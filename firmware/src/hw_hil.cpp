// Hardware-in-the-loop drivers (build env "hil"): the same hw.h API as hw.cpp, but every sensor
// value comes from Webots over the USB serial link and every actuator command goes back to it.
// Everything above this file (motion, perception, maze, sections, planner task) is the real
// firmware running on the real ESP32 at its own speed.
//
// Link (921600 baud, little-endian, packed, last byte = 8-bit sum of all bytes before it):
//   PC -> ESP32  HFrame "HILS" every 16 ms of simulated (= wall-clock) time
//   ESP32 -> PC  HAct   "HILA" sent right after each HFrame arrives (the current outputs)
// Text written with Serial.print / logf goes on the same line; the PC splits frames from text.
#ifdef HIL
#include <Preferences.h>

#include "hw.h"
#include "pins.h"

namespace hw {
namespace hil {

#pragma pack(push, 1)
struct HFrame {
  char magic[4];          // "HILS"
  uint32_t tick;
  float sonar[4];         // m, front rear left right; < 0 = no echo (what sonar::metres returns)
  int16_t tof[2];         // mm, left right; -1 = out of range
  uint8_t line;           // bit k = sensor k sees the dark line (k = 0 leftmost)
  uint8_t keys;           // bit0 START, bit1 CALIBRATE, bit2 back-stop closed
  uint16_t rgbc[4];       // TCS34725 counts at 24 ms / 4x: R G B C
  float gyro_dps;         // what read_gz() returns: yaw rate + chip bias + noise, deg/s
  uint32_t edges[2];      // encoder edges since boot, no direction
  float vbat;
  int8_t clues[4];        // blue green right left
  uint8_t nvs_cmd;        // 0 nothing, 1 write clues to flash, 2 erase "run" + "colour" (fresh flash)
  uint8_t chk;
};
struct HAct {
  char magic[4];          // "HILA"
  uint32_t tick;          // tick of the HFrame this answers
  float duty[2];          // PWM duty -1..1 left right, sign = direction
  uint8_t mode[2];        // 0 coast, 1 drive, 2 short brake
  uint8_t leds;           // bit0 blue, bit1 green, bit2 red
  uint8_t pad;
  float servo_us;
  uint32_t loop_gap_max_us;   // longest gap between two imu::update() calls since the last HAct
  uint32_t free_heap;
  uint8_t chk;
};
#pragma pack(pop)

static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static HFrame in;                         // latest valid frame
static volatile bool have = false;
static volatile uint32_t frames = 0;
static HAct out = {{'H', 'I', 'L', 'A'}};
static long edges_tot[2] = {0, 0}, cnt[2] = {0, 0};
static uint32_t edges_prev[2] = {0, 0};
static bool edges_init = false;
static volatile int dir[2] = {0, 0};
static volatile uint32_t gap_max = 0;

static uint8_t sum8(const uint8_t* p, size_t n) {
  uint8_t s = 0;
  while (n--) s += *p++;
  return s;
}

// send the current outputs; stats=true also hands over (and resets) the loop-gap maximum
static void send_act(bool stats) {
  uint32_t heap = ESP.getFreeHeap();
  HAct a;
  portENTER_CRITICAL(&mux);
  out.free_heap = heap;
  if (stats) { out.loop_gap_max_us = gap_max; gap_max = 0; }
  a = out;
  portEXIT_CRITICAL(&mux);
  a.chk = sum8(reinterpret_cast<const uint8_t*>(&a), sizeof a - 1);
  Serial.write(reinterpret_cast<const uint8_t*>(&a), sizeof a);   // one write = never split by a log line
}

static void got_frame(const HFrame& f) {
  portENTER_CRITICAL(&mux);
  if (!edges_init) { edges_prev[0] = f.edges[0]; edges_prev[1] = f.edges[1]; edges_init = true; }
  for (int s = 0; s < 2; s++) {
    long d = long(f.edges[s] - edges_prev[s]);
    edges_prev[s] = f.edges[s];
    edges_tot[s] += d;
    cnt[s] += dir[s] >= 0 ? d : -d;       // like the ISR: signed with the commanded direction
  }
  in = f;
  have = true;
  frames++;
  out.tick = f.tick;                      // the newest sensor frame the outputs are based on
  portEXIT_CRITICAL(&mux);
  send_act(true);
}

static void rx_task(void*) {
  static uint8_t buf[sizeof(HFrame)];
  size_t n = 0;
  for (;;) {
    while (Serial.available()) {
      uint8_t b = uint8_t(Serial.read());
      if (n < 4) {                                        // hunt for "HILS"
        if (b == uint8_t("HILS"[n])) buf[n++] = b;
        else n = (b == 'H') ? (buf[0] = b, 1) : 0;
        continue;
      }
      buf[n++] = b;
      if (n == sizeof(HFrame)) {
        if (sum8(buf, n - 1) == buf[n - 1]) got_frame(*reinterpret_cast<HFrame*>(buf));
        n = 0;
      }
    }
    vTaskDelay(1);
  }
}

static HFrame get() {
  portENTER_CRITICAL(&mux);
  HFrame f = in;
  portEXIT_CRITICAL(&mux);
  return f;
}

static void start() {
  static bool started = false;
  if (started) return;
  started = true;
  xTaskCreatePinnedToCore(rx_task, "hil_rx", 4096, nullptr, 3, nullptr, 0);
  Serial.println("HIL: waiting for Webots frames on the USB serial link");
  while (!have) delay(5);
  HFrame f = get();
  Preferences p;
  if (f.nvs_cmd == 2) {
    p.begin("run", false); p.clear(); p.end();
    p.begin("colour", false); p.clear(); p.end();
  } else if (f.nvs_cmd == 1) {
    int32_t c[4] = {f.clues[0], f.clues[1], f.clues[2], f.clues[3]};
    p.begin("colour", false); p.clear(); p.end();
    p.begin("run", false); p.clear(); p.putBytes("clues", c, sizeof c); p.end();
  }
  Serial.printf("HIL: link up (frame %u), flash: %s\n", unsigned(f.tick),
                f.nvs_cmd == 1 ? "clues written" : f.nvs_cmd == 2 ? "erased" : "kept");
}
}  // namespace hil

// ================================================================ PCF8574
namespace expander {
static uint8_t latch = 0xFF;
bool begin() { latch = 0xFF; return true; }
void set_bit(int bit, bool high) {
  if (high) latch |= uint8_t(1 << bit);
  else latch &= uint8_t(~(1 << bit));
  portENTER_CRITICAL(&hil::mux);
  if (latch & (1 << pcfpin::LED_RED)) hil::out.leds &= ~4; else hil::out.leds |= 4;   // sink: LOW = on
  portEXIT_CRITICAL(&hil::mux);
}
uint8_t line_bits() { return hil::get().line; }
}  // namespace expander

// ================================================================ motors
namespace motors {
int direction(int side) { return hil::dir[side]; }
void begin() {}
static void one(int side, float v) {
  v = constrain(v, -0.85f / MAX_DUTY, 0.85f / MAX_DUTY);
  if (v > 0) hil::dir[side] = 1; else if (v < 0) hil::dir[side] = -1;
  portENTER_CRITICAL(&hil::mux);
  hil::out.duty[side] = v * MAX_DUTY;
  hil::out.mode[side] = v == 0 ? 2 : 1;           // duty 0 = short brake, as in hw.cpp
  portEXIT_CRITICAL(&hil::mux);
}
// each command goes to Webots at once: the link then adds ~1 frame of delay, like the real wiring adds none
void set(float left, float right) { one(0, left); one(1, right); hil::send_act(false); }
void set_duty(float left, float right) {
  one(0, constrain(left, -0.85f, 0.85f) / MAX_DUTY);
  one(1, constrain(right, -0.85f, 0.85f) / MAX_DUTY);
  hil::send_act(false);
}
void brake() { one(0, 0); one(1, 0); hil::send_act(false); }
}  // namespace motors

// ================================================================ encoders
namespace encoders {
void begin() {}
void counts(long& l, long& r) {
  portENTER_CRITICAL(&hil::mux);
  l = hil::cnt[0]; r = hil::cnt[1];
  portEXIT_CRITICAL(&hil::mux);
}
void raw(long& l, long& r) {
  portENTER_CRITICAL(&hil::mux);
  l = hil::edges_tot[0]; r = hil::edges_tot[1];
  portEXIT_CRITICAL(&hil::mux);
}
}  // namespace encoders

// ================================================================ sonar / ToF / colour
namespace sonar {
void begin() {}
void update() {}
float metres(int i) { return hil::get().sonar[i]; }
bool alive(int) { return true; }                   // HIL: Webots supplies the readings
const char* name(int i) { static const char* n[4] = {"front", "rear", "left", "right"}; return n[i & 3]; }
}  // namespace sonar

namespace tof {
bool begin() { return true; }
void update() {}
int mm(int i) { return hil::get().tof[i]; }
}  // namespace tof

namespace colour {
bool begin() { return true; }
bool read(uint16_t& r, uint16_t& g, uint16_t& b, uint16_t& c) {
  hil::HFrame f = hil::get();
  r = f.rgbc[0]; g = f.rgbc[1]; b = f.rgbc[2]; c = f.rgbc[3];
  return true;
}
}  // namespace colour

// ================================================================ MPU6050 (same maths as hw.cpp)
namespace imu {
static float bias = 0, heading = 0, rate = 0;
static uint32_t last_us = 0;
static uint32_t raw_last_us = 0;
static bool read_gz(float& dps) { dps = hil::get().gyro_dps; return true; }
bool begin() { return true; }
void calibrate(uint32_t ms) {
  double sum = 0;
  int n = 0;
  uint32_t end = millis() + ms;
  while (millis() < end) {
    float v;
    if (read_gz(v)) { sum += v; n++; }
    delay(2);
  }
  bias = n ? float(sum / n) : 0;
  heading = 0;
  last_us = micros();
}
void update() {
  float v;
  if (!read_gz(v)) return;
  uint32_t t = micros();
  uint32_t gap = t - last_us;
  rate = v - bias;
  heading += rate * gap * 1e-6f;
  last_us = t;
}
float heading_deg() { return heading; }
bool rate_raw_dps(float& dps) {      // motion.cpp reads this once per control tick: time the loop here
  uint32_t t = micros(), gap = t - raw_last_us;
  raw_last_us = t;
  if (gap > hil::gap_max && gap < 5000000) hil::gap_max = gap;
  return read_gz(dps);
}
float rate_dps() { return rate; }
}  // namespace imu

// ================================================================ UI
namespace ui {
void begin() { hil::start(); }          // first driver setup() calls: bring the link up here
bool start_pressed() { return hil::get().keys & 1; }
bool calibrate_pressed() { return hil::get().keys & 2; }
bool backstop() { return hil::get().keys & 4; }
void led(char c, bool on) {
  if (c == 'r') { expander::set_bit(pcfpin::LED_RED, !on); return; }
  uint8_t m = c == 'b' ? 1 : 2;
  portENTER_CRITICAL(&hil::mux);
  if (on) hil::out.leds |= m; else hil::out.leds &= ~m;
  portEXIT_CRITICAL(&hil::mux);
}
}  // namespace ui

// ================================================================ claw
namespace claw {
void write(float deg) {
  float us = 500.0f + constrain(deg, 0.0f, 180.0f) / 180.0f * 1900.0f;
  portENTER_CRITICAL(&hil::mux);
  hil::out.servo_us = us;
  portEXIT_CRITICAL(&hil::mux);
}
void begin(float start_deg) { write(start_deg); }
}  // namespace claw

// ================================================================ battery
namespace battery {
void begin() {}
float volts() { return hil::get().vbat; }
}  // namespace battery

}  // namespace hw
#endif  // HIL
