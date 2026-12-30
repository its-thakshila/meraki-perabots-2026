// Real-hardware drivers. The "hil" build replaces this file with hw_hil.cpp (sensors from Webots over USB).
#ifndef HIL
#include "hw.h"
#ifdef ESP_PLATFORM
#include "soc/gpio_reg.h"
#include "soc/soc.h"
#include "soc/gpio_struct.h"
#endif
#ifndef DRAM_ATTR
#define DRAM_ATTR
#endif

#include <Wire.h>

#include "VL53L0X.h"
#include "pins.h"

namespace hw {

// ================================================================ I2C register helpers
static bool i2c_write8(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}
static bool i2c_read(uint8_t addr, uint8_t reg, uint8_t* buf, uint8_t n) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) buf[i] = uint8_t(Wire.read());
  return true;
}

// ================================================================ PCF8574
namespace expander {
static uint8_t latch = 0xFF;
static bool write_latch() {
  Wire.beginTransmission(ADDR_PCF);
  Wire.write(latch);
  return Wire.endTransmission() == 0;
}
bool begin() { latch = 0xFF; return write_latch(); }
void set_bit(int bit, bool high) {
  if (high) latch |= uint8_t(1 << bit);
  else latch &= uint8_t(~(1 << bit));
  write_latch();
}
uint8_t line_bits() {
  if (Wire.requestFrom(ADDR_PCF, (uint8_t)1) != 1) return 0;
  uint8_t raw = uint8_t(Wire.read());
  if (!linecfg::DARK_HIGH) raw = uint8_t(~raw);
  uint8_t bits = uint8_t(raw >> pcfpin::LINE0) & ((1 << pcfpin::LINE_N) - 1);   // P2..P7 (board v3)
  if (!linecfg::D1_ON_LEFT) {                            // mirror so bit 0 is always the leftmost sensor
    uint8_t m = 0;
    for (int k = 0; k < pcfpin::LINE_N; k++)
      if (bits >> k & 1) m |= uint8_t(1 << (pcfpin::LINE_N - 1 - k));
    bits = m;
  }
  return bits;
}
}  // namespace expander

// ================================================================ motors
namespace motors {
static int dir[2] = {0, 0};
int direction(int side) { return dir[side]; }
void begin() {
  for (int p : {pins::AIN1, pins::AIN2, pins::BIN1, pins::BIN2}) { pinMode(p, OUTPUT); digitalWrite(p, LOW); }
  ledcSetup(ledc_ch::MOTOR_A, 20000, 10);
  ledcSetup(ledc_ch::MOTOR_B, 20000, 10);
  ledcAttachPin(pins::PWMA, ledc_ch::MOTOR_A);
  ledcAttachPin(pins::PWMB, ledc_ch::MOTOR_B);
  ledcWrite(ledc_ch::MOTOR_A, 0);
  ledcWrite(ledc_ch::MOTOR_B, 0);
}
static void one(int side, float v) {
  int in1 = side ? pins::BIN1 : pins::AIN1, in2 = side ? pins::BIN2 : pins::AIN2;
  int ch = side ? ledc_ch::MOTOR_B : ledc_ch::MOTOR_A;
  v = constrain(v, -0.85f / MAX_DUTY, 0.85f / MAX_DUTY);
  if (v > 0) dir[side] = 1; else if (v < 0) dir[side] = -1;
  // duty 0 = short brake (IN1 = IN2 = HIGH). IN1 = IN2 = LOW would let the wheel coast, so
  // stop-before-reverse would wait much longer for the encoder pulses to stop.
  float w = (side == 0 && MOTOR_L_REVERSED) ? -v : v;   // wires swapped on the pads: flip the pins, not dir[]
  digitalWrite(in1, w >= 0 ? HIGH : LOW);
  digitalWrite(in2, w <= 0 ? HIGH : LOW);
  ledcWrite(ch, uint32_t(fabsf(v) * MAX_DUTY * 1023.0f));
}
void set(float left, float right) { one(0, left); one(1, right); }
void set_duty(float left, float right) {
  one(0, constrain(left, -0.85f, 0.85f) / MAX_DUTY);
  one(1, constrain(right, -0.85f, 0.85f) / MAX_DUTY);
}
void brake() {
  for (int p : {pins::AIN1, pins::AIN2, pins::BIN1, pins::BIN2}) digitalWrite(p, HIGH);
  ledcWrite(ledc_ch::MOTOR_A, 0);
  ledcWrite(ledc_ch::MOTOR_B, 0);
}
}  // namespace motors

// ================================================================ encoders
namespace encoders {
static volatile long cnt[2] = {0, 0}, edges[2] = {0, 0};
static volatile uint32_t last_us[2] = {0, 0};
static volatile uint32_t level[2] = {0, 0};   // last accepted pin level
// Glitch filter (bench test 2026-12-04: a slow hand turn gave 47 edges for 40 with a 0.5 ms filter). An edge counts
// only if the pin really changed level since the last counted edge AND 2 ms have passed. Top speed (MAX_DUTY,
// ~170 rpm, ~110 edges/s) puts edges ~4.5 ms or more apart, so real edges are never dropped.
static void IRAM_ATTR edge(int side, int pin) {
  uint32_t t = micros();
#ifdef ESP_PLATFORM
  uint32_t v = (GPIO.in >> pin) & 1;       // register read: digitalRead isn't safe in an ISR
#else
  uint32_t v = digitalRead(pin);           // virtual electronics
#endif
  if (v == level[side] || t - last_us[side] < 2000) return;
  level[side] = v;
  last_us[side] = t;
  edges[side]++;
  cnt[side] += motors::dir[side] >= 0 ? 1 : -1;   // read the array directly: a flash function must not run in an ISR
}
static void IRAM_ATTR isr_l() { edge(0, pins::ENC_L); }
static void IRAM_ATTR isr_r() { edge(1, pins::ENC_R); }
void begin() {
  pinMode(pins::ENC_L, INPUT_PULLUP);    // the module drives it; the pull-up only stops a loose pin from floating
  pinMode(pins::ENC_R, INPUT_PULLUP);
  level[0] = digitalRead(pins::ENC_L);
  level[1] = digitalRead(pins::ENC_R);
  attachInterrupt(digitalPinToInterrupt(pins::ENC_L), isr_l, CHANGE);
  attachInterrupt(digitalPinToInterrupt(pins::ENC_R), isr_r, CHANGE);
}
void counts(long& l, long& r) { noInterrupts(); l = cnt[0]; r = cnt[1]; interrupts(); }
void raw(long& l, long& r) { noInterrupts(); l = edges[0]; r = edges[1]; interrupts(); }
}  // namespace encoders

// ================================================================ sonar
namespace sonar {
// ISR rules on the ESP32 (found on the real board 2026-11-23: floating echo pins made the old ISR crash):
//  - no floating point in an ISR (the FPU state is not saved) -> the ISR stores the pulse width in us
//  - nothing from flash in an ISR -> pin bits in DRAM, level read straight from the GPIO register
//  - GPIO36/39 (ECHO LEFT/RIGHT) get ~80 ns false LOW pulses whenever the ADC runs (ESP32 errata 3.11,
//    the battery reading): a fall < 100 us after the rise is ignored, and so is the rise that follows it.
static const int echo_pin[4] = {pins::ECHO_FRONT, pins::ECHO_REAR, pins::ECHO_LEFT, pins::ECHO_RIGHT};
static DRAM_ATTR uint32_t echo_bit[4];
static volatile uint32_t rise[4], glitch[4];
static volatile uint32_t width_us[4] = {0, 0, 0, 0};   // 0 = no echo
static volatile uint32_t stamp[4] = {0, 0, 0, 0};
static uint32_t next_fire = 0;
static int pair = 0;
static inline bool IRAM_ATTR echo_high(int i) {
#ifdef ESP_PLATFORM
  return (REG_READ(GPIO_IN1_REG) & echo_bit[i]) != 0;    // echo pins are all 32..39
#else
  return digitalRead(echo_pin[i]);
#endif
}
static void IRAM_ATTR on_echo(int i) {
  uint32_t t = micros();
  if (echo_high(i)) {
    if (t - glitch[i] < 20) return;           // the line coming back after an ADC glitch: keep the real rise
    rise[i] = t;
    return;
  }
  uint32_t w = t - rise[i];
  if (w < 100) { glitch[i] = t; return; }     // too short for an echo (< 1.7 cm): ADC glitch / noise
  width_us[i] = (w < 3500) ? w : 0;          // 3.5 ms timeout = 0.60 m
  stamp[i] = t;
}
static void IRAM_ATTR e0() { on_echo(0); }
static void IRAM_ATTR e1() { on_echo(1); }
static void IRAM_ATTR e2() { on_echo(2); }
static void IRAM_ATTR e3() { on_echo(3); }
void begin() {
  pinMode(pins::TRIG_FR, OUTPUT);
  pinMode(pins::TRIG_LR, OUTPUT);
  digitalWrite(pins::TRIG_FR, LOW);
  digitalWrite(pins::TRIG_LR, LOW);
  void (*isr[4])() = {e0, e1, e2, e3};
  for (int i = 0; i < 4; i++) {
    echo_bit[i] = 1u << (echo_pin[i] - 32);
    pinMode(echo_pin[i], INPUT);
    attachInterrupt(digitalPinToInterrupt(echo_pin[i]), isr[i], CHANGE);
  }
}
static bool alive_flag[4] = {false, false, false, false};   // set in update(): no extra clock reads
void update() {
  uint32_t now = millis();
  if (now < next_fire) return;
  next_fire = now + 30;
  for (int i = 0; i < 4; i++)                      // any pulse (echo or the ~38 ms 'nothing' pulse) in 0.5 s
    alive_flag[i] = stamp[i] != 0 && int32_t(now * 1000u - stamp[i]) < 500000;   // < 0 = pulse in the last ms
  int trig = pair ? pins::TRIG_LR : pins::TRIG_FR;
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);
  pair ^= 1;
}
bool alive(int i) { return alive_flag[i]; }
const char* name(int i) { static const char* n[4] = {"front", "rear", "left", "right"}; return n[i & 3]; }
float metres(int i) {
  if (micros() - stamp[i] > 150000) return -1;   // nothing heard for 150 ms
  uint32_t w = width_us[i];
  return w ? w * 0.0001715f : -1.0f;
}
}  // namespace sonar

// ================================================================ VL53L0X
namespace tof {
static VL53L0X dev[2];
static int last[2] = {-1, -1};
static bool ok[2] = {false, false};
bool begin() {
  // Only the RIGHT ToF has an XSHUT line (PCF P6); the left one is always powered.
  // 1. Right off: it forgets any address and stays quiet.
  expander::set_bit(pcfpin::XSHUT_R, false);
  delay(10);
  // 2. Left: after a power-up it sits at 0x29 (shared with the TCS34725); after an ESP32-only
  //    reset it still has 0x30. setAddress() writes the new address to 0x29 and then talks to
  //    0x30, which is right in both cases (the write is harmless to the TCS34725).
  // 3. Right on, move it to 0x31 the same way. init() never runs at 0x29.
  const uint8_t addr[2] = {ADDR_TOF_L, ADDR_TOF_R};
  for (int i = 0; i < 2; i++) {
    if (i == 1) {
      expander::set_bit(pcfpin::XSHUT_R, true);
      delay(10);
    }
    dev[i].setTimeout(60);
    dev[i].setAddress(addr[i]);
    ok[i] = dev[i].init();
    if (ok[i]) dev[i].startContinuous();
  }
  return ok[0] && ok[1];
}
void update() {
  for (int i = 0; i < 2; i++) {
    if (!ok[i]) continue;
    if (dev[i].readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) {
      uint16_t v = dev[i].readRangeContinuousMillimeters();
      last[i] = (v >= 8000 || dev[i].timeoutOccurred()) ? -1 : int(v);
    }
  }
}
int mm(int i) { return last[i]; }
}  // namespace tof

// ================================================================ TCS34725
namespace colour {
bool begin() {
  uint8_t id = 0;
  if (!i2c_read(ADDR_TCS, 0x80 | 0x12, &id, 1)) return false;
  if (id != 0x44 && id != 0x4D) return false;
  i2c_write8(ADDR_TCS, 0x80 | 0x01, 0xF6);   // ATIME: 10 cycles = 24 ms
  i2c_write8(ADDR_TCS, 0x80 | 0x0F, 0x01);   // gain 4x
  i2c_write8(ADDR_TCS, 0x80 | 0x00, 0x01);   // PON
  delay(3);
  return i2c_write8(ADDR_TCS, 0x80 | 0x00, 0x03);   // PON | AEN
}
bool read(uint16_t& r, uint16_t& g, uint16_t& b, uint16_t& c) {
  uint8_t st = 0, d[8];
  if (!i2c_read(ADDR_TCS, 0x80 | 0x13, &st, 1) || !(st & 0x01)) return false;
  if (!i2c_read(ADDR_TCS, 0xA0 | 0x14, d, 8)) return false;
  c = uint16_t(d[0] | d[1] << 8);
  r = uint16_t(d[2] | d[3] << 8);
  g = uint16_t(d[4] | d[5] << 8);
  b = uint16_t(d[6] | d[7] << 8);
  return true;
}
}  // namespace colour

// ================================================================ MPU6050
namespace imu {
static float bias = 0, heading = 0, rate = 0;
static uint32_t last_us = 0;
static bool read_gz(float& dps) {
  uint8_t d[2];
  if (!i2c_read(ADDR_MPU, 0x47, d, 2)) return false;
  dps = int16_t(d[0] << 8 | d[1]) / 65.5f;
  if (IMU_UPSIDE_DOWN) dps = -dps;     // chip faces down: its Z axis points at the floor
  return true;
}
bool begin() {
  uint8_t who = 0;
  i2c_write8(ADDR_MPU, 0x6B, 0x00);   // wake up
  i2c_write8(ADDR_MPU, 0x1A, 0x03);   // DLPF 44 Hz
  i2c_write8(ADDR_MPU, 0x1B, 0x08);   // +-500 deg/s
  i2c_write8(ADDR_MPU, 0x1C, 0x08);   // +-4 g
  return i2c_read(ADDR_MPU, 0x75, &who, 1) && who == 0x68;
}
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
  rate = v - bias;
  heading += rate * (t - last_us) * 1e-6f;
  last_us = t;
}
float heading_deg() { return heading; }
bool rate_raw_dps(float& dps) { return read_gz(dps); }
float rate_dps() { return rate; }
}  // namespace imu

// ================================================================ UI
namespace ui {
void begin() {
  pinMode(pins::BTN_START, INPUT_PULLUP);   // GPIO12: never an external pull-up (boot strap)
  // CAL switches to 3V3 (2026-12-07): the DevKit drives its GPIO2 LED through a transistor whose base-emitter
  // junction holds the pin at ~0.67 V, so a button to GND read 'pressed' all the time. Released = LOW, pressed = HIGH,
  // and GPIO2 stays low at reset as uploading needs.
  pinMode(pins::BTN_CAL, INPUT_PULLDOWN);
  pinMode(pins::BACKSTOP, INPUT_PULLUP);    // TCRT5000 module drives it (LOW = piece seen); pull-up if it is unplugged
  pinMode(pins::LED_BLUE, OUTPUT);
  pinMode(pins::LED_GREEN, OUTPUT);
  digitalWrite(pins::LED_BLUE, LOW);
  digitalWrite(pins::LED_GREEN, LOW);
}
bool start_pressed() { return digitalRead(pins::BTN_START) == LOW; }
bool calibrate_pressed() { return digitalRead(pins::BTN_CAL) == HIGH; }
bool backstop() { return digitalRead(pins::BACKSTOP) == LOW; }
void led(char c, bool on) {
  if (c == 'b') digitalWrite(pins::LED_BLUE, on);
  else if (c == 'g') digitalWrite(pins::LED_GREEN, on);
  else expander::set_bit(pcfpin::LED_RED, !on);   // sink: LOW = on
}
}  // namespace ui

// ================================================================ claw
namespace claw {
void write(float deg) {
#ifndef VHW_SIM
  if (SERVO_REVERSED) deg = 180.0f - deg;      // mirrored on the real gripper (pins.h)
#endif
  float us = 500.0f + constrain(deg, 0.0f, 180.0f) / 180.0f * 1900.0f;
  ledcWrite(ledc_ch::SERVO, uint32_t(us / 20000.0f * 65536.0f));
}
void begin(float start_deg) {
  ledcSetup(ledc_ch::SERVO, 50, 16);
  ledcAttachPin(pins::SERVO, ledc_ch::SERVO);
  write(start_deg);
}
}  // namespace claw

// ================================================================ battery
namespace battery {
void begin() { analogSetPinAttenuation(pins::VBAT, ADC_11db); }
float volts() { return analogReadMilliVolts(pins::VBAT) / 1000.0f * (13300.0f / 3300.0f); }
}

}  // namespace hw
#endif  // !HIL
