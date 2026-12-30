// Behavioural models of every part on the robot, seen from the ESP32's pins and I2C bus.
#include <cmath>
#include <cstring>

#include "Arduino.h"
#include "vhw.h"

namespace vhw {
extern uint8_t pcf_latch_cache;
int pcf_external(int bit);
void pcf_latch_changed(uint8_t old_latch, uint8_t new_latch);
bool has_connection(Device* d, const std::string& pin);

static double rail_of(const std::string& r) {
  auto it = rail_v.find(r);
  return it == rail_v.end() ? 0 : it->second;
}

// ================================================================ ESP32 itself
struct Esp32 : Device {
  double current(const std::string& r) override { return r == "3V3" ? 0.080 : 0; }
};

// ================================================================ HC-SR04 ultrasonic
// TRIG falling edge after >= 10 us HIGH starts a ping. ECHO rises ~450 us later and stays
// HIGH for the round trip (5.83 us/mm). No echo -> ECHO stays HIGH ~38 ms, and the module
// ignores new triggers until ECHO is LOW again.
struct HCSR04 : Device {
  int echo = 0;
  uint64_t trig_rise = 0, busy_until = 0;
  int ch() const { return int(p.num("channel")); }
  void on_input(const std::string& pin, int level) override {
    if (pin != "TRIG" || !powered()) return;
    if (level) { trig_rise = now_ns; return; }
    if (now_ns - trig_rise < 8000 || now_ns < busy_until) return;
    double d = lerp_f(S_prev.sonar[ch()], S_next.sonar[ch()]);
    double dur_us;
    bool none = d >= 4.0 || rng_uniform() < 0.02 || (d < 0.025 && rng_uniform() < 0.5);
    dur_us = none ? 38000.0 : (std::max(d, 0.02) * 2.0 / 343.0 * 1e6 + rng_gauss(3));
    uint64_t t_rise = now_ns + 450000, t_fall = t_rise + uint64_t(dur_us * 1000);
    busy_until = t_fall + 200000;
    schedule(t_rise, [this] { echo = 1; device_output_changed(this, "ECHO"); });
    schedule(t_fall, [this] { echo = 0; device_output_changed(this, "ECHO"); });
  }
  bool drives(const std::string& pin, int& level, double& v) override {
    if (pin != "ECHO" || !powered()) return false;
    level = echo;
    v = echo ? rail_v() : 0.0;
    return true;
  }
  double current(const std::string& r) override { return r == p.str("rail") && powered() ? 0.015 : 0; }
};

// ================================================================ VL53L0X time-of-flight
// Enough of the register map for the Pololu library: model ID, SPAD info, reference
// calibration, single / continuous ranging, interrupt flag, address change, XSHUT reset.
struct VL53L0X : Device {
  uint8_t reg[256];
  uint8_t addr = 0x29, ptr = 0;
  bool enabled = true, cont = false;
  uint64_t ready_at = UINT64_MAX, t_start = 0, boot_until = 0;
  long consumed = 0;
  uint16_t latched_mm = 8190;
  static constexpr uint64_t BUDGET = 33000000ULL;
  void reset() {
    memset(reg, 0, sizeof reg);
    addr = 0x29;
    cont = false;
    ready_at = UINT64_MAX;
  }
  void boot() override {
    reset();
    enabled = !has_connection(this, "XSHUT") || input_level(this, "XSHUT");
  }
  void on_input(const std::string& pin, int level) override {
    if (pin != "XSHUT") return;
    if (!level && enabled) { enabled = false; reset(); }
    if (level && !enabled) { enabled = true; reset(); boot_until = now_ns + 1200000; }
  }
  int ch() const { return int(p.num("channel")); }
  bool ready() const {
    if (cont) return long((now_ns - t_start) / BUDGET) > consumed;
    return now_ns >= ready_at;
  }
  uint16_t measure() const {
    double mm = lerp_f(S_prev.tof[ch()], S_next.tof[ch()]);
    if (mm > 1200 || mm <= 0) return 8190;          // out of range
    mm = mm * (1 + rng_gauss(0.015)) + rng_gauss(2);
    return uint16_t(std::max(30.0, mm));            // blind zone reads ~30 mm, never "nothing"
  }
  bool i2c_acks(uint8_t a) override { return enabled && now_ns >= boot_until && a == addr; }
  void i2c_write(const uint8_t* d, size_t n) override {
    if (!n) return;
    ptr = d[0];
    for (size_t i = 1; i < n; i++) wr(uint8_t(ptr + i - 1), d[i]);
  }
  void wr(uint8_t r, uint8_t v) {
    reg[r] = v;
    if (r == 0x8A) addr = v & 0x7F;
    if (r == 0x0B && (v & 1)) {                    // SYSTEM_INTERRUPT_CLEAR
      if (cont) consumed = long((now_ns - t_start) / BUDGET);
      else ready_at = UINT64_MAX;
    }
    if (r == 0x00 && reg[0xFF] == 0x00 && reg[0x80] == 0x00) {   // SYSRANGE_START on page 0
      if (v & 0x06) { cont = true; t_start = now_ns; consumed = 0; }
      else if (v & 0x01) { cont = false; ready_at = now_ns + ((v & 0x40) || v == 0x01 ? 2000000 : BUDGET); }
      else { cont = false; ready_at = UINT64_MAX; }
    }
  }
  uint8_t rd(uint8_t r) {
    switch (r) {
      case 0xC0: return 0xEE;                      // IDENTIFICATION_MODEL_ID
      case 0x83: return reg[0x83] | 0x10;
      case 0x92: return 0x85;                      // 5 reference SPADs, aperture type
      case 0x13: return ready() ? 0x07 : 0x00;     // RESULT_INTERRUPT_STATUS
      case 0x00: return reg[0x00] & 0xFE;          // start bit self-clears
      case 0x1E: latched_mm = measure(); return uint8_t(latched_mm >> 8);
      case 0x1F: return uint8_t(latched_mm);
      case 0xF8: case 0xF9: return 0;              // OSC_CALIBRATE_VAL
      default: return reg[r];
    }
  }
  void i2c_read(uint8_t* d, size_t n) override {
    for (size_t i = 0; i < n; i++) d[i] = rd(uint8_t(ptr + i));
    ptr = uint8_t(ptr + n);
  }
  double current(const std::string& r) override {
    if (r != p.str("rail") || !powered()) return 0;
    return enabled ? (cont ? 0.019 : 0.005) : 0.000005;
  }
};

// ================================================================ TCS34725 colour sensor
struct TCS34725 : Device {
  uint8_t reg[32];
  uint8_t ptr = 0;
  bool autoinc = false;
  uint64_t integ_start = 0;
  uint16_t data[4] = {0, 0, 0, 0};                 // C, R, G, B
  void boot() override { memset(reg, 0, sizeof reg); reg[0x01] = 0xFF; reg[0x12] = 0x44; }
  bool i2c_acks(uint8_t a) override { return a == 0x29; }
  double int_ms() const { return (256 - reg[0x01]) * 2.4; }
  bool valid() const { return (reg[0] & 3) == 3 && now_ns >= integ_start + uint64_t(int_ms() * 1e6); }
  void latch() {
    static const double gains[4] = {1, 4, 16, 60};
    double k = 30.0 * gains[reg[0x0F] & 3] / 4.0 * int_ms() / 24.0;
    double maxc = std::min(65535.0, 1024.0 * (256 - reg[0x01]));
    double rgb[3];
    for (int i = 0; i < 3; i++) rgb[i] = std::min(maxc, lerp_f(S_prev.cam[i], S_next.cam[i]) * k * (1 + rng_gauss(0.01)));
    data[1] = uint16_t(std::max(0.0, rgb[0]));
    data[2] = uint16_t(std::max(0.0, rgb[1]));
    data[3] = uint16_t(std::max(0.0, rgb[2]));
    data[0] = uint16_t(std::min(maxc, rgb[0] + rgb[1] + rgb[2]));
  }
  void i2c_write(const uint8_t* d, size_t n) override {
    if (!n) return;
    if (!(d[0] & 0x80)) { report_once("tcscmd", "WARN", "TCS34725: byte without the command bit (0x80)"); return; }
    ptr = d[0] & 0x1F;
    autoinc = ((d[0] >> 5) & 3) == 1;
    for (size_t i = 1; i < n; i++) {
      uint8_t r = autoinc ? uint8_t(ptr + i - 1) : ptr;
      uint8_t old = reg[r];
      if (r != 0x12 && r != 0x13) reg[r] = d[i];
      if (r == 0x00 && (d[i] & 3) == 3 && (old & 3) != 3) integ_start = now_ns;
    }
  }
  void i2c_read(uint8_t* d, size_t n) override {
    if (ptr >= 0x14 && ptr <= 0x1B && valid()) latch();
    for (size_t i = 0; i < n; i++) {
      uint8_t r = autoinc ? uint8_t(ptr + i) : ptr;
      if (r == 0x13) d[i] = valid() ? 0x11 : 0x10;
      else if (r >= 0x14 && r <= 0x1B) { uint16_t w = data[(r - 0x14) / 2]; d[i] = (r & 1) ? uint8_t(w >> 8) : uint8_t(w); }
      else d[i] = reg[r & 0x1F];
    }
  }
  double current(const std::string& r) override { return r == p.str("rail") && powered() ? 0.0123 : 0; }
};

// ================================================================ MPU6050 IMU
struct MPU6050 : Device {
  uint8_t reg[128];
  uint8_t ptr = 0;
  double gbias[3], abias[3];
  void boot() override {
    memset(reg, 0, sizeof reg);
    reg[0x6B] = 0x40;   // sleeping after power-up
    reg[0x75] = 0x68;
    for (int i = 0; i < 3; i++) {
      gbias[i] = (rng_uniform() * 2 - 1) * 2.0 * DEG_TO_RAD;
      abias[i] = (rng_uniform() * 2 - 1) * 0.08;
    }
  }
  void interval_start() override {
    for (int i = 0; i < 3; i++) gbias[i] += rng_gauss(0.004 * DEG_TO_RAD * std::sqrt(TICK_NS / 1e9));
  }
  uint8_t addr() const { return uint8_t(0x68 + int(p.num("ad0"))); }
  bool i2c_acks(uint8_t a) override { return a == addr(); }
  void i2c_write(const uint8_t* d, size_t n) override {
    if (!n) return;
    ptr = d[0] & 0x7F;
    for (size_t i = 1; i < n; i++) {
      uint8_t r = uint8_t((ptr + i - 1) & 0x7F);
      if (r == 0x6B && (d[i] & 0x80)) { boot(); continue; }   // DEVICE_RESET
      if (r != 0x75) reg[r] = d[i];
    }
  }
  int16_t sample(int idx) {
    bool sleeping = reg[0x6B] & 0x40;
    if (sleeping) return 0;
    if (idx < 3) {
      static const double lsb_g[4] = {16384, 8192, 4096, 2048};
      double a = lerp_f(S_prev.accel[idx], S_next.accel[idx]) + abias[idx] + rng_gauss(0.03);
      if (p.num("upside_down", 0) && idx > 0) a = -a;
      return int16_t(std::max(-32768.0, std::min(32767.0, a / 9.81 * lsb_g[(reg[0x1C] >> 3) & 3])));
    }
    if (idx == 3) return int16_t((30.0 - 36.53) * 340);       // ~30 C
    static const double lsb_dps[4] = {131, 65.5, 32.8, 16.4};
    int k = idx - 4;
    double w = lerp_f(S_prev.gyro[k], S_next.gyro[k]) + gbias[k] + rng_gauss(0.05 * DEG_TO_RAD);
    if (p.num("upside_down", 0) && k > 0) w = -w;            // board turned over about x: y and z flip
    return int16_t(std::max(-32768.0, std::min(32767.0, w * RAD_TO_DEG * lsb_dps[(reg[0x1B] >> 3) & 3])));
  }
  void i2c_read(uint8_t* d, size_t n) override {
    int16_t cache[7];
    bool have = false;
    for (size_t i = 0; i < n; i++) {
      uint8_t r = uint8_t((ptr + i) & 0x7F);
      if (r >= 0x3B && r <= 0x48) {
        if (!have) { for (int k = 0; k < 7; k++) cache[k] = sample(k); have = true; }   // one consistent sample
        int16_t w = cache[(r - 0x3B) / 2];
        d[i] = ((r - 0x3B) & 1) ? uint8_t(w) : uint8_t(uint16_t(w) >> 8);
      } else {
        d[i] = reg[r];
      }
    }
    ptr = uint8_t((ptr + n) & 0x7F);
  }
  double current(const std::string& r) override {
    if (r != p.str("rail") || !powered()) return 0;
    return (reg[0x6B] & 0x40) ? 0.00001 : 0.0039;
  }
};

// ================================================================ PCF8574 I/O expander
struct PCF8574 : Device {
  void boot() override { pcf_latch_cache = 0xFF; }
  bool i2c_acks(uint8_t a) override { return a == uint8_t(p.num("addr", 32)); }
  void i2c_write(const uint8_t* d, size_t n) override {
    if (!n) return;
    uint8_t old = pcf_latch_cache;
    pcf_latch_cache = d[n - 1];
    if (old != pcf_latch_cache) pcf_latch_changed(old, pcf_latch_cache);
  }
  void i2c_read(uint8_t* d, size_t n) override {
    uint8_t v = 0;
    for (int b = 0; b < 8; b++) {
      int lvl = ((pcf_latch_cache >> b) & 1) ? pcf_external(b) : 0;
      v |= uint8_t(lvl << b);
    }
    for (size_t i = 0; i < n; i++) d[i] = v;
  }
  double current(const std::string& r) override { return r == p.str("rail") && powered() ? 0.0001 : 0; }
};

// ================================================================ N-channel TCRT5000 line array (comparator outputs)
// type "line5" (old 5-ch board) or "line" with channels=N (Raykha S8: 6 of its 8 channels on a 5 V rail,
// each output through a series resistor into the 3.3 V PCF8574: the clamp current stays tiny)
struct Line5 : Device {
  bool drives(const std::string& pin, int& level, double& v) override {
    if (pin.rfind("OUT", 0) != 0 || !powered()) return false;
    int k = atoi(pin.c_str() + 3) - 1;
    int n = type == "line5" ? 5 : int(p.num("channels", 6));
    if (k < 0 || k >= n || k >= 6) return false;
    double raw = lerp_f(S_prev.line[k], S_next.line[k]);
    bool dark = raw < p.num("threshold", 150);
    int dl = int(p.num("dark_level", 1));
    level = dark ? dl : 1 - dl;
    v = level ? rail_v() : 0;
    return true;
  }
  double current(const std::string& r) override { return r == p.str("rail") && powered() ? 0.065 : 0; }
};

// ================================================================ LM393 slot encoder (20-slot disc)
struct SlotEncoder : Device {
  int level = 0;
  int idx() const { return p.str("wheel") == "right" ? 1 : 0; }
  double step() const { return 2 * PI / (2 * p.num("slots", 20)); }
  void boot() override { level = int(std::floor(S_next.wheel[idx()] / step())) & 1; }
  void set(int l) { level = l; device_output_changed(this, "DO"); }
  void interval_start() override {
    double a0 = S_prev.wheel[idx()], a1 = S_next.wheel[idx()];
    if (!powered() || a0 == a1) return;
    double st = step();
    long q0 = long(std::floor(a0 / st)), q1 = long(std::floor(a1 / st));
    long n = std::labs(q1 - q0);
    int dir = q1 > q0 ? 1 : -1;
    for (long j = 1; j <= n; j++) {
      long q = q0 + dir * j;
      double edge_angle = (dir > 0 ? q : q + 1) * st;
      double f = (edge_angle - a0) / (a1 - a0);
      uint64_t t = interval_t0 + uint64_t(std::min(1.0, std::max(0.0, f)) * TICK_NS);
      int l = int(q & 1);
      schedule(t, [this, l] { set(l); });
      if (rng_uniform() < 0.002) {                  // comparator chatter on a slot edge
        schedule(t + 15000, [this, l] { set(1 - l); });
        schedule(t + 30000, [this, l] { set(l); });
      }
    }
  }
  bool drives(const std::string& pin, int& l, double& v) override {
    if (pin != "DO" || !powered()) return false;
    l = level;
    v = level ? rail_v() : 0;
    return true;
  }
  double current(const std::string& r) override { return r == p.str("rail") && powered() ? 0.012 : 0; }
};

// ================================================================ buttons and switches (to GND)
struct Button : Device {
  int last = 0;
  bool pressed() const {
    auto k = p.str("key");
    if (k == "start") return S_next.key_start;
    if (k == "calibrate") return S_next.key_cal;
    return S_next.backstop;
  }
  void interval_start() override {
    int now = pressed();
    if (now != last) { last = now; device_output_changed(this, type == "switch" ? "NO" : "1"); }
  }
  bool drives(const std::string& pin, int& l, double& v) override {
    if (!pressed()) return false;   // open contact: the pull-up (or pull-down) decides
    bool hi = p.num("active_high", 0) != 0;   // CAL switches to 3V3 since 2026-12-07
    l = hi ? 1 : 0;
    v = hi ? 3.3 : 0;
    return true;
  }
};

// ================================================================ LEDs
struct Led : Device {
  bool on() const {
    if (has_connection(const_cast<Led*>(this), "K"))       // cathode on a sinking pin (PCF8574)
      return !input_level(const_cast<Led*>(this), "K") && rail_of(p.str("anode_rail", "3V3")) > p.num("vf");
    return input_level(const_cast<Led*>(this), "A") && rail_of("3V3") > p.num("vf");
  }
  double amps() const { return std::max(0.0, (3.3 - p.num("vf")) / p.num("series_ohm", 220)); }
  void boot() override {
    if (amps() > 0.028)
      report("WARN", "%s: %.0f mA through the pin (ESP32 / PCF8574 limit ~20-25 mA) - use a larger resistor", name.c_str(),
             amps() * 1000);
  }
  double current(const std::string& r) override { return r == "3V3" && on() ? amps() : 0; }
  void output(AFrame& a) override {
    if (!on()) return;
    auto c = p.str("color");
    a.leds |= c == "blue" ? 1 : (c == "green" ? 2 : 4);
  }
};

// ================================================================ battery-sense divider
struct Divider : Device {
  bool drives(const std::string& pin, int& l, double& v) override {
    double top = p.num("top_ohm", 10000), bot = p.num("bottom_ohm", 3300);
    v = rail_of(p.str("from", "VBAT")) * bot / (top + bot);
    l = v > 1.65;
    return true;
  }
  double current(const std::string& r) override {
    return r == p.str("from", "VBAT") ? rail_of(r) / (p.num("top_ohm", 10000) + p.num("bottom_ohm", 3300)) : 0;
  }
};

// ================================================================ TB6612FNG motor driver + TT motors
struct TB6612 : Device {
  double i_vm = 0;
  static constexpr double R_MOTOR = 7.5, KE = 0.238, I_NOLOAD = 0.10;
  void output(AFrame& a) override {
    double vm = rail_of(p.str("vm", "VBAT"));
    bool on = powered() && input_level(this, "stby") && vm > 2.5;
    i_vm = 0;
    const char* in1[2] = {"AIN1", "BIN1"};
    const char* in2[2] = {"AIN2", "BIN2"};
    const char* pwm[2] = {"PWMA", "PWMB"};
    for (int k = 0; k < 2; k++) {
      int side = (p.str(k == 0 ? "A" : "B") == "right") ? 1 : 0;
      double V = 0;
      uint8_t mode = 0;
      if (on) {
        int a1 = input_level(this, in1[k]), a2 = input_level(this, in2[k]);
        double duty = input_pwm(this, pwm[k]);
        if (a1 == a2) mode = a1 ? 2 : 0;
        else if (duty <= 0) mode = 2;   // PWM low = short brake
        else {
          mode = 1;
          double sgn = a1 ? 1.0 : -1.0;
          if (p.str(k == 0 ? "A_wires" : "B_wires", "") == "reversed") sgn = -sgn;   // motor wires swapped on the pads
          V = sgn * std::max(0.0, duty * vm - 0.15);
          double e = KE * S_next.omega[side];
          double im = std::max(0.0, (std::fabs(V) - sgn * e) / R_MOTOR) + I_NOLOAD;
          i_vm += duty * im;
        }
      }
      a.motorV[side] = float(V);
      a.motorMode[side] = mode;
    }
  }
  double current(const std::string& r) override {
    if (r == p.str("vm", "VBAT")) return i_vm;
    return r == p.str("rail") && powered() ? 0.002 : 0;
  }
};

// ================================================================ MG90S servo
extern double servo_spike_t0, servo_spike_amp;
struct Servo : Device {
  bool signal = false;
  double last_us = 0;
  void output(AFrame& a) override {
    double f = 0;
    double duty = input_pwm(this, "SIG", &f);
    double us = (f > 0 && duty > 0) ? duty / f * 1e6 : 0;
    signal = us > 400 && us < 2600 && f > 40 && f < 400;
    // a new position makes the motor start against its gears: stall surge (MG90S up to ~1.2 A),
    // scaled by the size of the step (small ramp steps give small surges)
    if (signal && last_us > 0 && fabs(us - last_us) > 3 && rail_v() > 4.0) {
      double deg = fabs(us - last_us) / 11.1;
      servo_spike_t0 = (now_ns + TICK_NS) / 1e9;          // applies from the next power step
      servo_spike_amp = std::min(0.85, 0.85 * deg / 10.0);
    }
    last_us = signal ? us : 0;
    if (us > 0 && !signal) report_once("srvpw", "WARN", "servo signal %.0f us at %.0f Hz is outside 500-2400 us / 50 Hz", us, f);
    a.servo_us = signal ? float(us) : 0.f;
    a.servo_powered = rail_v() > 4.0;
  }
  double current(const std::string& r) override {
    if (r != p.str("rail") || rail_v() < 4.0) return 0;
    return signal ? S_next.servo_load_A : 0.008;
  }
};

std::unique_ptr<Device> make_device(const std::string& t) {
  if (t == "esp32") return std::make_unique<Esp32>();
  if (t == "hcsr04") return std::make_unique<HCSR04>();
  if (t == "vl53l0x") return std::make_unique<VL53L0X>();
  if (t == "tcs34725") return std::make_unique<TCS34725>();
  if (t == "mpu6050") return std::make_unique<MPU6050>();
  if (t == "pcf8574") return std::make_unique<PCF8574>();
  if (t == "line5" || t == "line") return std::make_unique<Line5>();
  if (t == "slot_encoder") return std::make_unique<SlotEncoder>();
  if (t == "button" || t == "switch") return std::make_unique<Button>();
  if (t == "led") return std::make_unique<Led>();
  if (t == "divider") return std::make_unique<Divider>();
  if (t == "tb6612") return std::make_unique<TB6612>();
  if (t == "servo") return std::make_unique<Servo>();
  return nullptr;
}

}  // namespace vhw
