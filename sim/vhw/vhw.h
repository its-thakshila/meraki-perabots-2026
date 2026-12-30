// Virtual electronics core: time, pins, nets, I2C bus, power rails and the Webots link.
#pragma once
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

namespace vhw {

constexpr uint64_t TICK_NS = 16000000ULL;  // Webots control step (16 ms)

// ---------------------------------------------------------------- Webots link frames
#pragma pack(push, 1)
struct SFrame {                 // physics -> firmware, at the END of the coming interval
  uint32_t magic, tick;
  float sonar[4];               // raw distance, m: front, rear, left, right
  float tof[2];                 // raw distance, mm: left, right
  float line[6];                // raw reflectance (Webots line sensors, Raykha D1-D6)
  float cam[3];                 // TCS34725 view: mean R, G, B level 0..255
  float gyro[3];                // rad/s, robot frame
  float accel[3];               // m/s^2
  double wheel[2];              // wheel angle, rad (left, right)
  float omega[2];               // wheel speed, rad/s
  float servo_load_A;           // servo current estimate from the claw model
  uint8_t backstop, key_start, key_cal, flags;
};
struct AFrame {                 // firmware -> physics
  uint32_t magic, tick;
  float motorV[2];              // average terminal voltage, signed (+ = forward)
  uint8_t motorMode[2];         // 0 coast, 1 drive, 2 brake
  uint8_t leds;                 // bit0 blue, bit1 green, bit2 red
  uint8_t servo_powered;
  float servo_us;               // pulse width, 0 = no signal
  float rails[4];               // VBAT, 5V, 3V3, SERVO
  float i_batt, soc;
  uint8_t status;               // bit0 reset follows, bit1 fuse blown, bit2 boot failed
  uint8_t pad[3];
};
#pragma pack(pop)
constexpr uint32_t MAGIC_S = 0x53574856, MAGIC_A = 0x41574856;

// ---------------------------------------------------------------- devices
struct Params : std::map<std::string, std::string> {
  std::string str(const std::string& k, const std::string& d = "") const;
  double num(const std::string& k, double d = 0) const;
};

class Device {
 public:
  std::string name, type;
  Params p;
  virtual ~Device() {}
  virtual void boot() {}
  virtual void interval_start() {}                       // after each Webots exchange
  virtual void on_input(const std::string& pin, int level) {}  // a GPIO/PCF output it listens to changed
  virtual bool drives(const std::string& pin, int& level, double& volts) { return false; }
  virtual double current(const std::string& rail) { return 0; }
  virtual void output(AFrame& a) {}                      // contribute to the frame sent to Webots
  // I2C
  virtual bool i2c_acks(uint8_t addr) { return false; }
  virtual void i2c_write(const uint8_t* d, size_t n) {}
  virtual void i2c_read(uint8_t* d, size_t n) {}
  // helpers for the core
  bool powered() const;
  double rail_v() const;
};

// ---------------------------------------------------------------- state shared with devices
extern uint64_t now_ns;
extern uint64_t interval_t0;
extern SFrame S_prev, S_next;
extern std::map<std::string, double> rail_v;
extern std::map<std::string, std::unique_ptr<Device>> devices;
double frac();                                  // 0..1 position inside the current interval
float lerp_f(float a, float b);
double lerp_d(double a, double b);
double rng_uniform();                           // 0..1
double rng_gauss(double sigma);

void schedule(uint64_t t_ns, std::function<void()> fn);
void advance(uint64_t dt_ns);

// a device output changed: update every GPIO / PCF pin wired to it (fires ISRs)
void device_output_changed(Device* d, const std::string& pin);
// level / PWM a device input sees (GPIO output, PCF latch, or a rail tie in its params)
int input_level(Device* d, const std::string& pin);
double input_pwm(Device* d, const std::string& pin, double* freq_hz = nullptr);

void report(const char* level, const char* fmt, ...);   // VHW diagnostics to the run log
void report_once(const std::string& key, const char* level, const char* fmt, ...);

std::unique_ptr<Device> make_device(const std::string& type);

}  // namespace vhw
