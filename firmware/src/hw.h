// Drivers for every part on the robot. Same code on the real ESP32 and on the virtual electronics.
#pragma once
#include <Arduino.h>

namespace hw {

// ---------------------------------------------------------------- PCF8574 (line array, ToF XSHUT, red LED)
namespace expander {
bool begin();
void set_bit(int bit, bool high);
uint8_t line_bits();          // bit k = 1 when sensor k sees the dark line
}

// ---------------------------------------------------------------- motors (TB6612FNG)
namespace motors {
constexpr float MAX_DUTY = 0.75f;   // TT motors are 6 V parts; 0.75 x 8.2 V ~ 6 V
void begin();
void set(float left, float right);  // -1..1 of MAX_DUTY; sign = direction
void set_duty(float left, float right);  // raw PWM duty -1..1 (clamped to +-0.85)
void brake();
}

// ---------------------------------------------------------------- encoders (one channel, no direction)
namespace encoders {
void begin();
void counts(long& left, long& right);   // signed with the commanded direction
void raw(long& left, long& right);      // edges since boot, no direction (what the sensor gives)
constexpr float MM_PER_EDGE = 3.14159265f * 65.0f / 40.0f;
}

// ---------------------------------------------------------------- HC-SR04 x4, fired in opposite pairs
namespace sonar {
enum { FRONT, REAR, LEFT, RIGHT };
void begin();
void update();                 // call often; fires a pair every 30 ms
float metres(int which);       // < 0 = no echo
// Wiring check: a working HC-SR04 answers EVERY trigger with an ECHO pulse (~38 ms when nothing is in range).
// false = no pulse at all for 0.5 s while update() keeps firing = broken VCC/GND/TRIG/ECHO wire, never open space.
bool alive(int which);
const char* name(int which);   // "front", "rear", "left", "right"
}

// ---------------------------------------------------------------- VL53L0X x2 (diagonals)
namespace tof {
bool begin();                  // XSHUT sequence + re-addressing; call BEFORE colour::begin()
void update();
int mm(int which);             // 0 = left, 1 = right; -1 = out of range / not ready
}

// ---------------------------------------------------------------- TCS34725
namespace colour {
bool begin();
bool read(uint16_t& r, uint16_t& g, uint16_t& b, uint16_t& c);
}

// ---------------------------------------------------------------- MPU6050
namespace imu {
bool begin();
void calibrate(uint32_t ms);   // robot must stand still
void update();
float heading_deg();
float rate_dps();
bool rate_raw_dps(float& dps);   // gyro Z, no bias removed
}

// ---------------------------------------------------------------- buttons, LEDs, back-stop
namespace ui {
void begin();
bool start_pressed();
bool calibrate_pressed();
bool backstop();
void led(char colour, bool on);   // 'b', 'g', 'r'
}

// ---------------------------------------------------------------- claw servo (MG90S)
namespace claw {
// CARRY was 27: only ~1 mm of spare tendon for the lift, so a little extra jaw closure (soft
// contact, slip) dropped the piece onto the floor and the robot sat on it. 33 = 10 deg lift
// even with 0.7 mm extra closure.
#ifdef VHW_SIM
constexpr float OPEN = 0, GRIP = 21, CARRY = 33, STOW = 156, LOWER = 18;   // the twin's design tendon
#else
// Measured on the real gripper 2026-12-10 (systest angle finder, tendon re-tied 6 mm shorter): tendon taut 12,
// pads touch a 50 mm piece 30, piece ~1 cm up 36, arm upright 142. LOWER = just below GRIP for setting a piece down.
// 2nd run 2026-12-10 (142 went past vertical): taut 12, pads touch 38, ~1 cm up 42, upright 134.
constexpr float OPEN = 0, GRIP = 86, CARRY = 97, STOW = 156, LOWER = 83;   // 2026-12-11 late finder: taut 20, grip 86, carry 96, upright 156 (spool slipping on the horn - angles drift)
#endif
void begin(float start_deg);
void write(float deg);
}

// ---------------------------------------------------------------- battery
namespace battery {
void begin();
float volts();
}

}  // namespace hw
