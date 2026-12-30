// ESP32-WROOM-32 pin map - must match hardware/electronics/wiring.html.
#pragma once
#include <Arduino.h>

namespace pins {   // main board v3 (single-sided PCB, 2026-11-25)
// 2026-12-07: the gripper back-stop is a TCRT5000 IR module (not a lever switch). Its output idles HIGH, which on
// GPIO12 (MTDI strap) would stop the ESP32 booting, so it moved to GPIO15 (BUTTONS START pin) and the START button
// (open = no pull, safe on GPIO12) moved to GPIO12 (BACK SIG pin). The PCB is unchanged: only the plugs swap.
constexpr int BTN_CAL = 2, LED_BLUE = 4, PWMA = 5, SCL = 13, SDA = 14, BTN_START = 12, LED_GREEN = 16, SERVO = 17;
constexpr int AIN2 = 18, AIN1 = 19, BIN1 = 21, BIN2 = 22, PWMB = 23, VBAT = 25, ENC_R = 26, ENC_L = 27;
constexpr int BACKSTOP = 15, TRIG_LR = 32, TRIG_FR = 33;   // IR module D0: LOW = piece seen (same as a pressed switch)
constexpr int ECHO_FRONT = 35, ECHO_REAR = 34, ECHO_LEFT = 39, ECHO_RIGHT = 36;
}  // namespace pins

namespace pcfpin {   // PCF8574 bits (main board v3, 2026-11-25)
constexpr int XSHUT_R = 0, LED_RED = 1, LINE0 = 2, LINE_N = 6;   // P0 = right ToF XSHUT, P1 = red LED, P2-P7 = Raykha S8 D1-D6 (via 2.2k)
}   // the left ToF has no XSHUT (always on): tof::begin() handles that

namespace linecfg {  // Raykha S8 middle six channels, 10 mm pitch - check both on the bench with the self-test
constexpr bool DARK_HIGH = true;    // module output HIGH on the black line (flip if the self-test shows 0 on black)
constexpr bool D1_ON_LEFT = true;   // D1 (PCF P0) is the robot's LEFTmost sensor (flip if the bits come out mirrored)
}

// 2026-12-07 bench: the IMU is mounted CHIP SIDE UP (accel Z +0.95 g at rest; a 90 deg left turn read -90.9 with true).
constexpr bool IMU_UPSIDE_DOWN = false;
// 2026-12-10: on the real gripper the tendon pulls in when the servo turns the OTHER way, so every claw angle
// (OPEN 0 .. STOW 156) is mirrored: written as 180 - angle. Real robot only (the simulator keeps 0 = 0).
constexpr bool SERVO_REVERSED = false;   // tried true 2026-12-10: the half-lift showed the original direction pulls
// Left motor's wires are swapped on the A01/A02 pads (bench test 2026-12-04, already soldered): its direction is flipped
// in software (hw.cpp motors, motortest.cpp). netlist.json tb6612.A_wires = reversed tells the simulator the same.
constexpr bool MOTOR_L_REVERSED = true;   // HW-123 mounted chip-down on the top deck: yaw rate sign flips

namespace ledc_ch {  // channels 0/1 share timer 0 (20 kHz), channel 2 owns timer 1 (50 Hz)
constexpr int MOTOR_A = 0, MOTOR_B = 1, SERVO = 2;
}

constexpr uint8_t ADDR_PCF = 0x20, ADDR_TOF_L = 0x30, ADDR_TOF_R = 0x31, ADDR_TCS = 0x29, ADDR_MPU = 0x68;
