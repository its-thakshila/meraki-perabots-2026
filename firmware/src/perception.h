// Floor colour and line position - port of perception.py, plus the colour calibration
// sequence (long press of CALIBRATE) whose results are kept in flash.
#pragma once
#include <Arduino.h>

namespace perception {

enum Colour { BLACK, WHITE, RED, GREEN, BLUE };
const char* name(Colour c);

void load_calibration();                         // from NVS at boot
Colour classify(uint16_t r, uint16_t g, uint16_t b, uint16_t c);
bool read_colour(Colour& out, uint16_t* raw4 = nullptr);   // false if no new sample

uint8_t line_bits();                             // bit k = sensor k (0 = leftmost) on the dark line
int count_bits(uint8_t bits);
void print_calibration();
bool line_offset(uint8_t bits, float& off_m);   // + = line to the robot's left

void run_calibration();                          // guided: red, white, black, blue, green
}  // namespace perception
