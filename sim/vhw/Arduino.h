// Virtual ESP32 Arduino core (subset of arduino-esp32 2.x) for running the robot firmware
// against the virtual electronics. The firmware includes this instead of the real core.
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <cstdarg>
#include <algorithm>

typedef uint8_t byte;
typedef bool boolean;

#define HIGH 0x1
#define LOW 0x0
#define INPUT 0x01
#define OUTPUT 0x03
#define PULLUP 0x04
#define INPUT_PULLUP 0x05
#define PULLDOWN 0x08
#define INPUT_PULLDOWN 0x09
#define RISING 0x01
#define FALLING 0x02
#define CHANGE 0x03
#define IRAM_ATTR
#define digitalPinToInterrupt(p) (p)
#ifndef PI
#define PI 3.14159265358979323846
#endif
#define DEG_TO_RAD 0.017453292519943295
#define RAD_TO_DEG 57.29577951308232

enum adc_attenuation_t { ADC_0db, ADC_2_5db, ADC_6db, ADC_11db };

using std::isinf;   // arduino-esp32's Arduino.h has the same using-declarations
using std::isnan;
using std::max;
using std::min;

template <class T, class L, class H> inline T constrain(T x, L lo, H hi) { return x < lo ? lo : (x > hi ? hi : x); }

void pinMode(uint8_t pin, uint8_t mode);
void digitalWrite(uint8_t pin, uint8_t val);
int digitalRead(uint8_t pin);
uint16_t analogRead(uint8_t pin);
uint32_t analogReadMilliVolts(uint8_t pin);
void analogSetPinAttenuation(uint8_t pin, adc_attenuation_t att);
double ledcSetup(uint8_t chan, double freq, uint8_t resolution_bits);
void ledcAttachPin(uint8_t pin, uint8_t chan);
void ledcWrite(uint8_t chan, uint32_t duty);
void attachInterrupt(uint8_t pin, void (*isr)(void), int mode);
void detachInterrupt(uint8_t pin);
unsigned long millis();
unsigned long micros();
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);
void yield();
void esp_restart();
inline void noInterrupts() {}
inline void interrupts() {}
long random(long howbig);
long random(long howsmall, long howbig);
void randomSeed(unsigned long seed);

class HardwareSerial {
 public:
  void begin(unsigned long) {}
  operator bool() const { return true; }
  int available() { return 0; }
  int read() { return -1; }
  void flush();
  size_t write(uint8_t c);
  size_t print(const char* s);
  size_t print(char c);
  size_t print(int v, int base = 10);
  size_t print(unsigned int v, int base = 10);
  size_t print(long v, int base = 10);
  size_t print(unsigned long v, int base = 10);
  size_t print(double v, int digits = 2);
  size_t println();
  template <class T> size_t println(T v) { size_t n = print(v); return n + println(); }
  template <class T> size_t println(T v, int f) { size_t n = print(v, f); return n + println(); }
  size_t printf(const char* fmt, ...);
};
extern HardwareSerial Serial;
