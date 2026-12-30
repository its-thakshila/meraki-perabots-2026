// Motor test firmware: ESP32 on the main board, USB + battery on the SWITCH / BAT- pads, no sensors needed.
//   pio run -e motortest -t upload    then    pio device monitor
// WHEELS OFF THE TABLE. Type a key in the serial monitor (each run lasts 2 s, then the motor brakes):
//   1 / 2 = left motor forward / back      3 / 4 = right motor forward / back
//   9 = right back held 20 s (measure BIN1 / BIN2)
//   5 / 6 = both forward / back            + / - = duty up / down (starts at 40 %)      any other key = stop
// "Forward" is what the real firmware calls forward (IN1 HIGH, IN2 LOW). If a wheel turns backwards on 1 or 3,
// swap that motor's two wires on its pads, or set MOTOR_L_REVERSED in pins.h (left only). The battery voltage (VBAT divider 10k / 3.3k on GPIO25) is printed too.
// Only built in the motortest env (build_src_filter).
#ifdef MOTORTEST
#include <Arduino.h>
#include "pins.h"

static float duty = 0.40f;

static void side(int s, int d) {          // d: +1 forward, -1 back, 0 brake
  if (s == 0 && MOTOR_L_REVERSED) d = -d;   // left motor wires swapped on the pads (pins.h)
  int in1 = s ? pins::BIN1 : pins::AIN1, in2 = s ? pins::BIN2 : pins::AIN2, ch = s ? ledc_ch::MOTOR_B : ledc_ch::MOTOR_A;
  digitalWrite(in1, d >= 0 ? HIGH : LOW);
  digitalWrite(in2, d <= 0 ? HIGH : LOW);
  ledcWrite(ch, d ? uint32_t(duty * 1023) : 0);
}
static void brake() { side(0, 0); side(1, 0); }
static float vbat() { return analogReadMilliVolts(pins::VBAT) / 1000.0f * (10.0f + 3.3f) / 3.3f; }

static void run(int l, int r, const char* what, int ms = 2000) {
  float v = vbat();
  Serial.printf("%s at %.0f %% duty, battery %.2f V\n", what, duty * 100, v);
  if (v < 5.0f) Serial.println("  battery reads < 5 V: is the battery on SWITCH / BAT- and the switch ON? (the motors need it, USB can't drive them)");
  side(0, l); side(1, r);
  delay(ms);
  brake();
  Serial.println("  stop");
}

void setup() {
  Serial.begin(115200);
  for (int p : {pins::AIN1, pins::AIN2, pins::BIN1, pins::BIN2}) { pinMode(p, OUTPUT); digitalWrite(p, HIGH); }
  ledcSetup(ledc_ch::MOTOR_A, 20000, 10);
  ledcSetup(ledc_ch::MOTOR_B, 20000, 10);
  ledcAttachPin(pins::PWMA, ledc_ch::MOTOR_A);
  ledcAttachPin(pins::PWMB, ledc_ch::MOTOR_B);
  brake();
  analogSetPinAttenuation(pins::VBAT, ADC_11db);
  delay(500);
  Serial.printf("\nMOTOR TEST - wheels off the table. Battery %.2f V\n"
                "1/2 left fwd/back  3/4 right fwd/back  5/6 both fwd/back  +/- duty  other = stop\n", vbat());
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  switch (c) {
    case '1': run(1, 0, "LEFT forward"); break;
    case '2': run(-1, 0, "LEFT back"); break;
    case '3': run(0, 1, "RIGHT forward"); break;
    case '4': run(0, -1, "RIGHT back"); break;
    case '5': run(1, 1, "BOTH forward"); break;
    case '6': run(-1, -1, "BOTH back"); break;
    case '9': run(0, -1, "RIGHT back, held 20 s for measuring (BIN1 should be 0 V, BIN2 3.3 V)", 20000); break;
    case '+': duty = min(duty + 0.1f, 0.75f); Serial.printf("duty %.0f %%\n", duty * 100); break;   // 0.75 = firmware MAX_DUTY
    case '-': duty = max(duty - 0.1f, 0.2f); Serial.printf("duty %.0f %%\n", duty * 100); break;
    case '\r': case '\n': break;
    default: brake(); Serial.println("stop");
  }
}
#endif
