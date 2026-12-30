// Encoder test firmware: main board + both encoder modules on ENC L (GPIO27) / ENC R (GPIO26). Motors optional.
//   pio run -e enctest -t upload    then    pio device monitor
// Between runs the motors coast, so you can turn the wheels by hand. Counts print live whenever they change.
//   0 = zero the counts        ? = print the counts again (they only print by themselves when they change)
//   1 / 3 = left / right wheel forward 3 s by motor (WHEELS OFF THE TABLE, battery on): edges, edges/s, rpm,
//           and the OTHER encoder's count, which must stay 0 (if it moves, the two signal wires are crossed or touching)
//   5 = both wheels 3 s: compares left vs right
//   +/- = motor duty up / down (starts at 40 %)        any other key = stop
// Expect 40 edges per wheel turn (20-slot disc, both edges counted, hw.h MM_PER_EDGE). Turn one wheel exactly one
// turn by hand after pressing 0 to check. "glitches" = pin changes the real firmware ignores (no real level change, or < 2 ms after the last edge);
// a few are fine, a lot means a noisy signal (loose wire, disc rubbing, module too far from the disc).
// Only built in the enctest env (build_src_filter).
#ifdef ENCTEST
#include <Arduino.h>
#include "pins.h"
#include <soc/gpio_struct.h>

static constexpr int EDGES_PER_REV = 40;
static float duty = 0.40f;
static volatile long edges[2] = {0, 0}, glitches[2] = {0, 0};
static volatile uint32_t last_us[2] = {0, 0}, level[2] = {0, 0};

static void IRAM_ATTR edge(int s, int pin) {  // same filter as hw.cpp encoders: real level change AND 2 ms apart
  uint32_t t = micros(), v = (GPIO.in >> pin) & 1;
  if (v == level[s] || t - last_us[s] < 2000) { glitches[s]++; return; }
  level[s] = v;
  last_us[s] = t;
  edges[s]++;
}
static void IRAM_ATTR isr_l() { edge(0, pins::ENC_L); }
static void IRAM_ATTR isr_r() { edge(1, pins::ENC_R); }
static void read(long& l, long& r, long& gl, long& gr) {
  noInterrupts(); l = edges[0]; r = edges[1]; gl = glitches[0]; gr = glitches[1]; interrupts();
}
static void zero() { noInterrupts(); edges[0] = edges[1] = glitches[0] = glitches[1] = 0; interrupts(); }

static void side(int s, int d) {             // d: +1 forward, -1 back, 0 coast (wheel turns freely by hand)
  if (s == 0 && MOTOR_L_REVERSED) d = -d;
  int in1 = s ? pins::BIN1 : pins::AIN1, in2 = s ? pins::BIN2 : pins::AIN2, ch = s ? ledc_ch::MOTOR_B : ledc_ch::MOTOR_A;
  digitalWrite(in1, d > 0 ? HIGH : LOW);
  digitalWrite(in2, d < 0 ? HIGH : LOW);
  ledcWrite(ch, d ? uint32_t(duty * 1023) : 0);
}
static void coast() { side(0, 0); side(1, 0); }

static void run(int l, int r, const char* what) {
  const int ms = 3000;
  Serial.printf("%s at %.0f %% duty for 3 s...\n", what, duty * 100);
  zero();
  side(0, l); side(1, r);
  delay(500);                                // spin up first, then measure
  long l0, r0, gl, gr; read(l0, r0, gl, gr);
  delay(ms - 500);
  long l1, r1; read(l1, r1, gl, gr);
  coast();
  float sec = (ms - 500) / 1000.0f;
  for (int s = 0; s < 2; s++) {
    long n = s ? r1 - r0 : l1 - l0, tot = s ? r1 : l1, g = s ? gr : gl;
    bool driven = s ? r : l;
    Serial.printf("  %s encoder: %ld edges total, %.0f edges/s = %.0f rpm, glitches %ld%s\n", s ? "RIGHT" : "LEFT ", tot,
                  n / sec, n / sec * 60 / EDGES_PER_REV, g,
                  driven ? (tot == 0 ? "   <- NO PULSES: check its wires (VCC, GND, OUT) and that the disc passes the slot" : "")
                         : (tot ? "   <- this wheel was NOT driven: crossed or touching signal wires?" : "   (good, not driven)"));
  }
  if (l && r && l1 - l0 > 0 && r1 - r0 > 0)
    Serial.printf("  left / right = %.2f (same duty, so near 1.0; motors differ a little, the firmware corrects it)\n",
                  float(l1 - l0) / float(r1 - r0));
  zero();
}

void setup() {
  Serial.begin(115200);
  for (int p : {pins::AIN1, pins::AIN2, pins::BIN1, pins::BIN2}) pinMode(p, OUTPUT);
  ledcSetup(ledc_ch::MOTOR_A, 20000, 10);
  ledcSetup(ledc_ch::MOTOR_B, 20000, 10);
  ledcAttachPin(pins::PWMA, ledc_ch::MOTOR_A);
  ledcAttachPin(pins::PWMB, ledc_ch::MOTOR_B);
  coast();
  pinMode(pins::ENC_L, INPUT_PULLUP);
  pinMode(pins::ENC_R, INPUT_PULLUP);
  level[0] = digitalRead(pins::ENC_L);
  level[1] = digitalRead(pins::ENC_R);
  attachInterrupt(digitalPinToInterrupt(pins::ENC_L), isr_l, CHANGE);
  attachInterrupt(digitalPinToInterrupt(pins::ENC_R), isr_r, CHANGE);
  delay(500);
  Serial.printf("\nENCODER TEST - turn a wheel by hand, or: 0 zero  1 left  3 right  5 both  +/- duty  other = stop\n"
                "pins now: ENC L = %d, ENC R = %d (each flips 0/1 as a slot passes; module LED on = 0 on most modules)\n",
                digitalRead(pins::ENC_L), digitalRead(pins::ENC_R));
}

void loop() {
  static long pl = -1, pr = -1;
  static uint32_t last = 0;
  if (millis() - last >= 200) {               // live counts, only when they change
    last = millis();
    long l, r, gl, gr; read(l, r, gl, gr);
    if (l != pl || r != pr) {
      Serial.printf("L %5ld edges (%.2f turns)  pin %d  glitches %ld   |   R %5ld edges (%.2f turns)  pin %d  glitches %ld\n",
                    l, float(l) / EDGES_PER_REV, digitalRead(pins::ENC_L), gl,
                    r, float(r) / EDGES_PER_REV, digitalRead(pins::ENC_R), gr);
      pl = l; pr = r;
    }
  }
  if (!Serial.available()) return;
  char c = Serial.read();
  switch (c) {
    case '0': zero(); pl = pr = -1; Serial.println("zeroed"); break;
    case '?': pl = pr = -1; break;            // print the counts now, without zeroing them
    case '1': run(1, 0, "LEFT forward"); pl = pr = 0; break;
    case '3': run(0, 1, "RIGHT forward"); pl = pr = 0; break;
    case '5': run(1, 1, "BOTH forward"); pl = pr = 0; break;
    case '+': duty = min(duty + 0.1f, 0.75f); Serial.printf("duty %.0f %%\n", duty * 100); break;
    case '-': duty = max(duty - 0.1f, 0.2f); Serial.printf("duty %.0f %%\n", duty * 100); break;
    case '\r': case '\n': break;
    default: coast(); Serial.println("stop");
  }
}
#endif
