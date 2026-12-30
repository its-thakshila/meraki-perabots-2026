// Bench self-test (start menu option 4): drives 30 cm, turns 90 deg left, cycles the claw,
// printing every sensor once a second. Hardware is already initialised by main.cpp.
#include <Arduino.h>

#include "hw.h"

using namespace hw;

static void telemetry(const char* tag) {
  long l, r;
  encoders::counts(l, r);
  uint16_t cr = 0, cg = 0, cb = 0, cc = 0;
  colour::read(cr, cg, cb, cc);
  uint8_t lb = expander::line_bits();
  char ls[7];                                    // robot's left first: '#' = sensor sees the black line
  for (int k = 0; k < 6; k++) ls[k] = (lb >> k & 1) ? '#' : '.';
  ls[6] = 0;
  Serial.printf("%s enc %ld/%ld hdg %.1f sonar F%.2f B%.2f L%.2f R%.2f tof %d/%d rgbc %u,%u,%u,%u line [%s] bat %.2fV stop %d\n",
                tag, l, r, imu::heading_deg(), sonar::metres(sonar::FRONT), sonar::metres(sonar::REAR),
                sonar::metres(sonar::LEFT), sonar::metres(sonar::RIGHT), tof::mm(0), tof::mm(1), cr, cg, cb, cc,
                ls, battery::volts(), ui::backstop());
}

void run_selftest() {
  imu::calibrate(500);
  telemetry("before");
  float target = imu::heading_deg();
  long l0, r0, l, r;
  encoders::counts(l0, r0);
  uint32_t t0 = millis();
  for (;;) {                                     // drive 30 cm with gyro heading hold
    sonar::update(); tof::update(); imu::update();
    encoders::counts(l, r);
    float mm = ((l - l0) + (r - r0)) * 0.5f * encoders::MM_PER_EDGE;
    float corr = 0.02f * (target - imu::heading_deg());
    motors::set(0.6f - corr, 0.6f + corr);
    if (mm >= 300 || millis() - t0 > 5000) {
      motors::brake();
      Serial.printf("drive: %.0f mm by encoders, heading %.1f deg\n", mm, imu::heading_deg());
      break;
    }
    delay(2);
  }
  delay(400);
  target += 90;
  t0 = millis();
  for (;;) {                                     // turn left 90 deg on the gyro
    imu::update();
    float err = target - imu::heading_deg();
    float s = constrain(0.012f * err, -0.6f, 0.6f);
    if (fabsf(s) < 0.38f) s = s < 0 ? -0.38f : 0.38f;
    motors::set(-s, s);
    if (fabsf(err) < 2.0f || millis() - t0 > 4000) { motors::brake(); break; }
    delay(2);
  }
  delay(500);
  imu::update();
  Serial.printf("turn: heading %.1f deg (target %.1f)\n", imu::heading_deg(), target);
  const float seq[] = {claw::OPEN, claw::GRIP, claw::CARRY, claw::OPEN, claw::STOW};
  const char* names[] = {"OPEN", "GRIP", "CARRY", "OPEN", "STOW"};
  for (int i = 0; i < 5; i++) {
    claw::write(seq[i]);
    Serial.printf("claw -> %s (%.0f deg)\n", names[i], seq[i]);
    delay(900);
  }
  sonar::update(); tof::update();
  delay(200);
  telemetry("after");
  Serial.println("SELFTEST DONE");
}
