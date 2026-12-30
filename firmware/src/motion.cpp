#include "motion.h"

#include "hw.h"

namespace motion {

const float LINE_POS[LINE_N] = {0.025f, 0.015f, 0.005f, -0.005f, -0.015f, -0.025f};   // bit 0 = leftmost, 10 mm pitch

float wrap(float a) {
  a = fmodf(a + PI, 2 * PI);
  if (a < 0) a += 2 * PI;
  return a - PI;
}

static float gyro_rate_rad() {
  float dps;
  return hw::imu::rate_raw_dps(dps) ? dps * DEG_TO_RAD : 0.0f;
}

void Bot::begin() {
  hw::encoders::raw(last_counts[0], last_counts[1]);
  next_tick_us = micros();
}

float Bot::time() const { return millis() / 1000.0f; }

// sensors that run in the background between control ticks
static void service() {
  hw::sonar::update();
  hw::tof::update();
}

void Bot::calibrate_gyro(float seconds) {
  stop();
  double sum = 0;
  int n = 0;
  float end = time() + seconds;
  while (time() < end) {
    tick();
    sum += last_rate;
    n++;
  }
  gyro_bias = n ? float(sum / n) : 0;
  hw::encoders::raw(last_counts[0], last_counts[1]);
}

void Bot::tick() {
  drive_update();
  next_tick_us += uint32_t(DT * 1e6f);
  if (int32_t(micros() - next_tick_us) > 50000) next_tick_us = micros();   // fell behind: resync
  while (int32_t(next_tick_us - micros()) > 0) {
    service();
    delayMicroseconds(500);
  }
  odometry();
}

void Bot::wait(float seconds) {
  float end = time() + seconds;
  while (time() < end) tick();
}

void Bot::stop(float settle) {
  v_cmd = w_cmd = 0;
  vi = wi = 0;
  hw::motors::set_duty(0, 0);
  duty[0] = duty[1] = 0;
  if (settle > 0) wait(settle);
}

void Bot::drive_update() {
  if (v_cmd == 0 && w_cmd == 0) {
    vi = wi = 0;
    hw::motors::set_duty(0, 0);
    duty[0] = duty[1] = 0;
    return;
  }
  // slow integrators absorb motor mismatch, battery level and floor friction; not during a
  // pure spin (a one-channel encoder can't tell a reversed wheel from one still coasting)
  if (v_cmd == 0) vi = 0;
  else vi += 1.2f * (v_cmd - v_meas) * DT;
  wi += 2.0f * (w_cmd - w_meas) * DT;
  vi = constrain(vi, -0.15f, 0.15f);
  wi = constrain(wi, -1.5f, 1.5f);
  float v = v_cmd + vi, w = w_cmd + wi;
  float vb = max(6.0f, hw::battery::volts());
  float wheel_v[2] = {v - w * TRACK / 2, v + w * TRACK / 2};
  for (int i = 0; i < 2; i++) {
    float omega = wheel_v[i] / WHEEL_R;
    if (fabsf(omega) < 0.3f) { duty[i] = 0; continue; }
    float volts = MOTOR_DEAD_V[i] + fabsf(omega) / MOTOR_K;
    duty[i] = copysignf(min(1.0f, volts / vb), omega);
  }
  // stop before reversing: a wheel that must change direction is held at duty 0 until its
  // pulses stop, so every pulse is counted with the right sign
  for (int i = 0; i < 2; i++) {
    want[i] = duty[i] > 0 ? 1 : (duty[i] < 0 ? -1 : 0);
    if (want[i] && want[i] != dir[i] && still[i] < STOP_TICKS) duty[i] = 0;
  }
  hw::motors::set_duty(duty[0], duty[1]);
}

void Bot::odometry() {
  long c[2];
  hw::encoders::raw(c[0], c[1]);
  float d_side[2];
  for (int i = 0; i < 2; i++) {
    long dc = c[i] - last_counts[i];
    last_counts[i] = c[i];
    still[i] = dc == 0 ? still[i] + 1 : 0;
    if (want[i] && want[i] != dir[i] && still[i] >= STOP_TICKS) dir[i] = want[i];
    d_side[i] = dc * M_PER_EDGE * dir[i];
  }
  float d = (d_side[0] + d_side[1]) / 2;
  last_rate = gyro_rate_rad();
  float w = last_rate - gyro_bias;
  float th_mid = th + w * DT / 2;
  th = wrap(th + w * DT);
  x += d * cosf(th_mid);
  y += d * sinf(th_mid);
  dist_total += fabsf(d);
  const float a = 0.35f;
  v_meas += a * (d / DT - v_meas);
  w_meas += a * (w - w_meas);
}

void Bot::local(float fx, float fy, float& ox, float& oy) const {
  float c = cosf(th), s = sinf(th);
  ox = x + fx * c - fy * s;
  oy = y + fx * s + fy * c;
}

void Bot::turn_to(float target, float tol_deg, float max_w) {
  if (max_w < 0) max_w = carrying ? 1.5f : TURN_MAX_W;
  float t_end = time() + 6.0f;
  float tol = tol_deg * DEG_TO_RAD;
  // 2026-12-11 wobble fix: the old floor of 1.2 rad/s moved ~1.4 deg per control tick, more than the +-1 deg window,
  // so the robot hunted left-right for up to a second after every turn. Now: a lower creep speed near the target,
  // and once it has passed the target by a small amount it stops there instead of turning back.
  float err0 = wrap(target - th);
  while (time() < t_end) {
    float err = wrap(target - th);
    if (fabsf(err) < tol && fabsf(w_meas) < 0.3f) break;
    if (fabsf(err0) > tol && err * err0 < 0 && fabsf(err) < 3.0f * DEG_TO_RAD) break;   // just passed it: done
    float w = min(max_w, min(5.0f * fabsf(err), sqrtf(2.0f * TURN_DECEL * fabsf(err))));
    if (w < 0.6f) w = fabsf(err) > tol ? 0.6f : 0.0f;
    set_vw(0, copysignf(w, err));
    tick();
  }
  stop(TURN_SETTLE);
}

float Bot::drive(float dist, float speed, float heading, std::function<bool()> until,
                 std::function<float()> steer, float timeout) {
  if (isnan(heading)) heading = th;
  float sign = dist >= 0 ? 1 : -1;
  float x0 = x, y0 = y;
  float t_end = time() + (timeout > 0 ? timeout : fabsf(dist) / max(0.05f, speed) * 2.5f + 2.0f);
  float travelled = 0;
  while (time() < t_end) {
    travelled = hypotf(x - x0, y - y0);
    float remaining = fabsf(dist) - travelled;
    if (remaining <= 0.002f || (until && until())) break;
    float v = min(speed, min(0.07f + 1.6f * remaining, 0.08f + 2.0f * travelled + 0.02f));
    float corr = steer ? steer() : 0.0f;
    if (isnan(corr)) corr = 0;
    float err = wrap(heading + corr - th);
    set_vw(sign * v, 3.0f * err);
    tick();
  }
  stop(0.06f);
  // Tried 2026-12-07: turning back to `heading` after braking (the real robot yaws 1-4 deg when the motors stop).
  // In the firmware simulation it made Section 1 seed 4 lose its way (stuck, aborted), so it is not used.
  return sign * travelled;
}

// turn towards a point, then drive to it, re-aiming continuously
float Bot::drive_to_xy(float tx, float ty, float speed, std::function<bool()> until, bool reverse) {
  float heading = atan2f(ty - y, tx - x);
  if (reverse) heading = wrap(heading + PI);
  turn_to(heading);
  float d = hypotf(tx - x, ty - y);
  auto steer = [&]() -> float {
    float h = atan2f(ty - y, tx - x);
    if (reverse) h = wrap(h + PI);
    return hypotf(tx - x, ty - y) > 0.05f ? wrap(h - heading) : 0.0f;
  };
  return drive(reverse ? -d : d, speed, heading, until, steer);
}

}  // namespace motion
