// Odometry and motion primitives - port of controllers/perabot_main/motion.py.
// Pose in the ARENA frame (m, rad; theta = 0 facing +x). One control tick = 16 ms.
#pragma once
#include <Arduino.h>

#include <functional>

namespace motion {

constexpr float DT = 0.016f;
constexpr float WHEEL_R = 0.0325f, TRACK = 0.117f;   // custom decks: wheel centres 117 mm apart
constexpr float M_PER_EDGE = 3.14159265f * 0.065f / 40.0f;
// Feed-forward volts before a wheel turns, {left, right}. Bench 2026-12-07: each motor's start voltage moves by
// +-0.3 V from run to run (left 1.7-2.2 V, right 1.4-1.8 V) with no fixed left/right difference; {2.0, 1.45}
// made the drives WORSE (start kick -14 deg, slow turns), so both stay at the simulator-tuned value.
constexpr float MOTOR_DEAD_V[2] = {1.25f, 1.25f};
constexpr float MOTOR_K = 4.0f;
constexpr float TURN_MAX_W = 4.5f, TURN_DECEL = 14.0f, TURN_SETTLE = 0.03f;
constexpr int STOP_TICKS = 5;
constexpr float LINE_X = 0.076f, TCS_X = 0.002f;    // Raykha sensor row 76 mm ahead of the axle; TCS chip 2 mm ahead
constexpr int LINE_N = 6;
extern const float LINE_POS[LINE_N];

float wrap(float a);

struct Bot {
  float x = 0, y = 0, th = 0;
  float gyro_bias = 0;
  float v_cmd = 0, w_cmd = 0, v_meas = 0, w_meas = 0, vi = 0, wi = 0;
  float dist_total = 0;
  bool carrying = false;
  int dir[2] = {1, 1}, still[2] = {0, 0}, want[2] = {0, 0};
  long last_counts[2] = {0, 0};
  float duty[2] = {0, 0};
  uint32_t next_tick_us = 0;
  float last_rate = 0;

  void begin();
  float time() const;                       // s since boot
  void set_pose(float px, float py) { x = px; y = py; }
  void set_pose(float px, float py, float pth) { x = px; y = py; th = pth; }
  void calibrate_gyro(float seconds);
  void tick();                              // actuate, wait for the 16 ms boundary, odometry
  void wait(float seconds);
  void stop(float settle = 0);
  void set_vw(float v, float w) { v_cmd = v; w_cmd = w; }
  void local(float fx, float fy, float& ox, float& oy) const;
  void turn_to(float target, float tol_deg = 1.5f, float max_w = -1);
  void turn_by(float a) { turn_to(wrap(th + a)); }
  float drive(float dist, float speed = 0.22f, float heading = NAN, std::function<bool()> until = nullptr,
              std::function<float()> steer = nullptr, float timeout = 0);
  float drive_to_xy(float tx, float ty, float speed = 0.22f, std::function<bool()> until = nullptr,
                    bool reverse = false);

 private:
  void drive_update();
  void odometry();
};

}  // namespace motion
