// System test firmware: the real drivers (hw.cpp) and the real motion code (motion.cpp: gyro-steered drive and
// turns, the same functions the competition firmware uses) on the assembled robot. No arena needed.
//   pio run -e systest -t upload    then    pio device monitor
// At start: I2C scan + every device's begin(), battery voltage, gyro calibration (keep the robot STILL for 2 s).
// Keys in the serial monitor:
//   l = live sensors on/off (5 per second): heading, ToF L/R, colour RGBC, line array, encoders, battery
//   h = heading to 0 (then turn the robot by hand: a LEFT turn must count UP, +90 for a quarter turn)
//   c = calibrate the gyro again (robot still, 2 s)
//   f / b = drive 50 cm forward / back, gyro-steered        q / e = turn 90 deg left / right        u = turn 180 deg
//   g = raw IMU registers  k = LED walk  o = red LED on/off  a = all LEDs on/off          r = the last battery-only run's results          any other key during a move = stop
// Battery-only start (USB unplugged, switch ON): the blue LED blinks briefly every second = waiting for a button.
//   START = obstacle course (nav_run): 10 s countdown, gyro calibration, then drive to the white paper round the
//           cubes; green LED = paper found, red = gave up. (The old drive_run() test is still in the file.)
//   CAL   = servo test: OPEN 0 -> GRIP -> CARRY -> 90 -> STOW -> 90 -> OPEN, 60 deg/s, 2 s at each (the servo runs on
//           the LM2596, so only with the battery). Green LED 3 s after each test; results go to flash (key r on USB).
// Buttons and the gripper back-stop print whenever one changes.
// Only built in the systest env.
#ifdef SYSTEST
#include <Arduino.h>
#include <Preferences.h>
#include <Wire.h>

#include "hw.h"
#include "motion.h"
#include "pins.h"
#include "perception.h"

using namespace hw;
static motion::Bot bot;
static bool live = false, live_col = false, ok_pcf, ok_tof, ok_tcs, ok_imu;
static String runlog;                          // the battery-only run's results, kept in flash for the next USB boot
static void logf(const char* fmt, ...) {
  char b[700];
  va_list a; va_start(a, fmt); vsnprintf(b, sizeof b, fmt, a); va_end(a);
  Serial.print(b);
  runlog += b;
}
static float deg(float rad) { return rad * RAD_TO_DEG; }

static const char* name(uint8_t a) {
  switch (a) {
    case ADDR_PCF: return "PCF8574";
    case ADDR_TOF_L: return "ToF left";
    case ADDR_TOF_R: return "ToF right";
    case ADDR_TCS: return "TCS34725 colour (or a ToF still at its power-up address)";
    case ADDR_MPU: return "MPU6050 IMU";
    default: return "unknown";
  }
}
static void scan() {
  Serial.print("I2C bus:");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf("\n  0x%02X %s", a, name(a)); n++; }
  }
  Serial.println(n ? "" : " nothing answered: check SDA / SCL and 3V3");
}

static bool key_waiting() {
  if (Serial.available()) { while (Serial.available()) Serial.read(); return true; }
  return false;
}

static void calibrate() {
  Serial.println("gyro calibration: keep the robot still...");
  bot.calibrate_gyro(2.0f);
  bot.th = 0;
  Serial.printf("  gyro bias %+.2f deg/s\n", deg(bot.gyro_bias));
}

// One move with the real motion code; logs what it did. kind: 'd' drive (amount in m), 't' turn (amount in deg)
static float vmin;
static void move(char kind, float amount, const char* what) {
  long l0, r0; encoders::raw(l0, r0);
  float x0 = bot.x, y0 = bot.y, th0 = bot.th;
  uint32_t t0 = millis();
  vmin = battery::volts();
  // heading trace (drives): every 0.2 s while driving, then just after drive() returns (it brakes 0.06 s),
  // then after 0.3 s more standing - tells drift while driving apart from a yaw kick when the motors brake
  String trace;
  int n = 0;
  auto watch = [&]() {
    vmin = min(vmin, battery::volts());
    if (n++ % 12 == 0) {
      char b[24];
      long l, r; encoders::raw(l, r);
      snprintf(b, sizeof b, " %+.1f(%ld/%ld)", deg(motion::wrap(bot.th - th0)), l - l0, r - r0);
      trace += b;
    }
    return key_waiting();
  };
  float th_end = 0;
  if (kind == 'd') {
    bot.drive(amount, 0.22f, th0, watch);
    th_end = bot.th;
  } else {
    float target = motion::wrap(th0 + amount * DEG_TO_RAD);
    bot.turn_to(target);
  }
  bot.stop(0.3f);
  if (kind == 'd')
    logf("  trace, heading deg (wheel edges L/R) every 0.2 s:%s | after braking %+.1f | standing %+.1f\n", trace.c_str(),
         deg(motion::wrap(th_end - th0)), deg(motion::wrap(bot.th - th0)));
  long l, r; encoders::raw(l, r);
  float moved = hypotf(bot.x - x0, bot.y - y0);
  if (kind == 'd')
    logf("%s: %.0f mm by odometry (wheels %.0f / %.0f mm), heading drift %+.1f deg, %.1f s, battery low %.2f V\n", what,
         moved * 1000, (l - l0) * encoders::MM_PER_EDGE, (r - r0) * encoders::MM_PER_EDGE, deg(motion::wrap(bot.th - th0)),
         (millis() - t0) / 1000.0f, vmin);
  else
    logf("%s: turned %+.1f deg by gyro (asked %+.0f), wheels %.0f / %.0f mm, %.1f s\n", what, deg(motion::wrap(bot.th - th0)),
         amount, (l - l0) * encoders::MM_PER_EDGE, (r - r0) * encoders::MM_PER_EDGE, (millis() - t0) / 1000.0f);
}

// Before driving on its own: spin briefly left and check the gyro sees a LEFT (positive) turn and both wheels move.
static bool spin_check() {
  float th0 = bot.th;
  long l0, r0; encoders::raw(l0, r0);
  for (int i = 0; i < 25; i++) { bot.set_vw(0, 2.0f); bot.tick(); }   // 0.4 s
  bot.stop(0.3f);
  long l, r; encoders::raw(l, r);
  float d = deg(motion::wrap(bot.th - th0));
  logf("spin check: gyro %+.1f deg (must be clearly positive), wheel edges %ld / %ld\n", d, l - l0, r - r0);
  if (d < 5) { logf("  STOPPED: the gyro didn't see a left turn - IMU wiring or IMU_UPSIDE_DOWN in pins.h\n"); return false; }
  if (l == l0 || r == r0) { logf("  STOPPED: an encoder isn't counting\n"); return false; }
  bot.turn_to(th0);                                                    // back to where it started
  return true;
}

// Motor start power: raise both wheels' PWM together in small steps and note where EACH wheel starts turning
// (2 encoder edges). Forward, then backward (the robot creeps a few cm and comes back). In volts = duty x battery,
// to compare with motion.h MOTOR_DEAD_V (per wheel, set from this sweep on 2026-12-07).
static void start_power() {
  for (int sgn : {1, -1}) {
    long l0, r0; encoders::raw(l0, r0);
    float dl = -1, dr = -1, vb = battery::volts();
    for (float d = 0.06f; d <= 0.70f && (dl < 0 || dr < 0); d += 0.01f) {
      motors::set_duty(sgn * d, sgn * d);
      delay(120);
      long l, r; encoders::raw(l, r);
      if (dl < 0 && l - l0 >= 2) dl = d;
      if (dr < 0 && r - r0 >= 2) dr = d;
    }
    motors::set_duty(0, 0);
    delay(400);
    logf("start power %s: left wheel at duty %.2f (%.2f V), right at %.2f (%.2f V), battery %.2f V\n",
         sgn > 0 ? "FORWARD" : "BACKWARD", dl, dl * vb, dr, dr * vb, vb);
  }
  encoders::raw(bot.last_counts[0], bot.last_counts[1]);   // odometry ignores the creep
}

// Servo test (battery only: the servo runs on the LM2596 5.5 V). Moves slowly (60 deg/s) through the gripper's
// working angles and holds each for 2 s; watch the horn. The firmware angles are hw.h claw::OPEN/GRIP/CARRY/STOW.
static float servo_deg = -1;
static void servo_to(float deg_target, const char* what) {
  if (servo_deg < 0) { claw::begin(deg_target); servo_deg = deg_target; }
  float vmin = battery::volts();
  while (fabsf(servo_deg - deg_target) > 0.5f) {
    servo_deg += constrain(deg_target - servo_deg, -1.2f, 1.2f);   // 1.2 deg per 20 ms = 60 deg/s
    claw::write(servo_deg);
    delay(20);
    vmin = min(vmin, battery::volts());
  }
  claw::write(deg_target);
  servo_deg = deg_target;
  logf("servo %5.1f deg  %-28s battery low %.2f V\n", deg_target, what, vmin);
  delay(2000);
}
// Servo angle finder (2026-12-10), step by step: START = up 2 deg (hold = keep going, 8 deg/s), CAL = save the
// angle of the next event (green flash, log saved to flash at once). After 4 saves it returns to 0. Max 180 deg (raised 2026-12-11: tendon slack).
static void save_log();
static void servo_calib() {
  static const char* ev[4] = {"claws start to move (tendon taut)", "GRIP: both pads touch the piece",
                              "CARRY: piece about 1 cm off the floor", "STOW: arm upright"};
  logf("SERVO ANGLE FINDER (step mode), battery %.2f V\n", battery::volts());
  if (servo_deg < 0) { claw::begin(0); servo_deg = 0; }
  for (float d = servo_deg; d > 0.0f; d -= 0.4f) { claw::write(d); delay(20); }
  claw::write(0); servo_deg = 0;
  save_log();
  float d = 0;
  int k = 0;
  while (k < 4) {
    if (ui::start_pressed() && d < 180.0f) {
      float to = min(180.0f, d + 2.0f);
      for (; d < to; d += 0.2f) { claw::write(d); delay(20); }   // 2 deg in 0.2 s
      d = to; claw::write(d); servo_deg = d;
      delay(50);                                     // held: next 2 deg (about 8 deg/s)
      continue;
    }
    if (ui::calibrate_pressed()) {
      logf("  %5.1f deg  %s\n", d, ev[k]);
      save_log();
      ui::led('g', true);
      while (ui::calibrate_pressed()) delay(10);
      delay(300);
      ui::led('g', false);
      k++;
    }
    ui::led('b', (millis() % 1000) < 100);           // short blue blink = waiting for START / CAL
    delay(10);
  }
  ui::led('b', false);
  delay(1500);
  for (; d > 0.0f; d -= 0.4f) { claw::write(d); delay(20); }  // 20 deg/s back down
  claw::write(0); servo_deg = 0;
  logf("servo back at 0 deg\n");
}

// Direction check (2026-12-10, gripper just fitted): 0 -> 20 deg slowly (20 deg/s), hold 4 s, back to 0.
// Increasing angle is what the firmware uses to close the jaws and lift: wind the tendon so this turn pulls it.
static void servo_nudge() {
  logf("SERVO NUDGE, battery %.2f V\n", battery::volts());
  if (servo_deg < 0) { claw::begin(0); servo_deg = 0; delay(500); }
  for (float d = servo_deg; d < 20.0f; d += 0.4f) { claw::write(d); delay(20); }
  claw::write(20); servo_deg = 20;
  logf("servo 20 deg (the direction GRIP / CARRY / STOW turn)\n");
  delay(4000);
  for (float d = 20; d > 0.0f; d -= 0.4f) { claw::write(d); delay(20); }
  claw::write(0); servo_deg = 0;
  logf("servo back at 0 deg\n");
}

static void servo_run() {
  logf("SERVO TEST, battery %.2f V\n", battery::volts());
  servo_to(claw::OPEN, "OPEN (jaws open, claw down)");
  servo_to(claw::GRIP, "GRIP (jaws on the piece)");
  servo_to(claw::CARRY, "CARRY (piece lifted)");
  servo_to(90, "halfway");
  servo_to(claw::STOW, "STOW (claw folded up)");
  servo_to(90, "halfway back");
  servo_to(claw::OPEN, "OPEN again");
  logf("servo test done: the horn should have stopped at each angle without buzzing or jerking\n");
}

static void drive_run() {
  Serial.println("driving in 10 s (blue LED blinks). Keep the robot STILL, 60 cm free in front.");
  // the button board's blue LED (GPIO4). Not the DevKit LED on GPIO2: that pin is the CAL button now.
  for (int i = 0; i < 16; i++) { ui::led('b', i & 1); delay(500); }
  ui::led('b', true);                      // on steady while the gyro calibrates
  calibrate();
  ui::led('b', false);
  logf("battery at start %.2f V, gyro bias %+.2f deg/s\n", battery::volts(), deg(bot.gyro_bias));
  start_power();
  bot.set_pose(0, 0, 0);
  if (spin_check()) {
    move('d', 0.50f, "FORWARD 50 cm");   bot.wait(0.8f);
    move('t', 180, "U-TURN");            bot.wait(0.8f);
    move('d', 0.50f, "BACK TO START");   bot.wait(0.8f);
    move('t', 180, "U-TURN");            bot.wait(0.8f);
    move('t', 90, "QUARTER LEFT");       bot.wait(0.8f);
    move('t', -90, "QUARTER RIGHT");
    logf("END: odometry says x %+.0f mm, y %+.0f mm, heading %+.1f deg from the start (all should be near 0). "
         "Measure the real offset from your tape mark.\n", bot.x * 1000, bot.y * 1000, deg(bot.th));
  }
}

// ---------------------------------------------------------------- obstacle course (2026-12-09)
// Test area: walls left and right, robot at the rear edge centre facing the far edge, white paper at the far edge
// centre, 10 cm black cubes in between, brownish floor. Drive towards the far edge (heading 0, back to the centre
// line y = 0), go round anything the front sonar / diagonal ToFs see, keep off the walls with the side sonars,
// stop when the colour sensor sees something clearly brighter than the starting floor (the paper).
static float sonar_m(int i) { float m = sonar::metres(i); return m < 0 ? 1.0f : m; }   // no echo = > 60 cm
static float tof_m(int i) { int v = tof::mm(i); return v < 0 ? 2.0f : v / 1000.0f; }
static uint16_t clear_now() { uint16_t r, g, b, c; return colour::read(r, g, b, c) ? c : 0; }

static void nav_run() {
  const float V = 0.14f;                    // m/s cruise
  const float FRONT_STOP = 0.22f;           // front sonar (from its face, ~7 cm ahead of the axle)
  const float DIAG_STOP = 0.14f;            // diagonal ToFs (+-40 deg): 14 cm puts the obstacle ~12 cm sideways = in the robot's path (was 20: refused gaps it fits)
  const float WALL_NEAR = 0.13f;            // side sonars
  const float T_MAX = 75.0f;
  Serial.println("obstacle course in 10 s (blue LED blinks). Keep the robot STILL at the start, facing the paper.");
  for (int i = 0; i < 16; i++) { ui::led('b', i & 1); delay(500); }
  ui::led('b', true);
  calibrate();
  ui::led('b', false);
  uint32_t f0 = 0; int nf = 0;
  for (int i = 0; i < 20; i++) { uint16_t c = clear_now(); if (c) { f0 += c; nf++; } bot.wait(0.03f); }
  float floor_c = nf ? float(f0) / nf : 0;
  float goal_c = max(floor_c * 1.6f, floor_c + 120.0f);   // white paper read C 758 vs red 201 (2026-12-09)
  logf("COURSE: battery %.2f V, gyro bias %+.2f deg/s, floor clear %.0f -> paper when clear > %.0f\n",
       battery::volts(), deg(bot.gyro_bias), floor_c, goal_c);
  bot.set_pose(0, 0, 0);
  float t0 = bot.time(), next_trace = 0;
  int bright = 0, avoids = 0;
  bool found = false;
  const char* why = "timeout";
  while (bot.time() - t0 < T_MAX) {
    float F = sonar_m(sonar::FRONT), SL = sonar_m(sonar::LEFT), SR = sonar_m(sonar::RIGHT);
    float DL = tof_m(0), DR = tof_m(1);
    float t = bot.time() - t0;
    uint16_t c = clear_now();
    // paper: confirm with a second reading straight away (run 2: a 3-loop count let two obstacle turns happen
    // on the paper first, because each avoid takes a whole loop)
    if (c > goal_c) { bot.stop(0.05f); if (clear_now() > goal_c) { found = true; why = "paper"; break; } }
    (void)bright;
    if (t >= next_trace) {
      next_trace = t + 1.0f;
      logf("%4.1fs x%4.0f y%+4.0f h%+4.0f F%3.0f DL%3.0f DR%3.0f SL%3.0f SR%3.0f C%4u\n", t, bot.x * 100, bot.y * 100,
           deg(bot.th), F * 100, min(DL, 1.0f) * 100, min(DR, 1.0f) * 100, SL * 100, SR * 100, c);
    }
    if (bot.x > 2.5f) { why = "drove 2.5 m without seeing the paper"; break; }
    bool blocked = F < FRONT_STOP || DL < DIAG_STOP || DR < DIAG_STOP;
    if (blocked) {
      bot.stop(0.2f);
      avoids++;
      // turn towards the freer side; near a wall (side sonar) or far off the centre line, turn back inwards
      float freeL = min(DL, SL * 1.5f), freeR = min(DR, SR * 1.5f);
      int s = freeL > freeR ? 1 : -1;
      if (bot.y > 0.35f) s = -1;
      if (bot.y < -0.35f) s = 1;
      // already turned well away from the goal direction: turn back towards it, not further round
      // (run 1: two LEFT avoids in a row ended up facing +170 deg, then a 160 deg swing back)
      if (bot.th > 0.6f && freeR > 0.15f) s = -1;
      if (bot.th < -0.6f && freeL > 0.15f) s = 1;
      logf("%4.1fs AVOID #%d at x%.0f y%+.0f cm: F %.0f DL %.0f DR %.0f SL %.0f SR %.0f -> turn %s\n", t, avoids,
           bot.x * 100, bot.y * 100, F * 100, min(DL, 1.0f) * 100, min(DR, 1.0f) * 100, SL * 100, SR * 100,
           s > 0 ? "LEFT" : "RIGHT");
      // one smooth spin (not 20 deg stop-start steps) until the front and the diagonal on the turning side are
      // clear; the other diagonal still sees the obstacle we are turning away from, so it only has to be > 15 cm.
      // At most 100 deg.
      float h0 = bot.th, turned = 0;
      for (;;) {
        turned = fabsf(motion::wrap(bot.th - h0)) * RAD_TO_DEG;
        float f = sonar_m(sonar::FRONT), lead = s > 0 ? tof_m(0) : tof_m(1), trail = s > 0 ? tof_m(1) : tof_m(0);
        if ((f > 0.35f && lead > 0.30f && trail > 0.15f && turned > 15) || turned > 100) break;
        bot.set_vw(0, s * 1.6f);
        bot.tick();
      }
      bot.stop(0.15f);
      // pass the obstacle: 25 cm on the new heading (stops early if something is in the way again)
      float h = bot.th;
      bot.drive(0.25f, V, h, [&]() {
        return sonar_m(sonar::FRONT) < FRONT_STOP || tof_m(0) < DIAG_STOP || tof_m(1) < DIAG_STOP ||
               clear_now() > goal_c;
      });
      logf("      turned %.0f deg, passed to x%.0f y%+.0f cm\n", turned, bot.x * 100, bot.y * 100);
      continue;
    }
    // cruise: heading back to the centre line (aim 50 cm ahead on y = 0), pushed off the walls
    // run 1 weaved +-25 deg: aim was only 50 cm ahead with a stiff gain, and the side sonars (which also see the
    // cubes beside the robot) kicked it 1 rad/s at a time. Now: aim 1 m ahead, at most 35 deg off, softer gain, and a
    // wall push that grows smoothly from 0 at 13 cm.
    float target = atan2f(-bot.y, 1.0f);
    target = constrain(target, -0.6f, 0.6f);
    float w = 1.5f * motion::wrap(target - bot.th);
    if (SL < WALL_NEAR) w -= 6.0f * (WALL_NEAR - SL);
    if (SR < WALL_NEAR) w += 6.0f * (WALL_NEAR - SR);
    bot.set_vw(V, constrain(w, -0.8f, 0.8f));
    bot.tick();
  }
  bot.stop(0.3f);
  logf("COURSE END (%s) after %.1f s: x %.0f cm, y %+.0f cm, heading %+.0f deg, %d avoid(s), clear %u (floor %.0f)\n",
       why, bot.time() - t0, bot.x * 100, bot.y * 100, deg(bot.th), avoids, clear_now(), floor_c);
  ui::led(found ? 'g' : 'r', true);
  delay(3000);
  ui::led('g', false); ui::led('r', false);
}

static void save_log() {
  Preferences p;
  p.begin("systest", false);
  if (runlog.length() > 3900) runlog = runlog.substring(0, 1900) + "\n...(cut)...\n" + runlog.substring(runlog.length() - 1900);
  p.putString("log", runlog);         // NVS strings max ~4000 bytes
  p.end();
}

// Battery-only start: wait for a button. START = driving test, CAL = servo test. Blue LED blinks slowly while it
// waits; green LED on for 3 s after each test (results saved). Then it waits again, so both tests can run in one go.
static void battery_menu() {
  Serial.println("battery start: press START for the obstacle course, CAL for the servo test");
  runlog = "";
  for (;;) {
    uint32_t t0 = millis();
    while (!ui::start_pressed() && !ui::calibrate_pressed()) {
      ui::led('b', (millis() - t0) % 1000 < 150);   // short blink every second = waiting for a button
      delay(10);
    }
    ui::led('b', false);
    bool drive = ui::start_pressed();
    while (ui::start_pressed() || ui::calibrate_pressed()) delay(10);   // wait for the release
    delay(300);
    if (drive) {
      if (ok_imu) nav_run();
      else logf("obstacle course skipped: no IMU\n");
    } else {
      servo_calib();                      // 2026-12-11: angle finder again (also: servo_run, servo_nudge)
    }
    save_log();
    if (!drive) { ui::led('g', true); delay(3000); ui::led('g', false); }
  }
}

// Raw MPU6050 registers: power state, config, and 5 samples of accel / temperature / gyro (all must jitter a little)
static void imu_raw() {
  auto rd = [](uint8_t reg, uint8_t* buf, uint8_t n) {
    Wire.beginTransmission(ADDR_MPU); Wire.write(reg);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(ADDR_MPU, n) != n) return false;
    for (int i = 0; i < n; i++) buf[i] = Wire.read();
    return true;
  };
  uint8_t r[14], who = 0, pwr = 0, cfg = 0, gcfg = 0;
  rd(0x75, &who, 1); rd(0x6B, &pwr, 1); rd(0x1A, &cfg, 1); rd(0x1B, &gcfg, 1);
  Serial.printf("MPU: WHO_AM_I 0x%02X  PWR_MGMT_1 0x%02X (bit6 = sleep)  CONFIG 0x%02X  GYRO_CONFIG 0x%02X\n", who, pwr, cfg, gcfg);
  for (int k = 0; k < 5; k++) {
    if (!rd(0x3B, r, 14)) { Serial.println("  read failed"); continue; }
    auto v = [&](int i) { return int16_t(r[i] << 8 | r[i + 1]); };
    Serial.printf("  acc %6d %6d %6d  temp %.1f C  gyro %6d %6d %6d\n", v(0), v(2), v(4), v(6) / 340.0f + 36.53f, v(8), v(10), v(12));
    delay(50);
  }
}

static void leds() {
  const char cs[] = {'r', 'g', 'b'};
  const char* nm[] = {"red", "green", "blue"};
  for (int i = 0; i < 3; i++) {
    Serial.printf("  %s LED on\n", nm[i]);
    ui::led(cs[i], true); delay(1000); ui::led(cs[i], false);
  }
}

// colour-only live view (key v, 2026-12-11): raw counts, channel shares, brightness and the calibrated answer
static void live_colour() {
  uint16_t r = 0, g = 0, b = 0, c = 0;
  if (!ok_tcs || !colour::read(r, g, b, c)) { Serial.println("colour: not ready"); return; }
  float cc = c ? float(c) : 1.0f;
  Serial.printf("COLOUR %-5s | raw R%5u G%5u B%5u C%5u | share r%.2f g%.2f b%.2f\n",
                perception::name(perception::classify(r, g, b, c)), r, g, b, c, r / cc, g / cc, b / cc);
}

static void live_line() {
  uint16_t r = 0, g = 0, b = 0, c = 0;
  bool col = ok_tcs && colour::read(r, g, b, c);
  uint8_t ln = ok_pcf ? expander::line_bits() : 0;
  char lb[7];
  for (int k = 0; k < 6; k++) lb[k] = (ln >> k & 1) ? '#' : '.';
  lb[6] = 0;
  long el, er; encoders::raw(el, er);
  Serial.printf("hdg %+7.1f | ToF L %5d R %5d mm | ", deg(bot.th), tof::mm(0), tof::mm(1));
  if (col) Serial.printf("colour R%5u G%5u B%5u C%5u", r, g, b, c); else Serial.print(ok_tcs ? "colour (not ready)" : "colour (none)");
  Serial.printf(" | line [%s] | enc %ld/%ld | bat %.2f V", lb, el, er, battery::volts());
  Serial.print(" | sonar cm");                      // F / B / L / R, '--' = no echo within 60 cm
  const char* nm[4] = {"F", "B", "L", "R"};
  for (int i = 0; i < 4; i++) {
    float m = sonar::metres(i);
    if (!sonar::alive(i)) Serial.printf(" %s DEAD", nm[i]);          // no pulse at all = wiring fault
    else if (m < 0) Serial.printf(" %s --", nm[i]); else Serial.printf(" %s %.1f", nm[i], m * 100);
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(300);
  ui::begin();
  motors::begin();
  encoders::begin();
  battery::begin();
  Wire.begin(pins::SDA, pins::SCL, 400000);
  ok_pcf = expander::begin();
  ok_tof = tof::begin();                    // re-addresses the ToFs before the colour sensor (both start at 0x29)
  ok_tcs = colour::begin();
  perception::load_calibration();                 // so the colour view names colours with YOUR calibration
  ok_imu = imu::begin();
  sonar::begin();                           // motion.cpp services it; harmless with no sonars plugged in
  bot.begin();
  Serial.printf("\n=== PeraBot system test (gyro navigation) ===\nbattery %.2f V%s\n", battery::volts(),
                battery::volts() < 6.0f ? "  <- LOW / switch off? the motors need the battery" : "");
  Serial.printf("PCF8574: %s   ToF: %s   TCS34725: %s   MPU6050: %s\n", ok_pcf ? "OK" : "FAIL", ok_tof ? "OK" : "FAIL",
                ok_tcs ? "OK" : "FAIL", ok_imu ? "OK" : "FAIL (check its 4 wires: GND, 3V3, SDA, SCL)");
  scan();
  {
    Preferences p;
    p.begin("systest", true);
    String last = p.getString("log", "");
    p.end();
    if (last.length()) Serial.printf("\n--- last battery-only run ---\n%s--- end ---\n", last.c_str());
  }
  if (battery::volts() > 6.5f) {            // on USB alone the battery line reads ~5 V: nothing moves while uploading
    battery_menu();                         // never returns
  } else if (ok_imu) {
    calibrate();
  }
  Serial.println("\nkeys: v colour only (calibrated name)  l live  h heading=0  c calibrate gyro  f/b 50 cm  q/e 90 deg  u 180 deg  k LEDs  r last run");
}

void loop() {
  static uint32_t last = 0;
  bot.tick();                               // keeps the heading integrating (16 ms), motors stay off
  static int pst = -1, pcal = -1, pbk = -1;   // buttons + gripper back-stop: printed whenever one changes
  int st = ui::start_pressed(), cal = ui::calibrate_pressed(), bk = ui::backstop();
  if (st != pst || cal != pcal || bk != pbk) {
    Serial.printf("buttons: START %s (GPIO12)   CAL %s (GPIO2)   back-stop %s (GPIO15)\n", st ? "PRESSED" : "up",
                  cal ? "PRESSED" : "up", bk ? "piece SEEN" : "clear");
    pst = st; pcal = cal; pbk = bk;
  }
  if (live && millis() - last >= 200) { last = millis(); live_line(); }
  if (live_col && millis() - last >= 200) { last = millis(); live_colour(); }
  if (!Serial.available()) return;
  char k = Serial.read();
  if ((strchr("fbqeu", k)) && !ok_imu) { Serial.println("no IMU: not driving"); return; }
  if (strchr("fbqeu", k) && battery::volts() < 6.0f) { Serial.println("battery reads < 6 V: switch ON first"); return; }
  switch (k) {
    case 'l': live = !live; live_col = false; Serial.printf("live view %s\n", live ? "on" : "off"); break;
    case 'v': live_col = !live_col; live = false; Serial.printf("colour view %s\n", live_col ? "on" : "off"); break;
    case 'h': bot.th = 0; Serial.println("heading = 0"); break;
    case 'c': calibrate(); break;
    case 'f': move('d', 0.50f, "FORWARD 50 cm"); break;
    case 'b': move('d', -0.50f, "BACK 50 cm"); break;
    case 'q': move('t', 90, "QUARTER LEFT"); break;
    case 'e': move('t', -90, "QUARTER RIGHT"); break;
    case 'u': move('t', 180, "U-TURN"); break;
    case 'k': leds(); break;
    case 'a': {                              // all three LEDs on / off together (brightness comparison)
      static bool all = false;
      all = !all;
      for (char c : {'r', 'g', 'b'}) ui::led(c, all);
      Serial.printf("all LEDs %s\n", all ? "ON" : "off");
      break;
    }
    case 'o': {                              // red LED on / off until pressed again (bench check of the RED-K path)
      static bool red = false;
      red = !red;
      ui::led('r', red);
      Serial.printf("red LED %s (PCF8574 P1 %s)\n", red ? "ON" : "off", red ? "LOW, sinking" : "HIGH");
      break;
    }
    case 'g': imu_raw(); break;
    case 'r': {
      Preferences p;
      p.begin("systest", true);
      Serial.printf("--- last battery-only run ---\n%s--- end ---\n", p.getString("log", "(none yet)\n").c_str());
      p.end();
      break;
    }
    case '\r': case '\n': break;
    default: bot.stop(); live = false; Serial.println("stop");
  }
}
#endif
