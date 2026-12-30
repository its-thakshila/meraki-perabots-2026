// PeraBot final-round firmware - boot, start menu, mission.
//
// Start menu (after the 1 s gyro calibration, robot standing still):
//   short press CALIBRATE   cycle the start point: 1 = START square, 2 = maze entrance,
//                           3 = maze exit cell (judge-ordered restart), 4 = bench self-test
//                           LEDs: 1 blue, 2 green, 3 blue + green, 4 red
//   hold CALIBRATE 1.5 s    colour calibration sequence (stored in flash)
//   press START             run from the chosen point
// Maze clues are kept in flash, so a restart at trial 3 still knows them.
#include <Arduino.h>
#ifndef VHW_SIM
#include <LittleFS.h>
#endif
#include <Preferences.h>
#include <Wire.h>

#include "board.h"
#include "hw.h"
#include "maze.h"
#include "section1.h"
#include "motion.h"
#include "perception.h"
#include "pins.h"

void run_selftest();

#ifdef M4TEST
// Practice build (env m4test): the competition maze code on a 4 x 4 practice maze (maze_policy.h MAZE_COLS = 4).
// Robot on the red entry tile, centred on the bottom-left cell, centre 280 mm in front of the maze's bottom wall
// line, facing in. Battery only: START -> 8 s countdown -> gyro -> maze -> stops at the exit cell facing the door.
// Arm stays at STOW (set at boot). Log saved to flash every 2 s; printed on the next USB boot.
static void m4_practice(motion::Bot& bot) {
  if (hw::battery::volts() < 6.5f) {
    Serial.println("M4TEST: on USB only (battery off) - nothing moves. Unplug USB, switch on, press START.");
    for (;;) delay(1000);
  }
  Serial.println("M4TEST: press START (hold CALIBRATE 1.5 s = colour calibration)");
  for (;;) {
    hw::ui::led('b', (millis() % 1000) < 150);
    if (hw::ui::start_pressed()) break;
    if (hw::ui::calibrate_pressed()) {                // hold 1.5 s: the competition colour calibration
      uint32_t t = millis();
      while (hw::ui::calibrate_pressed() && millis() - t < 1500) delay(10);
      if (millis() - t >= 1500) {
        hw::ui::led('b', false);
        perception::run_calibration();
      }
      while (hw::ui::calibrate_pressed()) delay(10);
    }
    delay(10);
  }
  while (hw::ui::start_pressed()) delay(10);
  for (int i = 0; i < 16; i++) { hw::ui::led('b', i & 1); delay(500); }
  hw::ui::led('b', true);
  bot.begin();
  bot.calibrate_gyro(2.0f);
  hw::ui::led('b', false);
  board::log_buf = "";
  board::log_keep = true;
  LittleFS.begin(true);
  LittleFS.remove("/run.log");
  board::log_file = true;                        // whole run to /run.log (the NVS copy filled up at ~4 kB)
  board::logf("M4TEST: practice maze %d across x %d deep, battery %.2f V, gyro bias %+.2f deg/s", maze::COLS, maze::ROWS, hw::battery::volts(), bot.gyro_bias * RAD_TO_DEG);
  bot.set_pose(0.22f, 1.272f, PI / 2);           // on the red transition strip (rulebook maze start), as menu point 2
  float t0 = bot.time();
  board::Clues clues;
  bool ok = maze::run(bot, clues);
  bot.stop(0.2f);
  if (ok) board::logf("M4TEST END: done in %.1f s - blue %d green %d, shortest path turns right %d left %d",
                      bot.time() - t0, clues.blue, clues.green, clues.right, clues.left);
  else board::logf("M4TEST END: FAILED after %.1f s", bot.time() - t0);
  board::logf("M4TEST log writes: %u ms in total, longest %u ms, %u over 100 ms", unsigned(board::log_file_ms),
              unsigned(board::log_file_max), unsigned(board::log_file_slow));
  board::log_keep = false;
  board::log_file = false;
  hw::ui::led(ok ? 'g' : 'r', true);
  for (;;) delay(1000);
}
#endif

#ifdef S1TEST
// Practice build (env s1test): the competition Section 1 code (section1::run_test_field = map-first mapper,
// planner and driver) in a home test area: walls left and right, robot at the rear edge centre facing the far
// edge, a white paper at the far edge centre (goal 1.15 m ahead), cubes in between. Battery only: START -> 10 s
// countdown -> run; green LED = paper / goal reached, red = not. The log goes to flash and prints on the next
// USB boot.
static void s1_practice(motion::Bot& bot) {
  if (hw::battery::volts() < 6.5f) {
    Serial.println("S1TEST: on USB only (battery off) - nothing moves. Unplug USB, switch on, press START.");
    for (;;) delay(1000);
  }
  Serial.println("S1TEST: press START");
  while (!hw::ui::start_pressed()) { hw::ui::led('b', (millis() % 1000) < 150); delay(10); }
  while (hw::ui::start_pressed()) delay(10);
  for (int i = 0; i < 16; i++) { hw::ui::led('b', i & 1); delay(500); }   // 8 s: step back
  hw::ui::led('b', true);
  bot.begin();
  bot.calibrate_gyro(2.0f);
  hw::ui::led('b', false);
  uint32_t sum = 0; int n = 0;
  for (int i = 0; i < 20; i++) { uint16_t r, g, b, c; if (hw::colour::read(r, g, b, c)) { sum += c; n++; } bot.wait(0.03f); }
  float floor_c = n ? float(sum) / n : 0, goal_c = max(floor_c * 1.6f, floor_c + 120.0f);
  board::log_buf = "";
  board::log_keep = true;
  { Preferences q; q.begin("s1test", false); q.remove("map0"); q.remove("path0"); q.remove("map1"); q.remove("path1"); q.end(); }
  board::logf("S1TEST: battery %.2f V, gyro bias %+.2f deg/s, floor clear %.0f -> paper when > %.0f",
              hw::battery::volts(), bot.gyro_bias * RAD_TO_DEG, floor_c, goal_c);
  bot.set_pose(1.0f, 0.3f, PI / 2);            // arena-frame pose; the map is relative to it
  int bright = 0;
  float next_save = bot.time() + 3.0f;
  auto paper = [&]() {
    if (bot.time() > next_save) {                   // keep the log even if the run is switched off
      next_save = bot.time() + 3.0f;
      Preferences q;
      q.begin("s1test", false);
      q.putString("log", board::log_buf);
      q.end();
    }
    uint16_t r, g, b, c;
    if (!hw::colour::read(r, g, b, c)) return false;
    bright = c > goal_c ? bright + 1 : 0;
    return bright >= 2;
  };
  float t0 = bot.time();
  bool ok = section1::run_test_field(bot, 1.15f, paper, 90.0f);   // 1.15: clear of a wall right behind the paper
  bot.stop(0.2f);
  board::logf("S1TEST END: %s after %.1f s", ok ? "REACHED" : "NOT reached", bot.time() - t0);
  board::log_keep = false;
  Preferences p;
  p.begin("s1test", false);
  p.putString("log", board::log_buf);
  p.end();
  hw::ui::led(ok ? 'g' : 'r', true);
  for (;;) delay(1000);
}
#endif

static motion::Bot bot;
static int start_point = 1;

static void show_menu() {
  hw::ui::led('b', start_point == 1 || start_point == 3 || start_point == 5);
  hw::ui::led('g', start_point == 2 || start_point == 3 || start_point == 4 || start_point == 5);
  hw::ui::led('r', start_point == 4 || start_point == 5 || start_point == 6);
}

static bool load_clues(board::Clues& c) {
  Preferences p;
  p.begin("run", true);
  bool ok = p.getBytes("clues", &c, sizeof c) == sizeof c;
  p.end();
  return ok;
}

static void save_clues(const board::Clues& c) {
  Preferences p;
  p.begin("run", false);
  p.putBytes("clues", &c, sizeof c);
  p.end();
  board::logf("clues saved to flash: blue=%d green=%d right=%d left=%d", c.blue, c.green, c.right, c.left);
}

// Below ~6.8 V under light load the LM2596 can no longer hold the servo rail at 5.5 V (it needs
// ~1.6 V headroom) and the pack is near empty: the red LED blinks in the menu - swap the pack.
constexpr float LOW_BATTERY_V = 6.8f;
static bool battery_low() { return hw::battery::volts() < LOW_BATTERY_V; }

// Health check (2026-12-09). Only checks that cannot fail on a healthy robot:
//   sonars: no ECHO pulse at all for 0.5 s while pinging (hw::sonar::alive) = broken VCC/GND/TRIG/ECHO wire
//   I2C parts: no acknowledge on the bus = broken SDA/SCL/power wire or a dead board
// The menu shows only THAT something is wrong (red LED: 3 quick blinks every 2 s; green if the IO expander, which
// drives the red LED, is the faulty part). Details go to the serial log and to flash ("health"/"log"), printed on
// the next USB boot. Not checkable this way: encoders/motors, servo, line array, gripper IR (use the system test).
enum { F_SONAR0 = 0, F_PCF = 4, F_TOF_L, F_TOF_R, F_TCS, F_MPU, F_N };
static const char* fault_text(int b) {
  switch (b) {
    case 0: return "front sonar: no pulses - check its VCC, GND, TRIG and ECHO wires";
    case 1: return "rear sonar: no pulses - check its VCC, GND, TRIG and ECHO wires";
    case 2: return "left sonar: no pulses - check its VCC, GND, TRIG and ECHO wires";
    case 3: return "right sonar: no pulses - check its VCC, GND, TRIG and ECHO wires";
    case F_PCF: return "IO expander PCF8574 (line array, red LED, right ToF XSHUT): not answering on I2C - check its SDA, SCL, VCC, GND";
    case F_TOF_L: return "left ToF (VL53L0X): not answering on I2C - check its SDA, SCL, VIN, GND";
    case F_TOF_R: return "right ToF (VL53L0X): not answering on I2C - check its SDA, SCL, VIN, GND and XSHUT";
    case F_TCS: return "colour sensor (TCS34725): not answering on I2C - check its SDA, SCL, VIN, GND";
    case F_MPU: return "IMU (MPU6050): not answering on I2C - check its SDA, SCL, VCC, GND";
    default: return "?";
  }
}
static bool i2c_ack(uint8_t addr) {
  for (int t = 0; t < 2; t++) {                  // one retry: a single NACK on a busy bus is not a fault
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) return true;
    delay(2);
  }
  return false;
}
static int health_faults() {
  int m = 0;
  for (int k = 0; k < 4; k++) if (!hw::sonar::alive(k)) m |= 1 << (F_SONAR0 + k);
  const uint8_t addr[5] = {ADDR_PCF, ADDR_TOF_L, ADDR_TOF_R, ADDR_TCS, ADDR_MPU};
  for (int i = 0; i < 5; i++) if (!i2c_ack(addr[i])) m |= 1 << (F_PCF + i);
  return m;
}
static int reported_faults = 0;
static void report_faults(int m) {
  if (m == reported_faults) return;
  char saved[700] = "";
  for (int b = 0; b < F_N; b++) {
    bool now = m >> b & 1, before = reported_faults >> b & 1;
    if (now && !before) board::logf("FAULT: %s", fault_text(b));
    if (!now && before) board::logf("fault cleared: %s", fault_text(b));
    if (now && strlen(saved) + strlen(fault_text(b)) + 4 < sizeof saved) {
      strcat(saved, "  "); strcat(saved, fault_text(b)); strcat(saved, "\n");
    }
  }
#ifndef VHW_SIM
  if (m) {                                       // keep the newest fault list for the next USB boot
    Preferences p;
    p.begin("health", false);
    p.putString("log", saved);
    p.end();
  }
#endif
  reported_faults = m;
}
static void fault_led() {                        // 3 quick blinks every 2 s
  uint32_t ph = millis() % 2000;
  bool on = ph < 600 && (ph / 100) % 2 == 0;
  hw::ui::led((reported_faults >> F_PCF & 1) ? 'g' : 'r', on);
}

#ifdef SINGLE_SECTION
// arena build (2026-12-11): the three sections stand on separate arenas, so each start point runs its own section
// and stops - green LED steady = finished. The competition build (esp32dev) chains 1 -> 2 -> 3 as the rules need.
static void single_section_done(const char* what) {
  bot.stop();
  board::logf("%s finished - arena build stops here (no automatic next section)", what);
  hw::ui::led('b', false);
  hw::ui::led('g', true);
  for (;;) delay(1000);
}
#endif

static void menu() {
  static const char* names[] = {"", "START square", "maze entrance", "maze exit cell (trial 3)",
                                "maze entrance, 2nd attempt with the 1st attempt's walls",
                                "START square, MEMORY run (saved Section 1 map + maze walls)", "bench self-test"};
#ifdef SINGLE_SECTION
  Serial.println("ARENA BUILD: each start point runs ONE section and stops (1 = Section 1, 2 = maze, 3 = Section 3)");
#endif
  Serial.printf("MENU: start point %d (%s) - CALIBRATE cycles, hold CALIBRATE = colour calibration, START runs\n",
                start_point, names[start_point]);
  show_menu();
  if (battery_low())
    Serial.printf("LOW BATTERY: %.2f V (< %.1f V) - swap the pack; the red LED blinks\n", hw::battery::volts(), LOW_BATTERY_V);
  uint32_t next_check = millis() + 1500;     // 2026-12-12: start-up log printing paused the sonar pings -> false "no pulses" on all 4
  for (;;) {
    hw::sonar::update();                       // keep pinging so a loose wire shows up while waiting
    if (millis() >= next_check) { next_check = millis() + 1000; report_faults(health_faults()); }
    if (reported_faults) fault_led();
    else if (battery_low()) hw::ui::led('r', (millis() / 250) % 2);    // 2 Hz blink (option 4 = steady)
    else if (start_point < 4) hw::ui::led('r', false);
    if (hw::ui::start_pressed()) {
      delay(30);
      if (hw::ui::start_pressed()) break;
    }
#ifndef VHW_SIM
    // 2026-12-11: maze clues for testing Section 3 on its own (start point 3), sent over USB as 'C' + 4 digits
    // (blue, green, right, left), e.g. C2533. '?' prints what is stored.
    if (Serial.available()) {
      char k = Serial.read();
      if (k == 'C') {
        int v[4], n = 0;
        uint32_t t0 = millis();
        while (n < 4 && millis() - t0 < 5000) {
          if (Serial.available()) { char d = Serial.read(); if (d >= '0' && d <= '9') v[n++] = d - '0'; }
          delay(2);
        }
        if (n == 4) {
          board::Clues c{v[0], v[1], v[2], v[3]};
          save_clues(c);
          board::Plan pl = board::solve(c);
          Serial.printf("CLUES: pieces cylinder1=%d cube1=%d cylinder2=%d cube2=%d, %s side, %s %d\n", pl.pieces[0],
                        pl.pieces[1], pl.pieces[2], pl.pieces[3], pl.blue_side ? "blue" : "green",
                        pl.ok ? "winning cell" : pl.reason, pl.ok ? pl.win : 0);
        } else Serial.println("CLUES: need 4 digits after C");
      } else if (k == 'K') {
        perception::print_calibration();
      } else if (k == '?') {
        board::Clues c;
        if (load_clues(c)) Serial.printf("CLUES stored: blue=%d green=%d right=%d left=%d\n", c.blue, c.green, c.right, c.left);
        else Serial.println("CLUES: none stored");
      }
    }
#endif
    if (hw::ui::calibrate_pressed()) {
      uint32_t t0 = millis();
      while (hw::ui::calibrate_pressed() && millis() - t0 < 1500) delay(10);
      if (millis() - t0 >= 1500) {
        perception::run_calibration();
      } else {
        start_point = start_point % 6 + 1;
        Serial.printf("MENU: start point %d (%s)\n", start_point, names[start_point]);
      }
      while (hw::ui::calibrate_pressed()) delay(10);
      show_menu();
    }
    delay(10);
  }
  hw::ui::led('b', false);
  hw::ui::led('g', false);
  hw::ui::led('r', false);
#ifdef PLANNER_BENCH
  for (;;) {                                     // bench build: time the planner, nothing else
    section1::planner_benchmark(bot);
    delay(3000);
  }
#endif
}

void setup() {
#ifndef PERABOT_BAUD
#define PERABOT_BAUD 115200
#endif
#ifdef HIL
  Serial.setRxBufferSize(2048);
#endif
  Serial.begin(PERABOT_BAUD);
  Serial.println("PeraBot final-round firmware");
  hw::ui::begin();
  hw::claw::begin(hw::claw::STOW);
  hw::motors::begin();
  hw::encoders::begin();
  hw::battery::begin();
  Wire.begin(pins::SDA, pins::SCL, 400000);
  bool ok_pcf = hw::expander::begin();
  hw::ui::led('r', true);
  bool ok_tof = hw::tof::begin();       // re-addresses each ToF before its init (TCS34725 is also at 0x29)
  bool ok_tcs = hw::colour::begin();
  bool ok_imu = hw::imu::begin();
  hw::sonar::begin();
  perception::load_calibration();
  Serial.printf("devices: PCF8574 %s, VL53L0X x2 %s, TCS34725 %s, MPU6050 %s, battery %.2f V\n", ok_pcf ? "ok" : "FAIL",
                ok_tof ? "ok" : "FAIL", ok_tcs ? "ok" : "FAIL", ok_imu ? "ok" : "FAIL", hw::battery::volts());
  bot.begin();
  bot.calibrate_gyro(1.0f);
  board::logf("gyro bias %+.2f deg/s battery %.2f V", bot.gyro_bias * RAD_TO_DEG, hw::battery::volts());
#ifndef VHW_SIM
  {
    Preferences p;                               // faults found on an earlier (battery) run, for the USB reader
    p.begin("health", true);
    String last = p.getString("log", "");
    p.end();
    if (last.length()) Serial.printf("last recorded fault(s):\n%s", last.c_str());
  }
#endif
  report_faults(health_faults());
  if (!reported_faults) board::logf("health check: all sonars and I2C parts answering");
#if defined(S1TEST) || defined(SINGLE_SECTION)
  {
    Preferences p;
    p.begin("s1test", true);
    String last = p.getString("log", "");
    p.end();
    if (last.length()) Serial.printf("\n--- last practice run ---\n%s--- end ---\n", last.c_str());
    p.begin("s1test", true);
    for (int slot = 0; slot < 2; slot++) {
      char k[8];
      static int16_t buf[1400];
      snprintf(k, sizeof k, "map%d", slot);
      size_t n = p.getBytes(k, buf, sizeof buf) / sizeof(int16_t);
      if (n >= 3) {
        Serial.printf("MAP%d pose %d %d %d cells", slot, buf[0], buf[1], buf[2]);
        for (size_t i = 3; i + 1 < n; i += 2) Serial.printf(" %d,%d", buf[i], buf[i + 1]);
        Serial.println();
      }
      snprintf(k, sizeof k, "path%d", slot);
      n = p.getBytes(k, buf, sizeof buf) / sizeof(int16_t);
      if (n >= 2) {
        Serial.printf("PATH%d", slot);
        for (size_t i = 0; i + 1 < n; i += 2) Serial.printf(" %d,%d", buf[i], buf[i + 1]);
        Serial.println();
      }
    }
    p.end();
  }
#endif
#if !defined(M4TEST) && !defined(S1TEST) && !defined(VHW_SIM)
  {
    LittleFS.begin(true);
    String last;
    File f = LittleFS.open("/run.log", FILE_READ);
    if (f) { last = f.readString(); f.close(); }
    if (last.length()) Serial.printf("\n--- last saved run log ---\n%s--- end ---\n", last.c_str());
  }
#endif
#ifdef M4TEST
  {
    LittleFS.begin(true);
    String last;
    File f = LittleFS.open("/run.log", FILE_READ);
    if (f) { last = f.readString(); f.close(); }
    if (last.length()) Serial.printf("\n--- last maze practice run ---\n%s--- end ---\n", last.c_str());
  }
#endif
  hw::ui::led('r', false);
}

void loop() {
#ifdef S1TEST
  s1_practice(bot);
#endif
#ifdef M4TEST
  m4_practice(bot);
#endif
#ifdef PLANNER_BENCH
  for (;;) {                                     // bench build: no buttons needed, time the planner forever
    section1::planner_benchmark(bot);
    delay(3000);
  }
#endif
  menu();
  if (start_point != 6) {
    // 2026-12-11 real 9x4 maze: the gyro was zeroed only at power-on (hand on the robot, sensor still warming up),
    // and the robot curved steadily right in two runs. Re-zero it now, robot untouched: 1 s hands off + 1.5 s.
    while (hw::ui::start_pressed()) delay(10);
    hw::ui::led('b', true);
    delay(1000);
    bot.begin();
    bot.calibrate_gyro(1.5f);
    hw::ui::led('b', false);
    board::logf("gyro re-zeroed after START: bias %+.2f deg/s", bot.gyro_bias * RAD_TO_DEG);
  }
  float t0 = bot.time();
  if (start_point == 6) {
    run_selftest();
    return;
  }
  if (start_point == 1 || start_point == 5) {
#if defined(SINGLE_SECTION) && !defined(VHW_SIM)
    LittleFS.begin(true);                        // arena build: Section 1 runs keep their log too
    LittleFS.remove("/run.log");
    board::log_buf = "";
    board::log_keep = true;
    board::log_file = true;
    board::logf("SECTION 1 ONLY (arena build): battery %.2f V", hw::battery::volts());
    {
      Preferences p;                             // old map snapshots would be shown as this run's
      p.begin("s1test", false);
      p.clear();
      p.end();
    }
#endif
    bot.begin();
    if (!section1::localize_start(bot)) {
      board::logf("START: falling back to the default START pose (facing +y)");
      bot.set_pose(2.315f, 0.125f, PI / 2);
    }
    bool ok = section1::run_mapfirst(bot, 240.0f, start_point == 5);
    board::logf("Trial 1 %s in %.1fs, travelled %.2f m", ok ? "done" : "FAILED", bot.time() - t0, bot.dist_total);
    if (!ok) {
      board::logf("MISSION INCOMPLETE: stopped in trial 1 after %.1fs", bot.time() - t0);
      bot.stop();
      for (;;) delay(1000);
    }
#ifdef SINGLE_SECTION
    single_section_done("Section 1");
#endif
  }
  board::Clues clues;
  if (start_point <= 2 || start_point == 4 || start_point == 5) {
    if (start_point == 2 || start_point == 4) {
#ifndef VHW_SIM
      // test starts at the maze keep their whole log in /run.log (shown at the next boot), like start point 3
      LittleFS.begin(true);
      LittleFS.remove("/run.log");
      board::log_buf = "";
      board::log_keep = true;
      board::log_file = true;
      board::logf("MAZE START (point 2): battery %.2f V", hw::battery::volts());
#endif
      // 2026-12-11: the rulebook start for the maze is ON the red transition strip (250 x 116 mm, y 1.214-1.330),
      // not in front of it: the old pose was 22 cm short, and the entry then drove the robot too far in.
      bot.set_pose(0.22f, 1.272f, PI / 2);
      bot.begin();
    }
    float t1 = bot.time();
    bool ok = maze::run(bot, clues, start_point == 4 || start_point == 5);
    board::logf("Trial 2 %s in %.1fs", ok ? "done" : "FAILED", bot.time() - t1);
    if (!ok) {
      board::logf("MISSION INCOMPLETE: stopped in trial 2 after %.1fs", bot.time() - t0);
      bot.stop();
      for (;;) delay(1000);
    }
    save_clues(clues);
#ifdef SINGLE_SECTION
    single_section_done("Maze");
#endif
  } else {
#ifndef VHW_SIM
    // 2026-12-11: a Section 3 test start (point 3) keeps its whole log in /run.log, shown at the next boot.
    // Competition runs from point 1 / 2 write no file (flash writes cost ~1.8 s of short stalls per run).
    LittleFS.begin(true);
    LittleFS.remove("/run.log");
    board::log_buf = "";
    board::log_keep = true;
    board::log_file = true;
#ifdef S3_NO_IR
    board::logf("SECTION 3 TEST (NO-IR build, not for the competition): battery %.2f V", hw::battery::volts());
#else
    board::logf("SECTION 3 TEST: battery %.2f V", hw::battery::volts());
#endif
#endif
    if (!load_clues(clues)) {
      board::logf("no maze clues stored in flash - run the maze first");
      return;
    }
    // rulebook 5.5: a restart begins at the designated start of the trial = the red transition strip between the
    // maze (ends y 2.33) and Section 3 (starts y 2.44): robot centre on the strip centre. The first corner re-fixes y.
    bot.set_pose(2.21f, 2.385f, PI / 2);
    bot.begin();
  }
  float t2 = bot.time();
  bool ok = board::run(bot, clues);
  board::logf("Trial 3 %s in %.1fs", ok ? "done" : "FAILED", bot.time() - t2);
  board::logf("MISSION %s: total %.1fs, distance %.2f m", ok ? "COMPLETE" : "INCOMPLETE", bot.time() - t0, bot.dist_total);
  bot.stop();
  for (;;) delay(1000);                          // stay put until power-off
}
