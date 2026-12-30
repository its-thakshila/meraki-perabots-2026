#include "section1.h"
#ifndef VHW_SIM
#include <LittleFS.h>
#endif

#include <stdlib.h>
#include <string.h>

#include <algorithm>
#include <cmath>
#include <queue>
#include <tuple>
#include <vector>

#include "board.h"
#include "hw.h"
#ifndef VHW_SIM
#include <Preferences.h>
#endif

#ifdef VHW_SIM
#include <chrono>
static uint32_t cpu_us() {
  return uint32_t(std::chrono::duration_cast<std::chrono::microseconds>(
                      std::chrono::steady_clock::now().time_since_epoch()).count());
}
static size_t free_heap() { return 0; }
#else
static uint32_t cpu_us() { return micros(); }
static size_t free_heap() { return ESP.getFreeHeap(); }
#endif

namespace section1 {

using board::logf;
using motion::Bot;
using motion::wrap;

// practice-field mode (run_test_field): no rulebook walls, no wall fixes, own goal and 'done' test
static bool tf_on = false;
// memory run (2026-12-12): start with the obstacle map of the last successful Section 1 run (saved with its arena
// origin, so a slightly different start pose does not shift it). Live readings keep updating it as usual.
static bool mem_on = false;
#ifdef SINGLE_SECTION
static const bool snap_on = true;    // arena build: save map snapshots + path like the practice field (no other change)
#else
static const bool snap_on = false;
#endif
static float tf_gx = 0, tf_gy = 0;
static std::function<bool()> tf_done;
static std::vector<int16_t> tf_path;                 // practice: estimated path, cm pairs (sideways, ahead), every 0.5 s

// ============================================================================ sensors
// order used by start_localize: front, left, rear, right
enum { F, L, B, R };
static const int SONAR_ID[4] = {hw::sonar::FRONT, hw::sonar::LEFT, hw::sonar::REAR, hw::sonar::RIGHT};
static const char* SONAR_NAME[4] = {"front", "left", "rear", "right"};
static const float SONAR_REL[4] = {0.0f, PI / 2, PI, -PI / 2};
static const float SONAR_OFF[4] = {0.068f, 0.049f, 0.071f, 0.049f};   // face from the axle (front sonar 3 mm back, 2026-11-22)

static float sonar(int k) { return hw::sonar::metres(SONAR_ID[k]); }   // < 0 = no echo
static float tof_m(int side) { int t = hw::tof::mm(side); return t < 0 ? -1.0f : t / 1000.0f; }
static const float K40 = 0.6427876f, C40 = 0.7660444f;                 // sin/cos 40 deg
static const float TOF_X = 0.040f, TOF_Y = 0.037f;                     // ToF chips (custom decks, plates under the deck)

// ============================================================================ start_localize
constexpr float WALL_X = 2.434f, WALL_Y = 0.006f, NEAR = 0.20f;
static const float WALL_DIRS[2] = {0.0f, -PI / 2};
constexpr float PROBE_DIST = 0.10f, PROBE_MIN = 0.04f, PROBE_MARGIN = 0.03f, PROBE_STOP = 0.05f;
constexpr float START_SIZE = 0.25f;                     // START square in the corner (kept clear)
constexpr float BODY_HALF_L = 0.075f, BODY_HALF_W = 0.0715f;
constexpr float OVERHANG_FREE = 0.02f, OVERHANG_WEIGHT = 8.0f;
constexpr float TOF_SHORT_WEIGHT = 0.25f;               // shorter than the predicted wall may be a cube

static void median_readings(Bot& bot, float out[4], int cycles = 4) {
  std::vector<float> v[4];
  for (int i = 0; i < cycles; i++) {
    bot.wait(0.065f);
    for (int k = 0; k < 4; k++) v[k].push_back(sonar(k));
  }
  for (int k = 0; k < 4; k++) {
    std::vector<float> s;
    for (float x : v[k]) if (x >= 0) s.push_back(x);
    std::sort(s.begin(), s.end());
    out[k] = s.empty() ? -1.0f : s[s.size() / 2];
  }
}

static float cast_ray(float x, float y, float ang) {     // to the Section 1 box walls
  float best = 9.0f, c = cosf(ang), s = sinf(ang);
  for (float wx : {0.006f, WALL_X})
    if (fabsf(c) > 1e-6f) { float t = (wx - x) / c; if (t > 0) best = std::min(best, t); }
  for (float wy : {WALL_Y, 1.214f})
    if (fabsf(s) > 1e-6f) { float t = (wy - y) / s; if (t > 0) best = std::min(best, t); }
  return best;
}

// wall each sonar faces at body heading th (-1 = none): index into WALL_DIRS
static int facing(float th, int k) {
  for (int w = 0; w < 2; w++)
    if (fabsf(wrap(th + SONAR_REL[k] - WALL_DIRS[w])) < 0.1f) return w;
  return -1;
}

static bool coarse(const float rd[4], float& th_out) {
  float tofs[2] = {tof_m(0), tof_m(1)};
  bool have = false;
  float best_err = 0;
  for (int q = 0; q < 4; q++) {
    float th = q * PI / 2;
    int n = 0;
    bool ok = true;
    float x = 0, y = 0;
    int nexp = 0, unexplained = 0;
    for (int k = 0; k < 4; k++) {
      bool near = rd[k] >= 0 && rd[k] < NEAR;
      int w = facing(th, k);
      if (w >= 0) {
        n++;
        if (!near) { ok = false; continue; }
        float reach = rd[k] + SONAR_OFF[k];
        if (w == 0) x = WALL_X - reach; else y = WALL_Y + reach;
        nexp++;
      } else if (near) {
        unexplained++;
      }
    }
    if (n != 2 || !ok) continue;
    float err = 0;
    for (int side = 0; side < 2; side++) {
      float oy = side == 0 ? TOF_Y : -TOF_Y, rel = side == 0 ? 40 * DEG_TO_RAD : -40 * DEG_TO_RAD;
      float gx = x + TOF_X * cosf(th) - oy * sinf(th), gy = y + TOF_X * sinf(th) + oy * cosf(th);
      float pred = std::min(1.2f, cast_ray(gx, gy, th + rel));
      float meas = tofs[side] < 0 ? 1.2f : std::min(1.2f, tofs[side]);
      // farther than the predicted wall contradicts the candidate; shorter can be a cube
      err += meas > pred ? meas - pred : TOF_SHORT_WEIGHT * (pred - meas);
    }
    err += 0.5f * unexplained;
    // the robot is put down inside the START square: a pose leaving the body well outside it is unlikely
    float hx = q % 2 == 0 ? BODY_HALF_L : BODY_HALF_W, hy = q % 2 == 0 ? BODY_HALF_W : BODY_HALF_L;
    float over = std::max(0.0f, (WALL_X - START_SIZE) - (x - hx)) + std::max(0.0f, (x + hx) - WALL_X) +
                 std::max(0.0f, WALL_Y - (y - hy)) + std::max(0.0f, (y + hy) - (WALL_Y + START_SIZE));
    err += OVERHANG_WEIGHT * std::max(0.0f, over - OVERHANG_FREE);
    logf("START: candidate %.0f deg at (%.3f, %.3f): ToF L/R %.3f/%.3f m, score %.3f", th * RAD_TO_DEG, x, y,
         tofs[0], tofs[1], err);
    if (!have || err < best_err) { have = true; best_err = err; th_out = th; }
  }
  return have;
}

static bool spin_room_ok() {
  for (int k = 0; k < 4; k++) { float d = sonar(k); if (d >= 0 && d <= 0.045f) return false; }
  for (int s = 0; s < 2; s++) { int t = hw::tof::mm(s); if (t >= 0 && t <= 60) return false; }
  return true;
}

static const char* fmt_m(float v, char* b) { if (v < 0) strcpy(b, "None"); else snprintf(b, 12, "%.3f", v); return b; }

// Robot squared (per the gyro) at th_sq: drive along the side wall away from the wall
// ahead/behind, twice, correcting bot.th. false = no room / no usable side wall.
static bool probe(Bot& bot, float th_sq, float& first_out) {
  int axial = facing(th_sq, F) >= 0 ? F : (facing(th_sq, B) >= 0 ? B : -1);
  int lateral = facing(th_sq, L) >= 0 ? L : (facing(th_sq, R) >= 0 ? R : -1);
  if (axial < 0 || lateral < 0) return false;
  int away = axial == F ? -1 : 1;
  int travel = away < 0 ? B : F;
  float r[4];
  median_readings(bot, r, 3);
  float room = r[travel] >= 0 ? r[travel] : 0.60f;
  if (away > 0) {                                      // forwards: diagonal hits inside the swept width
    for (int s = 0; s < 2; s++) {
      int t = hw::tof::mm(s);
      if (t >= 0 && TOF_Y + K40 * t / 1000.0f < 0.0715f + 0.01f)
        room = std::min(room, TOF_X + C40 * t / 1000.0f - 0.068f);
    }
  }
  float dist = std::min(PROBE_DIST, room - PROBE_MARGIN);
  if (dist < PROBE_MIN) {
    logf("START: only %.0f cm free towards the %s - no probe that way", room * 100, SONAR_NAME[travel]);
    return false;
  }
  auto too_close = [&] { float d = sonar(travel); return d >= 0 && d < PROBE_STOP; };
  bool have = false;
  float first = 0;
  for (int pass = 0; pass < 2; pass++) {
    float m[4];
    median_readings(bot, m, 4);
    float d0 = m[lateral], h = bot.th;
    float s = bot.drive(away * dist, 0.06f, h, too_close);
    median_readings(bot, m, 4);
    float d1 = m[lateral];
    if (d0 < 0 || d1 < 0 || fabsf(s) < PROBE_MIN * 0.8f) {
      char a[12], b[12];
      logf("START: skew probe stopped early (lateral %s -> %s, moved %.3f m)", fmt_m(d0, a), fmt_m(d1, b), s);
      bot.turn_to(th_sq);
      bot.drive(-s, 0.06f, th_sq);
      first_out = first;
      return have;
    }
    float ratio = constrain((d1 - d0) / s, -0.9f, 0.9f);
    float alpha = lateral == L ? asinf(-ratio) : asinf(ratio);
    bot.th = wrap(th_sq + alpha + (bot.th - h));        // true heading at gyro h = th_sq + alpha
    if (!have) { first = alpha; have = true; }
    bot.turn_to(th_sq);
    bot.drive(-s, 0.06f, th_sq);                        // back to where it started
  }
  logf("START: skew probe along the %s wall over %.0f cm: %+.1f deg", SONAR_NAME[lateral], dist * 100, first * RAD_TO_DEG);
  first_out = first;
  return true;
}

bool localize_start(Bot& bot) {
  float rd[4];
  float th_coarse = 0;
  bool found = false;
  for (int attempt = 0; attempt < 8 && !found; attempt++) {   // at most a full turn in 45 deg steps
    median_readings(bot, rd);
    found = coarse(rd, th_coarse);
    if (!found) bot.turn_by(45 * DEG_TO_RAD);
  }
  if (!found) {
    logf("START: could not recognise the START corner (sonars F %.3f L %.3f B %.3f R %.3f)", rd[F], rd[L], rd[B], rd[R]);
    return false;
  }
  // skew probe along a side wall; obstacles may stand right outside START, so the probe
  // is limited by the free space, stops if anything comes close, and tries the other wall
  bot.th = th_coarse;                                   // provisional: assume square
  float skew = 0;
  bool have = probe(bot, th_coarse, skew);
  if (!have && spin_room_ok()) {
    for (int side : {1, -1}) {
      float th_alt = wrap(th_coarse + side * PI / 2);
      bot.turn_to(th_alt);
      have = probe(bot, th_alt, skew);
      bot.turn_to(th_coarse);
      if (have) break;
    }
  }
  if (!have) {
    logf("START: no free direction for a skew probe - assuming the robot was placed square");
    skew = 0;
  }
  median_readings(bot, rd, 5);
  bool hx = false, hy = false;
  float x = 0, y = 0;
  char walls[80] = "";
  for (int k = 0; k < 4; k++) {
    int w = facing(th_coarse, k);
    if (w < 0) continue;
    char b[12], item[32];
    snprintf(item, sizeof item, "%s%s=%s", walls[0] ? ", " : "", SONAR_NAME[k], fmt_m(rd[k], b));
    strncat(walls, item, sizeof walls - strlen(walls) - 1);
    if (rd[k] < 0) continue;
    float reach = rd[k] + SONAR_OFF[k];
    if (w == 0) { x = WALL_X - reach; hx = true; } else { y = WALL_Y + reach; hy = true; }
  }
  if (!hx || !hy) {
    logf("START: orientation found but no position fix (%s)", walls);
    return false;
  }
  bot.set_pose(x, y, th_coarse);
  logf("START: facing %.0f deg (was skewed %+.1f deg), position (%.3f, %.3f) from walls %s", th_coarse * RAD_TO_DEG,
       skew * RAD_TO_DEG, x, y, walls);
  return true;
}

// ============================================================================ map-first Section 1
// grid of the original controller (frame = relative to the START pose), 2.5 cm cells
constexpr float MAP_RES = 0.025f, XMIN = -2.85f, XMAX = 0.65f, YMIN = -0.65f, YMAX = 1.85f;
constexpr int GW = 140, GH = 100;                       // ceil((XMAX-XMIN)/RES), ceil((YMAX-YMIN)/RES)
static_assert(GW * MAP_RES >= XMAX - XMIN - 1e-4 && GH * MAP_RES >= YMAX - YMIN - 1e-4, "grid size");
constexpr int NCELL = GW * GH;
constexpr float RANGE = 0.50f;                          // MF_MAP_RANGE (= MAX_SENSOR_RANGE here)

constexpr float WHEEL_OUT = 0.0715f;
constexpr float ASSIST_MARGIN = 0.035f, ASSIST_GAIN = 30.0f, ASSIST_MAX_W = 1.2f;
constexpr float MF_GOAL_X = 0.22f, MF_GOAL_Y = 1.05f;
// 9.5 cm first was tried (2026-11-18): -12 collisions on random layouts but a longer, tighter
// route on the official layout (4 contacts) - reverted
static const float MF_INFLATION_STEPS[] = {0.085f, 0.075f};   // 2026-12-10: 0.080 -> 0.075 (body half-width 0.0715): a real 25 cm gap tolerates ~5 cm of sensor smear per side
constexpr int MF_N_INFLATION = sizeof(MF_INFLATION_STEPS) / sizeof(MF_INFLATION_STEPS[0]);
constexpr float MF_COMFORT = 0.17f, MF_UNKNOWN_COST = 0.6f, MF_REPLAN = 0.4f, MF_LOOKAHEAD = 0.14f;
constexpr float MF_SPEED = 0.20f, MF_SPEED_TIGHT = 0.10f, MF_TURN_W = 1.6f;
constexpr float TURN_CLEAR_SIDE = 0.045f, TURN_CLEAR_DIAG = 0.060f;
constexpr float MF_STOP_FRONT = 0.055f, MF_STOP_SIDE = -0.005f, MF_STALL = 15.0f;
constexpr float MAP_SONAR_RANGE = 0.42f, MAP_TOF_RANGE = 0.60f;
#ifdef VHW_SIM
constexpr float MAP_TOF_MARK = MAP_TOF_RANGE;
#else
// 2026-12-11 real arena: both ToFs read the FLOOR at ~29-34 cm in open space (tilted slightly down) and Section 1
// mapped a phantom fence ~35 cm around the robot ('no route'). Only ToF echoes nearer than 25 cm mark obstacles.
constexpr float MAP_TOF_MARK = 0.25f;
#endif
// 2026-12-10: a real HC-SR04 hears +-15-20 deg, and an echo is drawn on the beam axis, so a far sonar echo off a cube
// corner landed IN the gap next to it (real 40 cm row of cubes mapped 65-80 cm, 25 cm gaps closed). Sonars now mark
// obstacles only close up (front 20 cm, sides/rear 15 cm: the beam is a few cm wide there); further echoes only clear
// free space up to 5 cm short of the echo. The narrow-beam ToFs map out to 60 cm. Safety stops still use every sonar.
constexpr float MAP_FRONT_SONAR_MARK = 0.30f, MAP_SIDE_SONAR_MARK = 0.25f, SONAR_FREE_GAP = 0.05f;   // 0.20/0.15 cost 2 of 12 sim seeds
// log-odds stored x10 in int8: SONAR_HIT 1.0, TOF_HIT 2.0, FREE 0.4, clamp [-6, 8], blocked >= 2
constexpr int8_t ODD_UNKNOWN = -128;
constexpr int SONAR_HIT = 10, TOF_HIT = 20, FREE = 4, ODD_MIN = -60, ODD_MAX = 80, ODD_OCC = 20;

// physical sensor poses, order front, front-left, front-right, left, right, rear
static const float GEOM[6][3] = {{0.068f, 0.0f, 0.0f}, {TOF_X, TOF_Y, 40 * DEG_TO_RAD}, {TOF_X, -TOF_Y, -40 * DEG_TO_RAD},
                                 {0.0525f, 0.049f, PI / 2}, {0.0525f, -0.049f, -PI / 2}, {-0.071f, 0.0f, PI}};

static bool map_cell(float x, float y, int& c, int& r) {
  c = int(floorf((x - XMIN) / MAP_RES));
  r = int(floorf((y - YMIN) / MAP_RES));
  return c >= 0 && c < GW && r >= 0 && r < GH;
}
static void map_xy(int c, int r, float& x, float& y) { x = XMIN + (c + 0.5f) * MAP_RES; y = YMIN + (r + 0.5f) * MAP_RES; }
static inline int idx(int c, int r) { return c * GH + r; }

class Mapper {
  friend void planner_benchmark(motion::Bot& bot);
 public:
  explicit Mapper(Bot& b) : bot(b) {
    odds = (int8_t*)malloc(NCELL);
    stat = (uint8_t*)malloc(NCELL);
    flags = (uint8_t*)malloc(NCELL);
    dist = (float*)malloc(NCELL * sizeof(float));
    prev = (int16_t*)malloc(NCELL * sizeof(int16_t));
    sdil = (uint8_t*)malloc(NCELL);
    ok_alloc = odds && stat && flags && dist && prev && sdil;
    if (ok_alloc) memset(odds, ODD_UNKNOWN, NCELL);
  }
  ~Mapper() { free(odds); free(stat); free(flags); free(dist); free(prev); free(sdil); }
  bool run(float timeout);

  // ---- route planning in the background (ESP32: second core; simulation: answered at once)
  struct Req { float sx, sy, gx, gy; };
  Req req{};
  volatile bool plan_busy = false, plan_ready = false;
  bool res_ok = false;
  std::vector<int> res_route;
  void request_plan(float sx, float sy, float gx, float gy);
#ifndef VHW_SIM
  TaskHandle_t worker = nullptr;
  static void worker_main(void* arg);
  void start_worker();
  void stop_worker();
#endif

 private:
  Bot& bot;
  int8_t* odds;
  uint8_t *stat, *flags;
  float* dist;
  uint8_t* sdil;                                          // static walls, pre-inflated per radius
  std::vector<int> dyn;                                   // occupied cells the robot has seen
  int16_t* prev;
  bool ok_alloc;
  float raw[6] = {RANGE, RANGE, RANGE, RANGE, RANGE, RANGE};   // f, fl, fr, l, r, b (clipped)
  bool dead[6] = {false, false, false, false, false, false};  // sonar with a wiring fault (hw::sonar::alive)
  float last_raw[6] = {NAN, NAN, NAN, NAN, NAN, NAN};
  float held_d[4] = {-1, -1, -1, -1}, held_t[4] = {0, 0, 0, 0};
  int turn_guards = 0;
 public:
  uint64_t plan_us_sum = 0;                               // route planner CPU time (see logs)
  uint32_t plan_us_max = 0, plan_n = 0;
 private:
  // outer-wall position fixes
  float fix_last[4] = {-2, -2, -2, -2};
  int wall_fixes = 0;
  float fix_sum = 0;
  // stuck detection (wheels slipping against something the sensors cannot see)
  struct Snap { float t, dist, x, y, r[6]; };              // r: 4 sonars + 2 ToFs (m, < 0 = none)
  Snap snaps[5];
  int nsnap = 0;
  int stucks = 0;

  float sonar_hold(int k);
  void read();
  void map_fresh(float x, float y, float yaw);
  void mark_static(float x0, float y0);
  bool plan_once(float sx, float sy, float gx, float gy, float inflation, std::vector<int>& route);
  bool plan(float sx, float sy, float gx, float gy, std::vector<int>& route);
  void swept_margins(float& lm, float& rm, float& f);
  float centring_assist();
  bool turn_space_ok();
  void make_turn_space();
  void wall_fix();
  bool stuck_check();
};

// HC-SR04 blind zone: no echo right after a close reading means "very close", not "free"
float Mapper::sonar_hold(int k) {
  if (!hw::sonar::alive(SONAR_ID[k])) {                // wiring fault: report once, then treat as 'no reading'
    static bool told[4] = {false, false, false, false};
    if (!told[k]) { told[k] = true; logf("S1: SENSOR FAULT - %s sonar gives no pulses (check its wires); not used for the map", SONAR_NAME[k]); }
    return -2;
  }
  float d = sonar(k), now = bot.time();
  if (d >= 0) { held_d[k] = d; held_t[k] = now; return d; }
  if (held_d[k] >= 0 && held_d[k] < 0.06f && now - held_t[k] < 0.5f) return 0.02f;
  return -1;
}

void Mapper::read() {
  float v[6] = {sonar_hold(F), tof_m(0), tof_m(1), sonar_hold(L), sonar_hold(R), sonar_hold(B)};
  for (int i = 0; i < 6; i++) {
    dead[i] = v[i] <= -2;                                // dead sonar: margins fall back on the ToFs, no map trace
    raw[i] = v[i] < 0 ? RANGE : std::min(RANGE, v[i]);
  }
}

void Mapper::swept_margins(float& lm, float& rm, float& f) {
  lm = std::min(raw[3] + 0.049f - WHEEL_OUT, TOF_Y + K40 * raw[1] - WHEEL_OUT);
  rm = std::min(raw[4] + 0.049f - WHEEL_OUT, TOF_Y + K40 * raw[2] - WHEEL_OUT);
  f = raw[0];
}

float Mapper::centring_assist() {
  float lm, rm, f, w = 0;
  swept_margins(lm, rm, f);
  if (lm < ASSIST_MARGIN) w -= ASSIST_GAIN * (ASSIST_MARGIN - lm);   // push right
  if (rm < ASSIST_MARGIN) w += ASSIST_GAIN * (ASSIST_MARGIN - rm);   // push left
  return constrain(w, -ASSIST_MAX_W, ASSIST_MAX_W);
}

bool Mapper::turn_space_ok() {
  return raw[0] > 0.025f && raw[5] > 0.025f && raw[3] > TURN_CLEAR_SIDE && raw[4] > TURN_CLEAR_SIDE &&
         raw[1] > TURN_CLEAR_DIAG && raw[2] > TURN_CLEAR_DIAG;
}

void Mapper::make_turn_space() {
  float f = raw[0], fl = raw[1], fr = raw[2], l = raw[3], r = raw[4], b = raw[5];
  bot.stop(0.05f);
  if (b > 0.08f) bot.drive(-0.04f, 0.08f);
  else if (f > 0.08f && fl > TURN_CLEAR_DIAG && fr > TURN_CLEAR_DIAG) bot.drive(0.03f, 0.06f);
  else if (l < r) bot.turn_by(-10 * DEG_TO_RAD);
  else bot.turn_by(10 * DEG_TO_RAD);
  turn_guards++;
}

// each fresh reading used once; wide sonar cones count less and only out to 42 cm
void Mapper::map_fresh(float x, float y, float yaw) {
  int pc, pr;
  if (!map_cell(x, y, pc, pr)) return;
  float co = cosf(yaw), si = sinf(yaw);
  for (int k = 0; k < 6; k++) {
    float d = raw[k];
    if (dead[k]) continue;                               // a dead sonar would 'see' free space
    if (d == last_raw[k]) continue;                      // same reading as last tick
    bool is_sonar = k == 0 || k == 3 || k == 4 || k == 5;
    float reach = is_sonar ? MAP_SONAR_RANGE : MAP_TOF_RANGE;
    int hit_w = is_sonar ? SONAR_HIT : TOF_HIT;
    float ox = x + co * GEOM[k][0] - si * GEOM[k][1], oy = y + si * GEOM[k][0] + co * GEOM[k][1];
    int oc, orow, ec, er;
    if (!map_cell(ox, oy, oc, orow)) continue;
    bool echo = d < reach;
    float mark_lim = k == 0 ? MAP_FRONT_SONAR_MARK : (is_sonar ? MAP_SIDE_SONAR_MARK : MAP_TOF_MARK);
    bool hit = echo && d < mark_lim;
    float dd = hit ? d : (echo ? std::max(0.0f, d - SONAR_FREE_GAP) : reach);
    float a = yaw + GEOM[k][2];
    if (!map_cell(ox + dd * cosf(a), oy + dd * sinf(a), ec, er)) continue;
    // Bresenham trace (s1_map_trace): free cells along the ray, the end cell too when no hit
    int cx = oc, cy = orow, dx = abs(ec - cx), dy = abs(er - cy);
    int sx = cx < ec ? 1 : -1, sy = cy < er ? 1 : -1, err = dx - dy;
    for (;;) {
      bool at_end = cx == ec && cy == er;
      if (!(hit && at_end)) {
        int8_t& o = odds[idx(cx, cy)];
        int cur = o == ODD_UNKNOWN ? 0 : o;
        o = int8_t(std::max(ODD_MIN, cur - FREE));
      }
      if (at_end) break;
      int e2 = 2 * err;
      if (e2 > -dy) { err -= dy; cx += sx; }
      if (e2 < dx) { err += dx; cy += sy; }
    }
    if (hit && dd > 0.025f) {
      int8_t& o = odds[idx(ec, er)];
      int cur = o == ODD_UNKNOWN ? 0 : o;
      o = int8_t(std::min(ODD_MAX, cur + hit_w));
    }
  }
  int8_t& o = odds[idx(pc, pr)];
  int cur = o == ODD_UNKNOWN ? 0 : o;
  o = int8_t(std::min(-30, cur));
  memcpy(last_raw, raw, sizeof raw);
}

// outer walls from the rulebook (2.44 x 1.22 m, exit opening at x 0.101-0.339). Their inflation
// for every radius the planner uses is computed ONCE here (it never changes); only the cells the
// robot has seen are inflated per plan.
enum : uint8_t { SB0 = 1, SB1 = 2, SNB = 4, SNR0 = 8, SNR1 = 16 };   // static inflation bits
static float static_radius(int bit) {
  switch (bit) {
    case SB0: return MF_INFLATION_STEPS[0] / MAP_RES;
    case SB1: return MF_INFLATION_STEPS[MF_N_INFLATION - 1] / MAP_RES;
    case SNB: return MF_COMFORT / MAP_RES;
    case SNR0: return (MF_INFLATION_STEPS[0] + 0.03f) / MAP_RES;
    default: return (MF_INFLATION_STEPS[MF_N_INFLATION - 1] + 0.03f) / MAP_RES;
  }
}
// Practice field: save the obstacle map (cells scored as occupied, cm from the start: sideways, ahead), the pose and
// the path so far to flash; slot 0 = first 'no route', slot 1 = end of the run. Printed on the next USB boot.
static void tf_snapshot(const int8_t* odds, int slot, float x, float y, float th) {
#ifndef VHW_SIM
  std::vector<int16_t> v = {int16_t(lroundf(x * 100)), int16_t(lroundf(y * 100)), int16_t(lroundf(th * RAD_TO_DEG))};
  for (int i = 0; i < NCELL && v.size() < 1400; i++)
    if (odds[i] != ODD_UNKNOWN && odds[i] >= ODD_OCC) {
      float cx, cy;
      map_xy(i / GH, i % GH, cx, cy);
      v.push_back(int16_t(lroundf(cx * 100)));
      v.push_back(int16_t(lroundf(cy * 100)));
    }
  Preferences p;
  p.begin("s1test", false);
  char k[8];
  snprintf(k, sizeof k, "map%d", slot);
  p.putBytes(k, v.data(), v.size() * sizeof(int16_t));
  snprintf(k, sizeof k, "path%d", slot);
  p.putBytes(k, tf_path.data(), tf_path.size() * sizeof(int16_t));
  p.end();
#else
  (void)odds; (void)slot; (void)x; (void)y; (void)th;
#endif
}

void Mapper::mark_static(float x0, float y0) {
  for (int c = 0; c < GW; c++)
    for (int r = 0; r < GH; r++) {
      float x, y;
      map_xy(c, r, x, y);
      if (tf_on) {
        // practice field: the real walls come from the sensors, but the open rear and far edges are fenced
        // virtually (2026-12-09: with nothing behind the start the planner routed round the back and the robot
        // wandered behind its start). Start faces +y: x = sideways, y = ahead.
        stat[idx(c, r)] = y < -0.15f || y > tf_gy + 0.20f || fabsf(x) > 0.72f;
        continue;
      }
      float ax = x + x0, ay = y + y0;
      bool outside = ax < 0.006f || ax > 2.434f || ay < 0.006f || ay > 1.4f;
      bool top = 1.208f < ay && ay < 1.25f && !(0.101f < ax && ax < 0.339f);
      stat[idx(c, r)] = outside || top;
    }
  memset(sdil, 0, NCELL);
  int rc = int(ceilf(static_radius(SNB)));
  for (int c = 0; c < GW; c++)
    for (int r = 0; r < GH; r++) {
      if (!stat[idx(c, r)]) continue;
      sdil[idx(c, r)] = 0x1F;
      bool edge = false;                                   // only boundary cells spread outwards
      for (int dx = -1; dx <= 1 && !edge; dx++)
        for (int dy = -1; dy <= 1; dy++) {
          int x = c + dx, y = r + dy;
          if (x >= 0 && x < GW && y >= 0 && y < GH && !stat[idx(x, y)]) { edge = true; break; }
        }
      if (!edge) continue;
      for (int dx = -rc; dx <= rc; dx++)
        for (int dy = -rc; dy <= rc; dy++) {
          int x = c + dx, y = r + dy;
          if (x < 0 || x >= GW || y < 0 || y >= GH) continue;
          float d2 = float(dx * dx + dy * dy);
          uint8_t bits = 0;
          for (uint8_t bit : {SB0, SB1, SNB, SNR0, SNR1})
            if (d2 <= static_radius(bit) * static_radius(bit)) bits |= bit;
          sdil[idx(x, y)] |= bits;
        }
    }
}

enum : uint8_t { OCC = 1, BLK = 2, NEARB = 4, NEARER = 8, KNOWN = 16, BLK0 = 32 };   // BLK0: blocked before freeing the start

bool Mapper::plan_once(float sx, float sy, float gx, float gy, float inflation, std::vector<int>& route) {
  int s0, s1, g0, g1;
  if (!map_cell(sx, sy, s0, s1) || !map_cell(gx, gy, g0, g1)) return false;
  bool first = inflation >= MF_INFLATION_STEPS[0] - 1e-6f;
  uint8_t sb = first ? SB0 : SB1, snr = first ? SNR0 : SNR1;
  dyn.clear();
  for (int i = 0; i < NCELL; i++) {
    int8_t o = odds[i];
    uint8_t sd = sdil[i], f = 0;
    if (stat[i]) f |= OCC;
    else if (o != ODD_UNKNOWN && o >= ODD_OCC) { f |= OCC; dyn.push_back(i); }
    if (o != ODD_UNKNOWN) f |= KNOWN;
    if (sd & sb) f |= BLK;
    if (sd & SNB) f |= NEARB;
    if (sd & snr) f |= NEARER;
    flags[i] = f;
  }
  // inflate the cells the robot has seen (a few hundred at most)
  const float rb = inflation / MAP_RES, rn = MF_COMFORT / MAP_RES, rr2 = (inflation + 0.03f) / MAP_RES;
  const int rc = int(ceilf(rn));
  for (int i : dyn) {
    int c = i / GH, r = i % GH;
    flags[i] |= BLK | NEARB | NEARER;
    for (int dx = -rc; dx <= rc; dx++)
      for (int dy = -rc; dy <= rc; dy++) {
        int x = c + dx, y = r + dy;
        if (x < 0 || x >= GW || y < 0 || y >= GH) continue;
        float d2 = float(dx * dx + dy * dy);
        if (d2 > rn * rn) continue;
        uint8_t& f = flags[idx(x, y)];
        f |= NEARB;
        if (d2 <= rr2 * rr2) f |= NEARER;
        if (d2 <= rb * rb) f |= BLK;
      }
  }
  // costs are taken from the inflation BEFORE freeing the start area (as in the Python)
  for (int i = 0; i < NCELL; i++)
    if (flags[i] & BLK) flags[i] |= BLK0;
  // let the robot leave a spot the inflation swallowed (it is already there)
  int rr = int(0.09f / MAP_RES);
  for (int c = std::max(0, s0 - rr); c <= std::min(GW - 1, s0 + rr); c++)
    for (int r = std::max(0, s1 - rr); r <= std::min(GH - 1, s1 + rr); r++)
      if (!(flags[idx(c, r)] & OCC)) flags[idx(c, r)] &= ~BLK;
  flags[idx(g0, g1)] &= ~BLK;
  if (tf_on) {                                        // practice: the paper area is known free - a wall's keep-out
    const int gr = int(0.10f / MAP_RES);               // zone must not swallow the goal (2026-12-10: wall right
    for (int dc = -gr; dc <= gr; dc++)                 // behind the paper -> endless 'no route' back-offs)
      for (int dr = -gr; dr <= gr; dr++) {
        int c = g0 + dc, r = g1 + dr;
        if (c < 0 || c >= GW || r < 0 || r >= GH || dc * dc + dr * dr > gr * gr) continue;
        if (!(flags[idx(c, r)] & OCC)) flags[idx(c, r)] &= ~BLK;
      }
  }
  auto bl = [&](int c, int r) { return (flags[idx(c, r)] & BLK) != 0; };
  auto cost = [&](int i) {
    uint8_t f = flags[i];
    bool blk0 = f & BLK0;
    return 1.0f + MF_UNKNOWN_COST * !(f & KNOWN) + 0.8f * ((f & NEARB) && !blk0) + 1.6f * ((f & NEARER) && !blk0);
  };

  for (int i = 0; i < NCELL; i++) { dist[i] = 1e18f; prev[i] = -1; }
  using Q = std::tuple<float, float, int, int>;             // (f, d, c, r) like Python's heap tuples
  std::priority_queue<Q, std::vector<Q>, std::greater<Q>> heap;
  dist[idx(s0, s1)] = 0;
  heap.emplace(0.0f, 0.0f, s0, s1);
  static const int MV[8][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}, {1, 1}, {1, -1}, {-1, 1}, {-1, -1}};
  bool reached = false;
  while (!heap.empty()) {
    auto [f, d, uc, ur] = heap.top();
    (void)f;
    heap.pop();
    if (uc == g0 && ur == g1) { reached = true; break; }
    if (d > dist[idx(uc, ur)] + 1e-6f) continue;
    for (auto& m : MV) {
      int vc = uc + m[0], vr = ur + m[1];
      if (vc < 0 || vc >= GW || vr < 0 || vr >= GH || bl(vc, vr)) continue;
      bool diag = m[0] && m[1];
      if (diag && (bl(uc + m[0], ur) || bl(uc, ur + m[1]))) continue;
      float nd = d + (diag ? 1.4142f : 1.0f) * cost(idx(vc, vr));
      if (nd < dist[idx(vc, vr)]) {
        dist[idx(vc, vr)] = nd;
        prev[idx(vc, vr)] = int16_t(idx(uc, ur));
        heap.emplace(nd + hypotf(float(g0 - vc), float(g1 - vr)), nd, vc, vr);
      }
    }
  }
  if (!reached && dist[idx(g0, g1)] >= 1e17f) return false;
  route.clear();
  int s = idx(s0, s1);
  for (int i = idx(g0, g1); i != s; i = prev[i]) route.push_back(i);
  route.push_back(s);
  std::reverse(route.begin(), route.end());
  return true;
}

// normal inflation first; with no route accept tighter squeezes down to the bare body radius
bool Mapper::plan(float sx, float sy, float gx, float gy, std::vector<int>& route) {
  uint32_t t0 = cpu_us();
  struct Timer { Mapper* m; uint32_t t0; ~Timer() {
    uint32_t dt = cpu_us() - t0; m->plan_us_sum += dt; m->plan_n++; if (dt > m->plan_us_max) m->plan_us_max = dt; } } timer{this, t0};
  for (int k = 0; k < MF_N_INFLATION; k++) {
    if (plan_once(sx, sy, gx, gy, MF_INFLATION_STEPS[k], route)) {
      if (k) logf("S1: route only with %.1f cm inflation (tight squeeze)", MF_INFLATION_STEPS[k] * 100);
      return true;
    }
  }
  return false;
}

#ifdef VHW_SIM
// simulation only: the robot's own map + route, same file as section1.py writes, for tools/plot_run.py
#include <stdio.h>
static void dump_map(const int8_t* odds, const std::vector<int>& route, float x0, float y0, float t,
                     const std::vector<std::pair<float, float>>& path) {
  char fn[300];
  const char* dir = getenv("PERABOT_RUN_DIR");                // parallel test runs: own folder
  if (getenv("S1_SNAP")) snprintf(fn, sizeof fn, "s1snap_%02d.json", int(t));
  else if (dir) snprintf(fn, sizeof fn, "%s/s1_map.json", dir);
  else snprintf(fn, sizeof fn, "../perabot_main/s1_map.json");
  FILE* f = fopen(fn, "w");
  if (!f) return;
  fprintf(f, "{\"t\": %.2f, \"res\": %.3f, \"occupied\": [", t, MAP_RES);
  bool first = true;
  for (int i = 0; i < NCELL; i++)
    if (odds[i] != ODD_UNKNOWN && odds[i] >= ODD_OCC) {
      float x, y;
      map_xy(i / GH, i % GH, x, y);
      fprintf(f, "%s[%.3f, %.3f]", first ? "" : ", ", x + x0, y + y0);
      first = false;
    }
  fprintf(f, "], \"route\": [");
  for (size_t k = 0; k < route.size(); k++) {
    float x, y;
    map_xy(route[k] / GH, route[k] % GH, x, y);
    fprintf(f, "%s[%.3f, %.3f]", k ? ", " : "", x + x0, y + y0);
  }
  fprintf(f, "], \"est_path\": [");
  for (size_t k = 0; k < path.size(); k++) fprintf(f, "%s[%.3f, %.3f]", k ? ", " : "", path[k].first, path[k].second);
  fprintf(f, "]}");
  fclose(f);
}
#endif

// Outer walls are known (rulebook), and the sonars see them all the time: when one points
// square (within 12 deg) at a wall and reads what that wall predicts (within 4 cm), pull the
// position along the wall normal towards the measurement. A cube in front of a wall reads
// short and is ignored. HC-SR04 = nearest point in its +/-15 deg cone = perpendicular distance.
constexpr float FIX_MAX_ANGLE = 12 * DEG_TO_RAD, FIX_GATE = 0.04f, FIX_GAIN = 0.25f, FIX_RANGE = 0.40f;
static const float SONAR_POS[4][2] = {{0.068f, 0.0f}, {0.0525f, 0.049f}, {-0.071f, 0.0f}, {0.0525f, -0.049f}};
struct OuterWall { bool is_x; float value, normal; int sign; };   // sign: +1 wall lies towards +axis
static const OuterWall OUTER[4] = {{true, 2.434f, 0.0f, 1}, {true, 0.006f, PI, -1},
                                   {false, 0.006f, -PI / 2, -1}, {false, 1.214f, PI / 2, 1}};

void Mapper::wall_fix() {
  if (tf_on) return;                                    // no known outer walls
  float co = cosf(bot.th), si = sinf(bot.th);
  for (int k = 0; k < 4; k++) {
    float d = sonar(k);
    if (d < 0 || d > FIX_RANGE || d == fix_last[k]) continue;          // fresh echoes only
    fix_last[k] = d;
    float sx = bot.x + co * SONAR_POS[k][0] - si * SONAR_POS[k][1];
    float sy = bot.y + si * SONAR_POS[k][0] + co * SONAR_POS[k][1];
    float a = bot.th + SONAR_REL[k];
    for (const OuterWall& w : OUTER) {
      float phi = wrap(a - w.normal);
      if (fabsf(phi) > FIX_MAX_ANGLE) continue;
      float perp = w.sign * (w.value - (w.is_x ? sx : sy));
      if (perp <= 0) continue;
      float along = (w.is_x ? sy : sx) + perp * tanf(phi);             // where the ray meets the wall
      if (w.is_x && (along < 0.03f || along > 1.19f)) continue;
      if (!w.is_x && (along < 0.03f || along > 2.41f || (w.value > 1 && along > 0.06f && along < 0.38f))) continue;
      float resid = d - perp;
      if (fabsf(resid) > FIX_GATE) continue;
      float corr = -w.sign * resid * FIX_GAIN;
      if (w.is_x) bot.x += corr; else bot.y += corr;
      wall_fixes++;
      fix_sum += fabsf(corr);
    }
  }
}

// Odometry says it moved but the sonar along the travel axis did not change: the wheels are
// slipping against something in a sensor blind spot. Undo that motion, back off, turn away.
bool Mapper::stuck_check() {
  float now = bot.time();
  if (nsnap && now - snaps[nsnap - 1].t < 0.25f) return false;
  Snap s{now, bot.dist_total, bot.x, bot.y, {sonar(F), sonar(L), sonar(B), sonar(R), tof_m(0), tof_m(1)}};
  if (nsnap == 5) { memmove(snaps, snaps + 1, 4 * sizeof(Snap)); nsnap = 4; }
  snaps[nsnap++] = s;
  if (nsnap < 5 || fabsf(bot.v_cmd) < 0.04f) return false;
  const Snap& o = snaps[0];
  if (s.dist - o.dist < 0.08f) return false;
  // pinned = EVERY sensor with an echo unchanged (passing a cube keeps one cone's nearest
  // point the same, but never all of them)
  int same = 0;
  for (int i = 0; i < 6; i++) {
    bool valid = o.r[i] >= 0 && s.r[i] >= 0;
    if (!valid) continue;
    if (fabsf(s.r[i] - o.r[i]) >= 0.01f) return false;
    same++;
  }
  if (same < 2) return false;
  // side readings alone stay constant when driving parallel to walls: the sonar along the travel
  // (front or rear) must have an echo that did not change either
  bool axial = (o.r[0] >= 0 && s.r[0] >= 0) || (o.r[2] >= 0 && s.r[2] >= 0);
  if (!axial) return false;
  stucks++;
  logf("S1: STUCK - odometry moved %.2f m in %.1f s but all %d sensors with an echo stayed the same; undoing it and backing off",
       s.dist - o.dist, s.t - o.t, same);
  bot.x = o.x;
  bot.y = o.y;
  float v = bot.v_cmd;
  bot.stop(0.05f);
  bot.drive(v > 0 ? -0.06f : 0.06f, 0.10f);
  bot.turn_by((raw[3] < raw[4] ? -25 : 25) * DEG_TO_RAD);
  nsnap = 0;
  return true;
}

// On the ESP32 the A* planner (milliseconds to tens of ms) runs on core 0 while the control loop
// keeps its 16 ms ticks on core 1. The map is only read there; int8 cell writes from the control
// loop meanwhile are harmless (the next plan sees them). In the PC build the plan is computed at
// once, which is what the tests check.
void Mapper::request_plan(float sx, float sy, float gx, float gy) {
  req = {sx, sy, gx, gy};
#ifdef VHW_SIM
  res_ok = plan(sx, sy, gx, gy, res_route);
  plan_ready = true;
#else
  plan_busy = true;
  xTaskNotifyGive(worker);
#endif
}

#ifndef VHW_SIM
void Mapper::worker_main(void* arg) {
  Mapper* m = static_cast<Mapper*>(arg);
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    Req r = m->req;
    m->res_ok = m->plan(r.sx, r.sy, r.gx, r.gy, m->res_route);
    __sync_synchronize();                                 // route written before the flags flip
    m->plan_ready = true;
    m->plan_busy = false;
  }
}
void Mapper::start_worker() {
  xTaskCreatePinnedToCore(worker_main, "s1_plan", 8192, this, 1, &worker, 0);
}
void Mapper::stop_worker() {
  while (plan_busy) delay(1);
  if (worker) vTaskDelete(worker);
  worker = nullptr;
}
#endif

bool Mapper::run(float timeout) {
  if (!ok_alloc) {
    logf("S1: not enough RAM for the map");
    return false;
  }
  float x0 = bot.x, y0 = bot.y;
  float gx = MF_GOAL_X - x0, gy = MF_GOAL_Y - y0;
  if (tf_on) gx = tf_gx, gy = tf_gy;
  bool tf_hit = false;
  mark_static(x0, y0);
#ifndef VHW_SIM
  if (mem_on && !tf_on) {
    LittleFS.begin(true);
    File f = LittleFS.open("/s1map.bin", FILE_READ);
    float o[2];
    if (f && f.read((uint8_t*)o, sizeof o) == sizeof o) {
      int known = 0;
      for (int i = 0; i < NCELL; i++) {
        int v = f.read();
        if (v < 0) break;
        int8_t od = int8_t(uint8_t(v));
        if (od == ODD_UNKNOWN) continue;
        float cx, cy;
        map_xy(i / GH, i % GH, cx, cy);
        int c, r;
        if (!map_cell(cx + o[0] - x0, cy + o[1] - y0, c, r)) continue;
        odds[idx(c, r)] = od;
        known++;
      }
      logf("S1: MEMORY map loaded: %d known cells (start moved %+.1f,%+.1f cm since it was saved)", known,
           (x0 - o[0]) * 100, (y0 - o[1]) * 100);
    } else {
      logf("S1: MEMORY run asked but no saved Section 1 map - mapping from scratch");
    }
    if (f) f.close();
  }
  start_worker();
#endif
  std::vector<int> route;
  bool have_route = false;
  float last_plan = -10.0f, last_best_t = bot.time(), best = 1e9f;
  int safety_stops = 0, replans = 0;
  float t_end = bot.time() + timeout;
  while (bot.time() < t_end) {
    float now = bot.time();
    read();
    wall_fix();
    if (stuck_check()) {
      have_route = false;
      last_plan = -10.0f;
      continue;
    }
    float x = bot.x - x0, y = bot.y - y0;
    map_fresh(x, y, bot.th);
#ifdef VHW_SIM
    static float next_dump = 0;
    static std::vector<std::pair<float, float>> est_path;
    if (now >= next_dump) {
      next_dump = now + 1.0f;
      est_path.push_back({bot.x, bot.y});
      dump_map(odds, route, x0, y0, now, est_path);
    }
#endif
    float dgoal = hypotf(gx - x, gy - y);
    if (dgoal < 0.04f) break;
    if (tf_on || snap_on) {
      static float next_pt = 0;
      if (now >= next_pt && tf_path.size() < 400) {
        next_pt = now + 0.5f;
        tf_path.push_back(int16_t(lroundf(x * 100)));
        tf_path.push_back(int16_t(lroundf(y * 100)));
      }
    }
    if (tf_on && tf_done && tf_done()) { tf_hit = true; logf("S1: practice goal seen at est. (%.2f,%.2f)", x, y); break; }
    if (dgoal < best - 0.04f) best = dgoal, last_best_t = now;
    if (now - last_best_t > MF_STALL) {
      logf("S1: no progress for %.0f s - backing off and re-planning", MF_STALL);
      bot.drive(-0.06f, 0.10f);
      bot.turn_by(45 * DEG_TO_RAD);
      last_best_t = now;
      have_route = false;
      continue;
    }
    float lm, rm, f;
    swept_margins(lm, rm, f);
    if (f < MF_STOP_FRONT || lm < MF_STOP_SIDE || rm < MF_STOP_SIDE) {
      safety_stops++;
      if (tf_on) logf("S1: safety stop #%d at (%.2f,%.2f) h%+.0f: front %.3f left %.3f right %.3f | son F%.2f L%.2f R%.2f ToF %.2f %.2f",
                      safety_stops, x, y, bot.th * RAD_TO_DEG, f, lm, rm, sonar(F), sonar(L), sonar(R), tof_m(0), tof_m(1));
      bot.stop(0.05f);
      bot.drive(-0.05f, 0.10f);
      if (lm < rm) bot.turn_by(-20 * DEG_TO_RAD);
      else if (rm < lm) bot.turn_by(20 * DEG_TO_RAD);
      have_route = false;
      last_plan = -10.0f;
      continue;
    }
    if (!plan_busy && !plan_ready && (!have_route || now - last_plan > MF_REPLAN)) {
      request_plan(x, y, gx, gy);
      last_plan = now;
      replans++;
    }
    if (plan_ready) {
      __sync_synchronize();
      plan_ready = false;
      if (res_ok) {
        route.swap(res_route);
        have_route = true;
      } else {
        have_route = false;
        logf("S1: no route even at body radius - forgetting weak single echoes");
        if (tf_on || snap_on) {
          int occ = 0;
          for (int i = 0; i < NCELL; i++) occ += odds[i] != ODD_UNKNOWN && odds[i] >= ODD_OCC;
          logf("S1:   at (%.2f,%.2f) h%+.0f, %d occupied map cells", x, y, bot.th * RAD_TO_DEG, occ);
          static bool snapped = false;
          if (!snapped) { snapped = true; tf_snapshot(odds, 0, x, y, bot.th); logf("S1:   map snapshot 0 saved"); }
        }
        for (int i = 0; i < NCELL; i++)
          if (odds[i] != ODD_UNKNOWN && odds[i] > 0 && odds[i] < 40) odds[i] = 0;
        bot.drive(-0.05f, 0.10f);
        continue;
      }
    }
    if (!have_route) {                                    // first plan still being computed
      bot.set_vw(0.0f, 0.0f);
      bot.tick();
      continue;
    }
    int hc, hr;
    map_cell(x, y, hc, hr);
    int n = std::min<int>(route.size(), 20), k = 0;
    float bestd = 1e9f;
    for (int i = 0; i < n; i++) {
      float d = hypotf(float(route[i] / GH - hc), float(route[i] % GH - hr));
      if (d < bestd) bestd = d, k = i;
    }
    route.erase(route.begin(), route.begin() + k);
    float tx = gx, ty = gy;
    if (!route.empty()) {
      int look = std::min<int>(route.size() - 1, int(MF_LOOKAHEAD / MAP_RES));
      map_xy(route[look] / GH, route[look] % GH, tx, ty);
    }
    float err = wrap(atan2f(ty - y, tx - x) - bot.th);
    if (fabsf(err) > 55 * DEG_TO_RAD) {
      if (!turn_space_ok()) {
        make_turn_space();
        have_route = false;
        last_plan = -10.0f;
        continue;
      }
      bot.set_vw(0.0f, copysignf(MF_TURN_W, err));
    } else {
      float tight = std::min(std::min(lm, rm), f - 0.04f);
      float speed = tight > 0.06f ? MF_SPEED : MF_SPEED_TIGHT;
      bot.set_vw(speed * std::max(0.35f, cosf(err)), 3.0f * err + centring_assist());
    }
    bot.tick();
  }
  bot.stop(0.1f);
#ifndef VHW_SIM
  stop_worker();
#endif
  bool ok = tf_hit || hypotf(gx - (bot.x - x0), gy - (bot.y - y0)) < 0.06f;
  if (snap_on && !tf_on) tf_snapshot(odds, 1, bot.x, bot.y, bot.th);
#ifndef VHW_SIM
  if (ok && !tf_on) {                                 // keep this run's map for a later memory run (robot is stopped)
    LittleFS.begin(true);
    File f = LittleFS.open("/s1map.bin", FILE_WRITE);
    if (f) {
      float o[2] = {x0, y0};
      f.write((const uint8_t*)o, sizeof o);
      f.write((const uint8_t*)odds, NCELL);
      f.close();
      logf("S1: map saved for a memory run");
    }
  }
#endif
  if (tf_on) {
    tf_snapshot(odds, 1, bot.x - x0, bot.y - y0, bot.th);
    logf("S1: practice field %s at est. (%.2f,%.2f) from the start; travelled %.2f m, %d plans, %d safety stops, "
         "%d turn guards, %d stuck recoveries", ok ? "REACHED the goal" : "did NOT reach the goal", bot.x - x0,
         bot.y - y0, bot.dist_total, replans, safety_stops, turn_guards, stucks);
    return ok;
  }
  // re-measure x on the arena's left wall before the narrow chamber
  bot.turn_to(PI / 2);
  bot.wait(0.15f);
  float dl = sonar(L);
  if (ok && dl >= 0 && dl < 0.45f) {
    float x_meas = 0.006f + dl + 0.049f;
    if (fabsf(x_meas - bot.x) < 0.10f) {
      logf("S1: left-wall fix x %.3f -> %.3f", bot.x, x_meas);
      bot.x = x_meas;
    }
  }
  logf("S1: map-first %s the exit at est. (%.2f,%.2f); travelled %.2f m, %d plans, %d safety stops, %d turn guards",
       ok ? "reached" : "did NOT reach", bot.x, bot.y, bot.dist_total, replans, safety_stops, turn_guards);
  logf("S1: route planner CPU time: %u plans, average %.1f ms, longest %.1f ms (control tick is 16 ms)", plan_n,
       plan_n ? plan_us_sum / 1000.0 / plan_n : 0.0, plan_us_max / 1000.0);
  logf("S1: %d outer-wall position fixes (%.2f m of correction in total), %d stuck recoveries", wall_fixes, fix_sum, stucks);
  return ok;
}

// Planner timing on the real chip: START -> exit on (a) the empty map Section 1 starts with and
// (b) the official layout fully mapped (10 cm cubes from protos/Obstacles.proto). Flash with
// "pio run -e bench -t upload" and watch the serial monitor.
void planner_benchmark(Bot& bot) {
  static const float CUBES[][2] = {{0.978f, 0.063f}, {0.309f, 0.355f}, {0.059f, 0.065f}, {0.419f, 0.315f}, {0.369f, 0.465f}, {0.479f, 0.425f}, {0.589f, 0.425f}, {0.679f, 0.505f}, {0.779f, 0.525f}, {1.406f, 0.293f}, {1.506f, 0.233f}, {1.606f, 0.273f}, {1.706f, 0.213f}, {1.806f, 0.163f}, {1.769f, 0.060f}, {0.513f, 0.317f}, {0.478f, 0.805f}, {0.997f, 0.783f}, {1.111f, 0.231f}, {1.011f, 0.171f}, {1.211f, 0.281f}, {1.311f, 0.331f}, {2.118f, 0.460f}, {2.078f, 0.560f}, {1.854f, 0.895f}, {1.298f, 0.715f}, {1.398f, 0.735f}, {1.508f, 0.685f}, {1.608f, 0.745f}, {1.708f, 0.715f}, {1.708f, 0.815f}, {1.808f, 0.795f}, {0.580f, 0.908f}, {0.830f, 1.168f}, {0.930f, 1.128f}, {1.030f, 1.108f}, {1.130f, 1.168f}, {1.230f, 1.168f}, {0.471f, 0.902f}, {0.366f, 0.871f}, {0.056f, 1.161f}, {2.138f, 0.659f}, {2.178f, 0.759f}};
  Mapper m(bot);
  if (!m.ok_alloc) { logf("BENCH: not enough RAM"); return; }
  const float x0 = 2.315f, y0 = 0.125f;                   // START pose = map origin
  m.mark_static(x0, y0);
  std::vector<int> route;
  for (int scenario = 0; scenario < 2; scenario++) {
    if (scenario == 1)
      for (int c = 0; c < GW; c++)
        for (int r = 0; r < GH; r++) {
          float x, y;
          map_xy(c, r, x, y);
          float ax = x + x0, ay = y + y0;
          int8_t o = -30;                                  // seen free
          for (auto& q : CUBES)
            if (fabsf(ax - q[0]) <= 0.05f && fabsf(ay - q[1]) <= 0.05f) o = 40;
          if (!m.stat[idx(c, r)]) m.odds[idx(c, r)] = o;
        }
    m.plan_us_sum = 0; m.plan_us_max = 0; m.plan_n = 0;
    bool ok = false;
    for (int k = 0; k < 20; k++) ok = m.plan(0, 0, MF_GOAL_X - x0, MF_GOAL_Y - y0, route);
    logf("BENCH: %s map: route %s (%d cells), average %.1f ms, longest %.1f ms per plan, free heap %u B",
         scenario ? "official layout fully mapped" : "empty (start of Section 1)", ok ? "found" : "NOT found",
         int(route.size()), m.plan_us_sum / 1000.0 / m.plan_n, m.plan_us_max / 1000.0, unsigned(free_heap()));
  }
}

bool run_test_field(Bot& bot, float ahead, std::function<bool()> done, float timeout) {
  tf_on = true;
  tf_path.clear();
  tf_gx = ahead * cosf(bot.th);
  tf_gy = ahead * sinf(bot.th);
  tf_done = done;
  Mapper m(bot);
  bool ok = m.run(timeout);
  tf_on = false;
  return ok;
}

bool run_mapfirst(Bot& bot, float timeout, bool memory) {
  mem_on = memory;
  Mapper m(bot);
  bool ok = m.run(timeout);
  mem_on = false;
  return ok;
}

}  // namespace section1
