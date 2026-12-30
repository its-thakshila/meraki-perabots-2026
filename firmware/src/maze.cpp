#include "maze.h"

#include <string.h>

#include <algorithm>
#include <cmath>
#include <map>

#ifndef VHW_SIM
#include <LittleFS.h>
#include <Preferences.h>
#endif
#include "hw.h"
#include "perception.h"

namespace maze {

using perception::Colour;
using board::logf;

constexpr float X0 = 0.095f, Y0 = 1.33f, PITCH = 0.25f;
const Cell ENTRY{0, 0}, EXIT = KNOWN_END_CELL;
constexpr int ENTRY_DIR = DIR_N, EXIT_DIR = DIR_N;
static const float HEAD[4] = {0.0f, PI / 2, PI, -PI / 2};
static const int DX[4] = {1, 0, -1, 0}, DY[4] = {0, 1, 0, -1};

constexpr float WALL_NEAR = 0.16f;       // sonar reading below this = wall of this cell
constexpr float SIDE_TARGET = 0.070f;    // side sonar reading when centred
constexpr float END_TARGET = 0.048f;     // front/rear sonar reading when centred against a wall
#ifndef MAZE_SPEED
#define MAZE_SPEED 0.18f        // 2026-12-11 real maze: 0.34 misread walls, 0.25 scraped walls; 0.18 clean in 5 runs
#define MAZE_REVERSE_SPEED 0.14f
#endif
constexpr float SPEED = MAZE_SPEED;                 // practice build m4test: slower (platformio.ini)
constexpr float REVERSE_SPEED = MAZE_REVERSE_SPEED;
#ifndef MAZE_KNOWN_SPEED
#define MAZE_KNOWN_SPEED 0.26f
#endif
constexpr float KNOWN_SPEED = MAZE_KNOWN_SPEED;       // through already-mapped cells (forward only)
constexpr float KNOWN_REVERSE_SPEED = 0.20f;          // backing out through already-mapped cells (dead ends: 3.9 s for 2 cells at 0.14)
constexpr float DECIDE_AT = 0.06f;       // decide the next move this far before the cell centre
constexpr float FAR_WALL_OFFSET = 0.292f;
constexpr int TOF_SIDE_WALL_MM = 190;
constexpr float RED_TILE_EDGE_Y = 1.214f;

enum { S_FRONT, S_LEFT, S_REAR, S_RIGHT };          // relative to the body: +0, +1, +2, +3 quarter turns
static const int SONAR_ID[4] = {hw::sonar::FRONT, hw::sonar::LEFT, hw::sonar::REAR, hw::sonar::RIGHT};

static void center(Cell c, float& x, float& y) {
  x = X0 + PITCH * (c.first + 0.5f);
  y = Y0 + PITCH * (c.second + 0.5f);
}
static bool has(float v) { return v >= 0; }                  // sonar: < 0 = no echo (Python None)

class Runner {
 public:
  // ---- map in flash for a second attempt (2026-12-11): walls, visited cells and tiles, written whenever the
  // robot is standing between moves (a flash write can stall the CPU for a moment - never while driving)
  void save_map() {
#ifndef VHW_SIM
    int8_t w[COLS * ROWS * 4];
    uint8_t v[COLS * ROWS], t[COLS * ROWS];
    for (int c = 0; c < COLS; c++)
      for (int r = 0; r < ROWS; r++) {
        for (int d = 0; d < 4; d++) w[(c * ROWS + r) * 4 + d] = policy.wall({c, r}, d);
        v[c * ROWS + r] = policy.visited.count({c, r}) ? 1 : 0;
        auto it = tiles.find({c, r});
        t[c * ROWS + r] = it == tiles.end() ? 0 : uint8_t(it->second);
      }
    // 2026-12-12: in the flash file system, not NVS - the NVS partition filled up mid-run (only 23 of 36 cells kept)
    LittleFS.begin(true);
    File f = LittleFS.open("/mazemap.bin", FILE_WRITE);
    bool ok = f && f.write((const uint8_t*)w, sizeof w) == sizeof w && f.write(v, sizeof v) == sizeof v &&
              f.write(t, sizeof t) == sizeof t;
    if (f) f.close();
    static bool warned = false;
    if (!ok && !warned) { warned = true; logf("S2: WARNING could not save the maze map"); }
#endif
  }
  int load_map() {
#ifndef VHW_SIM
    int8_t w[COLS * ROWS * 4];
    uint8_t v[COLS * ROWS], t[COLS * ROWS];
    LittleFS.begin(true);
    File f = LittleFS.open("/mazemap.bin", FILE_READ);
    bool ok = f && f.read((uint8_t*)w, sizeof w) == sizeof w && f.read(v, sizeof v) == sizeof v &&
              f.read(t, sizeof t) == sizeof t;
    if (f) f.close();
    if (!ok) return -1;
    int n = 0;
    for (int c = 0; c < COLS; c++)
      for (int r = 0; r < ROWS; r++) {
        for (int d = 0; d < 4; d++) policy.wall({c, r}, d) = w[(c * ROWS + r) * 4 + d];
        if (v[c * ROWS + r]) { policy.visited.insert({c, r}); n++; }
        if (t[c * ROWS + r]) tiles[{c, r}] = Colour(t[c * ROWS + r]);
      }
    return n;
#else
    return -1;
#endif
  }
  static void clear_map() {
#ifndef VHW_SIM
    LittleFS.begin(true);
    LittleFS.remove("/mazemap.bin");
    Preferences p;                               // the old NVS copy (2026-12-11 builds) - free its space
    p.begin("mazemap", false);
    p.clear();
    p.end();
#endif
  }

  explicit Runner(motion::Bot& b) : bot(b), policy(ENTRY, ENTRY_DIR) {
    policy.log = [](const std::string& m) { logf("S2: %s", m.c_str()); };
  }
  bool run(board::Clues& out, bool resume);

 private:
  struct Samples {
    std::vector<float> left, right;
    int front_wall = 0, far_wall = 0;
    std::vector<Colour> colour;
  };
  motion::Bot& bot;
  Policy policy;
  std::map<Cell, Colour> tiles;
  Cell cell = ENTRY;
  int dir = ENTRY_DIR;
  int moves = 0, reverses = 0, turns = 0, heading_fixes = 0, passes = 0, corners = 0;
  std::vector<float> corr_samples;
  Colour last_colour = perception::BLACK;

  float sonar(int rel) { return hw::sonar::metres(SONAR_ID[rel]); }
  Colour colour() {                                  // latest classified sample (= hal.color_raw())
    Colour c;
    if (perception::read_colour(c)) last_colour = c;
    return last_colour;
  }
  std::string walls_str(Cell c) {
    std::string s;
    for (int d = 0; d < 4; d++)
      if (policy.wall(c, d) == 1) s += DIR_NAMES[d];
    return s.empty() ? "-" : s;
  }
  float axis_remaining(Cell c, int d) {
    float cx, cy;
    center(c, cx, cy);
    return (cx - bot.x) * DX[d] + (cy - bot.y) * DY[d];
  }
  void sense();
  float side_steer(bool reverse);
  bool walls_used = false;                         // side sonars steered in this cell
  float centre_steer(int d, Cell target);
  void enter();
  void record_scan(Cell c, int d, const Samples& s);
  void peek_ahead(Cell c, int d, bool far_seen = true);
  void heading_fix();
  // wall-slope heading fix: (along-track position, side distance, gyro heading error) samples
  struct SlopeS { float s, d, psi; };
  std::vector<SlopeS> slope_l, slope_r;                 // travel-frame left / right wall
  float slope_last[2] = {-1, -1};
  int slope_fixes = 0;
  void slope_sample(int d, bool reverse);
  bool slope_fix();
  Action cruise(Action a, bool reverse);
#ifdef M4TEST
  Action arrived_timed(Cell c, int d, Kind k, bool fresh);
#define ARRIVED arrived_timed
#else
#define ARRIVED policy.arrived
#endif
  Action step(Action a);
  bool shortest_turns(int& length, std::vector<std::pair<int, int>>& results);
};

// ------------------------------------------------------------------ sensing
void Runner::sense() {
  bot.stop();
  std::vector<float> readings[4];
  bot.wait(0.07f);
  for (int i = 0; i < 3; i++) {
    bot.wait(0.065f);
    for (int k = 0; k < 4; k++) readings[k].push_back(sonar(k));
  }
  for (int k = 0; k < 4; k++) {
    int d = (dir + k) % 4;
    if (!inside(neighbor(cell, d))) continue;
    int hits = 0;
    for (float v : readings[k]) hits += has(v) && v < WALL_NEAR;
    policy.set_wall(cell, d, hits >= 2);
  }
  Colour c = colour();
  if (c == perception::BLUE || c == perception::GREEN) tiles[cell] = c;
  std::vector<float> f;
  for (float v : readings[S_FRONT])
    if (has(v)) f.push_back(v);
#ifdef M4TEST
  // 2026-12-11: standing in a cell, a wall straight ahead (this cell's or the next one's far wall) gives the
  // along-track position exactly. In c1r1 the front sonar read 18-24 cm instead of 29 in every practice run: the
  // edge entry leaves the robot ~8 cm further in than it thinks, and it then braked late into c1r2's wall.
  if (f.size() >= 2) {
    std::vector<float> fs = f;
    std::sort(fs.begin(), fs.end());
    float fm = fs[fs.size() / 2];
    int k = int(roundf((fm - END_TARGET) / PITCH));
    Cell ahead = neighbor(cell, dir);
    bool possible = k == 0 ? policy.wall(cell, dir) == 1
                           : (k == 1 && policy.wall(cell, dir) == 0 && inside(ahead) && policy.wall(ahead, dir) != 0);
    if (possible) {
      float fix = (END_TARGET + k * PITCH) - fm;                      // read short -> robot is further ahead
      if (fabsf(fix) < 0.08f) {
        bot.x -= fix * DX[dir];
        bot.y -= fix * DY[dir];
        logf("S2: front wall %d cell(s) ahead at %.1f cm: position %+.1f cm along", k, fm * 100, -fix * 100);
      }
    }
  }
#endif
  if (!f.empty() && policy.wall(cell, dir) == 0) {
    std::sort(f.begin(), f.end());
    if (fabsf(f[f.size() / 2] - FAR_WALL_OFFSET) < 0.06f) peek_ahead(cell, dir, true);
  }
  policy.visited.insert(cell);
  float med[4];
  for (int k = 0; k < 4; k++) {
    std::vector<float> v;
    for (float x : readings[k]) if (has(x)) v.push_back(x);
    std::sort(v.begin(), v.end());
    med[k] = v.empty() ? -1 : v[v.size() / 2] * 100;
  }
  logf("S2: scan %s walls=%s floor=%s visited=%d/36 | sonar cm F%.0f L%.0f B%.0f R%.0f", cardinal_name(cell).c_str(),
       walls_str(cell).c_str(), perception::name(c), int(policy.visited.size()), med[0], med[1], med[2], med[3]);
}

// ------------------------------------------------------------------ motion
float Runner::side_steer(bool reverse) {
  float dl = sonar(S_LEFT), dr = sonar(S_RIGHT);
  bool hl = has(dl) && dl < 0.13f, hr = has(dr) && dr < 0.13f;
  // 2026-12-11 real 9x4 maze: 2.5 rad/m re-centred too slowly (3 cm off -> 4 deg -> ~1.5 cells to recover) and the
  // robot brushed wall corners in turns. 5.0: ~half a cell; still ~3x slower than the heading loop (no weave).
  float k = reverse ? -5.0f : 5.0f, e;               // backing up: steer the other way
  if (hl || hr) walls_used = true;
  // 2026-12-11 (c4r3 hit at the exit): within 4 cm of a wall, steer away at full strength whatever else
  if (has(dl) && dl < 0.04f && !(has(dr) && dr < 0.04f)) { walls_used = true; return reverse ? 0.25f : -0.25f; }
  if (has(dr) && dr < 0.04f && !(has(dl) && dl < 0.04f)) { walls_used = true; return reverse ? -0.25f : 0.25f; }
  if (hl && hr) {
    e = (dl - dr) / 2;
    float corr = constrain(k * e, -0.25f, 0.25f);
    if (fabsf(e) < 0.012f) corr_samples.push_back(corr);   // centred: steering = gyro heading error
    return corr;
  } else if (hl) {
    e = dl - SIDE_TARGET;
  } else if (hr) {
    e = SIDE_TARGET - dr;
  } else {
    return NAN;
  }
  return constrain(k * e, -0.25f, 0.25f);
}

#ifndef M4TEST
// Competition entry (sim 12/12): the red tile fixes y; the arena's Section 1 wall end would fool the edge method.
void Runner::enter() {
  bool seen_red = false;
  float tx, ty;
  center(ENTRY, tx, ty);
  if (bot.y < ty - 0.33f) bot.drive_to_xy(tx, ty - 0.30f, 0.18f);   // still in front of the red tile
  bot.turn_to(HEAD[ENTRY_DIR]);
  {
    Colour c0;                               // already standing on red (start point 2): no edge crossing to use
    if (bot.y > RED_TILE_EDGE_Y && perception::read_colour(c0) && c0 == perception::RED) seen_red = true;
  }
  auto steer = [&]() -> float {
    Colour c;
    if (!seen_red && perception::read_colour(c) && c == perception::RED) {
      seen_red = true;
      bot.y = RED_TILE_EDGE_Y - motion::TCS_X + 0.005f;
    }
    slope_sample(ENTRY_DIR, false);          // c1r1's two walls as a compass (2026-12-11, see below)
    return side_steer(false);
  };
  slope_l.clear();
  slope_r.clear();
  bot.drive(ty - bot.y, 0.18f, HEAD[ENTRY_DIR], nullptr, steer);
  if (ty - bot.y > 0.01f) bot.drive(ty - bot.y, 0.10f, HEAD[ENTRY_DIR], nullptr, steer);
  // 2026-12-11 real 9x4 maze, start point 2: a robot placed a few degrees off square on the red strip drove that
  // angle into the maze and was pressed against c1r3's right wall two cells later. The entry drive passes ~12 cm
  // of c1r1's side walls: their slope gives the true heading before the first cell.
  float th_before = bot.th;
  if (slope_fix()) logf("S2: entry heading fix from c1r1's walls: %+.1f deg", (bot.th - th_before) * RAD_TO_DEG);
  bot.set_pose(tx, ty);
  cell = ENTRY;
  dir = ENTRY_DIR;
  logf("S2: entered maze (red tile seen: %s)", seen_red ? "True" : "False");
}

#else
// Practice maze (m4test): no Section 1 wall in front, so the outer-wall edge method below is used.
void Runner::enter() {
  bool seen_red = false;
  float tx, ty;
  center(ENTRY, tx, ty);
  if (bot.y < ty - 0.33f) bot.drive_to_xy(tx, ty - 0.30f, 0.18f);   // still in front of the red tile
  bot.turn_to(HEAD[ENTRY_DIR]);
  // Position along the entry from the sensors (2026-12-10, real 4x4 practice maze): the entry cell is in column 0, so
  // its LEFT side is always the maze's outer wall. The first fresh left-sonar echoes closer than EDGE_NEAR mean the
  // sonar has just passed the wall's start (the beam's width sees it ~2 cm early) = the maze edge Y0. The red tile edge
  // is the earlier, coarser fix. The drive stops on the CORRECTED position, so a start too close no longer overshoots.
  constexpr float EDGE_NEAR = 0.11f;       // outer wall ~7 cm from the left sonar; the arena's S1 wall is ~16 cm away
  bool seen_edge = false;
  int edge_hits = 0, gap_hits = 0;
  float last_l = -2, edge_shift = 0;
  auto steer = [&]() -> float {
    Colour c;
    if (!seen_red && !seen_edge && perception::read_colour(c) && c == perception::RED) {
      seen_red = true;
      bot.y = RED_TILE_EDGE_Y - motion::TCS_X + 0.005f;
    }
    // In the arena the end of the Section 1 wall (at the opening) passes on the left 8 cm BEFORE the maze's outer
    // wall: if the wall ends again while still driving in, undo that fix and wait for the next one (sim, 2026-12-11).
    float l = sonar(S_LEFT);
    if (l != last_l) {
      last_l = l;
      bool near = has(l) && l < EDGE_NEAR;
      if (!seen_edge) {
        edge_hits = near ? edge_hits + 1 : 0;
        if (edge_hits >= 2) { seen_edge = true; gap_hits = 0; edge_shift = (Y0 - 0.02f) - bot.y; bot.y += edge_shift; }
      } else {
        gap_hits = near ? 0 : gap_hits + 1;
        if (gap_hits >= 2) { bot.y -= edge_shift; seen_edge = false; edge_hits = 0; }
      }
    }
    return side_steer(false);
  };
  auto there = [&]() { return bot.y >= ty - 0.004f || (has(sonar(S_FRONT)) && sonar(S_FRONT) < 0.05f); };
  bot.drive(0.70f, 0.18f, HEAD[ENTRY_DIR], there, steer);
  if (ty - bot.y > 0.01f) bot.drive(ty - bot.y, 0.10f, HEAD[ENTRY_DIR], nullptr, steer);
  bot.set_pose(tx, ty);
  cell = ENTRY;
  dir = ENTRY_DIR;
  logf("S2: entered maze (red tile seen: %s, outer-wall edge seen: %s)", seen_red ? "True" : "False",
       seen_edge ? "True" : "False");
}

#endif

// No side wall in range: steer back to the cell's centre line from odometry (the same sign works
// forwards and in reverse, since the offset is measured relative to the travel direction).
float Runner::centre_steer(int d, Cell target) {
  float cx, cy;
  center(target, cx, cy);
  float lat = (bot.x - cx) * -DY[d] + (bot.y - cy) * DX[d];   // + = left of the line (travel frame)
  return constrain(-2.5f * lat, -0.25f, 0.25f);
}

// ------------------------------------------------------------------ continuous driving
void Runner::record_scan(Cell c, int d, const Samples& s) {
  auto wall = [](const std::vector<float>& vals, float limit) {
    if (vals.empty()) return false;
    int hits = 0, valid = 0;
    for (float v : vals) {
      valid += has(v);
      hits += has(v) && v < limit;
    }
    return hits * 2 > std::max(1, valid);
  };
  policy.set_wall(c, (d + 1) % 4, wall(s.left, WALL_NEAR));
  policy.set_wall(c, (d + 3) % 4, wall(s.right, WALL_NEAR));
  if (inside(neighbor(c, d))) policy.set_wall(c, d, s.front_wall >= 2);
  // 2026-12-11 (real 9x4 maze, user's idea): an open side whose sonar reads 26-38 cm sees the FAR wall of the side
  // cell - a pocket one cell deep. Record that wall so the policy can take the pocket now (2 moves) instead of
  // coming back for it later (c2r2 cost ~13 s). Only an unknown wall is filled in; the visit re-checks it.
  for (int side = 0; side < 2; side++) {
    int sd = side == 0 ? (d + 1) % 4 : (d + 3) % 4;
    if (policy.wall(c, sd) != 0) continue;
    std::vector<float> v;
    for (float x : side == 0 ? s.left : s.right) if (has(x)) v.push_back(x);
    if (v.size() < 2) continue;
    std::sort(v.begin(), v.end());
    float m = v[v.size() / 2];
    Cell nb = neighbor(c, sd);
    if (m > 0.26f && m < 0.38f && inside(nb) && !policy.visited.count(nb) && policy.wall(nb, sd) == -1) {
      policy.set_wall(nb, sd, true);
      logf("S2: side pocket: %s is one cell deep (far wall at %.0f cm)", cardinal_name(nb).c_str(), m * 100);
    }
  }
  Colour col = perception::BLACK;
  int best = 0, n[5] = {0, 0, 0, 0, 0};
  for (Colour k : s.colour) n[k]++;
  for (int k = 0; k < 5; k++)
    if (n[k] > best) best = n[k], col = Colour(k);
  if ((col == perception::BLUE || col == perception::GREEN) && n[col] >= 2) tiles[c] = col;
  policy.visited.insert(c);
  auto stats = [](const std::vector<float>& vals, char* out, size_t n) {
    std::vector<float> v;
    for (float x : vals) if (has(x)) v.push_back(x * 100);
    if (v.empty()) { snprintf(out, n, "none/%d", int(vals.size())); return; }
    std::sort(v.begin(), v.end());
    snprintf(out, n, "%.0f/%.0f/%.0f (%d of %d)", v.front(), v[v.size() / 2], v.back(), int(v.size()), int(vals.size()));
  };
  char ls[48], rs[48];
  stats(s.left, ls, sizeof ls);
  stats(s.right, rs, sizeof rs);
  logf("S2: roll-scan %s walls=%s floor=%s visited=%d/36 | L min/med/max %s R %s front votes %d",
       cardinal_name(c).c_str(), walls_str(c).c_str(), perception::name(col), int(policy.visited.size()), ls, rs,
       s.front_wall);
}

// From (near) the centre of c facing d, with the front sonar on the next cell's far wall:
// the diagonal VL53L0X rays hit that cell's side walls. A confirmed dead end is cleared now.
void Runner::peek_ahead(Cell c, int d, bool far_seen) {
  Cell nb = neighbor(c, d);
  if (!inside(nb)) return;
  // 2026-12-11 real 4x3 maze: from c4r1 the diagonal ToF read 89 mm (c4r1's own wall end) and overwrote c3r1's
  // north side - an opening the robot had just driven through - cutting the exit off the map. A look-ahead now
  // only looks into unvisited cells and only fills in UNKNOWN walls; the side sonars re-check them on the visit.
  if (policy.visited.count(nb)) return;
  auto mark = [&](int side) { if (policy.wall(nb, side) == -1) policy.set_wall(nb, side, true); };
  if (far_seen) mark(d);
  int tl = hw::tof::mm(0), tr = hw::tof::mm(1);
  if (tl >= 0 && tl < TOF_SIDE_WALL_MM) mark((d + 1) % 4);
  if (tr >= 0 && tr < TOF_SIDE_WALL_MM) mark((d + 3) % 4);
  bool dead = policy.is_seen_dead_end(nb, d);
  char l[12], r[12];
  if (tl >= 0) snprintf(l, sizeof l, "%d", tl); else strcpy(l, "None");
  if (tr >= 0) snprintf(r, sizeof r, "%d", tr); else strcpy(r, "None");
  logf("S2: look-ahead into %s: ToF L/R=%s/%s mm%s", cardinal_name(nb).c_str(), l, r,
       dead ? " -> confirmed dead end, clearing it now" : "");
}

// Walls as a compass, directly: driving along a wall, the side sonar distance changes by
// sin(true angle to the wall) per metre travelled. Fitting that slope over the cell gives the TRUE
// heading; the gyro's heading at the same moments gives the estimate; half the difference is
// removed. Works with a single wall (the steering-effort method below needs two, centred).
constexpr float SLOPE_MIN_SPAN = 0.10f, SLOPE_MAX_FIX = 8 * DEG_TO_RAD, SLOPE_GAIN = 0.5f;
void Runner::slope_sample(int d, bool reverse) {
  float along = bot.x * DX[d] + bot.y * DY[d];
  float psi = motion::wrap(bot.th + (reverse ? PI : 0.0f) - HEAD[d]);       // gyro heading in the travel frame
  float dl = sonar(S_LEFT), dr = sonar(S_RIGHT);
  // body-left is travel-left going forwards, travel-right in reverse
  float travel_left = reverse ? dr : dl, travel_right = reverse ? dl : dr;
  if (has(travel_left) && travel_left < 0.13f && travel_left != slope_last[0]) slope_l.push_back({along, travel_left, psi});
  if (has(travel_right) && travel_right < 0.13f && travel_right != slope_last[1]) slope_r.push_back({along, travel_right, psi});
  slope_last[0] = travel_left;
  slope_last[1] = travel_right;
}

bool Runner::slope_fix() {
  float err_sum = 0;
  int n_sides = 0;
  for (int side = 0; side < 2; side++) {
    std::vector<SlopeS>& v = side == 0 ? slope_l : slope_r;
    if (v.size() < 5) continue;
    float smin = v.front().s, smax = v.front().s;
    double ms = 0, md = 0, mp = 0;
    for (auto& q : v) { smin = std::min(smin, q.s); smax = std::max(smax, q.s); ms += q.s; md += q.d; mp += q.psi; }
    if (smax - smin < SLOPE_MIN_SPAN) continue;
    ms /= v.size(); md /= v.size(); mp /= v.size();
    double sxy = 0, sxx = 0;
    for (auto& q : v) { sxy += (q.s - ms) * (q.d - md); sxx += (q.s - ms) * (q.s - ms); }
    float slope = float(sxy / sxx);
    if (fabsf(slope) > 0.5f) continue;                                // not a straight wall
    float psi_true = side == 0 ? -asinf(slope) : asinf(slope);       // + = turned left (CCW)
    err_sum += float(mp) - psi_true;
    n_sides++;
  }
  slope_l.clear();
  slope_r.clear();
  if (!n_sides) return false;
  float err = err_sum / n_sides;
  if (fabsf(err) > SLOPE_MAX_FIX) return false;                     // implausible: ignore
  bot.th = motion::wrap(bot.th - SLOPE_GAIN * err);
  slope_fixes++;
  return true;
}

void Runner::heading_fix() {
  if (slope_fix()) {                                                 // the direct method wins
    corr_samples.clear();
    return;
  }
  // walls as a compass: centred between two parallel walls, the median steering correction
  // equals the gyro's heading error (MPU6050 drift)
  if (corr_samples.size() >= 8) {
    std::vector<float> s = corr_samples;
    std::sort(s.begin(), s.end());
    bot.th -= 0.6f * s[s.size() / 2];
    heading_fixes++;
  }
  corr_samples.clear();
}

// Drive through consecutive cells without stopping while the policy keeps choosing the same
// travel direction. reverse = back up (body heading unchanged). Returns the first action
// that changes direction.
Action Runner::cruise(Action action, bool reverse) {
  int d = action.dir;
  Cell target = action.target;
  Kind kind = action.kind;
  float heading = HEAD[dir];
  int ahead = reverse ? S_REAR : S_FRONT;
  float sign = reverse ? -1 : 1;
  corr_samples.clear();
  walls_used = false;
  slope_l.clear();
  slope_r.clear();
#ifdef M4TEST
  // Corridor position from wall ends ("posts", 2026-12-11, real 4x4 maze): a side wall starts or ends exactly on a
  // cell boundary. When a side sonar sees a crisp change (wall < 12 cm <-> open > 20 cm, 2 fresh readings each), the
  // robot is at that boundary (the 30 deg beam sees a wall ~2 cm early / ~2 cm late): correct the along-track position.
  int post_state[2] = {0, 0}, post_votes[2] = {0, 0};   // 0 unknown, 1 wall, 2 open
  float post_last[2] = {-3, -3};
  // 2026-12-11: joints between panels looked like wall ends (+-6 cm fixes that contradicted each other). A change
  // is now only a CANDIDATE; it is applied (max 3 cm) once the robot has gone 6 cm further with no change back.
  bool pend[2] = {false, false};
  float pend_p[2] = {0, 0}, pend_fix[2] = {0, 0};
  const char* pend_what[2] = {"", ""};
#endif
  for (;;) {
    bool is_new = !policy.visited.count(target);
    bool scan = is_new && !reverse;
    Samples samples;
    bool braking = false, have_last = false, peek_wait = false, have_decided = false, sense_wait = false;
    float last[3] = {0, 0, 0};
    Action decided;
    for (;;) {
      float r = axis_remaining(target, d);
      float f = sonar(ahead);
      // a wall ahead of the target cell: stop exactly on it, measured by the sonar
      if (policy.wall(target, d) == 1 || (scan && samples.front_wall >= 2)) {
        braking = true;
        if (has(f) && f < 0.20f) r = f - END_TARGET;
      }
      if (scan && 0.055f < r && r < 0.115f) {
        float st[3] = {sonar(S_LEFT), sonar(S_RIGHT), f};
        if (!have_last || st[0] != last[0] || st[1] != last[1] || st[2] != last[2]) {   // a fresh sonar cycle
          have_last = true;
          memcpy(last, st, sizeof last);
          samples.left.push_back(st[0]);
          samples.right.push_back(st[1]);
          if (has(f) && f < r + END_TARGET + 0.06f) samples.front_wall++;
          else if (has(f) && fabsf(f - (r + FAR_WALL_OFFSET)) < 0.06f) samples.far_wall++;
        }
        samples.colour.push_back(colour());
      }
      if (!have_decided && is_new && reverse && r <= 0.004f) {
        bot.stop(0.03f);                             // backed into an unseen cell: look
        cell = target;
        moves++;
        sense();
        decided = ARRIVED(target, d, kind, true);
        have_decided = true;
        break;
      }
      if (sense_wait && !have_decided && r <= 0.004f) {
        bot.stop(0.03f);                             // no rolling samples: look from the centre
        sense();
        decided = ARRIVED(target, d, kind, true);
        have_decided = true;
        break;
      }
      if (!have_decided && !peek_wait && !sense_wait && r <= DECIDE_AT && !(is_new && reverse)) {
        if (scan && (samples.left.empty() || samples.right.empty())) {
          // braked so hard (e.g. into a confirmed dead end) that the side sonars never sampled
          // the cell: no evidence is NOT "no wall" - stop in the centre and scan it standing
          logf("S2: no side samples while rolling into %s - stopping to scan it", cardinal_name(target).c_str());
          cell = target;
          moves++;
          sense_wait = true;
          braking = true;
          continue;
        }
        if (scan) record_scan(target, d, samples);
        cell = target;
        moves++;
        if (scan && samples.far_wall >= 2 && samples.front_wall < 2) {
          // a short pocket ahead: ask the policy on a scratch copy. Straight on anyway -> keep rolling.
          Policy trial = policy;
          trial.log = nullptr;
          Action guess = trial.arrived(target, d, kind, is_new);
          if (!(guess.type == 'M' && guess.dir == d)) {
            peek_wait = true;                        // it stops here anyway: look from the centre
            braking = true;
          }
        }
        if (!peek_wait) {
          decided = ARRIVED(target, d, kind, is_new);
          have_decided = true;
          if (decided.type == 'M' && decided.dir == d) break;   // roll on into the next cell
          braking = true;
        }
      }
      if (peek_wait && !have_decided && r <= 0.0f) {
        peek_ahead(target, d);
        decided = ARRIVED(target, d, kind, is_new);
        have_decided = true;
        if (decided.type == 'M' && decided.dir == d) break;     // into the confirmed pocket
        braking = true;
      }
      if (have_decided && r <= 0.004f) break;
      // 2026-12-11: the slow speed is for SCANNING a new cell (side sonars need several readings). Through cells
      // already mapped (backtracking, routes, the final run to the exit) it may go faster.
      float top = scan ? SPEED : KNOWN_SPEED;
      float v = !braking ? top : std::max(0.04f, std::min(top, 0.05f + 1.8f * std::max(0.0f, r)));
      slope_sample(d, reverse);
#ifdef M4TEST
      {
        constexpr float LEAD = 0.02f, POST_WALL = 0.12f, POST_OPEN = 0.20f, POST_MAX = 0.03f, JOINT = 0.06f;
        bool along_x = (d == DIR_E || d == DIR_W);
        float m = float(DX[d] + DY[d]) * (reverse ? -1.0f : 1.0f);   // travel sign along the axis
        float base = along_x ? X0 : Y0;
        for (int side = 0; side < 2; side++) {
          float pn = along_x ? bot.x : bot.y;
          if (pend[side] && fabsf(pn - pend_p[side]) >= JOINT) {      // no change back within 6 cm: a real wall end
            if (along_x) bot.x += pend_fix[side]; else bot.y += pend_fix[side];
            logf("S2: post %s %s at %s: %+.1f cm", side == 0 ? "L" : "R", pend_what[side], cardinal_name(cell).c_str(),
                 pend_fix[side] * 100);
            pend[side] = false;
          }
          float v = sonar(side == 0 ? S_LEFT : S_RIGHT);
          if (v == post_last[side]) continue;                          // only fresh readings
          post_last[side] = v;
          int st = (has(v) && v < POST_WALL) ? 1 : ((!has(v) || v > POST_OPEN) ? 2 : 0);
          if (st == 0) { post_votes[side] = 0; continue; }
          if (st == post_state[side]) { post_votes[side] = 0; continue; }
          if (++post_votes[side] < 2) continue;
          int before = post_state[side];
          post_state[side] = st;
          post_votes[side] = 0;
          if (before == 0) continue;                                   // first state seen: no edge yet
          float pnow = along_x ? bot.x : bot.y;
          if (pend[side] && fabsf(pnow - pend_p[side]) < JOINT) {      // changed back within 6 cm: a joint, ignore both
            pend[side] = false;
            continue;
          }
          float lead = (st == 1 ? -LEAD : LEAD) * m;                   // wall seen early, its end seen late
          float k = roundf((pnow - lead - base) / PITCH);
          float expect = base + PITCH * k + lead;
          float fix = expect - pnow;
          if (fabsf(fix) < POST_MAX) {
            pend[side] = true;
            pend_p[side] = pnow;
            pend_fix[side] = fix;
            pend_what[side] = st == 1 ? "wall starts" : "wall ends";
          }
        }
      }
#endif
      float corr = side_steer(reverse);
      if (isnan(corr)) corr = centre_steer(d, target);
      float err = motion::wrap(heading + corr - bot.th);
      bot.set_vw(sign * (reverse ? std::min(v, is_new ? REVERSE_SPEED : KNOWN_REVERSE_SPEED) : v), 3.0f * err);
      bot.tick();
    }
    // lateral position: only when the side sonars really centred the robot in this cell does the
    // estimate snap to the centre line (in an open cell it keeps the odometry - a snap there
    // erased real drift and the robot clipped the next wall end)
    float cx, cy;
    center(target, cx, cy);
    if (walls_used) {
      if (d == DIR_E || d == DIR_W) bot.y = cy;
      else bot.x = cx;
    }
    walls_used = false;
    heading_fix();
    if (decided.type == 'M' && decided.dir == d) {
      target = decided.target;
      kind = decided.kind;
      passes++;
      if (reverse) reverses++;
      continue;
    }
    bot.stop(0.03f);
    bot.set_pose(cx, cy);
    return decided;
  }
}

// Reverse when the next cell is directly behind, otherwise (turn 90 degrees and) roll forward.
Action Runner::step(Action a) {
  save_map();                                    // standing between moves: keep the map for a second attempt
  int delta = ((a.dir - dir) % 4 + 4) % 4;
  if (delta == 2) {
    reverses++;
    return cruise(a, true);
  }
  if (delta == 1 || delta == 3) {
    bot.turn_to(HEAD[a.dir]);
    dir = a.dir;
    turns++;
  }
  return cruise(a, false);
}

// ------------------------------------------------------------------ clues
bool Runner::shortest_turns(int& length, std::vector<std::pair<int, int>>& results) {
  auto open_dirs = [&](Cell c) {
    std::vector<int> o;
    for (int d = 0; d < 4; d++)
      if (policy.wall(c, d) == 0 && inside(neighbor(c, d))) o.push_back(d);
    return o;
  };
  std::map<Cell, int> dist{{ENTRY, 0}};
  std::deque<Cell> q{ENTRY};
  while (!q.empty()) {
    Cell c = q.front();
    q.pop_front();
    for (int d : open_dirs(c)) {
      Cell n = neighbor(c, d);
      if (!dist.count(n)) {
        dist[n] = dist[c] + 1;
        q.push_back(n);
      }
    }
  }
  if (!dist.count(EXIT)) return false;
  std::set<std::pair<int, int>> res;
  std::function<void(Cell, int, int, int)> walk = [&](Cell c, int heading, int left, int right) {
    if (c == EXIT) {
      res.insert({left, right});
      return;
    }
    for (int d : open_dirs(c)) {
      Cell n = neighbor(c, d);
      auto it = dist.find(n);
      if (it != dist.end() && it->second == dist[c] + 1) {
        int t = ((d - heading) % 4 + 4) % 4;
        walk(n, d, left + (t == 1), right + (t == 3));
      }
    }
  };
  walk(ENTRY, ENTRY_DIR, 0, 0);
  length = dist[EXIT] + 1;
  results.assign(res.begin(), res.end());           // sorted, like Python sorted(set)
  return true;
}

// ------------------------------------------------------------------ run
static const char* action_name(const Action& a) {
  switch (a.type) {
    case 'M': return "MOVE";
    case 'F': return "FINISH";
    case 'D': return "DONE";
    default: return "None";
  }
}

#ifdef M4TEST
Action Runner::arrived_timed(Cell c, int d, Kind k, bool fresh) {
  uint32_t t0 = millis();
  Action a = policy.arrived(c, d, k, fresh);
  uint32_t dt = millis() - t0;
  if (dt > 60) logf("S2: deciding at %s took %u ms", cardinal_name(c).c_str(), unsigned(dt));
  return a;
}
#endif

bool Runner::run(board::Clues& out, bool resume) {
  if (resume) {
    int n = load_map();
    if (n < 0) logf("S2: 2nd ATTEMPT asked but no saved map - exploring from scratch");
    else {
      // the rules want every cell explored again: keep only the WALLS as a guide, visit and read everything anew
      policy.visited.clear();
      tiles.clear();
      policy.prior_map = true;
      logf("S2: 2nd ATTEMPT with the walls of the 1st (%d cells were mapped): exit-side branches last", n);
    }
  } else {
    clear_map();                                 // a fresh attempt must not leave an older maze's map behind
  }
  enter();
  sense();
  Action action = policy.start();
  while (action.type == 'M') action = step(action);
  logf("S2: exploration %s: %d cells, %d moves (%d in reverse, %d quarter turns, %d rolled through, "
       "%d rolling corners, %d wall heading fixes, %d of them from wall slopes)",
       action_name(action), int(policy.visited.size()), moves, reverses, turns, passes, corners,
       heading_fixes + slope_fixes, slope_fixes);
  int blue = 0, green = 0;
  std::string ts;
  for (auto& kv : tiles) {
    blue += kv.second == perception::BLUE;
    green += kv.second == perception::GREEN;
    ts += (ts.empty() ? "" : ", ") + cardinal_name(kv.first) + ": " + perception::name(kv.second);
  }
  int length;
  std::vector<std::pair<int, int>> options;
  if (!shortest_turns(length, options)) {
    logf("S2: exit not reachable on the map");
    return false;
  }
  int left = options[0].first, right = options[0].second;
  if (options.size() > 1)
    logf("S2: WARNING shortest paths disagree on turns (%d options, using the first)", int(options.size()));
  logf("S2: tiles {%s}", ts.c_str());
  logf("S2: blue=%d green=%d; shortest path %d cells, left=%d right=%d", blue, green, length, left, right);
  hw::ui::led('b', blue > green);
  hw::ui::led('g', green > blue);

  action = policy.route_to_end();
  while (action.type == 'M') action = step(action);
  bot.turn_to(HEAD[EXIT_DIR]);
  dir = EXIT_DIR;
  logf("S2: at exit cell %s, facing the exit door (%d moves total)", cardinal_name(cell).c_str(), moves);
  out = board::Clues{blue, green, right, left};
  return true;
}

bool run(motion::Bot& bot, board::Clues& clues, bool resume) {
  Runner r(bot);
  return r.run(clues, resume);
}

}  // namespace maze
