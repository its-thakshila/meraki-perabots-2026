#include "board.h"
#ifndef VHW_SIM
#include <LittleFS.h>
#include <Preferences.h>
#endif

#include <stdarg.h>

#include <queue>
#include <vector>

#include "hw.h"
#include "perception.h"

using motion::Bot;
using motion::LINE_X;
using motion::TCS_X;
using motion::wrap;

namespace board {

// ---- arena geometry (rulebook figure 1, arena frame) --------------------------------
constexpr float ENTRY_LINE_X = 2.21f, CORNER_Y = 3.05f, JUNCTION_X = 1.97f, COLLECT_DY = 0.30f;
constexpr float BOARD_ENTRY_X = 1.63f, BOARD_ENTRY_Y = 3.05f, BOARD_EXIT_X = 0.43f, BOARD_EXIT_Y = 3.05f;
constexpr float END_X = 0.131f;
static const float CELL_X[3] = {1.43f, 1.03f, 0.63f};   // near, middle, far row
static const float CELL_Y[3] = {2.75f, 3.05f, 3.35f};   // robot's left .. right when entering
static const int MAGIC[3][3] = {{6, 1, 8}, {7, 5, 3}, {2, 9, 4}};
static const float XS[7] = {1.63f, 1.43f, 1.23f, 1.03f, 0.83f, 0.63f, 0.43f};
static const float YS[7] = {2.60f, 2.75f, 2.90f, 3.05f, 3.20f, 3.35f, 3.50f};
static const float X_LINES[4] = {1.63f, 1.23f, 0.83f, 0.43f};
static const float Y_LINES[4] = {2.60f, 2.90f, 3.20f, 3.50f};

// Section 3 by GRAB AND SLIDE (2026-12-08, rules now allow pushing / sliding the piece along the floor): the jaws close
// on the piece (SERVO_GRIP) and it slides with the robot, no lift. More reliable than the tendon lift (the piece once
// slipped out at 27 deg in the simulator), never dropped, less servo load. SLIDE = false = grip-lift-carry.
// Default false for now: in the firmware simulation sliding failed 0/8 because the simplified Webots claw, pinching the
// piece on the floor, pushed the robot FORWARD while its wheels reversed (physically impossible with a 40 g piece).
// Decide on the real robot with the printed gripper: try SLIDE = true there.
constexpr bool SLIDE = false;
constexpr float PIECE_R = 0.036f, BODY_R = 0.092f, PLACE_X = 0.110f;
constexpr float CARRY_X = SLIDE ? PLACE_X : 0.121f;   // carried piece centre ahead of the axle (lifted: it swings out)
// Back-stop sensor (Rev D gripper): an IR module looks down at the piece's top, its spot 20 mm ahead of
// the paddle (x 105 vs 85 mm), so after it fires drive 20 mm + 30 mm: the paddle pushes the piece into the open
// jaws, which centres a piece met off to one side (30 mm left seed 6 off-centre: it tipped over in the jaws).
// The Webots twin models the same beam (protos/PeraBotPhysical.proto "backstop_ir", 2026-12-09).
constexpr float SEAT_PUSH = 0.050f;
constexpr float SERVO_LOWER = hw::claw::LOWER, RAMP_UP = 40.0f, RAMP_DOWN = 25.0f;   // LOWER: hw.h (real / twin)
constexpr float LINE_SPEED = 0.18f;
#ifdef VHW_SIM
constexpr int JUNCTION_BITS = 4;   // 6 sensors at 10 mm: a plain 20 mm line lights 2-3, a corner 4+, a crossing 6
#else
// real array as tuned 2026-12-11 (D6 ignored, D3 blind): a straight line lights 1 sensor (2 at most), and a board
// crossing passed at speed was missed with 4 (route to cell 7 failed: 'distance' instead of the junction)
constexpr int JUNCTION_BITS = 3;
#endif
// (2026-12-11: 3 was tried with the array raised; it was lowered back the same day - D3 is weak on black, see notes)
constexpr uint8_t LINE_CENTRE = 0x1E;   // middle four sensors
constexpr float LINE_KP = 22.0f, LOST_LIMIT = 0.05f;
static const float H[4] = {0.0f, PI / 2, PI, -PI / 2};   // E, N, W, S
enum { E, N, W, S };

void logf(const char* fmt, ...) {
  char buf[400];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  Serial.printf("[%7.2fs] %s\n", millis() / 1000.0f, buf);
#ifndef VHW_SIM
  if (log_keep) {
    char line[440];
    snprintf(line, sizeof line, "[%6.1f] %s\n", millis() / 1000.0f, buf);
    log_buf += line;
    if (log_file) {                                       // never fills up during a run
      uint32_t t0 = millis();
      File f = LittleFS.open("/run.log", FILE_APPEND);
      if (f) { f.print(line); f.close(); }
      uint32_t dt = millis() - t0;                        // 2026-12-11: does the flash write cause the pauses?
      log_file_ms += dt;
      if (dt > log_file_max) log_file_max = dt;
      if (dt > 100) log_file_slow++;
    }
    if (log_buf.length() > 3800) log_buf = log_buf.substring(log_buf.length() - 3800);   // keep the end
    static uint32_t last_save = 0;
    if (log_nvs && millis() - last_save > 2000) {
      last_save = millis();
      Preferences p;
      p.begin(log_nvs, false);
      p.putString("log", log_buf);
      p.end();
    }
  }
#endif
}
#ifndef VHW_SIM
bool log_keep = false;
String log_buf;
const char* log_nvs = nullptr;
bool log_file = false;
uint32_t log_file_ms = 0, log_file_max = 0, log_file_slow = 0;
#endif

static void cell_xy(int pos, float& x, float& y) {
  for (int r = 0; r < 3; r++)
    for (int c = 0; c < 3; c++)
      if (MAGIC[r][c] == pos) { x = CELL_X[r]; y = CELL_Y[c]; return; }
  x = y = 0;
}

Plan solve(const Clues& c) {
  Plan p{};
  p.pieces[0] = c.blue; p.pieces[1] = c.green; p.pieces[2] = c.right; p.pieces[3] = c.left;
  p.blue_side = c.blue > c.green;
  bool distinct = true;
  for (int i = 0; i < 4; i++) {
    if (p.pieces[i] < 1 || p.pieces[i] > 9) distinct = false;
    for (int j = 0; j < i; j++) if (p.pieces[i] == p.pieces[j]) distinct = false;
  }
  if (!distinct) { snprintf(p.reason, sizeof p.reason, "clues do not give 4 distinct positions 1..9 - inspect the board"); return p; }
  int a = p.blue_side ? c.blue : c.green, b = p.blue_side ? c.right : c.left;
  p.win = 15 - a - b;
  bool taken = false;
  for (int i = 0; i < 4; i++) taken |= p.pieces[i] == p.win;
  if (p.win < 1 || p.win > 9 || taken) {
    snprintf(p.reason, sizeof p.reason, "no winning cell for %s (%d+%d)", p.blue_side ? "blue" : "green", a, b);
    return p;
  }
  p.ok = true;
  return p;
}

// ------------------------------------------------------------------ route planner (grid of lines)
struct WP { int i, j, h; };                 // node indices into XS / YS, heading index
struct XY { float x, y; };
static bool on_x_line(int i) { return i % 2 == 0; }
static bool on_y_line(int j) { return j % 2 == 0; }
static bool is_node(int i, int j) { return on_x_line(i) || on_y_line(j); }

static bool turn_clear(int i, int j, float h0, float h1, const std::vector<XY>& pieces, bool carrying, bool from_here = false) {
  float d = wrap(h1 - h0);
  float nx = XS[i], ny = YS[j];
  for (int k = 0; k < 13; k++) {
    float th = h0 + d * k / 12;
    for (auto& p : pieces) {
      if (hypotf(p.x - nx, p.y - ny) < BODY_R + PIECE_R) return false;
      if (!carrying) continue;
      float dc = hypotf(p.x - (nx + CARRY_X * cosf(th)), p.y - (ny + CARRY_X * sinf(th)));
      // 2026-12-12 (real board, cylinder in cell 1): turning where the robot ALREADY stands is fine while the
      // carried piece does not get closer to any piece than it is now; it was refused at the board entry.
      float d0 = hypotf(p.x - (nx + CARRY_X * cosf(h0)), p.y - (ny + CARRY_X * sinf(h0)));
      if (dc < 2 * PIECE_R + 0.01f && !(from_here && dc >= d0 - 0.002f)) return false;
    }
  }
  return true;
}

struct QE {
  float cost, x, y, h;
  int idx;
  bool operator>(const QE& o) const {   // same order as Python's heap of (cost, node, heading, ...)
    if (cost != o.cost) return cost > o.cost;
    if (x != o.x) return x > o.x;
    if (y != o.y) return y > o.y;
    return h > o.h;
  }
};

static std::vector<WP> plan_route(WP start, int gi, int gj, int gh, const std::vector<XY>& pieces, bool carrying) {
  struct Ent { WP w; int parent; };
  std::vector<Ent> ents;
  std::priority_queue<QE, std::vector<QE>, std::greater<QE>> pq;
  bool seen[7][7][4] = {};
  ents.push_back({start, -1});
  pq.push({0, XS[start.i], YS[start.j], H[start.h], 0});
  auto path_of = [&](int idx) {
    std::vector<WP> out;
    for (; idx >= 0; idx = ents[idx].parent) out.insert(out.begin(), ents[idx].w);
    return out;
  };
  while (!pq.empty()) {
    QE q = pq.top();
    pq.pop();
    WP w = ents[q.idx].w;
    if (seen[w.i][w.j][w.h]) continue;
    seen[w.i][w.j][w.h] = true;
    if (w.i == gi && w.j == gj) {
      if (w.h == gh) return path_of(q.idx);
      if (turn_clear(w.i, w.j, H[w.h], H[gh], pieces, carrying, q.idx == 0)) {
        auto p = path_of(q.idx);
        p.push_back({gi, gj, gh});
        return p;
      }
    }
    WP nb[4];
    int n = 0;
    if (on_y_line(w.j))
      for (int di : {-1, 1})
        if (w.i + di >= 0 && w.i + di < 7) nb[n++] = {w.i + di, w.j, XS[w.i + di] < XS[w.i] ? W : E};
    if (on_x_line(w.i))
      for (int dj : {-1, 1})
        if (w.j + dj >= 0 && w.j + dj < 7) nb[n++] = {w.i, w.j + dj, YS[w.j + dj] > YS[w.j] ? N : S};
    for (int k = 0; k < n; k++) {
      float turn = fabsf(wrap(H[nb[k].h] - H[w.h]));
      if (turn > 1e-3f && !turn_clear(w.i, w.j, H[w.h], H[nb[k].h], pieces, carrying, q.idx == 0)) continue;
      float c = q.cost + hypotf(XS[nb[k].i] - XS[w.i], YS[nb[k].j] - YS[w.j]) + 0.25f * (turn / (PI / 2));
      ents.push_back({nb[k], q.idx});
      pq.push({c, XS[nb[k].i], YS[nb[k].j], H[nb[k].h], int(ents.size() - 1)});
    }
  }
  return {};
}

static int index_of(const float* arr, float v) {
  for (int k = 0; k < 7; k++) if (fabsf(arr[k] - v) < 0.005f) return k;
  return -1;
}

static void log_route(const char* what, const std::vector<WP>& r) {
  char buf[380];
  int n = snprintf(buf, sizeof buf, "%s:", what);
  for (auto& w : r) n += snprintf(buf + n, sizeof buf - n, " ((%.2f, %.2f), %d)", XS[w.i], YS[w.j], int(lroundf(H[w.h] * RAD_TO_DEG)));
  logf("%s", buf);
}

// ------------------------------------------------------------------ line primitives
enum Res { JUNCTION, LOST, STOP, DISTANCE };
static const char* res_name(Res r) { static const char* n[] = {"junction", "lost", "stop", "distance"}; return n[r]; }

struct Section3 {
  Bot& bot;
  explicit Section3(Bot& b) : bot(b) {}
  int carry_recoveries = 0;
  uint32_t carry_lost_ms = 0;

  // 2026-12-11 (user's idea): while carrying, the gripper IR must keep seeing the piece. Gone for 0.4 s -> it slipped
  // out just in front of the jaws: open, back off 8 cm, creep forward along `heading` until the IR sees it, grab and
  // lift again. At most 2 recoveries per run; a piece that rolled away or fell over is not found (carry on).
  void check_carry(float heading) {
    if (!bot.carrying || SLIDE || carry_recoveries >= 2) return;
    if (hw::ui::backstop()) { carry_lost_ms = 0; return; }
    if (!carry_lost_ms) { carry_lost_ms = millis(); return; }
    if (millis() - carry_lost_ms < 400) return;
    carry_lost_ms = 0;
    carry_recoveries++;
    bot.stop(0.05f);
    logf("S3: piece lost while carrying at est. (%.2f,%.2f) - looking for it (recovery %d)", bot.x, bot.y, carry_recoveries);
    servo_ramp(hw::claw::CARRY, hw::claw::OPEN, RAMP_DOWN * 2);
    hw::claw::write(hw::claw::OPEN);
    bot.wait(0.5f);
    bot.drive(-0.08f, 0.06f, heading);
    bool felt = false;
    bot.drive(0.15f, 0.05f, heading, [&]() { if (hw::ui::backstop()) felt = true; return felt; });
    if (!felt) {
      logf("S3: lost piece not found - carrying on without it");
      bot.carrying = false;
      return;
    }
    bot.drive(SEAT_PUSH, 0.04f, heading);
    hw::claw::write(hw::claw::GRIP);
    bot.wait(0.5f);
    servo_ramp(hw::claw::GRIP, hw::claw::CARRY, RAMP_UP);
    bot.wait(0.45f);
    logf("S3: piece re-gripped at est. (%.2f,%.2f)", bot.x, bot.y);
  }

  void snap_heading(float h) {
    if (fabsf(wrap(bot.th - h)) < 6 * DEG_TO_RAD) bot.th = wrap(bot.th + 0.15f * wrap(h - bot.th));
  }

  bool reacquire(float heading) {
    if (perception::line_bits() & LINE_CENTRE) return true;
    for (float sweep : {45 * DEG_TO_RAD, -45 * DEG_TO_RAD}) {
      float target = wrap(heading + sweep), t_end = bot.time() + 2.0f;
      while (bot.time() < t_end) {
        if (perception::line_bits() & LINE_CENTRE) { bot.stop(0.05f); return true; }
        float err = wrap(target - bot.th);
        if (fabsf(err) < 2 * DEG_TO_RAD) break;
        bot.set_vw(0, copysignf(1.3f, err));
        bot.tick();
      }
    }
    bot.turn_to(heading);
    logf("S3: WARNING line not found around heading %.0f", heading * RAD_TO_DEG);
    return false;
  }

  Res follow(float heading, float max_dist, float speed = LINE_SPEED, float ignore = 0.06f,
             std::function<bool()> stop_fn = nullptr) {
    float x0 = bot.x, y0 = bot.y, lost_at = -1, last_off = 0, last_seen_d = 0;
    int seen = 0, searches = 0;
    uint8_t last_bits = 0;
    Res result = DISTANCE;
    for (;;) {
      float d = hypotf(bot.x - x0, bot.y - y0);
      if (d >= max_dist) break;
      if (stop_fn && stop_fn()) { result = STOP; break; }
      check_carry(heading);
      uint8_t bits = perception::line_bits();
      if (perception::count_bits(bits) >= JUNCTION_BITS && d > ignore) {
        if (++seen >= 2) { result = JUNCTION; break; }
      } else {
        seen = 0;
      }
      float off, w;
      if (!perception::line_offset(bits, off)) {
        if (lost_at < 0) lost_at = d;
        // 2026-12-11 real arena: the sensors' switching point differs from the line's centre to its edges, so the
        // line can drop out of the array for a moment. After 2 cm without it (not near the planned end), stop and
        // swing left/right in growing arcs - towards the side it was last seen first - until a sensor finds it.
        if (d - lost_at > 0.02f && d < max_dist - 0.06f && searches < 8) {
          searches++;
          // back up to where the line was last seen first: searching 2 cm past a bend swings the sensors past it
          float back = std::max(0.0f, d - last_seen_d);
          if (back > 0.005f) bot.drive(-back, 0.08f, heading);
          if (search_line(heading, last_off)) { lost_at = -1; continue; }
          logf("S3: line lost, last pattern %02X", last_bits);
          result = LOST;
          break;
        }
        if (d - lost_at > LOST_LIMIT) { logf("S3: line lost, last pattern %02X", last_bits); result = LOST; break; }
        w = 3.0f * wrap(heading - bot.th);
      } else {
        lost_at = -1;
        last_off = off;
        last_seen_d = d;
        last_bits = bits;
        w = LINE_KP * off + 0.4f * wrap(heading - bot.th);   // 2026-12-12: was 1.0 - a skewed start fought the line
        if (fabsf(off) < 0.008f) snap_heading(heading);
      }
      bot.set_vw(min(speed, 0.08f + 1.5f * d), w);
      bot.tick();
    }
    bot.stop(0.05f);
    return result;
  }

  // swing in place around `heading`: +-12, +-25, +-40 deg, last-seen side first; true when a sensor sees the line
  bool search_line(float heading, float last_off) {
    bot.stop(0.05f);
    float first = last_off >= 0 ? 1.0f : -1.0f;     // positive offset = line to the left (LINE_POS) = turn left
    for (float a : {12.0f, 25.0f, 40.0f})
      for (float side : {first, -first}) {
        float target = wrap(heading + side * a * DEG_TO_RAD), t_end = bot.time() + 2.5f;
        while (bot.time() < t_end) {
          if (perception::line_bits()) {
            bot.stop(0.03f);
            logf("S3: line found again %+.0f deg off the heading at est. (%.2f,%.2f)",
                 wrap(bot.th - heading) * RAD_TO_DEG, bot.x, bot.y);
            return true;
          }
          float err = wrap(target - bot.th);
          if (fabsf(err) < 1.5f * DEG_TO_RAD) break;
          bot.set_vw(0, copysignf(std::min(1.0f, std::max(0.5f, 3.0f * fabsf(err))), err));
          bot.tick();
        }
      }
    bot.turn_to(heading);
    logf("S3: line not found by searching at est. (%.2f,%.2f)", bot.x, bot.y);
    return false;
  }

  // follow through `count` junctions and stop with the AXLE on the last one
  // dists (optional): axle distance from here to each crossing. 2026-12-11 real board: a branch to the robot's RIGHT
  // lit only D4+D5 (D6 ignored, D3 blind) and was driven past. With dists, a crossing not seen by 4 cm after the
  // spot where the sensor row must be over it is taken by distance (odometry over a 15-40 cm hop: ~1 cm).
  bool to_junction(float heading, float max_dist, char snap_axis = 0, float snap_v = 0, float ignore = 0.06f, int count = 1,
                   const std::vector<float>* dists = nullptr) {
    float jx0 = bot.x, jy0 = bot.y;
    for (int k = 0; k < count; k++) {
      float lim = max_dist;
      if (dists) lim = std::max(0.02f, (*dists)[k] - LINE_X + 0.04f - hypotf(bot.x - jx0, bot.y - jy0));
      Res r = follow(heading, lim, LINE_SPEED, k == 0 ? ignore : 0.10f);
      if (r == DISTANCE && dists) {
        bot.drive(-0.04f, 0.08f, heading);
        logf("S3:   junction %d/%d not seen - taken by distance at est. (%.2f,%.2f)", k + 1, count, bot.x, bot.y);
        if (k < count - 1) bot.drive(0.04f, 0.12f, heading);
        continue;
      }
      if (r != JUNCTION) {
        logf("S3: WARNING expected junction, got '%s' at est. (%.2f,%.2f)", res_name(r), bot.x, bot.y);
        return false;
      }
      logf("S3:   junction %d/%d at est. (%.2f,%.2f) bits %02X", k + 1, count, bot.x, bot.y, perception::line_bits());
      if (k < count - 1) bot.drive(0.04f, 0.12f, heading);
    }
    bot.drive(LINE_X, 0.10f, heading);
    if (snap_axis == 'x') bot.x = snap_v;
    if (snap_axis == 'y') bot.y = snap_v;
    return true;
  }

  bool turn_onto(float heading) {
    bot.turn_to(heading);
    return reacquire(heading);
  }

  bool go_route(const std::vector<WP>& route) {
    size_t i = 1;
    while (i < route.size()) {
      const WP& w = route[i];
      const WP& prev = route[i - 1];
      float h = H[w.h];
      if (w.i == prev.i && w.j == prev.j) { bot.turn_to(h); i++; continue; }
      size_t j = i;
      while (j + 1 < route.size() && route[j + 1].h == w.h && !(route[j + 1].i == route[j].i && route[j + 1].j == route[j].j)) j++;
      float sx = XS[prev.i], sy = YS[prev.j], ex = XS[route[j].i], ey = YS[route[j].j];
      turn_onto(h);
      int axis = fabsf(cosf(h)) > 0.5f ? 0 : 1;
      const float* lines = axis == 0 ? X_LINES : Y_LINES;
      float s0 = axis == 0 ? sx : sy, e0 = axis == 0 ? ex : ey;
      float lo = min(s0, e0), hi = max(s0, e0);
      std::vector<float> cross;
      for (int k = 0; k < 4; k++)
        if (lo - 0.001f < lines[k] && lines[k] < hi + 0.001f && fabsf(lines[k] - s0) > 0.02f) cross.push_back(lines[k]);
      std::sort(cross.begin(), cross.end(), [&](float a, float b) { return fabsf(a - s0) < fabsf(b - s0); });
      if (!cross.empty()) {
        std::vector<float> dists;
        for (float c : cross) dists.push_back(fabsf(c - s0));
        if (!to_junction(h, fabsf(cross.back() - s0) + 0.12f, axis == 0 ? 'x' : 'y', cross.back(), 0.06f, int(cross.size()),
                         &dists))
          return false;
      }
      float rest = fabsf(e0 - (axis == 0 ? bot.x : bot.y));
      if (rest > 0.01f) follow(h, rest, LINE_SPEED, 1.0f);
      if (axis == 0) bot.y = ey; else bot.x = ex;
      i = j + 1;
    }
    return true;
  }

  void servo_ramp(float start, float end, float deg_per_s) {
    int n = max(1, int(fabsf(end - start) / deg_per_s / motion::DT));
    for (int k = 1; k <= n; k++) {
      hw::claw::write(start + (end - start) * k / n);
      bot.tick();
    }
  }

  bool grab(bool blue) {
    float h = blue ? H[N] : H[S];
    turn_onto(h);
    hw::claw::write(hw::claw::OPEN);
    bot.wait(0.7f);
#ifdef S3_NO_IR
    // Test build s3noir (2026-12-11): the back-stop IR is not wired yet. Drive until the jaws are centred over the
    // collection square, close and lift as if a piece were there (remove the piece from the square for this test).
    follow(h, COLLECT_DY - PLACE_X, 0.09f, 1.0f);
    logf("S3: NO-IR TEST - pretending a piece is in the jaws");
    hw::claw::write(hw::claw::GRIP);
    bot.wait(0.5f);
    servo_ramp(hw::claw::GRIP, hw::claw::CARRY, RAMP_UP);
    bot.wait(0.45f);
    bot.carrying = true;
    logf("S3: picked (pretend) %s piece at est. (%.3f,%.3f)", blue ? "blue" : "green", bot.x, bot.y);
    return true;
#endif
    // 2026-12-11 (user's idea): the IR rides on the gripper, so after the lift it must still see the piece.
    // If it does not, the piece slipped out: open, back off 8 cm and grab again (2 retries).
    for (int attempt = 0;; attempt++) {
      bool felt = false;
      auto touched = [&]() {             // latch: the sensor can flicker at the piece's edge
        if (hw::ui::backstop()) felt = true;
        return felt;
      };
      Res r = follow(h, attempt == 0 ? COLLECT_DY + 0.05f : 0.16f, 0.09f, 1.0f, touched);
      if (r != STOP) {
        logf("S3: back-stop not reached by line following (%s), creeping", res_name(r));
        bot.drive(0.05f, 0.05f, h, touched);
      }
      if (!felt) { logf("S3: no piece felt - not gripping"); return false; }
      bot.drive(SEAT_PUSH, 0.04f, h);   // the IR spot is ~20 mm ahead of the paddle: drive the piece onto it
      hw::claw::write(hw::claw::GRIP);
      bot.wait(0.5f);
      if (!SLIDE) {
        servo_ramp(hw::claw::GRIP, hw::claw::CARRY, RAMP_UP);
        bot.wait(0.45f);
      }
      int seen = 0;
      for (int k = 0; k < 10; k++) { seen += hw::ui::backstop(); bot.wait(0.02f); }
      if (seen >= 4 || attempt >= 2) {
        if (seen < 4) logf("S3: WARNING piece not seen after the lift (attempt %d) - carrying on anyway", attempt + 1);
        break;
      }
      logf("S3: piece slipped out after the lift (IR %d/10) - opening, backing off, grab attempt %d", seen, attempt + 2);
      if (!SLIDE) { servo_ramp(hw::claw::CARRY, hw::claw::OPEN, RAMP_DOWN * 2); }
      hw::claw::write(hw::claw::OPEN);
      bot.wait(0.5f);
      bot.drive(-0.08f, 0.06f, h);
    }
    bot.carrying = true;
    logf("S3: %s %s piece at est. (%.3f,%.3f)", SLIDE ? "gripped (slide)" : "picked", blue ? "blue" : "green", bot.x, bot.y);
    return true;
  }

  bool run(const Clues& clues) {
    Plan plan = solve(clues);
    logf("S3: clues blue %d green %d right %d left %d -> pieces cyl1 %d cube1 %d cyl2 %d cube2 %d side=%s win=%d",
         clues.blue, clues.green, clues.right, clues.left, plan.pieces[0], plan.pieces[1], plan.pieces[2],
         plan.pieces[3], plan.blue_side ? "blue" : "green", plan.win);
    hw::ui::led('b', plan.blue_side);
    hw::ui::led('g', !plan.blue_side);
    if (!plan.ok) { logf("S3: %s", plan.reason); return false; }

    // 2026-12-11 real arena: the old blind 30 cm drive missed the line when the start heading was a few degrees off
    // (the line starts ~5 cm ahead of the sensor row). Stop at the first sensor that sees the line, then reacquire.
    float y_start = bot.y;
    // the LINE = 1-3 sensors. From the maze exit cell's black floor (all 6 lit) only after plain white has been
    // seen: the floor's edge also lights 1-3 sensors for a moment (sim seed 5, 2026-12-11, took it for the line).
    bool armed = perception::count_bits(perception::line_bits()) <= 3;
    bot.drive(0.30f, 0.12f, H[N], [&armed]() {
      uint8_t b = perception::line_bits();
      if (b == 0) armed = true;
      return armed && b != 0 && perception::count_bits(b) <= 3;
    });
    logf("S3: line met after %.1f cm, bits %02X, heading %.1f deg", (bot.y - y_start) * 100, perception::line_bits(),
         bot.th * RAD_TO_DEG);
    reacquire(H[N]);
    logf("S3: through the exit door, line bits %02X", perception::line_bits());
    if (!to_junction(H[N], 0.70f, 'y', CORNER_Y, 0.05f)) return false;
    bot.x = ENTRY_LINE_X;
    turn_onto(H[W]);
    if (!to_junction(H[W], 0.40f, 'x', JUNCTION_X)) return false;
    bot.y = CORNER_Y;
    if (!grab(plan.blue_side)) return false;

    // back to the junction without spinning round (front-heavy robot slides when it spins)
    float face = plan.blue_side ? H[N] : H[S];
    auto crossing = [] { return perception::count_bits(perception::line_bits()) >= JUNCTION_BITS; };
    float x0 = bot.x, y0 = bot.y;
    auto past_square = [&] { return hypotf(bot.x - x0, bot.y - y0) > 0.10f && crossing(); };
    bot.drive(-0.45f, 0.10f, face, past_square);
    if (!crossing()) { logf("S3: WARNING main line not found while reversing"); return false; }
    bot.drive(LINE_X, 0.08f, face);
    bot.x = JUNCTION_X; bot.y = CORNER_Y;
    turn_onto(H[W]);
    if (!to_junction(H[W], 0.50f, 'x', BOARD_ENTRY_X)) return false;
    bot.y = BOARD_ENTRY_Y;
    logf("S3: at the board entry (%.2f, %.2f)", BOARD_ENTRY_X, BOARD_ENTRY_Y);

    std::vector<XY> pieces;
    for (int k = 0; k < 4; k++) { XY p; cell_xy(plan.pieces[k], p.x, p.y); pieces.push_back(p); }
    WP start{index_of(XS, BOARD_ENTRY_X), index_of(YS, BOARD_ENTRY_Y), W};
    float wx, wy;
    cell_xy(plan.win, wx, wy);
    struct SP { float x, y; int h; float fwd; };
    SP sps[4] = {{wx, wy + 0.15f, S, 0.15f - PLACE_X}, {wx, wy - 0.15f, N, 0.15f - PLACE_X},
                 {wx + 0.20f, wy, W, 0.20f - PLACE_X}, {wx - 0.20f, wy, E, 0.20f - PLACE_X}};
    std::vector<WP> best;
    float best_len = 1e9f, fwd = 0;
    for (auto& sp : sps) {
      int gi = index_of(XS, sp.x), gj = index_of(YS, sp.y);
      if (gi < 0 || gj < 0 || !is_node(gi, gj)) continue;
      auto r = plan_route(start, gi, gj, sp.h, pieces, true);
      if (r.empty()) continue;
      float len = 0;
      for (size_t k = 1; k < r.size(); k++) len += hypotf(XS[r[k].i] - XS[r[k - 1].i], YS[r[k].j] - YS[r[k - 1].j]);
      if (len < best_len) best_len = len, best = r, fwd = sp.fwd;
    }
    if (best.empty()) { logf("S3: no collision-free route to the winning cell"); return false; }
    char what[48];
    snprintf(what, sizeof what, "S3: route to place at %d", plan.win);
    log_route(what, best);
    if (!go_route(best)) return false;

    // place: face the cell, square up on the standing line, push in, (lower,) open, back out, fold
    float h_face = H[best.back().h];
    bot.turn_to(h_face);
    auto on_line = [] { return perception::count_bits(perception::line_bits()) >= JUNCTION_BITS; };
    if (!on_line()) bot.drive(-0.10f, 0.05f, h_face, on_line);
    if (on_line()) fwd += LINE_X;
    else logf("S3: WARNING could not square up on the standing line");
    bot.drive(fwd, 0.08f, h_face);
    if (!SLIDE) {
      servo_ramp(hw::claw::CARRY, SERVO_LOWER, RAMP_DOWN);
      bot.wait(0.2f);
    }
    hw::claw::write(hw::claw::OPEN);
    bot.wait(0.6f);
    bot.carrying = false;
    float px, py;
    bot.local(PLACE_X, 0, px, py);
    logf("S3: released %s piece for position %d at est. (%.3f,%.3f), cell centre (%.2f, %.2f)",
         plan.blue_side ? "blue" : "green", plan.win, px, py, wx, wy);
    bot.drive(-(fwd > LINE_X ? fwd - LINE_X : fwd), 0.08f, h_face);
    hw::claw::write(hw::claw::STOW);
    bot.wait(0.6f);

    // leave the board along the lines, then follow the END line onto the red zone
    pieces.push_back({wx, wy});
    auto exit_r = plan_route(best.back(), index_of(XS, BOARD_EXIT_X), index_of(YS, BOARD_EXIT_Y), W, pieces, false);
    if (exit_r.empty()) { logf("S3: could not leave the board"); return false; }
    log_route("S3: exit route", exit_r);
    if (!go_route(exit_r)) { logf("S3: could not leave the board"); return false; }
    turn_onto(H[W]);
    bool red = false;
    auto on_red = [&] {
      perception::Colour c;
      if (perception::read_colour(c) && c == perception::RED) red = true;
      return red;
    };
    follow(H[W], 0.45f, LINE_SPEED, 0.05f, on_red);
    if (!red) bot.drive(0.12f, 0.08f, H[W], on_red);
    if (red) {
      bot.x = 0.256f + TCS_X;                       // colour sensor just over the END edge
      bot.drive(bot.x - END_X, 0.10f, H[W]);       // centre the robot on the END square
    }
    bot.stop();
    uint16_t raw[4] = {0, 0, 0, 0};
    perception::Colour c = perception::BLACK;
    perception::read_colour(c, raw);
    logf("S3: stopped on END (red seen: %s) at est. x=%.3f y=%.3f colour (%u, %u, %u, %u) %s", red ? "True" : "False",
         bot.x, bot.y, raw[0], raw[1], raw[2], raw[3], perception::name(c));
    return red;
  }
};

bool run(Bot& bot, const Clues& clues) {
  Section3 s3(bot);
  return s3.run(clues);
}

}  // namespace board
