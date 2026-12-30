#include "maze_policy.h"

#include <stdarg.h>

#include <algorithm>
#include <cmath>
#include <tuple>

namespace maze {

// ---- constants (identical to maze_policy.py) ----------------------------------------
constexpr int ENDGAME_START_VISITED = COLS * ROWS - 8;
constexpr double FRONTIER_TURN_90_COST = 0.20, FRONTIER_UTURN_COST = 0.35;
constexpr double FRONTIER_LOOKAHEAD_WEIGHT = 0.55, FRONTIER_END_WEIGHT_MAX = 0.85;
constexpr double FRONTIER_SWITCH_MARGIN = 6.00;
constexpr int FRONTIER_SHORTCUT_MIN_SAVING = 1;
constexpr int FRONTIER_DEBT_MIN_RETURN = 2;
constexpr int FRONTIER_DEBT_MIN_AGE = 5;            // max(3, round(sqrt(36) - 1))
constexpr double FRONTIER_DEBT_AGE_WEIGHT = 0.65, FRONTIER_DEBT_RETURN_WEIGHT = 2.0;
constexpr double FRONTIER_DEBT_SWEEP_WEIGHT = 0.10, FRONTIER_DEBT_SWITCH_COST = FRONTIER_UTURN_COST;
constexpr double FRONTIER_DEBT_PRESSURE_TRIGGER = 1.0;
constexpr int FRONTIER_DEBT_PROBE_BUDGET = 3;        // max(2, round(sqrt(36) / 2))
constexpr int COLUMN_CHECKPOINT_MIN_AGE = ROWS, COLUMN_CHECKPOINT_MAX_RETURN = ROWS;
constexpr int COLUMN_CHECKPOINT_SAME_COL_RETURN = std::max(1, ROWS / 2);
constexpr double COLUMN_ENDGAME_BIAS = 0.28, COLUMN_ENDGAME_NEXT_WEIGHT = 0.55;
constexpr double COLUMN_ENDGAME_TERMINAL_WEIGHT = 0.12;
constexpr int GRAPH_TOUR_MAX_PARENTS = 9;
constexpr double GRAPH_CHECKPOINT_MIN_GAIN = 1.60, GRAPH_CHECKPOINT_UNSEEN_PENALTY = 0.25;
constexpr double GRAPH_REGION_EXPOSURE_WEIGHT = 2.15, GRAPH_ENDGAME_SWITCH_MARGIN = 1.25;
constexpr int ALL = COLS * ROWS;

const char* DIR_NAMES[4] = {"E", "N", "W", "S"};
static const int DIR_DC[4] = {1, 0, -1, 0}, DIR_DR[4] = {0, 1, 0, -1};

bool inside(Cell c) { return c.first >= 0 && c.first < COLS && c.second >= 0 && c.second < ROWS; }
Cell neighbor(Cell c, int d) { return {c.first + DIR_DC[d], c.second + DIR_DR[d]}; }
int direction_between(Cell a, Cell b) {
  for (int d = 0; d < 4; d++)
    if (DIR_DC[d] == b.first - a.first && DIR_DR[d] == b.second - a.second) return d;
  return -1;
}
std::string cardinal_name(Cell c) {
  char b[28];
  snprintf(b, sizeof b, "c%dr%d", c.first + 1, c.second + 1);
  return b;
}
static int mod4(int x) { return ((x % 4) + 4) % 4; }
static int turn_steps_from_heading(int h, int d) { int k = mod4(d - h); return k == 2 ? 2 : (k == 1 || k == 3 ? 1 : 0); }
static int relative_direction_rank(int ref, int d) { int k = mod4(d - ref); return k == 0 ? 0 : (k == 1 ? 1 : (k == 3 ? 2 : 3)); }
int coverage_sweep_rank(Cell c) { int row = (c.first % 2 == 0) ? c.second : ROWS - 1 - c.second; return c.first * ROWS + row; }
static int known_end_manhattan(Cell c) { return abs(c.first - KNOWN_END_CELL.first) + abs(c.second - KNOWN_END_CELL.second); }
static const char* N(Cell c) { static char buf[4][28]; static int k = 0; k = (k + 1) % 4; snprintf(buf[k], sizeof buf[k], "c%dr%d", c.first + 1, c.second + 1); return buf[k]; }

// ---------------------------------------------------------------------------- policy
Policy::Policy(Cell entry, int entry_dir) : current_cell(entry), arrival_dir_for_decision(entry_dir) {
  memset(walls, -1, sizeof walls);
  for (int r = 0; r < ROWS; r++) { walls[0][r][DIR_W] = 1; walls[COLS - 1][r][DIR_E] = 1; }
  for (int c = 0; c < COLS; c++) { walls[c][0][DIR_S] = 1; walls[c][ROWS - 1][DIR_N] = 1; }
  dfs_stack.push_back(entry);
}

void Policy::logf(const char* fmt, ...) {
  if (!log) return;
  char b[300];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(b, sizeof b, fmt, ap);
  va_end(ap);
  log(b);
}

void Policy::set_wall(Cell c, int d, bool w) {
  if (!inside(c)) return;
  if (wall(c, d) != (w ? 1 : 0)) route_cache.clear();
  wall(c, d) = w ? 1 : 0;
  Cell nb = neighbor(c, d);
  if (inside(nb)) wall(nb, (d + 2) % 4) = w ? 1 : 0;
}

bool Policy::is_seen_dead_end(Cell c, int entry_dir) {
  int back = (entry_dir + 2) % 4;
  for (int k = 0; k < 4; k++)
    if (k != back && wall(c, k) != 1) return false;
  return true;
}

bool Policy::endgame_frontier_active() const { return int(visited.size()) >= ENDGAME_START_VISITED; }

std::vector<std::pair<int, Cell>> Policy::open_unvisited_neighbors(Cell c, int ref) {
  std::vector<std::pair<int, Cell>> ch;
  for (int d = 0; d < 4; d++) {
    Cell nb = neighbor(c, d);
    if (inside(nb) && wall(c, d) == 0 && !visited.count(nb)) ch.push_back({d, nb});
  }
  int nv = int(visited.size());
  if (nv < ALL - 1) {
    auto avail = frontier_edges();
    bool other = false;
    for (auto& e : avail) other |= e.child != KNOWN_END_CELL;
    if (other) ch.erase(std::remove_if(ch.begin(), ch.end(), [](auto& it) { return it.second == KNOWN_END_CELL; }), ch.end());
  }
  auto key = [&](const std::pair<int, Cell>& it) {
    // a SIDE pocket whose far wall is known (one cell deep) is cheapest now: in and straight back out
    bool pocket = it.first != ref && wall(it.second, it.first) == 1;
    return std::make_tuple(it.second == KNOWN_END_CELL && nv < ALL - 1 ? 1 : 0,
                           prior_map && leads_to_exit(c, it.first) ? 1 : 0,
                           pocket ? 0 : 1,
                           (shallow_first && it.first == ref && is_seen_dead_end(it.second, it.first)) ? 0 : 1,
                           coverage_sweep_rank(it.second), relative_direction_rank(ref, it.first),
                           turn_steps_from_heading(ref, it.first));
  };
  std::stable_sort(ch.begin(), ch.end(), [&](auto& a, auto& b) { return key(a) < key(b); });
  return ch;
}

// true if the exit can be reached from neighbor(from, d) without passing back through `from` (unknown walls = open)
bool Policy::leads_to_exit(Cell from, int d) {
  Cell start = neighbor(from, d);
  if (!inside(start)) return false;
  std::set<Cell> seen{from, start};
  std::deque<Cell> q{start};
  while (!q.empty()) {
    Cell c = q.front();
    q.pop_front();
    if (c == KNOWN_END_CELL) return true;
    for (int k = 0; k < 4; k++) {
      Cell n = neighbor(c, k);
      if (!inside(n) || wall(c, k) == 1 || seen.count(n)) continue;
      seen.insert(n);
      q.push_back(n);
    }
  }
  return false;
}

static bool bfs(const Policy& P, Cell start, Cell goal, bool visited_only, std::vector<Cell>& path) {
  path.clear();
  if (start == goal) return true;
  if (visited_only && (!P.visited.count(start) || !P.visited.count(goal))) return false;
  std::deque<Cell> q{start};
  std::map<Cell, Cell> prev;
  prev[start] = start;
  bool found = false;
  while (!q.empty() && !found) {
    Cell cur = q.front();
    q.pop_front();
    for (int d = 0; d < 4; d++) {
      if (P.walls[cur.first][cur.second][d] != 0) continue;
      Cell nb = neighbor(cur, d);
      if (!inside(nb) || (visited_only && !P.visited.count(nb)) || prev.count(nb)) continue;
      prev[nb] = cur;
      if (nb == goal) { found = true; break; }
      q.push_back(nb);
    }
  }
  if (!prev.count(goal)) return false;
  for (Cell cur = goal; cur != start; cur = prev[cur]) path.push_back(cur);
  std::reverse(path.begin(), path.end());
  return true;
}
bool Policy::bfs_path(Cell s, Cell g, std::vector<Cell>& p) { return bfs(*this, s, g, false, p); }
bool Policy::bfs_path_visited(Cell s, Cell g, std::vector<Cell>& p) { return bfs(*this, s, g, true, p); }

std::vector<Edge> Policy::frontier_edges() {
  std::vector<Edge> out;
  for (const Cell& p : visited)
    for (int d = 0; d < 4; d++) {
      if (wall(p, d) != 0) continue;
      Cell ch = neighbor(p, d);
      if (inside(ch) && !visited.count(ch)) out.push_back({p, d, ch});
    }
  if (int(visited.size()) < ALL - 1) {
    std::vector<Edge> unfinished;
    for (auto& e : out) if (e.child != KNOWN_END_CELL) unfinished.push_back(e);
    if (!unfinished.empty()) return unfinished;
  }
  return out;
}

void Policy::sync_frontier_births() {
  std::set<std::pair<Cell, Cell>> active;
  for (auto& e : frontier_edges()) active.insert({e.parent, e.child});
  int vc = int(visited.size());
  for (auto& e : active) frontier_birth_visit.emplace(e, vc);
  for (auto it = frontier_birth_visit.begin(); it != frontier_birth_visit.end();)
    it = active.count(it->first) ? std::next(it) : frontier_birth_visit.erase(it);
}

double Policy::path_motion_cost(Cell start, const std::vector<Cell>& path, int ref, int* final_dir) {
  double cost = 0;
  Cell cur = start;
  int prev = ref;
  for (const Cell& nxt : path) {
    int dir = direction_between(cur, nxt);
    cost += 1.0;
    int delta = mod4(dir - prev);
    if (delta == 1 || delta == 3) cost += FRONTIER_TURN_90_COST;
    else if (delta == 2) cost += FRONTIER_UTURN_COST;
    prev = dir;
    cur = nxt;
  }
  if (final_dir) *final_dir = prev;
  return cost;
}

void Policy::frontier_debt_economics(Cell from, Cell parent, int dir, Cell child, const std::vector<Cell>& path,
                                     int local_rank, int vc, int& age, int& lag, double& travel, double& detour,
                                     double& pressure) {
  auto it = frontier_birth_visit.find({parent, child});
  int birth = it == frontier_birth_visit.end() ? vc : it->second;
  age = vc - birth;
  lag = local_rank - coverage_sweep_rank(child);
  int final_dir;
  travel = path_motion_cost(from, path, arrival_dir_for_decision, &final_dir);
  int turn = turn_steps_from_heading(final_dir, dir);
  double turn_cost = turn == 2 ? FRONTIER_UTURN_COST : (turn == 1 ? FRONTIER_TURN_90_COST : 0.0);
  detour = FRONTIER_DEBT_RETURN_WEIGHT * travel + turn_cost + FRONTIER_DEBT_SWITCH_COST;
  pressure = FRONTIER_DEBT_AGE_WEIGHT * age + FRONTIER_DEBT_SWEEP_WEIGHT * std::max(0, lag) - detour;
}

double Policy::graph_known_route_cost(Cell a, Cell b) {
  if (a == b) return 0.0;
  if (route_cache_visited != visited.size()) { route_cache.clear(); route_cache_visited = visited.size(); }
  auto hit = route_cache.find({a, b});
  if (hit != route_cache.end()) return hit->second;
  double v = graph_known_route_cost_raw(a, b);
  route_cache[{a, b}] = v;
  return v;
}

double Policy::graph_known_route_cost_raw(Cell a, Cell b) {
  std::vector<Cell> path;
  if (!bfs_path_visited(a, b, path)) return INFINITY;
  double cost = double(path.size());
  int previous = -1;
  Cell at = a;
  for (const Cell& nxt : path) {
    int mv = direction_between(at, nxt);
    if (previous >= 0) {
      int delta = mod4(mv - previous);
      if (delta == 2) cost += FRONTIER_UTURN_COST;
      else if (delta == 1 || delta == 3) cost += FRONTIER_TURN_90_COST;
    }
    previous = mv;
    at = nxt;
  }
  return cost;
}

bool Policy::graph_frontier_tour_cost(Cell from, Cell first_parent, const std::vector<Edge>& fl, double& out) {
  std::set<Cell> ps;
  for (auto& e : fl) if (e.child != KNOWN_END_CELL) ps.insert(e.parent);
  std::vector<Cell> parents(ps.begin(), ps.end());
  int n = int(parents.size());
  auto fit = std::find(parents.begin(), parents.end(), first_parent);
  if (!n || fit == parents.end() || n > GRAPH_TOUR_MAX_PARENTS) return false;
  int first = int(fit - parents.begin());
  std::vector<std::vector<double>> inter(n, std::vector<double>(n));
  for (int i = 0; i < n; i++) for (int j = 0; j < n; j++) inter[i][j] = graph_known_route_cost(parents[i], parents[j]);
  std::vector<double> entry(n);
  for (int i = 0; i < n; i++) entry[i] = graph_known_route_cost(from, parents[i]);
  if (!std::isfinite(entry[first])) return false;
  std::vector<Cell> terminal_parents;
  for (auto& e : frontier_edges()) if (e.child == KNOWN_END_CELL) terminal_parents.push_back(e.parent);
  std::vector<double> terminal(n);
  for (int i = 0; i < n; i++) {
    if (!terminal_parents.empty()) {
      double best = INFINITY;
      for (auto& ep : terminal_parents) best = std::min(best, graph_known_route_cost(parents[i], ep) + 1.0);
      terminal[i] = best;
    } else {
      terminal[i] = double(known_end_manhattan(parents[i]));
    }
  }
  std::vector<double> memo(size_t(n) << n, NAN);
  std::function<double(int, int)> solve = [&](int here, int mask) -> double {
    if (!mask) return terminal[here];
    double& m = memo[(size_t(here) << n) | size_t(mask)];
    if (!std::isnan(m)) return m;
    double best = INFINITY;
    for (int j = 0; j < n; j++)
      if (mask & (1 << j)) {
        double c = inter[here][j] + solve(j, mask ^ (1 << j));
        if (c < best) best = c;
      }
    return m = best;
  };
  out = entry[first] + solve(first, ((1 << n) - 1) ^ (1 << first));
  return true;
}

bool Policy::choose_column_checkpoint(Cell from, const std::vector<std::pair<int, Cell>>& local, Decision& out) {
  if (local.empty() || endgame_frontier_active()) return false;
  if (has_probe || route_mode) return false;
  Cell lc = local[0].second;
  if (lc.first <= from.first) return false;
  sync_frontier_births();
  auto all = frontier_edges();
  double local_tour;
  if (!graph_frontier_tour_cost(from, from, all, local_tour)) return false;
  int vc = int(visited.size());
  bool have = false;
  std::tuple<double, double, int, int> best_key;
  Decision sel;
  int sel_gap = 0;
  std::set<Cell> dp;
  for (auto& e : all) dp.insert(e.parent);
  int distinct_parents = int(dp.size());
  for (auto& e : all) {
    if (e.parent == from || e.child == KNOWN_END_CELL) continue;
    if (e.child.first >= lc.first) continue;
    auto it = frontier_birth_visit.find({e.parent, e.child});
    int age = vc - (it == frontier_birth_visit.end() ? vc : it->second);
    if (age < COLUMN_CHECKPOINT_MIN_AGE) continue;
    std::vector<Cell> path;
    if (!bfs_path_visited(from, e.parent, path) || path.empty()) continue;
    int gap = lc.first - e.child.first;
    int limit = gap >= 2 ? COLUMN_CHECKPOINT_MAX_RETURN : COLUMN_CHECKPOINT_SAME_COL_RETURN;
    if (int(path.size()) > limit) continue;
    double old_tour;
    if (!graph_frontier_tour_cost(from, e.parent, all, old_tour)) continue;
    double travel = path_motion_cost(from, path, arrival_dir_for_decision);
    int unknown = 0;
    for (int d = 0; d < 4; d++) if (inside(neighbor(e.child, d)) && wall(e.child, d) == -1) unknown++;
    int lead = std::max(0, known_end_manhattan(e.child) - known_end_manhattan(lc));
    double coverage_left = (ALL - vc) / double(ALL);
    double exposure_credit = 0.85 * lead * coverage_left;
    int forward_columns = std::max(0, COLS - 1 - lc.first);
    double exposure_region = 0.0;
    if (distinct_parents == 2 && gap >= 2 && lead >= 2) exposure_region = GRAPH_REGION_EXPOSURE_WEIGHT * forward_columns * coverage_left;
    double gain = local_tour - old_tour + exposure_credit + exposure_region - GRAPH_CHECKPOINT_UNSEEN_PENALTY * unknown;
    if (gain < GRAPH_CHECKPOINT_MIN_GAIN) continue;
    auto key = std::make_tuple(-gain, travel, -age, coverage_sweep_rank(e.child));
    if (!have || key < best_key) {
      have = true;
      best_key = key;
      sel = Decision{};
      sel.parent = e.parent; sel.dir = e.dir; sel.child = e.child; sel.path = path; sel.age = age;
      sel.lag = coverage_sweep_rank(lc) - coverage_sweep_rank(e.child); sel.pressure = gain;
      sel_gap = gap;
    }
  }
  if (!have) return false;
  logf("GRAPH-CHECKPOINT at=%s next=%s older=%s age=%d columns=%d knownMoves=%d gain=%.2f", N(from), N(lc),
       N(sel.child), sel.age, sel_gap, int(sel.path.size()), sel.pressure);
  out = sel;
  return true;
}

bool Policy::choose_frontier_debt_preemption(Cell from, const std::vector<std::pair<int, Cell>>& local, Decision& out) {
  if (endgame_frontier_active() || local.empty()) return false;
  sync_frontier_births();
  int local_rank = coverage_sweep_rank(local[0].second);
  int vc = int(visited.size());
  struct El { std::tuple<double, double, int, int, int> key; Decision d; };
  std::vector<El> eligible;
  for (auto& e : frontier_edges()) {
    if (e.parent == from) continue;
    if (e.child == KNOWN_END_CELL && vc < ALL - 1) continue;
    std::vector<Cell> path;
    if (!bfs_path_visited(from, e.parent, path) || int(path.size()) < FRONTIER_DEBT_MIN_RETURN) continue;
    int age, lag;
    double travel, detour, pressure;
    frontier_debt_economics(from, e.parent, e.dir, e.child, path, local_rank, vc, age, lag, travel, detour, pressure);
    if (age < FRONTIER_DEBT_MIN_AGE) continue;
    El el;
    el.key = std::make_tuple(-pressure, detour, -age, coverage_sweep_rank(e.child),
                             relative_direction_rank(arrival_dir_for_decision, e.dir));
    el.d.parent = e.parent; el.d.dir = e.dir; el.d.child = e.child; el.d.path = path; el.d.age = age;
    el.d.lag = lag; el.d.pressure = pressure; el.d.detour = detour;
    eligible.push_back(el);
  }
  if (eligible.empty()) return false;
  std::stable_sort(eligible.begin(), eligible.end(), [](const El& a, const El& b) { return a.key < b.key; });
  if (eligible[0].d.pressure < FRONTIER_DEBT_PRESSURE_TRIGGER) return false;
  out = eligible[0].d;
  return true;
}

void Policy::start_frontier_debt_probe(Cell from, const Decision& d) {
  has_probe = true;
  probe = {d.parent, d.dir, d.child, int(visited.size()), FRONTIER_DEBT_PROBE_BUDGET};
  logf("FRONTIER-DEBT-WARNING at=%s candidate=%s age=%d pressure=%.1f probe=%d new cells", N(from), N(d.child), d.age,
       d.pressure, FRONTIER_DEBT_PROBE_BUDGET);
}

bool Policy::update_frontier_debt_probe(Cell from, const std::vector<std::pair<int, Cell>>& local, Action& out) {
  if (!has_probe) return false;
  sync_frontier_births();
  Cell parent = probe.parent, child = probe.child;
  bool active = false;
  for (auto& e : frontier_edges()) active |= (e.parent == parent && e.child == child);
  int discovered = int(visited.size()) - probe.start_visits;
  if (!active) { has_probe = false; return false; }
  if (discovered >= probe.budget && local.empty()) { has_probe = false; return false; }
  if (endgame_frontier_active()) { has_probe = false; return false; }
  if (discovered < probe.budget) return false;
  std::vector<Cell> path;
  if (!bfs_path_visited(from, parent, path) || path.empty()) { has_probe = false; return false; }
  int local_rank = !local.empty() ? coverage_sweep_rank(local[0].second) : coverage_sweep_rank(from);
  int age, lag;
  double travel, detour, pressure;
  frontier_debt_economics(from, parent, probe.dir, child, path, local_rank, int(visited.size()), age, lag, travel,
                          detour, pressure);
  int pdir = probe.dir;
  has_probe = false;
  if (pressure < FRONTIER_DEBT_PRESSURE_TRIGGER) {
    logf("FRONTIER-DEBT-PROBE-DEFER at=%s candidate=%s pressure=%.1f", N(from), N(child), pressure);
    return false;
  }
  Decision d;
  d.parent = parent; d.dir = pdir; d.child = child; d.path = path; d.age = age; d.lag = lag;
  d.pressure = pressure; d.detour = detour;
  return arm_frontier_debt_route(from, d, out);
}

bool Policy::arm_frontier_debt_route(Cell from, const Decision& d, Action& out) {
  if (d.path.empty()) return false;
  route_mode = 'F';
  has_route_child = true;
  route_frontier_child = d.child;
  has_route_restore = false;
  has_debt_child = true;
  debt_route_child = d.child;
  route_queue.assign(d.path.begin() + 1, d.path.end());
  logf("FRONTIER-DEBT-PREEMPT %s -> %s (%d known moves), then %s", N(from), N(d.parent), int(d.path.size()), N(d.child));
  out = Action::move(direction_between(from, d.path[0]), d.path[0], ROUTE);
  return true;
}

double Policy::frontier_candidate_score(Cell from, int ref, const Edge& cand, const std::vector<Edge>& all) {
  std::vector<Cell> path_here;
  if (!bfs_path_visited(from, cand.parent, path_here)) return INFINITY;
  double score = path_motion_cost(from, path_here, ref) + 1.0;
  int siblings = 0;
  for (auto& e : all) siblings += e.parent == cand.parent;
  score -= 0.10 * std::max(0, siblings - 1);
  double best_future = INFINITY;
  bool any = false;
  int return_ref = (cand.dir + 2) % 4;
  for (auto& e : all) {
    if (e.parent == cand.parent && e.dir == cand.dir && e.child == cand.child) continue;
    std::vector<Cell> p2;
    if (!bfs_path_visited(cand.parent, e.parent, p2)) continue;
    best_future = std::min(best_future, path_motion_cost(cand.parent, p2, return_ref) + 1.0);
    any = true;
  }
  if (any) score += FRONTIER_LOOKAHEAD_WEIGHT * best_future;
  double completion = double(visited.size()) / double(ALL);
  score += FRONTIER_END_WEIGHT_MAX * completion * completion * known_end_manhattan(cand.child);
  return score;
}

bool Policy::choose_travel_aware_frontier(Cell from, int ref, Edge& out_e, std::vector<Cell>& out_path, double& out_score) {
  auto all = frontier_edges();
  struct C { std::tuple<double, int, int, int> key; Edge e; std::vector<Cell> path; double score; };
  std::vector<C> cands;
  int nv = int(visited.size());
  for (auto& e : all) {
    std::vector<Cell> ph;
    if (!bfs_path_visited(from, e.parent, ph)) continue;
    double s = frontier_candidate_score(from, ref, e, all);
    cands.push_back({std::make_tuple(s, e.child == KNOWN_END_CELL && nv < ALL - 1 ? 1 : 0, coverage_sweep_rank(e.child),
                                     relative_direction_rank(ref, e.dir)), e, ph, s});
  }
  if (cands.empty()) return false;
  std::stable_sort(cands.begin(), cands.end(), [](const C& a, const C& b) { return a.key < b.key; });
  out_e = cands[0].e;
  out_path = cands[0].path;
  out_score = cands[0].score;
  return true;
}

bool Policy::deepest_dfs_frontier(const std::vector<Cell>& stack, int ref, int& idx, Edge& out) {
  auto all = frontier_edges();
  int nv = int(visited.size());
  for (int i = int(stack.size()) - 2; i >= 0; i--) {
    std::vector<Edge> opts;
    for (auto& e : all) if (e.parent == stack[i]) opts.push_back(e);
    if (opts.empty()) continue;
    auto key = [&](const Edge& e) {
      return std::make_tuple(e.child == KNOWN_END_CELL && nv < ALL - 1 ? 1 : 0, coverage_sweep_rank(e.child),
                             relative_direction_rank(ref, e.dir));
    };
    std::stable_sort(opts.begin(), opts.end(), [&](const Edge& a, const Edge& b) { return key(a) < key(b); });
    idx = i;
    out = opts[0];
    return true;
  }
  return false;
}

bool Policy::choose_exhausted_frontier(Cell from, int ref, const std::vector<Cell>& stack, Decision& out) {
  Edge g{};
  std::vector<Cell> gpath;
  double gscore = 0;
  bool have_global = choose_travel_aware_frontier(from, ref, g, gpath, gscore);
  int idx;
  Edge pe{};
  if (!deepest_dfs_frontier(stack, ref, idx, pe)) {
    if (!have_global) return false;
    out = Decision{};
    out.kind = 'R'; out.parent = g.parent; out.dir = g.dir; out.child = g.child; out.path = gpath;
    out.pressure = gscore; out.has_restore = false; out.reason = "global-no-dfs-frontier";
    return true;
  }
  std::vector<Cell> ppath;
  if (!bfs_path_visited(from, pe.parent, ppath)) ppath.clear();
  auto all = frontier_edges();
  double pscore = frontier_candidate_score(from, ref, pe, all);
  Decision sel;
  sel.kind = 'R'; sel.parent = pe.parent; sel.dir = pe.dir; sel.child = pe.child; sel.path = ppath; sel.pressure = pscore;
  sel.has_restore = true;
  sel.restore.assign(stack.begin(), stack.begin() + idx + 1);
  sel.reason = "dfs-preferred";
  if (have_global) {
    bool same = g.parent == pe.parent && g.dir == pe.dir && g.child == pe.child;
    if (!same && gscore + FRONTIER_SWITCH_MARGIN < pscore) {
      sel.parent = g.parent; sel.dir = g.dir; sel.child = g.child; sel.path = gpath; sel.pressure = gscore;
      sel.has_restore = false;
      sel.restore.clear();
      sel.reason = "travel-score-switch";
    }
  }
  if (sel.reason == "dfs-preferred") {
    int tree_edges = (int(stack.size()) - 1) - idx;
    int saving = tree_edges - int(sel.path.size());
    if (saving < FRONTIER_SHORTCUT_MIN_SAVING) {
      if (stack.size() > 1) {
        Cell target = stack[stack.size() - 2];
        out = Decision{};
        out.kind = 'B';
        out.dir = direction_between(from, target);
        out.target = target;
        out.pressure = pscore;
        return true;
      }
      return false;
    }
    char b[40];
    snprintf(b, sizeof b, "dfs-loop-shortcut-%d", saving);
    sel.reason = b;
  }
  out = sel;
  return true;
}

bool Policy::choose_global_frontier(Cell from, Edge& out_e, std::vector<Cell>& out_path) {
  auto fl = frontier_edges();
  if (fl.empty()) return false;
  int earliest = COLS;
  for (auto& e : fl) earliest = std::min(earliest, e.child.first);
  int nv = int(visited.size());
  struct C { std::tuple<int, double, int, int, int> key; Edge e; std::vector<Cell> path; };
  std::vector<C> cands;
  for (auto& e : fl) {
    std::vector<Cell> path;
    if (!bfs_path_visited(from, e.parent, path)) continue;
    int approach;
    double access = path_motion_cost(from, path, arrival_dir_for_decision, &approach);
    int et = mod4(e.dir - approach);
    double entry_cost = et == 2 ? FRONTIER_UTURN_COST : ((et == 1 || et == 3) ? FRONTIER_TURN_90_COST : 0.0);
    double best_next = INFINITY;
    bool any = false;
    for (auto& o : fl) {
      if (o.parent == e.parent && o.dir == e.dir && o.child == e.child) continue;
      std::vector<Cell> fp;
      if (bfs_path_visited(e.parent, o.parent, fp)) {
        best_next = std::min(best_next, path_motion_cost(e.parent, fp, (e.dir + 2) % 4) + 1.0);
        any = true;
      }
    }
    double score = access + 1.0 + entry_cost;
    if (any) {
      score += COLUMN_ENDGAME_NEXT_WEIGHT * best_next;
      score -= COLUMN_ENDGAME_TERMINAL_WEIGHT * known_end_manhattan(e.child);
    }
    score += COLUMN_ENDGAME_BIAS * (e.child.first - earliest);
    cands.push_back({std::make_tuple(e.child == KNOWN_END_CELL && nv < ALL - 1 ? 1 : 0, score, e.child.first,
                                     coverage_sweep_rank(e.child), relative_direction_rank(arrival_dir_for_decision, e.dir)),
                     e, path});
  }
  if (cands.empty()) return false;
  std::stable_sort(cands.begin(), cands.end(), [](const C& a, const C& b) { return a.key < b.key; });
  Edge legacy = cands[0].e;
  std::vector<Cell> legacy_path = cands[0].path;
  if (fl.size() > 1) {
    double baseline;
    if (graph_frontier_tour_cost(from, legacy.parent, fl, baseline)) {
      struct S { double cost; int rank; Edge e; std::vector<Cell> path; };
      std::vector<S> scored;
      for (auto& e : fl) {
        double tc;
        if (!graph_frontier_tour_cost(from, e.parent, fl, tc)) continue;
        std::vector<Cell> path;
        if (!bfs_path_visited(from, e.parent, path)) continue;
        scored.push_back({tc, coverage_sweep_rank(e.child), e, path});
      }
      if (!scored.empty()) {
        std::stable_sort(scored.begin(), scored.end(), [](const S& a, const S& b) {
          return std::make_tuple(a.cost, a.rank) < std::make_tuple(b.cost, b.rank);
        });
        auto& b = scored[0];
        if (b.cost + GRAPH_ENDGAME_SWITCH_MARGIN < baseline && b.e.parent != legacy.parent) {
          logf("GRAPH-ENDGAME-ORDER at=%s chosen=%s tourSaved=%.2f", N(from), N(b.e.child), baseline - b.cost);
          out_e = b.e;
          out_path = b.path;
          return true;
        }
      }
    }
  }
  out_e = legacy;
  out_path = legacy_path;
  return true;
}

Action Policy::start_exhausted_frontier_plan(Cell from, int ref, const std::vector<Cell>& stack) {
  Decision d;
  if (!choose_exhausted_frontier(from, ref, stack, d)) return Action::of('F');
  if (d.kind == 'B') return Action::move(d.dir, d.target, BACKTRACK);
  if (d.path.empty()) {
    if (d.has_restore) dfs_stack = d.restore; else dfs_stack = {from};
    has_route_restore = false;
    logf("FRONTIER-DESCEND %s -> %s reason=%s", N(from), N(d.child), d.reason.c_str());
    return Action::move(d.dir, d.child, DESCEND);
  }
  has_debt_child = false;
  route_mode = 'F';
  has_route_child = true;
  route_frontier_child = d.child;
  has_route_restore = d.has_restore;
  route_stack_restore = d.restore;
  route_queue.assign(d.path.begin(), d.path.end());
  logf("FRONTIER-TRAVEL %s -> %s (%d known moves), then %s reason=%s", N(from), N(d.parent), int(d.path.size()),
       N(d.child), d.reason.c_str());
  Cell nxt = route_queue.front();
  route_queue.pop_front();
  return Action::move(direction_between(from, nxt), nxt, ROUTE);
}

Action Policy::start_frontier_plan(Cell from) {
  has_debt_child = false;
  Edge e{};
  std::vector<Cell> path;
  if (!choose_global_frontier(from, e, path)) return Action::of('F');
  if (path.empty()) {
    has_route_restore = false;
    dfs_stack = {from};
    logf("ENDGAME-DESCEND %s -> %s", N(from), N(e.child));
    return Action::move(e.dir, e.child, DESCEND);
  }
  route_mode = 'F';
  has_route_child = true;
  route_frontier_child = e.child;
  has_route_restore = false;
  route_queue.assign(path.begin(), path.end());
  Cell nxt = route_queue.front();
  route_queue.pop_front();
  logf("ENDGAME-ROUTE %s -> %s (%d known moves), then %s", N(from), N(e.parent), int(path.size()), N(e.child));
  return Action::move(direction_between(from, nxt), nxt, ROUTE);
}

Action Policy::plan_after_known_arrival(int ref) {
  Cell c = current_cell;
  auto choices = open_unvisited_neighbors(c, ref);
  if (!choices.empty()) {
    Decision cp;
    if (choose_column_checkpoint(c, choices, cp)) {
      Action a;
      if (arm_frontier_debt_route(c, cp, a)) return Action::move(a.dir, a.target, ROUTE);
    }
    return Action::move(choices[0].first, choices[0].second, DESCEND);
  }
  if (endgame_frontier_active()) return start_frontier_plan(c);
  std::vector<Cell> stack = dfs_stack;
  return start_exhausted_frontier_plan(c, ref, stack);
}

Action Policy::plan_after_rolling_descend(Cell target, Cell parent, int arrival_dir) {
  if (int(visited.size()) >= ALL) return Action::of('F');
  auto choices = open_unvisited_neighbors(target, arrival_dir);
  Action pa;
  if (update_frontier_debt_probe(target, choices, pa)) return pa;
  if (!choices.empty()) {
    Decision cp;
    if (choose_column_checkpoint(target, choices, cp)) {
      Action a;
      if (arm_frontier_debt_route(target, cp, a)) return a;
    }
    if (!has_probe) {
      Decision debt;
      if (choose_frontier_debt_preemption(target, choices, debt)) start_frontier_debt_probe(target, debt);
    }
    if (choices.size() > 1) {
      std::string opts;
      for (size_t k = 0; k < choices.size(); k++) {
        char b[48];
        snprintf(b, sizeof b, "%s%s(sweep=%d)", k ? ", " : "", N(choices[k].second), coverage_sweep_rank(choices[k].second));
        opts += b;
      }
      logf("BRANCH %s: [%s] -> %s first", N(target), opts.c_str(), N(choices[0].second));
    }
    return Action::move(choices[0].first, choices[0].second, DESCEND);
  }
  return Action::move(direction_between(target, parent), parent, BACKTRACK);
}

Action Policy::finish_route_arrival() {
  if (route_mode == 'F') {
    bool hc = has_route_child;
    Cell child = route_frontier_child;
    bool hr = has_route_restore;
    std::vector<Cell> restore = route_stack_restore;
    route_mode = 0;
    has_route_child = false;
    has_route_restore = false;
    route_queue.clear();
    if (!hc || visited.count(child)) return start_frontier_plan(current_cell);
    int dir = direction_between(current_cell, child);
    if (dir < 0 || wall(current_cell, dir) != 0) {
      logf("FRONTIER-EDGE-INVALID at %s; replanning", N(current_cell));
      return start_frontier_plan(current_cell);
    }
    if (hr) dfs_stack = restore; else dfs_stack = {current_cell};
    if (has_debt_child && debt_route_child == child) {
      logf("FRONTIER-DEBT-SERVICE %s -> %s", N(current_cell), N(child));
      has_debt_child = false;
    }
    return Action::move(dir, child, DESCEND);
  }
  route_mode = 0;
  has_route_child = false;
  route_queue.clear();
  return Action::of('D');
}

Action Policy::start() { return plan_after_known_arrival(arrival_dir_for_decision); }

Action Policy::arrived(Cell cell, int travel_dir, Kind kind, bool) {
  Cell source = neighbor(cell, (travel_dir + 2) % 4);
  set_wall(source, travel_dir, false);
  current_cell = cell;
  arrival_dir_for_decision = travel_dir;
  if (kind == DESCEND) {
    dfs_stack.push_back(cell);
    sync_frontier_births();
    return plan_after_rolling_descend(cell, source, travel_dir);
  }
  if (kind == BACKTRACK) {
    if (dfs_stack.size() > 1) dfs_stack.pop_back();
    return plan_after_known_arrival(travel_dir);
  }
  if (route_mode == 'E') {
    if (!route_queue.empty()) {
      Cell nxt = route_queue.front();
      route_queue.pop_front();
      return Action::move(direction_between(cell, nxt), nxt, ROUTE);
    }
    route_mode = 0;
    return Action::of('D');
  }
  if (!route_queue.empty()) {
    Cell nxt = route_queue.front();
    route_queue.pop_front();
    return Action::move(direction_between(cell, nxt), nxt, ROUTE);
  }
  return finish_route_arrival();
}

Action Policy::route_to_end() {
  exploration_finished = true;
  std::vector<Cell> path;
  if (!bfs_path(current_cell, KNOWN_END_CELL, path)) return Action::of('N');
  route_mode = 'E';
  route_queue.assign(path.begin(), path.end());
  if (route_queue.empty()) return Action::of('D');
  Cell nxt = route_queue.front();
  route_queue.pop_front();
  return Action::move(direction_between(current_cell, nxt), nxt, ROUTE);
}

}  // namespace maze
