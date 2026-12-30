// Maze exploration DECISION logic - port of controllers/perabot_main/maze_policy.py, which is
// itself the simulation-round main_controller.py logic. Same constants, scoring and messages.
#pragma once
#include <Arduino.h>

#include <deque>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <utility>
#include <vector>

namespace maze {

#ifndef MAZE_COLS
#define MAZE_COLS 9           // columns = across; practice build m4test: 4
#endif
#ifndef MAZE_ROWS
#define MAZE_ROWS 4           // rows = depth from the entry; practice build m4test: 5
#endif
constexpr int COLS = MAZE_COLS, ROWS = MAZE_ROWS;
enum { DIR_E, DIR_N, DIR_W, DIR_S };
extern const char* DIR_NAMES[4];

using Cell = std::pair<int, int>;              // (column, row), like the Python tuples
const Cell KNOWN_END_CELL{COLS - 1, ROWS - 1};

bool inside(Cell c);
Cell neighbor(Cell c, int d);
int direction_between(Cell a, Cell b);
std::string cardinal_name(Cell c);
int coverage_sweep_rank(Cell c);

enum Kind { DESCEND, BACKTRACK, ROUTE };
struct Action {
  char type = 'F';           // 'M' move, 'F' finish exploration, 'D' done, 'N' none (no route)
  int dir = 0;
  Cell target{0, 0};
  Kind kind = DESCEND;
  static Action move(int d, Cell t, Kind k) { Action a; a.type = 'M'; a.dir = d; a.target = t; a.kind = k; return a; }
  static Action of(char t) { Action a; a.type = t; return a; }
};

struct Edge { Cell parent; int dir; Cell child; };

class Policy {
 public:
  std::function<void(const std::string&)> log;
  int8_t walls[COLS][ROWS][4];                 // -1 unknown (None), 0 open (False), 1 wall (True)
  std::set<Cell> visited;
  std::vector<Cell> dfs_stack;
  Cell current_cell;
  int arrival_dir_for_decision;
  std::map<std::pair<Cell, Cell>, int> frontier_birth_visit;
  bool exploration_finished = false;
  bool shallow_first = true;
  // 2nd attempt (2026-12-11): walls known from the 1st attempt. At a branch, explore first the side that does NOT
  // lead to the exit, so the walk ends at the exit (tree maze: every corridor twice, the exit path once).
  bool prior_map = false;
  bool leads_to_exit(Cell from, int d);

  Policy(Cell entry_cell, int entry_dir);
  void set_wall(Cell c, int d, bool is_wall);
  int8_t& wall(Cell c, int d) { return walls[c.first][c.second][d]; }
  bool is_seen_dead_end(Cell c, int entry_dir);

  Action start();
  Action arrived(Cell cell, int travel_dir, Kind kind, bool newly_scanned);
  Action route_to_end();
  bool bfs_path(Cell start, Cell goal, std::vector<Cell>& path);

 private:
  struct Probe { Cell parent; int dir; Cell child; int start_visits, budget; };
  struct Decision {
    Cell parent; int dir; Cell child; std::vector<Cell> path;
    int age; double lag, pressure, detour; bool has_restore = false; std::vector<Cell> restore;
    std::string reason; char kind = 'R'; Cell target{0, 0};
  };
  bool has_probe = false;
  Probe probe{};
  char route_mode = 0;                         // 0 none, 'F' frontier, 'E' end
  std::deque<Cell> route_queue;
  bool has_route_child = false;
  Cell route_frontier_child{0, 0};
  bool has_route_restore = false;
  std::vector<Cell> route_stack_restore;
  bool has_debt_child = false;
  Cell debt_route_child{0, 0};

  void logf(const char* fmt, ...);
  bool endgame_frontier_active() const;
  std::vector<std::pair<int, Cell>> open_unvisited_neighbors(Cell c, int reference_dir);
  bool bfs_path_visited(Cell start, Cell goal, std::vector<Cell>& path);
  std::vector<Edge> frontier_edges();
  void sync_frontier_births();
  double path_motion_cost(Cell start, const std::vector<Cell>& path, int reference_dir, int* final_dir = nullptr);
  void frontier_debt_economics(Cell from, Cell parent, int dir, Cell child, const std::vector<Cell>& path,
                               int local_rank, int visit_count, int& age, int& lag, double& travel,
                               double& detour, double& pressure);
  double graph_known_route_cost(Cell a, Cell b);
  double graph_known_route_cost_raw(Cell a, Cell b);
  std::map<std::pair<Cell, Cell>, double> route_cache;   // cleared on any wall change or new visited cell
  size_t route_cache_visited = 0;
  bool graph_frontier_tour_cost(Cell from, Cell first_parent, const std::vector<Edge>& frontiers, double& out);
  bool choose_column_checkpoint(Cell from, const std::vector<std::pair<int, Cell>>& local, Decision& out);
  bool choose_frontier_debt_preemption(Cell from, const std::vector<std::pair<int, Cell>>& local, Decision& out);
  void start_frontier_debt_probe(Cell from, const Decision& d);
  bool update_frontier_debt_probe(Cell from, const std::vector<std::pair<int, Cell>>& local, Action& out);
  bool arm_frontier_debt_route(Cell from, const Decision& d, Action& out);
  double frontier_candidate_score(Cell from, int reference_dir, const Edge& cand, const std::vector<Edge>& all);
  bool choose_travel_aware_frontier(Cell from, int reference_dir, Edge& e, std::vector<Cell>& path, double& score);
  bool deepest_dfs_frontier(const std::vector<Cell>& stack, int reference_dir, int& idx, Edge& e);
  bool choose_exhausted_frontier(Cell from, int reference_dir, const std::vector<Cell>& stack, Decision& out);
  bool choose_global_frontier(Cell from, Edge& e, std::vector<Cell>& path);
  Action start_exhausted_frontier_plan(Cell from, int reference_dir, const std::vector<Cell>& stack);
  Action start_frontier_plan(Cell from);
  Action plan_after_known_arrival(int reference_dir);
  Action plan_after_rolling_descend(Cell target, Cell parent, int arrival_dir);
  Action finish_route_arrival();
};

}  // namespace maze
