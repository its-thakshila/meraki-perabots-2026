"""Maze exploration DECISION logic, ported from the simulation-round main_controller.py.

The functions, constants, scoring and log messages are the original ones; only the
module-level globals became attributes of ExplorationPolicy, and the original
start_maze_move(...) calls became returned actions. Motion is NOT here: maze.py
executes the actions on the real robot (forward, reverse when the next cell is
directly behind, or a 90 degree turn then forward - exactly like start_maze_move).

Action = ("MOVE", direction, target_cell, kind)  kind in DESCEND / BACKTRACK / ROUTE
       | ("FINISH",)                              exploration done, then route_to_end()
"""

import math
from collections import deque
from functools import lru_cache

MAZE_COLS = 9
MAZE_ROWS = 4

KNOWN_END_CELL = (MAZE_COLS - 1, MAZE_ROWS - 1)
ENDGAME_REMAINING_CELLS = 8
ENDGAME_START_VISITED = MAZE_COLS * MAZE_ROWS - ENDGAME_REMAINING_CELLS

MIDGAME_END_BIAS_START_VISITED = 20
MIDGAME_END_BIAS_STOP_VISITED = ENDGAME_START_VISITED

FRONTIER_TURN_90_COST = 0.20
FRONTIER_UTURN_COST = 0.35
FRONTIER_LOOKAHEAD_WEIGHT = 0.55
FRONTIER_END_WEIGHT_MAX = 0.85
FRONTIER_SWITCH_MARGIN = 6.00
FRONTIER_SHORTCUT_MIN_SAVING = 1

FRONTIER_DEBT_MIN_RETURN = 2
FRONTIER_DEBT_MIN_AGE = max(3, int(round(math.sqrt(MAZE_COLS * MAZE_ROWS) - 1)))
FRONTIER_DEBT_AGE_WEIGHT = 0.65
FRONTIER_DEBT_RETURN_WEIGHT = 2.0
FRONTIER_DEBT_SWEEP_WEIGHT = 0.10
FRONTIER_DEBT_SWITCH_COST = FRONTIER_UTURN_COST
FRONTIER_DEBT_PRESSURE_TRIGGER = 1.0
FRONTIER_DEBT_PROBE_BUDGET = max(2, int(round(math.sqrt(MAZE_COLS * MAZE_ROWS) / 2.0)))

COLUMN_CHECKPOINT_MIN_AGE = MAZE_ROWS
COLUMN_CHECKPOINT_MAX_RETURN = MAZE_ROWS
COLUMN_CHECKPOINT_SAME_COL_RETURN = max(1, MAZE_ROWS // 2)
COLUMN_ENDGAME_BIAS = 0.28
COLUMN_ENDGAME_NEXT_WEIGHT = 0.55
COLUMN_ENDGAME_TERMINAL_WEIGHT = 0.12

GRAPH_TOUR_MAX_PARENTS = 9
GRAPH_CHECKPOINT_MIN_GAIN = 1.60
GRAPH_CHECKPOINT_UNSEEN_PENALTY = 0.25
GRAPH_REGION_EXPOSURE_WEIGHT = 2.15
GRAPH_ENDGAME_SWITCH_MARGIN = 1.25

DIR_E, DIR_N, DIR_W, DIR_S = 0, 1, 2, 3
DIR_NAMES = ("E", "N", "W", "S")
DIR_DC = (1, 0, -1, 0)
DIR_DR = (0, 1, 0, -1)


def inside_maze(cell):
    c, r = cell
    return 0 <= c < MAZE_COLS and 0 <= r < MAZE_ROWS


def neighbor(cell, direction):
    c, r = cell
    return c + DIR_DC[direction], r + DIR_DR[direction]


def direction_between(a, b):
    dc = b[0] - a[0]
    dr = b[1] - a[1]
    for d in range(4):
        if DIR_DC[d] == dc and DIR_DR[d] == dr:
            return d
    raise ValueError(f"Cells {a} and {b} are not adjacent")


def cardinal_name(cell):
    return f"c{cell[0] + 1}r{cell[1] + 1}"


def turn_steps_from_heading(heading_dir, direction):
    delta = (direction - heading_dir) % 4
    if delta == 2:
        return 2
    if delta in (1, 3):
        return 1
    return 0


def relative_direction_rank(reference_dir, direction):
    delta = (direction - reference_dir) % 4
    if delta == 0:
        return 0
    if delta == 1:
        return 1
    if delta == 3:
        return 2
    return 3


def coverage_sweep_rank(cell):
    c, r = cell
    row_rank = r if (c % 2 == 0) else (MAZE_ROWS - 1 - r)
    return c * MAZE_ROWS + row_rank


def known_end_manhattan(cell):
    return abs(cell[0] - KNOWN_END_CELL[0]) + abs(cell[1] - KNOWN_END_CELL[1])


class ExplorationPolicy:
    def __init__(self, log=print, entry_cell=(0, 0), entry_dir=DIR_N):
        self.log = log
        self.walls = {(c, r): [None, None, None, None]
                      for r in range(MAZE_ROWS) for c in range(MAZE_COLS)}
        for r in range(MAZE_ROWS):
            self.walls[(0, r)][DIR_W] = True
            self.walls[(MAZE_COLS - 1, r)][DIR_E] = True
        for c in range(MAZE_COLS):
            self.walls[(c, 0)][DIR_S] = True
            self.walls[(c, MAZE_ROWS - 1)][DIR_N] = True
        self.visited = set()
        self.dfs_stack = [entry_cell]
        self.current_cell = entry_cell
        self.arrival_dir_for_decision = entry_dir
        self.frontier_birth_visit = {}
        self.frontier_debt_probe = None
        self.route_mode = None
        self.route_queue = deque()
        self.route_frontier_child = None
        self.route_stack_restore = None
        self.debt_route_child = None
        self.exploration_finished = False
        self.shallow_first = True

    # ------------------------------------------------------------------ map
    def set_wall(self, cell, direction, is_wall):
        if not inside_maze(cell):
            return
        self.walls[cell][direction] = bool(is_wall)
        nb = neighbor(cell, direction)
        if inside_maze(nb):
            self.walls[nb][(direction + 2) % 4] = bool(is_wall)

    def is_seen_dead_end(self, cell, entry_dir):
        """All three walls of `cell` other than the one we would enter through are known
        walls (seen from the previous cell: far wall by the front sonar, side walls by the
        diagonal ToFs)."""
        back = (entry_dir + 2) % 4
        return all(self.walls[cell][k] is True for k in range(4) if k != back)

    def endgame_frontier_active(self):
        return len(self.visited) >= ENDGAME_START_VISITED

    def open_unvisited_neighbors(self, cell, visited, reference_dir):
        choices = []
        for d in range(4):
            nb = neighbor(cell, d)
            if inside_maze(nb) and self.walls[cell][d] is False and nb not in visited:
                choices.append((d, nb))
        if len(visited) < MAZE_COLS * MAZE_ROWS - 1:
            available = self.frontier_edges()
            if any(child != KNOWN_END_CELL for _, _, child in available):
                choices = [item for item in choices if item[1] != KNOWN_END_CELL]
        choices.sort(
            key=lambda item: (
                1 if item[1] == KNOWN_END_CELL and
                len(visited) < MAZE_COLS * MAZE_ROWS - 1 else 0,
                # added for the physical robot: a SHORT POCKET (its far wall already seen by
                # the sonar from here) is cleared now - in and reverse out - instead of
                # costing a long return trip later
                0 if (self.shallow_first and item[0] == reference_dir and
                      self.is_seen_dead_end(item[1], item[0])) else 1,
                coverage_sweep_rank(item[1]),
                relative_direction_rank(reference_dir, item[0]),
                turn_steps_from_heading(reference_dir, item[0]),
            )
        )
        return choices

    def bfs_path(self, start, goal):
        if start == goal:
            return []
        q = deque([start])
        prev = {start: None}
        while q:
            cur = q.popleft()
            for d in range(4):
                if self.walls[cur][d] is not False:
                    continue
                nb = neighbor(cur, d)
                if not inside_maze(nb) or nb in prev:
                    continue
                prev[nb] = cur
                if nb == goal:
                    q.clear()
                    break
                q.append(nb)
        if goal not in prev:
            return None
        path = []
        cur = goal
        while cur != start:
            path.append(cur)
            cur = prev[cur]
        path.reverse()
        return path

    def bfs_path_visited(self, start, goal):
        if start == goal:
            return []
        if start not in self.visited or goal not in self.visited:
            return None
        q = deque([start])
        prev = {start: None}
        while q:
            cur = q.popleft()
            for d in range(4):
                if self.walls[cur][d] is not False:
                    continue
                nb = neighbor(cur, d)
                if not inside_maze(nb) or nb not in self.visited or nb in prev:
                    continue
                prev[nb] = cur
                if nb == goal:
                    q.clear()
                    break
                q.append(nb)
        if goal not in prev:
            return None
        path = []
        cur = goal
        while cur != start:
            path.append(cur)
            cur = prev[cur]
        path.reverse()
        return path

    def frontier_edges(self):
        out = []
        for parent in self.visited:
            for d in range(4):
                if self.walls[parent][d] is not False:
                    continue
                child = neighbor(parent, d)
                if inside_maze(child) and child not in self.visited:
                    out.append((parent, d, child))
        if len(self.visited) < MAZE_COLS * MAZE_ROWS - 1:
            unfinished = [edge for edge in out if edge[2] != KNOWN_END_CELL]
            if unfinished:
                return unfinished
        return out

    def sync_frontier_births(self):
        active = set((parent, child) for parent, _, child in self.frontier_edges())
        visit_count = len(self.visited)
        for edge in active:
            self.frontier_birth_visit.setdefault(edge, visit_count)
        for edge in list(self.frontier_birth_visit):
            if edge not in active:
                del self.frontier_birth_visit[edge]

    # ------------------------------------------------------------------ costs
    def path_motion_cost(self, start_cell, path, reference_dir):
        cost = 0.0
        cur = start_cell
        prev_dir = reference_dir
        for nxt in path:
            direction = direction_between(cur, nxt)
            cost += 1.0
            delta = (direction - prev_dir) % 4
            if delta in (1, 3):
                cost += FRONTIER_TURN_90_COST
            elif delta == 2:
                cost += FRONTIER_UTURN_COST
            prev_dir = direction
            cur = nxt
        return cost, prev_dir

    def frontier_debt_economics(self, from_cell, parent, direction, child, path,
                                local_rank, visit_count):
        birth = self.frontier_birth_visit.get((parent, child), visit_count)
        age = visit_count - birth
        lag = local_rank - coverage_sweep_rank(child)
        travel_cost, final_direction = self.path_motion_cost(
            from_cell, path, self.arrival_dir_for_decision
        )
        turn = turn_steps_from_heading(final_direction, direction)
        if turn == 2:
            turn_cost = FRONTIER_UTURN_COST
        elif turn == 1:
            turn_cost = FRONTIER_TURN_90_COST
        else:
            turn_cost = 0.0
        detour_cost = (
            FRONTIER_DEBT_RETURN_WEIGHT * travel_cost
            + turn_cost + FRONTIER_DEBT_SWITCH_COST
        )
        pressure = (
            FRONTIER_DEBT_AGE_WEIGHT * age
            + FRONTIER_DEBT_SWEEP_WEIGHT * max(0, lag)
            - detour_cost
        )
        return age, lag, travel_cost, detour_cost, pressure

    def graph_known_route_cost(self, start, goal):
        if start == goal:
            return 0.0
        path = self.bfs_path_visited(start, goal)
        if path is None:
            return float("inf")
        cost = float(len(path))
        previous = None
        at = start
        for nxt in path:
            move_dir = direction_between(at, nxt)
            if previous is not None:
                delta = (move_dir - previous) % 4
                if delta == 2:
                    cost += FRONTIER_UTURN_COST
                elif delta in (1, 3):
                    cost += FRONTIER_TURN_90_COST
            previous = move_dir
            at = nxt
        return cost

    def graph_frontier_tour_cost(self, from_cell, first_parent, frontier_list):
        parents = sorted(set(p for p, _, ch in frontier_list if ch != KNOWN_END_CELL))
        if not parents or first_parent not in parents or len(parents) > GRAPH_TOUR_MAX_PARENTS:
            return None
        n = len(parents)
        index = {parent: i for i, parent in enumerate(parents)}
        first = index[first_parent]
        inter = [[self.graph_known_route_cost(a, b) for b in parents] for a in parents]
        entry = [self.graph_known_route_cost(from_cell, p) for p in parents]
        if not math.isfinite(entry[first]):
            return None
        terminal_parents = [p for p, _, ch in self.frontier_edges() if ch == KNOWN_END_CELL]
        if terminal_parents:
            terminal = [min(self.graph_known_route_cost(p, ep) + 1.0
                            for ep in terminal_parents) for p in parents]
        else:
            terminal = [float(known_end_manhattan(p)) for p in parents]

        @lru_cache(maxsize=None)
        def solve(here, mask):
            if not mask:
                return terminal[here]
            best = float("inf")
            for j in range(n):
                if mask & (1 << j):
                    cost = inter[here][j] + solve(j, mask ^ (1 << j))
                    if cost < best:
                        best = cost
            return best

        return entry[first] + solve(first, ((1 << n) - 1) ^ (1 << first))

    # ------------------------------------------------------------------ strategic choices
    def choose_column_checkpoint(self, from_cell, local_choices):
        if not local_choices or self.endgame_frontier_active():
            return None
        if self.frontier_debt_probe is not None or self.route_mode is not None:
            return None
        local_child = local_choices[0][1]
        if local_child[0] <= from_cell[0]:
            return None
        self.sync_frontier_births()
        all_frontiers = self.frontier_edges()
        local_tour = self.graph_frontier_tour_cost(from_cell, from_cell, all_frontiers)
        if local_tour is None:
            return None
        visit_count = len(self.visited)
        selected = None
        for parent, direction, child in all_frontiers:
            if parent == from_cell or child == KNOWN_END_CELL:
                continue
            if child[0] >= local_child[0]:
                continue
            age = visit_count - self.frontier_birth_visit.get((parent, child), visit_count)
            if age < COLUMN_CHECKPOINT_MIN_AGE:
                continue
            path = self.bfs_path_visited(from_cell, parent)
            if not path:
                continue
            gap = local_child[0] - child[0]
            limit = (COLUMN_CHECKPOINT_MAX_RETURN if gap >= 2 else COLUMN_CHECKPOINT_SAME_COL_RETURN)
            if len(path) > limit:
                continue
            old_tour = self.graph_frontier_tour_cost(from_cell, parent, all_frontiers)
            if old_tour is None:
                continue
            travel_cost, _ = self.path_motion_cost(from_cell, path, self.arrival_dir_for_decision)
            unknown_count = sum(1 for d in range(4)
                                if inside_maze(neighbor(child, d)) and self.walls[child][d] is None)
            lead = max(0, known_end_manhattan(child) - known_end_manhattan(local_child))
            coverage_left = (MAZE_COLS * MAZE_ROWS - visit_count) / float(MAZE_COLS * MAZE_ROWS)
            exposure_credit = 0.85 * lead * coverage_left
            distinct_parents = len(set(p for p, _, _ in all_frontiers))
            forward_columns = max(0, MAZE_COLS - 1 - local_child[0])
            exposure_region = 0.0
            if distinct_parents == 2 and gap >= 2 and lead >= 2:
                exposure_region = GRAPH_REGION_EXPOSURE_WEIGHT * forward_columns * coverage_left
            gain = (local_tour - old_tour + exposure_credit + exposure_region -
                    GRAPH_CHECKPOINT_UNSEEN_PENALTY * unknown_count)
            if gain < GRAPH_CHECKPOINT_MIN_GAIN:
                continue
            key = (-gain, travel_cost, -age, coverage_sweep_rank(child))
            if selected is None or key < selected[0]:
                selected = (key, parent, direction, child, path, age, gap, travel_cost,
                            gain, local_tour, old_tour)
        if selected is None:
            return None
        (_, parent, direction, child, path, age, gap, travel_cost, gain, local_tour, old_tour) = selected
        self.log(f"GRAPH-CHECKPOINT at={cardinal_name(from_cell)} next={cardinal_name(local_child)} "
                 f"older={cardinal_name(child)} age={age} columns={gap} knownMoves={len(path)} "
                 f"gain={gain:.2f}")
        return {"parent": parent, "direction": direction, "child": child, "path": path,
                "return_dist": len(path), "age": age,
                "lag": coverage_sweep_rank(local_child) - coverage_sweep_rank(child), "pressure": gain}

    def choose_frontier_debt_preemption(self, from_cell, local_choices):
        if self.endgame_frontier_active() or not local_choices:
            return None
        self.sync_frontier_births()
        local_child = local_choices[0][1]
        local_rank = coverage_sweep_rank(local_child)
        visit_count = len(self.visited)
        eligible = []
        for parent, direction, child in self.frontier_edges():
            if parent == from_cell:
                continue
            if child == KNOWN_END_CELL and visit_count < MAZE_COLS * MAZE_ROWS - 1:
                continue
            path = self.bfs_path_visited(from_cell, parent)
            if path is None or len(path) < FRONTIER_DEBT_MIN_RETURN:
                continue
            age, lag, travel_cost, detour_cost, pressure = self.frontier_debt_economics(
                from_cell, parent, direction, child, path, local_rank, visit_count)
            if age < FRONTIER_DEBT_MIN_AGE:
                continue
            key = (-pressure, detour_cost, -age, coverage_sweep_rank(child),
                   relative_direction_rank(self.arrival_dir_for_decision, direction))
            eligible.append((key, parent, direction, child, path, age, lag, travel_cost,
                             detour_cost, pressure))
        if not eligible:
            return None
        eligible.sort(key=lambda item: item[0])
        (_, parent, direction, child, path, age, lag, travel_cost, detour_cost, pressure) = eligible[0]
        if pressure < FRONTIER_DEBT_PRESSURE_TRIGGER:
            return None
        return {"parent": parent, "direction": direction, "child": child, "path": path,
                "return_dist": len(path), "age": age, "lag": lag, "pressure": pressure,
                "detour_cost": detour_cost}

    def start_frontier_debt_probe(self, from_cell, decision):
        self.frontier_debt_probe = {
            "parent": decision["parent"], "direction": decision["direction"],
            "child": decision["child"], "start_visits": len(self.visited),
            "budget": FRONTIER_DEBT_PROBE_BUDGET,
        }
        self.log(f"FRONTIER-DEBT-WARNING at={cardinal_name(from_cell)} "
                 f"candidate={cardinal_name(decision['child'])} age={decision['age']} "
                 f"pressure={decision['pressure']:.1f} probe={FRONTIER_DEBT_PROBE_BUDGET} new cells")

    def update_frontier_debt_probe(self, from_cell, local_choices):
        if self.frontier_debt_probe is None:
            return None
        self.sync_frontier_births()
        probe = self.frontier_debt_probe
        parent = probe["parent"]
        child = probe["child"]
        active = any(p == parent and c == child for p, _, c in self.frontier_edges())
        discovered = len(self.visited) - probe["start_visits"]
        if not active:
            self.frontier_debt_probe = None
            return None
        if discovered >= probe["budget"] and not local_choices:
            self.frontier_debt_probe = None
            return None
        if self.endgame_frontier_active():
            self.frontier_debt_probe = None
            return None
        if discovered < probe["budget"]:
            return None
        path = self.bfs_path_visited(from_cell, parent)
        if path is None or not path:
            self.frontier_debt_probe = None
            return None
        local_rank = (coverage_sweep_rank(local_choices[0][1]) if local_choices
                      else coverage_sweep_rank(from_cell))
        age, lag, travel_cost, detour_cost, pressure = self.frontier_debt_economics(
            from_cell, parent, probe["direction"], child, path, local_rank, len(self.visited))
        self.frontier_debt_probe = None
        if pressure < FRONTIER_DEBT_PRESSURE_TRIGGER:
            self.log(f"FRONTIER-DEBT-PROBE-DEFER at={cardinal_name(from_cell)} "
                     f"candidate={cardinal_name(child)} pressure={pressure:.1f}")
            return None
        decision = {"parent": parent, "direction": probe["direction"], "child": child,
                    "path": path, "return_dist": len(path), "age": age, "lag": lag,
                    "pressure": pressure, "detour_cost": detour_cost}
        route_action = self.arm_frontier_debt_route(from_cell, decision)
        if route_action is None:
            return None
        direction, target, kind = route_action
        return ("MOVE", direction, target, kind)

    def arm_frontier_debt_route(self, from_cell, decision):
        if decision is None or not decision.get("path"):
            return None
        path = decision["path"]
        self.route_mode = "FRONTIER"
        self.route_frontier_child = decision["child"]
        self.route_stack_restore = None
        self.debt_route_child = decision["child"]
        self.route_queue = deque(path[1:])
        self.log(f"FRONTIER-DEBT-PREEMPT {cardinal_name(from_cell)} -> "
                 f"{cardinal_name(decision['parent'])} ({len(path)} known moves), then "
                 f"{cardinal_name(decision['child'])}")
        return direction_between(from_cell, path[0]), path[0], "ROUTE"

    def frontier_candidate_score(self, from_cell, reference_dir, candidate, all_frontiers=None):
        if all_frontiers is None:
            all_frontiers = self.frontier_edges()
        parent, direction, child = candidate
        path_here = self.bfs_path_visited(from_cell, parent)
        if path_here is None:
            return float("inf")
        route_cost, _ = self.path_motion_cost(from_cell, path_here, reference_dir)
        score = route_cost + 1.0
        siblings = sum(1 for p, _, _ in all_frontiers if p == parent)
        score -= 0.10 * max(0, siblings - 1)
        future = []
        return_ref = (direction + 2) % 4
        for p2, d2, child2 in all_frontiers:
            if (p2, d2, child2) == candidate:
                continue
            path2 = self.bfs_path_visited(parent, p2)
            if path2 is None:
                continue
            c2, _ = self.path_motion_cost(parent, path2, return_ref)
            future.append(c2 + 1.0)
        if future:
            score += FRONTIER_LOOKAHEAD_WEIGHT * min(future)
        completion = len(self.visited) / float(MAZE_COLS * MAZE_ROWS)
        terminal_weight = FRONTIER_END_WEIGHT_MAX * completion * completion
        score += terminal_weight * known_end_manhattan(child)
        return score

    def choose_travel_aware_frontier(self, from_cell, reference_dir):
        all_frontiers = self.frontier_edges()
        candidates = []
        for parent, direction, child in all_frontiers:
            path_here = self.bfs_path_visited(from_cell, parent)
            if path_here is None:
                continue
            score = self.frontier_candidate_score(from_cell, reference_dir,
                                                  (parent, direction, child), all_frontiers)
            key = (score,
                   1 if child == KNOWN_END_CELL and len(self.visited) < MAZE_COLS * MAZE_ROWS - 1 else 0,
                   coverage_sweep_rank(child), relative_direction_rank(reference_dir, direction))
            candidates.append((key, parent, direction, child, path_here, score))
        if not candidates:
            return None
        candidates.sort(key=lambda item: item[0])
        _, parent, direction, child, path_here, score = candidates[0]
        return parent, direction, child, path_here, score

    def deepest_dfs_frontier(self, stack_view, reference_dir):
        all_frontiers = self.frontier_edges()
        by_parent = {}
        for parent, direction, child in all_frontiers:
            by_parent.setdefault(parent, []).append((direction, child))
        for idx in range(len(stack_view) - 2, -1, -1):
            parent = stack_view[idx]
            options = by_parent.get(parent, [])
            if not options:
                continue
            options.sort(key=lambda item: (
                1 if item[1] == KNOWN_END_CELL and len(self.visited) < MAZE_COLS * MAZE_ROWS - 1 else 0,
                coverage_sweep_rank(item[1]), relative_direction_rank(reference_dir, item[0])))
            direction, child = options[0]
            return idx, parent, direction, child
        return None

    def choose_exhausted_frontier(self, from_cell, reference_dir, stack_view):
        global_best = self.choose_travel_aware_frontier(from_cell, reference_dir)
        preferred = self.deepest_dfs_frontier(stack_view, reference_dir)
        if preferred is None:
            if global_best is None:
                return None
            parent, direction, child, path, score = global_best
            return {"kind": "ROUTE", "parent": parent, "direction": direction, "child": child,
                    "path": path, "score": score, "stack_restore": None,
                    "reason": "global-no-dfs-frontier"}
        idx, parent, direction, child = preferred
        preferred_path = self.bfs_path_visited(from_cell, parent)
        if preferred_path is None:
            preferred_path = []
        all_frontiers = self.frontier_edges()
        preferred_score = self.frontier_candidate_score(from_cell, reference_dir,
                                                        (parent, direction, child), all_frontiers)
        selected_parent, selected_direction, selected_child = parent, direction, child
        selected_path = preferred_path
        selected_score = preferred_score
        selected_restore = stack_view[:idx + 1]
        reason = "dfs-preferred"
        if global_best is not None:
            gp, gd, gc, gpath, gscore = global_best
            if (gp, gd, gc) != (parent, direction, child) and gscore + FRONTIER_SWITCH_MARGIN < preferred_score:
                selected_parent, selected_direction, selected_child = gp, gd, gc
                selected_path, selected_score = gpath, gscore
                selected_restore = None
                reason = "travel-score-switch"
        if reason == "dfs-preferred":
            tree_edges = (len(stack_view) - 1) - idx
            saving = tree_edges - len(selected_path)
            if saving < FRONTIER_SHORTCUT_MIN_SAVING:
                if len(stack_view) > 1:
                    target = stack_view[-2]
                    return {"kind": "BACKTRACK", "direction": direction_between(from_cell, target),
                            "target": target, "score": preferred_score}
                return None
            reason = f"dfs-loop-shortcut-{saving}"
        return {"kind": "ROUTE", "parent": selected_parent, "direction": selected_direction,
                "child": selected_child, "path": selected_path, "score": selected_score,
                "stack_restore": selected_restore, "reason": reason}

    def choose_global_frontier(self, from_cell):
        frontier_list = self.frontier_edges()
        if not frontier_list:
            return None
        earliest_column = min(child[0] for _, _, child in frontier_list)
        candidates = []
        for parent, direction, child in frontier_list:
            path = self.bfs_path_visited(from_cell, parent)
            if path is None:
                continue
            access_cost, approach_dir = self.path_motion_cost(from_cell, path, self.arrival_dir_for_decision)
            entry_turn = (direction - approach_dir) % 4
            if entry_turn == 2:
                entry_cost = FRONTIER_UTURN_COST
            elif entry_turn in (1, 3):
                entry_cost = FRONTIER_TURN_90_COST
            else:
                entry_cost = 0.0
            next_costs = []
            for other_parent, other_dir, other_child in frontier_list:
                if (other_parent, other_dir, other_child) == (parent, direction, child):
                    continue
                future_path = self.bfs_path_visited(parent, other_parent)
                if future_path is not None:
                    future_cost, _ = self.path_motion_cost(parent, future_path, (direction + 2) % 4)
                    next_costs.append(future_cost + 1.0)
            score = access_cost + 1.0 + entry_cost
            if next_costs:
                score += COLUMN_ENDGAME_NEXT_WEIGHT * min(next_costs)
                score -= COLUMN_ENDGAME_TERMINAL_WEIGHT * known_end_manhattan(child)
            score += COLUMN_ENDGAME_BIAS * (child[0] - earliest_column)
            key = (1 if child == KNOWN_END_CELL and len(self.visited) < MAZE_COLS * MAZE_ROWS - 1 else 0,
                   score, child[0], coverage_sweep_rank(child),
                   relative_direction_rank(self.arrival_dir_for_decision, direction))
            candidates.append((key, parent, direction, child, path))
        if not candidates:
            return None
        candidates.sort(key=lambda item: item[0])
        _, legacy_parent, legacy_direction, legacy_child, legacy_path = candidates[0]
        if len(frontier_list) > 1:
            baseline_tour = self.graph_frontier_tour_cost(from_cell, legacy_parent, frontier_list)
            if baseline_tour is not None:
                scored = []
                for parent, direction, child in frontier_list:
                    tour_cost = self.graph_frontier_tour_cost(from_cell, parent, frontier_list)
                    if tour_cost is None:
                        continue
                    path = self.bfs_path_visited(from_cell, parent)
                    if path is None:
                        continue
                    scored.append((tour_cost, coverage_sweep_rank(child), parent, direction, child, path))
                if scored:
                    scored.sort(key=lambda item: item[:2])
                    best_cost, _, best_parent, best_dir, best_child, best_path = scored[0]
                    if best_cost + GRAPH_ENDGAME_SWITCH_MARGIN < baseline_tour and best_parent != legacy_parent:
                        self.log(f"GRAPH-ENDGAME-ORDER at={cardinal_name(from_cell)} "
                                 f"chosen={cardinal_name(best_child)} tourSaved={baseline_tour - best_cost:.2f}")
                        return best_parent, best_dir, best_child, best_path
        return legacy_parent, legacy_direction, legacy_child, legacy_path

    # ------------------------------------------------------------------ plans (return actions)
    def start_exhausted_frontier_plan(self, from_cell, reference_dir, stack_view):
        decision = self.choose_exhausted_frontier(from_cell, reference_dir, stack_view)
        if decision is None:
            return ("FINISH",)
        if decision["kind"] == "BACKTRACK":
            return ("MOVE", decision["direction"], decision["target"], "BACKTRACK")
        if not decision["path"]:
            self.dfs_stack = (list(decision["stack_restore"]) if decision.get("stack_restore") is not None
                              else [from_cell])
            self.route_stack_restore = None
            self.log(f"FRONTIER-DESCEND {cardinal_name(from_cell)} -> {cardinal_name(decision['child'])} "
                     f"reason={decision['reason']}")
            return ("MOVE", decision["direction"], decision["child"], "DESCEND")
        self.debt_route_child = None
        self.route_mode = "FRONTIER"
        self.route_frontier_child = decision["child"]
        self.route_stack_restore = decision.get("stack_restore")
        self.route_queue = deque(decision["path"])
        self.log(f"FRONTIER-TRAVEL {cardinal_name(from_cell)} -> {cardinal_name(decision['parent'])} "
                 f"({len(decision['path'])} known moves), then {cardinal_name(decision['child'])} "
                 f"reason={decision['reason']}")
        nxt = self.route_queue.popleft()
        return ("MOVE", direction_between(from_cell, nxt), nxt, "ROUTE")

    def start_frontier_plan(self, from_cell):
        self.debt_route_child = None
        plan = self.choose_global_frontier(from_cell)
        if plan is None:
            return ("FINISH",)
        parent, direction, child, path = plan
        if not path:
            self.route_stack_restore = None
            self.dfs_stack = [from_cell]
            self.log(f"ENDGAME-DESCEND {cardinal_name(from_cell)} -> {cardinal_name(child)}")
            return ("MOVE", direction, child, "DESCEND")
        self.route_mode = "FRONTIER"
        self.route_frontier_child = child
        self.route_stack_restore = None
        self.route_queue = deque(path)
        nxt = self.route_queue.popleft()
        self.log(f"ENDGAME-ROUTE {cardinal_name(from_cell)} -> {cardinal_name(parent)} "
                 f"({len(path)} known moves), then {cardinal_name(child)}")
        return ("MOVE", direction_between(from_cell, nxt), nxt, "ROUTE")

    def plan_after_known_arrival(self, reference_dir):
        cell = self.current_cell
        choices = self.open_unvisited_neighbors(cell, self.visited, reference_dir)
        if choices:
            checkpoint = self.choose_column_checkpoint(cell, choices)
            if checkpoint is not None:
                route_action = self.arm_frontier_debt_route(cell, checkpoint)
                if route_action is not None:
                    direction, target, _ = route_action
                    return ("MOVE", direction, target, "ROUTE")
            direction, target = choices[0]
            return ("MOVE", direction, target, "DESCEND")
        if self.endgame_frontier_active():
            return self.start_frontier_plan(cell)
        return self.start_exhausted_frontier_plan(cell, reference_dir, self.dfs_stack[:])

    def plan_after_rolling_descend(self, target_cell, parent_cell, arrival_direction):
        if len(self.visited) >= MAZE_COLS * MAZE_ROWS:
            return ("FINISH",)
        choices = self.open_unvisited_neighbors(target_cell, self.visited, arrival_direction)
        probe_action = self.update_frontier_debt_probe(target_cell, choices)
        if probe_action is not None:
            return probe_action
        if choices:
            checkpoint = self.choose_column_checkpoint(target_cell, choices)
            if checkpoint is not None:
                route_action = self.arm_frontier_debt_route(target_cell, checkpoint)
                if route_action is not None:
                    direction, target, kind = route_action
                    return ("MOVE", direction, target, kind)
            if self.frontier_debt_probe is None:
                debt = self.choose_frontier_debt_preemption(target_cell, choices)
                if debt is not None:
                    self.start_frontier_debt_probe(target_cell, debt)
            direction, target = choices[0]
            if len(choices) > 1:
                opts = ", ".join(f"{cardinal_name(nb)}(sweep={coverage_sweep_rank(nb)})" for d, nb in choices)
                self.log(f"BRANCH {cardinal_name(target_cell)}: [{opts}] -> {cardinal_name(target)} first")
            return ("MOVE", direction, target, "DESCEND")
        direction = direction_between(target_cell, parent_cell)
        return ("MOVE", direction, parent_cell, "BACKTRACK")

    def finish_route_arrival(self):
        if self.route_mode == "FRONTIER":
            child = self.route_frontier_child
            restore_stack = self.route_stack_restore
            self.route_mode = None
            self.route_frontier_child = None
            self.route_stack_restore = None
            self.route_queue.clear()
            if child is None or child in self.visited:
                return self.start_frontier_plan(self.current_cell)
            direction = direction_between(self.current_cell, child)
            if self.walls[self.current_cell][direction] is not False:
                self.log(f"FRONTIER-EDGE-INVALID at {cardinal_name(self.current_cell)}; replanning")
                return self.start_frontier_plan(self.current_cell)
            self.dfs_stack = list(restore_stack) if restore_stack is not None else [self.current_cell]
            if self.debt_route_child == child:
                self.log(f"FRONTIER-DEBT-SERVICE {cardinal_name(self.current_cell)} -> {cardinal_name(child)}")
                self.debt_route_child = None
            return ("MOVE", direction, child, "DESCEND")
        self.route_mode = None
        self.route_frontier_child = None
        self.route_queue.clear()
        return ("DONE",)

    # ------------------------------------------------------------------ driver API
    def start(self):
        """Decision at the entry cell (after it has been scanned)."""
        return self.plan_after_known_arrival(self.arrival_dir_for_decision)

    def arrived(self, cell, travel_dir, kind, newly_scanned):
        """Call after a move of `kind` ended in `cell` (and after scanning it if new)."""
        source = neighbor(cell, (travel_dir + 2) % 4)
        self.set_wall(source, travel_dir, False)
        self.current_cell = cell
        self.arrival_dir_for_decision = travel_dir
        if kind == "DESCEND":
            self.dfs_stack.append(cell)
            self.sync_frontier_births()
            return self.plan_after_rolling_descend(cell, source, travel_dir)
        if kind == "BACKTRACK":
            if len(self.dfs_stack) > 1:
                self.dfs_stack.pop()
            return self.plan_after_known_arrival(travel_dir)
        # ROUTE
        if self.route_mode == "END":
            if self.route_queue:
                nxt = self.route_queue.popleft()
                return ("MOVE", direction_between(cell, nxt), nxt, "ROUTE")
            self.route_mode = None
            return ("DONE",)
        if self.route_queue:
            nxt = self.route_queue.popleft()
            return ("MOVE", direction_between(cell, nxt), nxt, "ROUTE")
        return self.finish_route_arrival()

    def route_to_end(self):
        """finish_maze_exploration(): BFS route over sensed-open walls to the fixed end."""
        self.exploration_finished = True
        path = self.bfs_path(self.current_cell, KNOWN_END_CELL)
        if path is None:
            return None
        self.route_mode = "END"
        self.route_queue = deque(path)
        if not self.route_queue:
            return ("DONE",)
        nxt = self.route_queue.popleft()
        return ("MOVE", direction_between(self.current_cell, nxt), nxt, "ROUTE")
