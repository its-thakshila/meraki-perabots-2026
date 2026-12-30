// Trial 2 - Labyrinth of Hidden Signs. Port of controllers/perabot_main/maze.py.
// WHAT to do next: maze_policy (the simulation-round exploration logic).
// HOW to move: here - forward / reverse / 90 degree turns, rolling through straight cells.
#pragma once
#include "board.h"
#include "maze_policy.h"
#include "motion.h"

namespace maze {

// Explores the maze from in front of the red tile, counts tiles and the turns on the
// shortest path, then drives to the exit cell facing the exit door. false = failed.
bool run(motion::Bot& bot, board::Clues& clues, bool resume = false);
// resume = start from the map saved in flash by an earlier attempt (start point 4, 2026-12-11)

}  // namespace maze
