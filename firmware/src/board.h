// Trial 3 - the Nine-Point Board. Port of controllers/perabot_main/board.py.
#pragma once
#include "motion.h"

namespace board {

struct Clues { int blue, green, right, left; };

struct Plan {
  int pieces[4];          // cylinder_1, cube_1, cylinder_2, cube_2 (board positions 1..9)
  bool blue_side;
  int win;
  bool ok;
  char reason[80];
};
Plan solve(const Clues& c);

bool run(motion::Bot& bot, const Clues& clues);   // maze exit cell -> place -> END

void logf(const char* fmt, ...);
#ifndef VHW_SIM
extern bool log_keep;      // true: logf lines are also kept in log_buf (last ~3.8 kB) to save to flash
extern String log_buf;
extern const char* log_nvs;   // set: log_buf is also saved to this flash namespace every 2 s
extern bool log_file;          // true: every logf line is appended to /run.log (LittleFS, whole run kept)
extern uint32_t log_file_ms, log_file_max, log_file_slow;
#endif
}  // namespace board
