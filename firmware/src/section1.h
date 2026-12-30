// Trial 1 - Cross the Fallen Stones. Port of controllers/perabot_main/start_localize.py and
// the map-first mode of section1.py (Section1.run_mapfirst, the default on the robot).
#pragma once
#include "motion.h"

namespace section1 {

// Orientation and position in the START square from any placement (two arena walls are
// always next to it). false = START corner not recognised.
bool localize_start(motion::Bot& bot);

// Map the obstacle field with the sonars/ToFs and follow a planned route to the red tile
// in front of the maze entrance. false = did not reach it.
bool run_mapfirst(motion::Bot& bot, float timeout = 240.0f, bool memory = false);   // memory: start from the saved map

// Times the Section 1 route planner on this CPU and prints the result (bench firmware build).
void planner_benchmark(motion::Bot& bot);

// Practice field (no arena): the same map-first mapper / planner / driver, but no rulebook walls (everything is
// mapped from the sensors), no outer-wall position fixes, goal 'ahead' metres straight in front of the start
// pose, and 'done' (e.g. the colour sensor on a white paper) also ends the run. Set the pose first.
bool run_test_field(motion::Bot& bot, float ahead, std::function<bool()> done, float timeout = 120.0f);

}  // namespace section1
