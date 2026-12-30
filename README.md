# Team Meraki — PeraBots 2026 Championship Robot 🏆

**Champions, PeraBots 2026 Final Round (University Category).**

This is an autonomous ESP32 robot that crosses an unknown obstacle field, explores a maze for hidden colour clues, and uses those clues to make the winning move on a magic-square game board. It picks and places the game piece with a gripper driven by a single servo.

It is built with **low-cost, basic parts**: ultrasonic sensors, optical slot encoders and an IR line array, with no LiDAR and no motors with built-in encoders. Most of the work is in the embedded software, a Webots **digital twin**, and **software-in-the-loop** and **hardware-in-the-loop** testing.

<!-- Add a photo or GIF of the robot here, e.g.  ![Robot](docs/robot.jpg) -->

---

## Contents
- [The challenge](#the-challenge)
- [Highlights](#highlights)
- [Hardware](#hardware)
- [Software](#software)
- [Simulation, SIL and HIL](#simulation-sil-and-hil)
- [Repository structure](#repository-structure)
- [Getting started](#getting-started)
- [Results](#results)
- [Team](#team)
- [Acknowledgements](#acknowledgements)
- [License](#license)

---

## The challenge

The robot must be fully autonomous and fit inside 20 × 20 × 20 cm. It completes three trials in a row:

| Trial | Task |
|---|---|
| **1. Obstacle field** | Cross an unknown field of obstacles from START to the transition strip along a short, collision-free route |
| **2. Maze** | Explore a 9 × 4 cell maze, count the blue and green clue tiles, and count the left and right turns on the shortest path to the exit |
| **3. Game board** | Turn the clues into the current game-board layout, work out the winning move (magic square: `15 − a − b`), pick the correct piece, place it on the right cell, and reach END |

Each team gets 3 attempts in 15 minutes and a 2-minute calibration window. No code changes are allowed after hand-over.

## Highlights

- **Low-cost sensing:** 4× HC-SR04 ultrasonic sensors, 2× VL53L0X ToF sensors, optical slot encoders, an IR line array, a TCS34725 colour sensor and an MPU6050 gyro, all on one ESP32.
- **Custom acrylic chassis:** multi-deck, designed in code (`hardware/chassis`) and laser-cut.
- **Single-servo gripper:** one MG90S servo with a tendon grips, lifts, carries and stows the game piece. The judges singled it out.
- **Mapping on the robot:** a 2.5 cm log-odds occupancy grid and a route planner running on the ESP32 in real time.
- **Maze exploration with memory:** the maze map is saved, so a second attempt explores more efficiently using the walls already known.
- **Digital twin with SIL and HIL:** the same firmware runs on simulated electronics on a PC, and also on the real ESP32 connected to the simulator.

## Hardware

| Subsystem | Parts |
|---|---|
| Controller | ESP32-WROOM-32 DevKit |
| Drive | 2× TT gear motors, 65 mm wheels, TB6612FNG driver, 2× IR slot (optical) encoders |
| Distance | 4× HC-SR04 ultrasonic sensors (front, rear, left, right), 2× VL53L0X ToF sensors (front diagonals) |
| Ground sensing | TCRT5000 IR line array (through a PCF8574 I/O expander), TCS34725 colour sensor |
| Orientation | MPU6050 gyroscope |
| Manipulation | MG90S servo with a tendon-driven gripper, IR piece sensor |
| Power | 2S 18650 Li-ion, fuse and switch, buck regulators for logic and servo |
| Structure | Custom multi-deck acrylic chassis, 3D-printed gripper parts |

Design files:
- [`hardware/chassis`](hardware/chassis): deck generator
- [`hardware/gripper`](hardware/gripper): gripper model, drawings, STL/STEP and print pack
- [`hardware/electronics`](hardware/electronics): netlist and wiring pages
- [`hardware/pcb`](hardware/pcb): single-sided main board
- [`hardware/assembly`](hardware/assembly): assembly guide and 3D model

## Software

The firmware is in [`firmware/`](firmware): a PlatformIO project for the ESP32, written in C++.

| Module | What it does |
|---|---|
| `main.cpp` | Start menu (6 options with LED codes), calibration, and the order of the three sections |
| `section1.cpp` | Trial 1: occupancy-grid mapping from sonar and ToF, route planning, and position fixes against the outer walls |
| `maze.cpp`, `maze_policy.cpp` | Trial 2: maze exploration policy, wall mapping, clue-tile detection, wall-based re-centring, and the saved map for second attempts |
| `board.cpp` | Trial 3: line following and junction counting, the winning-move logic, collision-free route planning, and grab retry with a carry check |
| `perception.cpp` | Line array, colour classification and sensor clean-up |
| `motion.cpp` | Gyro-steered driving and turns, using encoder odometry |
| `hw.cpp` / `hw_hil.cpp` | Hardware layer for the real robot or for HIL |

Build variants (`firmware/platformio.ini`):

| Env | Purpose |
|---|---|
| `esp32dev` | **Competition firmware:** all three sections in a row |
| `arena` | Runs one section per start point (for testing on separate arenas) |
| `hil` | Hardware-in-the-loop build |
| `systest`, `boardtest`, `motortest`, `enctest` | Bench and system tests |
| `s1test`, `m4test`, `s3noir` | Practice builds for each section |

## Simulation, SIL and HIL

- **Digital twin** ([`worlds/`](worlds), [`protos/`](protos), [`controllers/`](controllers)): a Webots model of the robot and the arenas, plus randomised obstacle layouts.
- **Software-in-the-loop** ([`sim/vhw`](sim/vhw)): the *unchanged* firmware sources are compiled for the PC against virtual electronics, then tested on many randomised arenas (`tools/test_vhw_seeds.py`).
- **Hardware-in-the-loop** (`firmware` env `hil`, `controllers/perabot_vhw/hil_bridge.py`, `tools/run_hil.py`): the real ESP32 runs the real firmware, while Webots sends it sensor data over USB and moves the simulated robot from its motor commands. In HIL the robot finished the full three-trial mission with zero collisions.

## Repository structure

```
├── firmware/        ESP32 firmware (PlatformIO)
├── sim/vhw/         Virtual electronics for software-in-the-loop
├── controllers/     Webots controllers (twin, judge, HIL bridge)
├── worlds/          Webots worlds (final arena, test layouts)
├── protos/          Webots models (robot, arena, obstacles)
├── tools/           Build, test, HIL and plotting scripts
├── hardware/        Chassis, gripper, electronics, PCB, assembly, arena tools
└── docs/            Photos and media
```

## Getting started

**Firmware** (needs [PlatformIO](https://platformio.org/)):
```bash
cd firmware
pio run -e esp32dev -t upload     # competition firmware
pio device monitor
```

**Software-in-the-loop** (needs [Webots](https://cyberbotics.com/) and Python 3):
```bash
python tools/build_vhw.py                                   # build firmware against the virtual electronics
python tools/test_vhw_seeds.py _t_vhw_s1.wbt --seeds 1-12   # run on randomised arenas
```

**Hardware-in-the-loop:**
```bash
cd firmware && pio run -e hil -t upload && cd ..
python tools/run_hil.py --world _t_vhw_s1.wbt --port COM8
```

> ⚠️ Never connect USB and the battery at the same time. Turn the robot's power switch off before uploading.

## Results

- 🏆 **Champions, PeraBots 2026 Final (University Category)**
- Real-arena testing before the final:
  - Trial 1 obstacle field: about 26 s
  - Full 9 × 4 maze: about 104 s on a fresh run, about 85 s using the saved map
  - Trial 3 game board: pick and place completed in about 54 s, released within 1 cm of the cell centre
- HIL: full three-trial mission with zero collisions

<!-- Add competition-day results here -->

## Team

**Team Meraki**

| Name | Role |
|---|---|
| Thakshila ([@its-thakshila](https://github.com/its-thakshila)) | _role_ |
| _Name_ | _role_ |
| _Name_ | _role_ |
| _Name_ | _role_ |

## Acknowledgements

- The PeraBots 2026 organisers, for a well-run and challenging competition.
- Developed with the help of AI-assisted coding (Claude).

## License

[MIT](LICENSE) © 2026 Team Meraki
