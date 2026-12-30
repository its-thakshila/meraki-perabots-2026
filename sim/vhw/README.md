# Virtual electronics (vhw)

Runs the **real robot firmware** (`firmware/`) in Webots with every electronic part simulated, with no hardware needed.

```
Webots (physics, sensors)  <-- 16 ms frames -->  perabot_fw.exe
controllers/perabot_vhw                           = firmware/src + firmware/lib (same code as the ESP32)
                                                  + sim/vhw (virtual ESP32 core, parts, wiring, power)
```

## Run it

```bash
python tools/build_vhw.py          # compile firmware + virtual electronics (uses Webots' bundled g++)
python tools/run_vhw.py            # headless run of worlds/_t_vhw.wbt, prints the log
```

Test worlds:

| World | What runs |
|---|---|
| `_t_vhw.wbt` | Start menu → option 4, the bench self-test |
| `_t_vhw_s1.wbt` | Menu option 1 (default) → START localisation → Section 1 map-first → maze → Trial 3 → END (official layout) |
| `_t_vhw_full_r7.wbt` | Whole mission from START on random layout r7 |
| `_t_vhw_s2.wbt` | Menu option 2 → maze from the entrance (explore, tiles, turn counts, clues saved to flash) → Trial 3 → END |
| `_t_vhw_s3.wbt` | Clues 5, 2, 4, 3 pre-loaded in flash → menu option 3 → Trial 3 (pick, place on cell 6, END) |
| `_t_vhw_s3_cal.wbt` | Colour calibration through the buttons, then Trial 3 with the calibrated classifier |

```bash
python tools/run_vhw.py --world _t_vhw_s3.wbt --until MISSION --timeout 240
```

Section 1 on many layouts and placements, several simulations at once: `python tools/test_s1_vhw.py [layouts] [--yaw 0,90,180,270] [--skew 7] [--jobs 6]`. Each run gets its own folder `tools/results/vhw_runs/<layout>_<yaw>/` (firmware log, judge log, map) and Webots port; `run_vhw.py --run-dir DIR --port N` does the same for a single run. Runs stop as soon as the judge aborts.

Scripted button presses come from the robot's `controllerArgs`, e.g. `"buttons=C@2,C@2.4,S@3"` (`C@2+2` holds for 2 s). `"clues=B,G,R,L"` writes maze clues into the virtual flash.

To watch it, open `worlds/_t_vhw.wbt` in Webots. Press **S** (start) and **C** (calibrate) after clicking the 3D view. Logs are written to `controllers/perabot_vhw/vhw_run.log`: `FW` lines are the firmware's `Serial` output, `ELEC` lines are electrical diagnostics. Rail voltages and currents go to `vhw_power.csv`.

## What is simulated

| Part | Model |
|---|---|
| ESP32 | GPIO modes, input-only pins 34–39, internal pull-ups, interrupts (CHANGE/RISING/FALLING), LEDC PWM incl. shared timers, ADC with 11 dB range, `millis/micros/delay` in simulated time, NVS (`Preferences`) kept across resets, boot strapping (GPIO12) |
| Wiring | `hardware/electronics/netlist.json` decides what every pin is connected to: dividers, pull-ups, PCF8574 bits |
| I²C bus | Address ACK/NACK, wrong SDA/SCL pins, address clashes (wired-AND corruption on reads), transfer time at the set clock |
| HC-SR04 | TRIG pulse ≥ 10 µs, ECHO pulse 5.83 µs/mm, 38 ms "no echo" pulse that blocks new triggers, blind zone, dropouts, 5 V ECHO level |
| VL53L0X | Register-level enough for the Pololu library: ID, SPAD info, reference calibration, continuous ranging every 33 ms, interrupt flag, address change, XSHUT reset, 30 mm blind zone |
| TCS34725 | Command byte, auto-increment, ATIME/gain, integration time, AVALID, saturation |
| MPU6050 | Sleep after power-up, WHO_AM_I, range settings, per-boot gyro bias, drift, noise |
| PCF8574 | Quasi-bidirectional pins, line-array inputs, XSHUT outputs, LED sink |
| Encoders | One slot-sensor pulse per slot edge from the real wheel angle, comparator chatter |
| TB6612FNG | IN1/IN2/PWM truth table (drive, short brake, coast), STBY, VM drop, motor current from back-EMF |
| MG90S | Pulse width/frequency check, limp when unpowered (band pulls the claw down) |
| Power | 2S pack OCV + internal resistance + wiring, T3A fuse heating, MP1584/LM2596 dropout and current limits, DevKit 3.3 V regulator, brownout reset (RAM lost, NVS kept) |
| Capacitors (transient) | Every 16 ms tick is solved in 2 µs steps: each rail = the capacitor we add (`cap_uF`, `esr_ohm`) + the ones on the module (`module_cap_uF`); each regulator catches a load step within `response_ms` and never above its current limit, the capacitors carry the load meanwhile. 470 µF at VBAT, 100 µF on 5 V and 3V3, 1000 µF at the servo. Servo start surge (up to ~1.2 A, ~3 ms). `DIP` warnings when 5V < 4.5 V, SERVO < 4.0 V, 3V3 < 3.0 V; brownout uses the lowest point inside the tick; `POWER` summary every 10 s. Fault example `faults/no_added_caps.json`. Not modelled: motor PWM ripple at 20 kHz, wire inductance spikes |

## Real ESP32 build

`firmware/platformio.ini` builds the same sources for the ESP32-WROOM-32 DevKit (Arduino core 2.0.17):

```bash
cd firmware
pio run -t upload -e esp32dev      # mission firmware
pio run -t upload -e bench         # Section 1 planner timing only (BENCH lines on the serial monitor)
pio device monitor
```

On the ESP32 the Section 1 route planner runs on core 0 while the control loop keeps its 16 ms ticks on core 1; the end of Section 1 logs the planner's real CPU time.

## Limits

- The firmware is compiled for the PC, not the Xtensa CPU. Loop timing comes from simulated time, not measured CPU cycles.
- Electrical behaviour is static (levels, currents). Fast transients, noise coupling, solder faults and fake chips aren't modelled.
- Real sonar echoes off cube corners and real colour/IR surfaces come from the Webots sensor models.

## Fault examples

`sim/vhw/faults/*.json` with the worlds `_t_vhw_divider_and_i2c.wbt` and `_t_vhw_gpio12_pullup.wbt` show what a wiring mistake looks like.
