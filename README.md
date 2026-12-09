# ToF 3D Scanner (ECE 5730)

A time-of-flight sensor rides up and down on a stepper-driven carriage, aimed at an object on a stepper-driven turntable. Each sample (carriage height, turntable angle, ToF distance) becomes a point in cylindrical coordinates around the turntable axis, and the RP2350 draws the growing point cloud as a 3D wireframe on a VGA monitor.

Target board: Raspberry Pi Pico 2 (RP2350). Built with Pico SDK 2.3.1 through the Raspberry Pi Pico VS Code extension.

## Projects

| Folder | What it is | Status |
|---|---|---|
| [`scanner_display/`](scanner_display/) | The main firmware. Live scanner: spins the turntable, reads the VL53L4CD, and steps the carriage up level by level, and draws the scan as a 3D point cloud / wireframe on VGA, with 3 rotary encoders for the camera. | Working |
| [`vl53l4cd_test/`](vl53l4cd_test/) | Standalone sensor bring-up and noise characterization: readings and statistics over USB serial, no display. | Working |
| [`lib/vl53l4cd/`](lib/vl53l4cd/) | VL53L4CD driver shared by both projects. | |

Each folder is a standalone Pico SDK project: open it in VS Code with the Pico extension, or build from the command line:

```sh
cmake -S scanner_display -B scanner_display/build -G Ninja
cmake --build scanner_display/build
```

## Pin map (so far)

| GPIO | Use | Project |
|---|---|---|
| 0, 1 | UART0 TX/RX (display command console) | scanner_display |
| 2 | Turntable DRV8825 STEP (PWM) | scanner_display |
| 6, 7 | Carriage DRV8825 STEP, DIR | scanner_display |
| 4, 5 | I2C0 SDA/SCL: VL53L4CD | both |
| 10, 11 | Elevation encoder A, B (B is RC low-passed) | scanner_display |
| 12, 13 | Zoom encoder A, B (B is RC low-passed) | scanner_display |
| 14, 15 | Yaw encoder A, B (B is RC low-passed) | scanner_display |
| 16–21 | VGA: Hsync, Vsync, Green lo, Green hi, Blue, Red | scanner_display |

## scanner_display

- **Data:** samples are stored in a `[height level][turntable step]` grid (61 × 72, 0–300 mm). Each ToF reading is tagged with the turntable angle at the middle of its measurement and filed into that angle's 5° slot of the ring at the carriage's current level (z / 4 mm), overwriting the previous revolution. `add_scan_point()` converts the reading to `r = sensor_to_axis_mm - tof`. Invalid readings, or readings at or past the axis, leave the slot empty. Points are colored by radius from the turntable axis, blue at the axis through magenta at 90 mm (`TABLE_RADIUS_MM`). Readings with sigma (the sensor's own error estimate) ≥ 2 mm (mostly mixed returns at the object's edges) are skipped by default; `q <mm>` changes the cutoff, and `q 0` turns it off. To fill every slot at ~20 readings/s, keep the table at or below ~16 rpm (about `f 440`).
- **Rendering:** 640×480, 16 colors, double-buffered at 60 fps. The wireframe connects each point to its neighbor around the ring and the one above it. Edges that jump more than `EDGE_BREAK_MM` are dropped (outliers and depth discontinuities). Core 0 and core 1 each draw half of the screen's rows.
- **Camera:** sits on a sphere aimed at the object. Yaw (GPIO 14/15), elevation (10/11) and zoom (12/13) encoders.
- **Real ToF sensor:** `tof_sensor.c` reads the VL53L4CD on core 1 without blocking. If the sensor is unplugged, a red warning appears on screen and it retries every 2 s.
- **Turntable motor:** `turntable.c` drives a DRV8825 with a hardware-PWM STEP signal on GPIO 2 (from `motor_code/pwm-demo.c`): the PWM frequency is the step rate. The step count, and so the turntable angle, is computed from the exact PWM period and elapsed time, so no steps are missed when the CPU is busy. The table only turns during a scan: it starts once the carriage reaches z = 0, keeps spinning through the level-to-level moves (starting and stopping without a ramp can skip steps), and stops after the last level or an abort. Each level waits at least one revolution after settling, then until every 5° slot has a reading (up to 3 revolutions). Scans run it at 100 Hz; `f <hz>` on UART0 sets the scan rate (10–6000), and takes effect right away if a scan is running. `c <steps>` trims the STEP pulses per table revolution at run time (default 1600, `TT_STEPS_PER_TABLE_REV` in `turntable.h`), and `a <mm>` sets the sensor-face-to-axis distance (default 235 mm, `SENSOR_TO_AXIS_MM` in `scanner.c`). DIR and MODE are wired externally.
- **Carriage motor:** `carriage.c` drives a second DRV8825 (STEP GPIO 6, DIR GPIO 7). A repeating timer generates and counts every STEP pulse, so moves are exact and the carriage can come back down. There's no limit switch: z = 0 is wherever the carriage is at power-up, or wherever `o` was last sent. Calibrated at 200 steps/mm (`u 5` moves exactly 5 mm); `z <steps/mm>` changes it at run time, and `CAR_DIR_UP` in `carriage.h` sets which DIR level moves up.
- **Scanning:** `g` starts a scan (nothing moves vertically at power-up). It clears the point cloud, moves to z = 0, then at each level waits one full turntable revolution and steps up 5 mm, up to the scan top: default 50 mm (wire length), set with `t <mm>` up to 300 mm. Lowering `t` mid-scan stops the climb. At the end it returns to z = 0 and holds the result; `r` clears it. `x` aborts and returns to z = 0. Readings are only filed while the carriage is stopped. **The carriage must be at the bottom before power-up or reset**, since that position becomes z = 0.
- **Two serial consoles:**
  - UART0 (GPIO 0/1, 115200), commands: `s` toggle spin · `r` clear the ring · `m` dots/wireframe mode · `y <deg>` / `p <deg>` set yaw / pitch · `f <hz>` turntable step rate during scans · `h` command list (also printed at reset) · `v <mm/s>` carriage speed (default 4) · `q <mm>` sigma cutoff · `a <mm>` sensor-to-axis distance · `c <steps>` steps per table revolution · `g` scan · `x` abort · `u <mm>` jog · `o` set z = 0 · `z <steps/mm>` carriage calibration · `t <mm>` scan top · `l <n>` levels per scan.
  - USB serial, ToF stream: every reading plus a statistics line every 50 valid readings. Keys: `t` timing budget · `v` per-reading output on/off · `r` reset stats · `h` help. USB also lets `picotool load -f` flash without pressing BOOTSEL.
- **On-screen timing:** total draw time vs. the 16.7 ms budget, overrun count, and a per-stage breakdown.
## vl53l4cd_test

- **Wiring:** VIN → 3V3(OUT), GND → GND, SDA → GPIO 4, SCL → GPIO 5. Leave XSHUT and GPIO1 unconnected.
- **Output:** every reading (distance, range status, sigma, signal and ambient rates), plus a statistics line every 50 valid readings: mean, std dev, min/max, valid %, rate.
- **Keys (USB serial):** `t` cycle timing budget (10–200 ms) · `v` verbose on/off · `r` reset stats · `h` help.
- **Driver:** [`lib/vl53l4cd/`](lib/vl53l4cd/) is ST's VL53L4CD ultra-lite driver (BSD-3-Clause, from [stm32duino/VL53L4CD](https://github.com/stm32duino/VL53L4CD)), ported from Arduino C++ to plain C on the Pico SDK's I2C.
