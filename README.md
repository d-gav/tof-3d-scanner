# ToF 3D Scanner (ECE 5730)

A time-of-flight sensor rides up and down on a stepper-driven carriage, aimed at an object on a stepper-driven turntable. Each sample (carriage height, turntable angle, ToF distance) becomes a point in cylindrical coordinates around the turntable axis, and the RP2350 draws the growing point cloud as a 3D wireframe on a VGA monitor.

Target board: Raspberry Pi Pico 2 (RP2350). Built with Pico SDK 2.3.1 through the Raspberry Pi Pico VS Code extension.

## Projects

| Folder | What it is | Status |
|---|---|---|
| [`scanner_display/`](scanner_display/) | The main firmware. VGA point-cloud / wireframe viewer with 3 rotary encoders for the camera, plus live readings from the real VL53L4CD (on-screen and over USB serial). The point cloud is still a **simulated** scan until the motors are in. | Working |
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
| 4, 5 | I2C0 SDA/SCL: VL53L4CD | both |
| 10, 11 | Elevation encoder A, B (B is RC low-passed) | scanner_display |
| 12, 13 | Zoom encoder A, B (B is RC low-passed) | scanner_display |
| 14, 15 | Yaw encoder A, B (B is RC low-passed) | scanner_display |
| 16–21 | VGA: Hsync, Vsync, Green lo, Green hi, Blue, Red | scanner_display |

## scanner_display

- **Data:** samples are stored in a `[height level][turntable step]` grid (40 × 72). `add_scan_point(level, step, height_mm, angle_rad, tof_mm)` converts a raw reading to `r = SENSOR_TO_AXIS_MM - tof`. A miss leaves its cell empty.
- **Rendering:** 640×480, 16 colors, double-buffered at 60 fps. The wireframe connects each point to its neighbor around the ring and the one above it. Edges that jump more than `EDGE_BREAK_MM` are dropped (outliers and depth discontinuities). Core 0 and core 1 each draw half of the screen's rows.
- **Camera:** sits on a sphere aimed at the object. Yaw (GPIO 14/15), elevation (10/11) and zoom (12/13) encoders.
- **Real ToF sensor:** `tof_sensor.c` reads the VL53L4CD on core 1 without blocking. A small distance-vs-time plot (0–400 mm, last 240 readings, about 12 s) is drawn over the lower left of the 3D view: valid readings are a green line, invalid ones are red dots. The readings are **not** added to the point cloud yet. If the sensor is unplugged, it retries every 2 s.
- **Turntable motor:** `turntable.c` drives a DRV8825 with a hardware-PWM STEP signal on GPIO 2 (from `motor_code/pwm-demo.c`): the PWM frequency is the step rate. A PWM wrap interrupt counts steps, so the screen shows the turntable angle. It starts stopped; `f <hz>` on UART0 sets the rate (10–6000, 0 = stop). Set `TT_MICROSTEPS` and `TT_GEAR_RATIO` in `turntable.h` to match the hardware. DIR and MODE are wired externally. The carriage (z) motor isn't driven yet.
- **Two serial consoles:**
  - UART0 (GPIO 0/1, 115200), display commands: `s` toggle spin · `r` rescan · `m` dots/wireframe mode · `n` simulated sensor noise preset · `y <deg>` / `p <deg>` set yaw / pitch · `f <hz>` turntable step rate.
  - USB serial, ToF stream: every reading plus a statistics line every 50 valid readings. Keys: `t` timing budget · `v` per-reading output on/off · `r` reset stats · `h` help. USB also lets `picotool load -f` flash without pressing BOOTSEL.
- **On-screen timing:** total draw time vs. the 16.7 ms budget, overrun count, and a per-stage breakdown.
- **Hooking up real hardware:** replace `fake_tof_reading()` and the "REAL HARDWARE GOES HERE" block in `protothread_scan()`.

## vl53l4cd_test

- **Wiring:** VIN → 3V3(OUT), GND → GND, SDA → GPIO 4, SCL → GPIO 5. Leave XSHUT and GPIO1 unconnected.
- **Output:** every reading (distance, range status, sigma, signal and ambient rates), plus a statistics line every 50 valid readings: mean, std dev, min/max, valid %, rate.
- **Keys (USB serial):** `t` cycle timing budget (10–200 ms) · `v` verbose on/off · `r` reset stats · `h` help.
- **Driver:** [`lib/vl53l4cd/`](lib/vl53l4cd/) is ST's VL53L4CD ultra-lite driver (BSD-3-Clause, from [stm32duino/VL53L4CD](https://github.com/stm32duino/VL53L4CD)), ported from Arduino C++ to plain C on the Pico SDK's I2C.
