# ToF 3D Scanner (ECE 5730)

A time-of-flight sensor rides up and down on a stepper-driven carriage, aimed at an object on a stepper-driven turntable. Each sample (carriage height, turntable angle, ToF distance) becomes a point in cylindrical coordinates around the turntable axis, and the RP2350 draws the growing point cloud as a 3D wireframe on a VGA monitor.

Target board: Raspberry Pi Pico 2 (RP2350). Built with Pico SDK 2.3.1 through the Raspberry Pi Pico VS Code extension.

## Projects

| Folder | What it is | Status |
|---|---|---|
| [`scanner_display/`](scanner_display/) | VGA point-cloud / wireframe viewer with 3 rotary encoders for the camera. Uses a **simulated** scan and ToF error model until the hardware is ready. | Working |
| [`vl53l4cd_test/`](vl53l4cd_test/) | Bring-up and noise characterization for the Adafruit VL53L4CD ToF breakout. Streams readings and statistics over USB serial. | New |

Each folder is a standalone Pico SDK project: open it in VS Code with the Pico extension, or build from the command line:

```sh
cmake -S scanner_display -B scanner_display/build -G Ninja
cmake --build scanner_display/build
```

## Pin map (so far)

| GPIO | Use | Project |
|---|---|---|
| 0, 1 | UART0 TX/RX (serial console) | both |
| 4, 5 | I2C0 SDA/SCL: VL53L4CD | vl53l4cd_test |
| 10, 11 | Elevation encoder A, B (B is RC low-passed) | scanner_display |
| 12, 13 | Zoom encoder A, B (B is RC low-passed) | scanner_display |
| 14, 15 | Yaw encoder A, B (B is RC low-passed) | scanner_display |
| 16–21 | VGA: Hsync, Vsync, Green lo, Green hi, Blue, Red | scanner_display |

## scanner_display

- **Data:** samples are stored in a `[height level][turntable step]` grid (40 × 72). `add_scan_point(level, step, height_mm, angle_rad, tof_mm)` converts a raw reading to `r = SENSOR_TO_AXIS_MM - tof`. A miss leaves its cell empty.
- **Rendering:** 640×480, 16 colors, double-buffered at 60 fps. The wireframe connects each point to its neighbor around the ring and the one above it. Edges that jump more than `EDGE_BREAK_MM` are dropped (outliers and depth discontinuities). Core 0 and core 1 each draw half of the screen's rows.
- **Camera:** sits on a sphere aimed at the object. Yaw (GPIO 14/15), elevation (10/11) and zoom (12/13) encoders.
- **Serial (UART0, 115200):** `s` toggle spin · `r` rescan · `m` dots/wireframe mode · `n` simulated sensor noise preset · `y <deg>` / `p <deg>` set yaw / pitch.
- **On-screen timing:** total draw time vs. the 16.7 ms budget, overrun count, and a per-stage breakdown.
- **Hooking up real hardware:** replace `fake_tof_reading()` and the "REAL HARDWARE GOES HERE" block in `protothread_scan()`.

## vl53l4cd_test

- **Wiring:** VIN → 3V3(OUT), GND → GND, SDA → GPIO 4, SCL → GPIO 5. Leave XSHUT and GPIO1 unconnected.
- **Output:** every reading (distance, range status, sigma, signal and ambient rates), plus a statistics line every 50 valid readings: mean, std dev, min/max, valid %, rate.
- **Keys (USB serial):** `t` cycle timing budget (10–200 ms) · `v` verbose on/off · `r` reset stats · `h` help.
- **Driver:** `vl53l4cd.c/.h` is ST's VL53L4CD ultra-lite driver (BSD-3-Clause, from [stm32duino/VL53L4CD](https://github.com/stm32duino/VL53L4CD)), ported from Arduino C++ to plain C on the Pico SDK's I2C.
