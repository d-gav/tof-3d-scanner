---
title: "ToF 3D Scanner"
subtitle: "ECE 5730 Final Project"
author:
  - Demetrios Gavalas (deg273)
  - Akmal Rupasingha (ar2346)
  - Parishee Bajaj (pb587)
date: December 2026
lang: en
---

<div class="video">
<iframe src="https://www.youtube.com/embed/DaVkLRCv9Ag" title="Project demo video" allow="accelerometer; autoplay; clipboard-write; encrypted-media; gyroscope; picture-in-picture; web-share" referrerpolicy="strict-origin-when-cross-origin" allowfullscreen></iframe>
</div>

# Project Introduction

We built a 3D scanner that measures a real object with a laser distance sensor and draws a 3D model of it, live, on a VGA monitor. The whole system, including two stepper motors, the sensor, and the graphics, runs on a single Raspberry Pi Pico 2 (RP2350).

The object sits on a turntable driven by a stepper motor, and a VL53L4CD time-of-flight (ToF) sensor rides on a second, stepper-driven carriage that moves up and down beside it. As the table spins, the sensor measures the distance to the object's surface about 20 times a second. Each reading is combined with the turntable's angle and the sensor's height to become one point in cylindrical coordinates $(r, \theta, z)$. The scanner works level by level: one full revolution at each height, then up 5 mm. The point cloud builds up on screen as the scan runs, drawn as dots or a wireframe, and three rotary encoders let us orbit and zoom the camera around the model while it grows. What makes the project interesting is that it brings three very different jobs onto one microcontroller at the same time: precise motor timing, reading a sensor that counts single photons of laser light, and real-time 3D graphics at 60 frames per second. 

# High Level Design

## Rationale and sources
We were inspired by a past project in ECE 4760 called the [PicoScope](https://ece4760.github.io/Projects/Spring2025/am2589_dcl252_mpm297/index.html) by Mac Marsh, Dalton Luce, Arnav Muthiayan. They used a rotating ToF sensor to create a LiDAR system. At its core, they used the ToF sensor to map the distance of items facing outwardly from the axis of rotation. We wanted to see if we could rotate an object and use a ToF sensor into the axis of rotation to map the surface of different objects and display a point cloud onto the VGA display. 

## Background Math and Sensor Model

Our distance sensor is a time-of-flight sensor (the VL53L4CD). It measures distance the way you might time an echo, but with light. The sensor fires very short pulses of invisible infrared laser light and has a grid of tiny detectors sensitive enough to catch single particles of light (photons) as they bounce back. For each photon, it records how long after the pulse it arrived. Light travels at a known speed, so the round-trip time $t$ gives the distance:

$$
d = \frac{c\,t}{2}
$$

where $c$ is the speed of light, and we divide by 2 because the light travels to the object and back.

One reading takes 50 ms, during which the sensor fires many pulses and keeps a tally of when each photon arrived. Laser photons that bounced off the object all arrive at about the same time, so they pile up into a peak. Background light from the room arrives at random times, so it forms a flat floor under that peak. The sensor reports the distance at the center of the peak, along with a few other values: a status code (0 means the reading is valid), the signal rate (how much laser light came back), the ambient rate (how much room light it saw), and sigma. Sigma is the sensor's own estimate of how far off the distance might be, in millimeters, like a plus-or-minus. A tall, narrow peak gives a small sigma; a short or wide peak, or a lot of room light, gives a large one.

The laser also spreads out in a cone about $18^\circ$ wide, so the sensor measures a small patch of the object instead of a single point. This matters most at an object's edge, where part of the cone hits the object and part hits whatever is behind it. The photons then come back at two different times, and the sensor averages them into a distance somewhere behind the real edge. Because the photons are spread out instead of forming one sharp peak, that reading also gets a high sigma, which is how we detect and remove these readings (see Program details).

<!-- area: motor control and estimation -->
### Estimating angle and height

Each reading is converted to a radius from the turntable axis, then to Cartesian coordinates:

$$
r = d_\text{axis} - d_\text{ToF}, \qquad x = r\cos\theta, \qquad y = -r\sin\theta
$$

Our motors are stepper motors, which turn a small, fixed amount every time they receive an electrical pulse. That means we never need a sensor to measure where the turntable is: we always know, because we are the ones sending every pulse. It takes 1600 pulses to turn the table one full revolution, so each pulse moves the table $360^\circ / 1600 = 0.225^\circ$. To find the table's angle, we divide the number of pulses sent so far by 1600 to get how far around the table is, then multiply by $360^\circ$:

$$
\theta = \frac{\text{pulses sent}}{1600} \times 360^\circ
$$

(the count wraps back to zero after every full turn).

The pulses come from a hardware timer (PWM) that sends them at a steady rate, 100 per second during a scan. So instead of counting each pulse as it goes out, we multiply how long the table has been spinning by that rate, which gives the exact count even when the processor is busy. A single distance reading takes 50 ms, and the table keeps turning during that time, so we label each reading with the table's angle at the middle of its 50 ms measurement. The sensor's height works the same way. The carriage motor counts every step it takes up or down, and since 200 steps move the sensor 1 mm, its height is the step count divided by 200. With the angle, the height, and the radius from the equation above, every reading becomes a point in 3D.

<!-- area: graphics (deg273) -->
### 3D projection

The view rotates by yaw $\psi$ about the table axis and by pitch $\phi$ about the screen's horizontal axis, then uses a pinhole projection:

$$
\begin{aligned}
x_r &= x\cos\psi - y\sin\psi, & y_r &= x\sin\psi + y\cos\psi \\
\text{depth} &= y_r\cos\phi - z_c\sin\phi, & \text{up} &= z_c\cos\phi + y_r\sin\phi \\
s &= \frac{f}{d_\text{cam} + \text{depth}}, & (s_x, s_y) &= (320 + x_r s,\; 255 - \text{up}\cdot s)
\end{aligned}
$$

We convert readings from cylindrical $(r, \theta, z)$ points to Cartesian $(x, y, z) coordinates when they are stored. Each needs four trigonometry operations, the $\sin$ and $\cos$ for yaw and pitch. The frame is fixed to the object, with the origin at the bottom of the center axis. $z$ points up the axis and $x$ points on the reference line. 

Yaw is implemented as a 2D rotation of $x$ and $y$ about the table axis. Changing the yaw looks like spinning the object on the turntable. We set $z_c = z - 100$ mm, so yaw is about the camera origin at the center of the turntable rather than at the camera's focal point. Likewise, pitch is a rotation depth and height about the horizontal axis. 

A point at distance $D = d_\text{cam} + \text{depth}$ lands $f/D$ pixels per mm from the screen center. We set a focal length of $f = 700$, with a 620px screen the horizontal feel of view is $\approx 49^\circ$. Points with $D < 10$ are dropped as they are behind the camera. Zooming changes the distance between the camera and the origin. 

## Logical structure

<figure>
  <img src="images/data_flow.svg" alt="Block diagram of the firmware's data flow. On core 1, the VL53L4CD reading, the turntable angle and the carriage height feed file_reading and add_scan_point, which write the shared grid. On core 0, the encoders set the camera, project_points projects the grid to screen coordinates, and both cores draw the wireframe into the VGA frame buffer.">
  <figcaption>How a reading becomes a pixel. Amber blocks run on core 1, blue blocks on core 0, and the pink grid in the middle is the only data the two sides share. Arrows are labeled with the values that cross them.</figcaption>
</figure>

The firmware is split across the RP2350's two cores. Core 1 runs the scan: it reads the sensor, drives the motors, and turns each reading into a point. Core 0 runs the graphics: it projects the points onto the screen and draws them. The only data the two cores share is the `grid` of points (see Graphics), which core 1 only writes to and core 0 only reads from.

Each point comes from three independent sources. `tof_service()` polls the VL53L4CD over I2C without blocking, writes the distance, sigma, and range status into `tof_live`, and increments `count` when a new reading comes in. The turntable angle comes from `turntable_angle_deg()`, which calculates it from the elapsed time and the step rate, and the carriage height comes from `carriage_z_mm()`, which counts every step the carriage takes.

When `count` changes, `file_reading()` checks that the carriage is stopped and the turntable is spinning, then picks the reading's cell in the grid. The level is the height divided by 5 mm, and the slot is the angle at the middle of the 50 ms measurement divided by $5^\circ$. Readings with a sigma at or above the cutoff are dropped. `add_scan_point()` then computes $r$, $x$, $y$, and the color, and writes the point into `grid[level][slot]`.

On core 0, each frame reads the encoders to update yaw, pitch, and zoom, and `project_points()` runs every valid cell through the projection, storing the results in `scr_x`, `scr_y`, and `scr_ok`. The wireframe is split between both cores at row `split_y`: core 0 draws the rows above it and core 1 draws the rows below, synchronized with two semaphores. The sensor gives about 20 readings per second while the screen draws at 60 FPS, and the two aren't synchronized. Since each frame re-projects the whole grid, a new point just shows up on the next frame.

## Hardware/software tradeoffs


We use double buffered graphics running at 60 FPS, giving a frame time of 16.7 ms to caclulate each frame. Each frame, we iterate over the grid of points and write `scr_x`, `scr_y`, and `scr_ok`, effectively caching the coordinates in memory to save having to recalculate them We found that the 30 FPS mode did not work well for us. 


<!-- area: motor control and estimation -->

We chose stepper motors instead of regular DC motors with encoders. A stepper motor is open loop: every pulse moves it a fixed amount, so we know where it is just by knowing how many pulses we sent, with no sensor needed. A DC motor with an encoder is closed loop: the encoder measures where the motor actually is, and a PID controller keeps adjusting the motor until it reaches a target angle. Closed loop is more robust, but it needs an extra sensor and careful tuning. Our turntable never needs to stop at a target angle. It just spins slowly and steadily, and we only need to know where it is each time a reading comes in. Counting pulses already tells us that, so a closed-loop system would have added work without making the scan better. The downside of open loop is that if the motor ever skipped a step, nothing would notice. We avoid that by spinning slowly, keeping the load light, and never suddenly stopping and restarting the table during a scan.

<!-- area: sensor reads -->
The sensor's laser spreads out in a cone about $18^\circ$ wide, so instead of measuring a single point, it measures a patch of the object that gets bigger the farther away the object is. At 200 mm, that patch is roughly 60 mm across. This rounds off sharp corners and blurs small details. Moving the sensor closer makes the patch smaller and the edges sharper, but the sensor still has to sit far enough back to fit the widest object we want to scan. We accepted some rounding as a limit of the sensor, and handled the worst readings at edges in software instead.

The second tradeoff is how long each reading takes, called the timing budget. A longer budget lets the sensor collect more photons, which makes each reading less noisy, but it also means fewer readings per second. We kept the default of 50 ms, which gives about 20 readings per second. Because we split each revolution into 72 angle slots of $5^\circ$ each, the table can't spin too fast, or it would skip past slots without a reading. The sigma cutoff is also a balance: if it is too strict, good readings get thrown away and the scan has holes; if it is too loose, bad edge readings show up as spikes. We chose 2 mm and made it adjustable while the scanner runs with the `q` command.

## Standards and patents

The display output follows the VGA standard at 640×480 and 60 Hz, using the VGA driver from the course, which generates the horizontal and vertical sync signals with the RP2350's PIO. The ToF sensor communicates over I2C in fast mode at 400 kHz, using ST's VL53L4CD driver ported to the Pico SDK. The debug console is a standard UART at 115200 baud. The VL53L4CD is a Class 1 laser product under IEC 60825-1, so it is eye-safe in normal use and needed no extra precautions.

There are many commercial 3D scanners that work on the same idea of spinning an object on a turntable and measuring it from the side, usually with a laser line and a camera or with structured light. Our scanner is much simpler and lower resolution, and the techniques we used, a turntable, a single-point distance sensor, and stepper motor dead reckoning, are well known. We did not search for patents that might cover the design, and we are not pursuing any patents ourselves.

# Program/Hardware Design

## Program details

The program is built on the course protothreads library, with a separate scheduler on each core. Core 0 runs two threads: `protothread_render`, which draws each frame, and `protothread_serial`, which reads commands from the UART console. Core 1 runs three: `protothread_tof`, which reads the sensor and files each reading into the grid, `protothread_scan`, which moves the motors through a scan, and `wire_helper`, which draws the bottom part of the wireframe for core 0. Before the schedulers start, `main` sets up the VGA output, the sensor, the encoders, and both motors, then launches core 1.

The threads pass data through a few shared variables instead of queues or messages. The sensor thread publishes its latest reading in `tof_live`, the motor modules expose their position through `turntable_angle_deg()` and `carriage_z_mm()`, and the finished points go into the `grid`. The serial thread sets flags like `scan_start_request` and `clear_request` that the core 1 threads check on their next pass. Each of these has one writer, so the only locking needed is in the turntable step count and the wireframe split (see Logical structure).

<!-- area: sensor reads -->
### Sensor reads

We used Claude Code to port ST's VL53L4CD ultra lite driver (ULD) to the Pico SDK. The sensor is on I2C0 at 400 kHz. `tof_init()` runs once in main before the threads start. `tof_service()` is called every 2 ms by `protothread_tof`. A service call may not have ready data, in which case the function returns immediately. When a reading is ready, the sensor interrupt is cleared and the distance and sigma values are copied into `tof_live`, and `count` is incremented. 

<!-- area: motor control and estimation -->
### Motor control and scan sequencing

The STEP pin of the turntable (GPIO 2) is driven by a PWM channel at a 50% duty cycle. The default scan rate is 100 steps/s, which is one revolution every 16 s, or 3.75 RPM. `turntable_steps()` computes the count of steps from the time since the turntable rate was last set based on the clock divider and PWM period. Each time the rate changes, the start time, step count, divider, and PWM period are recorded.

The STEP pin of the sensor carriage (GPIO 6) is toggled by a repeating timer. The falling edge updates the position in steps.

The scan sequence is controlled with `protothread_scan`, and follows a general sequence.

1. Clear the grid, move the carriage to $z = 0$, and start the turntable.
2. For each level: move up 5 mm, wait 200 ms for the carriage to settle, and reset that level's coverage.
3. Stay on the level until the table has made at least one full revolution and every one of the 72 slots has a reading. If some slots are still empty after 3 revolutions, move on anyway.
4. After the last level (set with `t` or `l`), stop the turntable and return the carriage to $z = 0$.

We drove the motor by sending a PWM signal to the DRV8825 driver
<!-- area: graphics (deg273) -->
### Graphics

Points are stored in a fixed size `grid[61][72]` data structure, indexed by height and angle in $5$ mm / $5^\circ$ steps. Each cell in the grid stores:

- $r$, $\theta$ and $z$
- cached $x$ and $y$
- sigma
- a color
- a `valid` flag

`add_scan_point`, on core 1, computes $r$, $x$, and $y$ as well as the color. A memory barrier separates the writes to the data fields from the write to the valid flag, so half-written cells aren't read by core 0. 8 colors are assigned based on the radius field. 

The frame loop `protothread_render` runs on core 0. On each frame it waits for `vsync`, reads from the encoders, and updates the sine and cosine values for the elevation and yaw indicated by the encoders. Then, it clears the buffer, draws the static parts of the UI, the table circle and axis. Then, it projects every point and draws the dots, and finally it draws text. 

To project the points, we iterate through the `grid` and call `project` on each cell. Points are meshed based on their neighbors in the `grid`, so each cell has an edge with `[l][s+1]`, `[l+1][s]`. Missing or rejected readings have invalid cells, an edge is skipped if its neighbors are not valid. To efficiently draw lines without missing frames we use Bresenham's algorithm along with 4 bit color. For large numbers of points however the frame thread will still miss timing, especially when zoomed in. 

The camera is controlled with 3 rotary encoders for pitch, yaw, and zoom respectively. Interrupts are triggered on the falling edge of terminal A of the encoder, and the handler reads B for the direction. The A pins are debounced with a 10 µF capacitor. 

## Hardware details

<!-- area: assembly -->
| GPIO | Function |
|------|----------|
| 0 / 1 | UART0 console |
| 2 | Turntable STEP (DRV8825, PWM) |
| 4 / 5 | I2C0 SDA / SCL to VL53L4CD |
| 6 / 7 | Carriage STEP / DIR (DRV8825) |
| 10 / 11 | Pitch (elevation) encoder A / B |
| 12 / 13 | Zoom encoder A / B |
| 14 / 15 | Yaw encoder A / B |
| 16 to 21 | VGA |

: Pin assignments

### Assembly

<figure>
  <img src="images/scanner_assembly.svg" alt="Scanner assembly redrawn from the original sketch, showing the turntable and its stepper, the VL53L4CD on the vertical lift, and the Pico 2 feeding a VGA monitor.">
  <figcaption><em>Graphic generated by Claude Opus 5.5, prompted with each component and labeled specification.</em></figcaption>
</figure>

We used motors to drive our turntable and linear actuator, and for both we used a NEMA-17 stepper motor from Adafruit. We drove both motors using two DRV8825 stepper motor driver boards. We chose both of these parts because of the extensive documentation and software library Adafruit provided. 

The target object is placed on a constantly rotating turntable so that it can be scanned all the way around. Since our motor was not driving any other gears and would not be placed under unreasonable load, we decided to affix the end of the motor shaft directly to the center of the turntable. We did this by 3-D printing a disk that we could slot into the end of the shaft and then glued that disk to the bottom of our 3-D printed turntable platform. This way we were able to achieve a 1:1 rotation between the motor and the turntable.

The sensor had to move up and down finite amounts, pausing at each step to get a complete circumferential scan. To achieve this, we needed an accurate linear actuator that would be able to move the same amount in each step without drift. We attached our motor using a shaft coupler to a threaded rod with a lead screw. The lead screw was then attached to a linear guide rail that would allow for the screw to move up or down as the motor rotated but also stay at a constant height/point on the threaded rod when the motor was stationary. The guide rail and the motor + threaded rod system were both screwed onto a plank of wood to provide a strong, portable base and ensure that the rod and guide rail were always parallel to each other.

The VL53L4CD ToF sensor was clamped between the 2 metal platforms that screw together to join the lead screw to the linear guide rail. Since the sensor was relatively light we did not need to worry about using any extra mounting. 

We used one breadboard for all of our wiring coming to the RP2350. We connected the wiring coming out of both motors to the drivers on our breadboard. We left the microstep pins disconnected on both of the drivers so each pulse we sent the drivers corresponded with 1/8 of a full step. For the ToF sensor we used a JST PH connector and extended the power & I2C wires to allow for it to connect to the RP2350 on the breadboard while allowing the sensor to travel to the tallest part of the threaded rod. The breadboard also housed the VGA DAC that we received from a prior lab, which let us drive the VGA display, and 3 rotary encoders that let the user zoom in and rotate on 2 different axes.

We used a 12V power supply to drive each of the motors since we were surpassing current limit if we drove both motors with the same supply. The ToF sensor was powered off the 3.3V output on the RP2350. 

## Things that didn't work

We had to make several optimizations for the graphics to draw to the screen fast enough. For one, the library's line drawing was too slow for full wireframe animations. We ameliorated this by writing lines directly into the frame buffer using Bresenham's line algorithm. Still, frames will overrun when the mesh is zoomed in as long lines run off the screen. We added an option to disable meshing for more performant rendering of large meshes.

<!-- area: assembly -->
We initially tried to follow this [Adafruit stepper motor turntable guide](https://learn.adafruit.com/stepper-motor-turntable/overview) to create a turntable since all the CAD files were available for us to print. After we printed out all of our parts we realized the stepper motor that we were using was too tall for the casing and also we needed to harvest a part from an IKEA Lazy Susan that we did not have. After re-assessing and realizing that we wouldn't be putting a huge load on the turntable we decided to simply glue our motor shaft to the same turntable platform that we had printed earlier.


<!-- area: sensor reads -->
- Our first scans had stray points at the edges of objects that landed behind where the object actually was. This happened because the laser's cone was partly hitting the object and partly hitting the background, so the sensor averaged the two distances together. We noticed that these readings always came with a high sigma, so we added a filter that throws out any reading with a sigma of 2 mm or more, which removed most of these points. The wide cone also rounds off sharp corners, which no software filter can fully fix: scans of a rectangular wooden block came out as a rounded rectangle. We also found that the scan depends heavily on the sensor-to-axis distance we enter. With the default of 235 mm, the straight faces of the same block came out curved and warped. After changing it to 250 mm with the `a` command, the faces came out straight. This is because every point's radius is calculated by subtracting the reading from that distance, so if the distance is wrong, every point is shifted by the same amount and flat faces bend.

# Results

<figure class="results-figure">
  <div class="figure-pair" role="group" aria-label="Bottle and point cloud comparison" tabindex="0">
<img src="images/bottle_on_turntable.jpg" width="1070" height="1146" alt="A blue whiteboard cleaner spray bottle on the scanner's yellow turntable.">
<img src="images/bottle_point_cloud.jpg" width="900" height="1106" alt="The VGA display showing colored scan points that trace the bottle's body, neck, and spray head.">
  </div>
  <figcaption>The whiteboard cleaner bottle on the turntable and its completed point cloud in dots mode.</figcaption>
</figure>


The frame for a full scan at default zoom and rotation with meshing is 14,487 µs. With meshing disabled, this dips to 9,210 µs. 

# Conclusions
Overall, we were impressed with our results, as we were able to get a system that worked very close to our initial proposal. The limitations of the system were primarily based on the quality of the ToF sensor readings which we expected going in. An unexpected challenge was assembling the rig. It took some time to decide on a design that worked. Ultimately it limited the quality of the finished scan and made the system harder to use: we had to manually align the sensor with the turntable center each time, which was a time-consuming and error-prone process.

## Intellectual property

We reused code from three sources, and all of it is credited in the source files:

- The VGA driver (`vga16_graphics_v3`, with its PIO programs) and the turntable's PWM setup come from V. Hunter Adams' [RP2040 demo code](https://github.com/vha3/Hunter-Adams-RP2040-Demos) for the course.
- The protothreads header (`pt_cornell_rp2040_v1_4.h`) is Bruce Land's version for the course, built on Adam Dunkels' protothreads, which is BSD licensed.
- The sensor driver in `lib/vl53l4cd` is a port of ST's VL53L4CD ultra lite driver, taken from the [stm32duino/VL53L4CD](https://github.com/stm32duino/VL53L4CD) library. It is BSD-3 licensed, and the port keeps ST's copyright notice. We used Claude Code to port it from Arduino C++ to C on the Pico SDK.

The rest of the firmware is our own. We did not sign any non-disclosure agreements to get parts or sample code, and we did not use any trademarked names beyond describing the parts we bought.

# Appendix A: Permissions

The group approves this report for inclusion on the course website.

The group approves the video for inclusion on the course YouTube channel.

# Appendix B: Schematics

<figure>
  <img src="images/scanner_wiring_overview.png" alt="Annotated Pico wiring sketch showing the motor drivers, ToF sensor, VGA board, and three rotary encoders.">
  <figcaption>
    Scanner wiring overview. Rotary Encoder 1 controls elevation. Its A terminal connects to GP10 (pin 14), its B terminal connects to GP11 (pin 15) through the RC filter, and COM connects to Pico GND. The detailed schematic below shows the ToF connections used by the firmware, with SDA on GP4 (pin 6) and SCL on GP5 (pin 7).
  </figcaption>
</figure>

<!-- images/scanner_schematic.svg was deleted in the "schematic" commit; restore it or remove this line:
![Electrical schematic of the Pico 2 connections to the VL53L4CD sensor, stepper motor drivers, VGA resistor DAC, and rotary encoders.](images/scanner_schematic.svg)
-->

# Appendix C: Code

The full source is on GitHub at [d-gav/tof-3d-scanner](https://github.com/d-gav/tof-3d-scanner).

## scanner.c

!include ../scanner_display/scanner.c

## turntable.c

!include ../scanner_display/turntable.c

## carriage.c

!include ../scanner_display/carriage.c

## tof_sensor.c

!include ../scanner_display/tof_sensor.c

# Appendix D: Work Distribution

- Graphics: Demetrios Gavalas (deg273)
- Motor control and estimation: Akmal Rupasingha (ar2346) and Parishee Bajaj (pb587)
- Assembly: Parishee Bajaj (pb587)
- Sensor reads: Demetrios Gavalas (deg273)

# References

Datasheets:

- [VL53L4CD time-of-flight sensor](https://www.st.com/resource/en/datasheet/vl53l4cd.pdf), STMicroelectronics
- [DRV8825 stepper motor driver](https://www.ti.com/lit/ds/symlink/drv8825.pdf), Texas Instruments, and the [Pololu DRV8825 carrier](https://www.pololu.com/product/2133)
- [RP2350](https://datasheets.raspberrypi.com/rp2350/rp2350-datasheet.pdf) and [Raspberry Pi Pico 2](https://datasheets.raspberrypi.com/pico/pico-2-datasheet.pdf), Raspberry Pi
- [NEMA-17 stepper motor, 200 steps/rev, 12 V](https://www.adafruit.com/product/324), Adafruit

Code and course pages:

- [ECE 4760/5730 course page](https://ece4760.github.io/)
- V. Hunter Adams, [PIO Assembly VGA Driver for RP2040](https://vanhunteradams.com/Pico/VGA/VGA.html)
- V. Hunter Adams, [RP2040 demo code](https://github.com/vha3/Hunter-Adams-RP2040-Demos)
- [stm32duino/VL53L4CD](https://github.com/stm32duino/VL53L4CD), ST's VL53L4CD driver
- Adafruit, [VL53L4CD breakout guide](https://learn.adafruit.com/adafruit-vl53l4cd-time-of-flight-distance-sensor/overview), for the breakout board and its pinout
- V. Hunter Adams, [rotary encoder guide](https://vanhunteradams.com/Pico/Galton/Rotary_Encoder.html)

Inspiration:

- M. Marsh, D. Luce, A. Muthiayan, [PicoScope LiDAR visualizer](https://ece4760.github.io/Projects/Spring2025/am2589_dcl252_mpm297/index.html), ECE 4760, Spring 2025
- Adafruit, [Stepper motor turntable](https://learn.adafruit.com/stepper-motor-turntable/overview)
