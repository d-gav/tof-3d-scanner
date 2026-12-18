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
<iframe src="https://www.youtube.com/embed/DaVkLRCv9Ag" title="Project demo video" allowfullscreen></iframe>
</div>

# Project Introduction

We built a 3D scanner that measures a real object with a laser distance sensor and draws a 3D model of it, live, on a VGA monitor. The whole system, including two stepper motors, the sensor, and the graphics, runs on a single Raspberry Pi Pico 2 (RP2350).

The object sits on a turntable driven by a stepper motor, and a VL53L4CD time-of-flight (ToF) sensor rides on a second, stepper-driven carriage that moves up and down beside it. As the table spins, the sensor measures the distance to the object's surface about 20 times a second. Each reading is combined with the turntable's angle and the sensor's height to become one point in cylindrical coordinates $(r, \theta, z)$. The scanner works level by level: one full revolution at each height, then up 5 mm. The point cloud builds up on screen as the scan runs, drawn as dots or a wireframe, and three rotary encoders let us orbit and zoom the camera around the model while it grows. What makes the project interesting is that it brings three very different jobs onto one microcontroller at the same time: precise motor timing, reading a sensor that counts single photons of laser light, and real-time 3D graphics at 60 frames per second. 

# High Level Design

## Rationale and sources
We were inspired by a past project in ECE 4760 called the PicoScope by Mac Marsh, Dalton Luce, Arnav Muthiayan. They used a rotating ToF sensor to create a LiDAR system. At its core, they used the ToF sensor to map the distance of items facing outwardly from the axis of rotation. We wanted to see if we could rotate an object and use a ToF sensor into the axis of rotation to map the surface of different objects and display a point cloud onto the VGA display. 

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

TODO: what each step does (yaw, recentering, pitch, perspective divide), the focal length and field of view, and why straight edges stay straight.

## Logical structure

TODO: block diagram. Put it in `images/` and reference it like this (remove the comment markers):

<!-- ![System block diagram. The caption goes here.](images/block_diagram.png) -->

## Hardware/software tradeoffs

<!-- area: graphics (deg273) -->
TODO graphics: double buffering at 60 fps, projecting once per point, splitting the wireframe across both cores.

<!-- area: motor control and estimation -->
We chose stepper motors instead of regular DC motors with encoders. A stepper motor is open loop: every pulse moves it a fixed amount, so we know where it is just by knowing how many pulses we sent, with no sensor needed. A DC motor with an encoder is closed loop: the encoder measures where the motor actually is, and a PID controller keeps adjusting the motor until it reaches a target angle. Closed loop is more robust, but it needs an extra sensor and careful tuning. Our turntable never needs to stop at a target angle. It just spins slowly and steadily, and we only need to know where it is each time a reading comes in. Counting pulses already tells us that, so a closed-loop system would have added work without making the scan better. The downside of open loop is that if the motor ever skipped a step, nothing would notice. We avoid that by spinning slowly, keeping the load light, and never suddenly stopping and restarting the table during a scan.

<!-- area: sensor reads -->
The sensor's laser spreads out in a cone about $18^\circ$ wide, so instead of measuring a single point, it measures a patch of the object that gets bigger the farther away the object is. At 200 mm, that patch is roughly 60 mm across. This rounds off sharp corners and blurs small details. Moving the sensor closer makes the patch smaller and the edges sharper, but the sensor still has to sit far enough back to fit the widest object we want to scan. We accepted some rounding as a limit of the sensor, and handled the worst readings at edges in software instead.

The second tradeoff is how long each reading takes, called the timing budget. A longer budget lets the sensor collect more photons, which makes each reading less noisy, but it also means fewer readings per second. We kept the default of 50 ms, which gives about 20 readings per second. Because we split each revolution into 72 angle slots of $5^\circ$ each, the table can't spin too fast, or it would skip past slots without a reading. The sigma cutoff is also a balance: if it is too strict, good readings get thrown away and the scan has holes; if it is too loose, bad edge readings show up as spikes. We chose 2 mm and made it adjustable while the scanner runs with the `q` command.

## Standards and patents

TODO: VGA timing, I2C. Note any existing 3D scanner products.

# Program/Hardware Design

## Program details

TODO: overview of the threads on each core and how data passes between them (see the Scanner Data Flow diagram).

<!-- area: sensor reads -->
### Sensor reads

TODO: the VL53L4CD driver port, non-blocking polling on I2C0, `tof_live`, and the sigma cutoff.

<!-- area: motor control and estimation -->
### Motor control and scan sequencing

TODO: turntable PWM and the time-based step count (seqlock), the carriage repeating timer, the per-level scan loop with its coverage check, and filing each reading into a [level][slot] cell.

We drove the motor by sending a PWM signal to the TMC2209 driver
<!-- area: graphics (deg273) -->
### Graphics

TODO: the [level][slot] grid as a mesh, cylindrical → Cartesian at insert, per-frame projection, wireframe edges and the edge break, direct frame-buffer line drawing with clipping, the two-core band split, encoders for the camera, and the HUD.

## Hardware details

<!-- area: assembly -->
| GPIO | Function |
|------|----------|
| 0 / 1 | UART0 console |
| 2 | Turntable STEP (DRV8825, PWM) |
| 4 / 5 | I2C0 SDA / SCL to VL53L4CD |
| 6 / 7 | Carriage STEP / DIR (DRV8825) |
| 10 to 15 | Rotary encoders (zoom, elevation, yaw) |
| 16 to 21 | VGA |

: Pin assignments

### Assembly

<figure>
  <img src="images/scanner_assembly.svg" alt="Scanner assembly redrawn from the original sketch, showing the turntable and its stepper, the VL53L4CD on the vertical lift, and the Pico 2 feeding a VGA monitor.">
  <figcaption><em>Graphic generated by Claude Opus 5.5, prompted with each component and labeled specification.</em></figcaption>
</figure>

We used a motors to driver our turntable and linear actuator, and for both we used a NEMA-17 stepper motor from Adafruit. We drove both motors using the two Adafruit TMC2209 Stepper Motor Driver Breakout Board. We chose both of these parts because of the extensive documentation and software library Adafruit provided. 

The target object is placed on a constantly rotating turntable to allow for it circumferentially scanned. Since our motor was not driving any other gears and would not be placed under unreasonable load, we decided to affix the end of motor shift directly to the center of the turntable. We did this by 3-D printing a disk that we could slot into the end of the shaft and then glued that disk to the bottom of our 3-D printed turntable platform. This way we were able to achieve a 1:1 rotation between the motor and the turntable.

The sensor had to move up and down finite amounts, pausing at each step to get a complete circumferential scan. To achieve this, we needed an accurate linear actuator that would be able to move the same amount in each step without drift. We attached our motor using a shaft coupler to a threaded rod with a lead screw. The lead screw was then attached to a linear guide rail that would allow for the screw to move up or down as the motor rotated but also stay at a constant height/point on the threaded rod when the motor was stationary. The guide rail and the motor + threaded rod system were both screwed onto a plank of wood to provide a strong, portable base and ensure that both that the rod and guide rail were always parallel to each other 

The VL53L4CD ToF sensor was clamped in between the 2 metal platforms that screw together to join the lead screw to the linear guide rail. Since the sensor was relatively light we did not need to worry about using any extra mounting. 

We used one breadboard for all of our wiring coming to the RP2350. We connected the wiring coming out of both motors to the drivers on our breadboard. We left the microstep pins disconnected on both of the drivers so each pulse we sent the drivers corresponded with 1/8 of a full step. For the ToF sensor we used a JST PH connector and extended the power & I2C wires to allow for it to connect to the RP2350 on the breader while allowing the sensor to travel to the tallest part of the threaded rod. The breadboard also housed the the VGA DAC that we recieved from a prior lab to allow us to display to the VGA & 3 rotary encoders to allow for the user to zoom in and rotate on 2 different axes. 

We used a 12V power supply to drive each of the motors since we were surpassing current limit if we drove both motors with the same supply. The ToF sensor was powered off the 3.3V output on the RP2350. 

## Things that didn't work

<!-- area: graphics (deg273) -->
- TODO graphics: frame overruns and flicker before the fast line and core split, ghosting, encoder glitches.

<!-- area: motor control and estimation -->
- TODO motors: losing step counts at high step rates, the 200 vs. 1600 steps per revolution confusion.

<!-- area: assembly -->
We initially tried to follow this Adafruit guide (https://learn.adafruit.com/stepper-motor-turntable/overview) to create a turntable since all the CAD files were available us to print. After we printed out all of our parts we realized the stepper motor that we were using was to tall for the casing and also we needed to harvest a part from an IKEA Lazy Susan that we did not have. After re-assessing and realizing that we wouldn't be putting a huge load on the turn table we decided to simply glue our motor shaft to the same turntable platform that we had printed earlier.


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

TODO: scans of a few objects, with photos of the object next to screenshots of the scan.

<!-- area: sensor reads -->
TODO accuracy: measured vs. true dimensions, noise (sigma) on flat vs. curved surfaces.

<!-- area: motor control and estimation -->
TODO timing: scan time vs. resolution and turntable speed, slot coverage per revolution.

<!-- area: graphics (deg273) -->
TODO rendering: frame time and overruns vs. point count and zoom (from the on-screen timing line).

# Conclusions

TODO: how the results compared with what you expected, and what you'd change next time.

TODO: intellectual property: the code you reused (ST VL53L4CD ULD driver, BSD-3; V. Hunter Adams' VGA and protothreads libraries).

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

![Electrical schematic of the Pico 2 connections to the VL53L4CD sensor, stepper motor drivers, VGA resistor DAC, and rotary encoders.](images/scanner_schematic.svg)

# Appendix C: Code

Source: TODO repo link if public.

## scanner.c

!include ../scanner_display/scanner.c

## turntable.c

!include ../scanner_display/turntable.c

## carriage.c

!include ../scanner_display/carriage.c

## tof_sensor.c

!include ../scanner_display/tof_sensor.c

# Appendix D: Work Distribution

- Graphics: TODO name (deg273)
- Motor control and estimation: TODO
- Assembly: TODO
- Sensor reads: TODO

# References

- Breakout board overview and pinouts. [Adafruit VL53L4CD guide](https://learn.adafruit.com/adafruit-vl53l4cd-time-of-flight-distance-sensor/overview)
- Sensor specifications and application schematic. [STMicroelectronics VL53L4CD datasheet](https://www.st.com/resource/en/datasheet/vl53l4cd.pdf)

TODO: datasheets (VL53L4CD, DRV8825, RP2350) and the course pages you used.
