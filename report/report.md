---
title: "ToF 3D Scanner"
subtitle: "ECE 5730 Final Project"
author:
  - TODO name (deg273)
  - TODO partner name (netid)
date: December 2026
lang: en
---

<div class="video">
<iframe src="https://www.youtube.com/embed/TODO_VIDEO_ID" title="Project demo video" allowfullscreen></iframe>
</div>

# Project Introduction

TODO: one or two sentences on what the project is. Then a paragraph on what it does and why it's interesting.

A VL53L4CD time-of-flight sensor on a stepper-driven carriage measures the distance to an object turning on a stepper turntable. Each reading becomes a point in cylindrical coordinates (r, θ, z). The RP2350 draws the growing scan as a 3D point cloud or wireframe on a VGA monitor, with rotary encoders to move the camera.

# High Level Design

## Rationale and sources

TODO: where the idea came from, and prior work on turntable scanners.

## Background math

<!-- area: sensor reads -->
### Sensor model

TODO: how time of flight measures distance, the ~18° field of view, and what sigma, signal and ambient mean.

<!-- area: motor control and estimation -->
### Estimating angle and height

Each reading is converted to a radius from the turntable axis, then to Cartesian coordinates:

$$
r = d_\text{axis} - d_\text{ToF}, \qquad x = r\cos\theta, \qquad y = -r\sin\theta
$$

TODO: steps per revolution and microstepping (1600 steps per table turn), the angle from elapsed time × PWM period, and the timing-budget correction to mid-measurement.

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
TODO motors: hardware PWM with a time-based step count vs. counting steps in an interrupt; no limit switch.

<!-- area: sensor reads -->
TODO sensor: fixed field of view vs. resolution, timing budget vs. readings per second.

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

TODO: the mechanical build (turntable, carriage and lead screw, sensor mount), wiring, the DRV8825 drivers and their microstepping pins, and the power supply.

## Things that didn't work

<!-- area: graphics (deg273) -->
- TODO graphics: frame overruns and flicker before the fast line and core split, ghosting, encoder glitches.

<!-- area: motor control and estimation -->
- TODO motors: losing step counts at high step rates, the 200 vs. 1600 steps per revolution confusion.

<!-- area: assembly -->
- TODO assembly: the GPIO 4 STEP/SDA conflict, the encoder filter capacitor, wire length limiting carriage travel.

<!-- area: sensor reads -->
- TODO sensor: noisy mixed-return points at edges (the sigma cutoff), the wide field of view.

# Results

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

TODO: schematic image.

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

TODO: datasheets (VL53L4CD, DRV8825, RP2350) and the course pages you used.
