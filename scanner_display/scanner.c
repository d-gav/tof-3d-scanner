/**
 * ToF 3D Scanner -- VGA point-cloud display (RP2350)
 *
 * Based on V. Hunter Adams' VGA Animation Demo.
 *
 * Final system: a time-of-flight sensor rides up/down on a stepper-driven
 * carriage, pointed at an object sitting on a stepper-driven turntable.
 * Each sample is (carriage height, turntable angle, ToF distance). That is
 * converted to cylindrical coordinates about the turntable axis (r, theta, z)
 * and rendered as a rotating 3D point cloud on the VGA screen.
 *
 * LIVE scan: the turntable spins (f <hz>) and every VL53L4CD reading is
 * tagged with the turntable angle and stored in that angle's slot of the ring
 * at the carriage's current level (only while the carriage is stopped).
 * "g" runs a scan (nothing moves vertically at power-up): clear, go to
 * z = 0, one revolution per level, step up Z_STEP_MM (5 mm), repeat up to the
 * scan top (SCAN_TOP_MM_DEFAULT, "t <mm>", max Z_MAX_MM = 300 mm), then return
 * to z = 0 and hold the result.
 * The sensor also streams over USB serial.
 * Points are colored by radius from the turntable axis (blue = axis, magenta = TABLE_RADIUS_MM).
 *
 * GEOMETRY (top view)
 *
 *            turntable axis
 *                 (+)  <------ sensor_to_axis_mm ------>  [ToF]
 *            object surface at radius r
 *
 *     tof reading = sensor_to_axis_mm - r    =>    r = sensor_to_axis_mm - tof
 *
 *  Measure the sensor face -> turntable axis distance and set it with
 *  "a <mm>" (default SENSOR_TO_AXIS_MM). Readings at or past the axis are
 *  treated as misses.
 *
 *  Angular resolution: the ring has STEPS_PER_REV slots (5 deg). The sensor
 *  gives ~20 readings/s at a 50 ms budget, so to hit every slot the table
 *  must turn <= 100 deg/s (~16 rpm, about f 440 at 1600 steps/rev).
 *
 * HARDWARE CONNECTIONS
 *  - GPIO 16 ---> VGA Hsync
 *  - GPIO 17 ---> VGA Vsync
 *  - GPIO 18 ---> 470 ohm resistor ---> VGA Green
 *  - GPIO 19 ---> 330 ohm resistor ---> VGA Green
 *  - GPIO 20 ---> 330 ohm resistor ---> VGA Blue
 *  - GPIO 21 ---> 330 ohm resistor ---> VGA Red
 *  - RP2350 GND ---> VGA GND
 *  - GPIO 14 ---> Yaw encoder A       (IRQ on falling edge)
 *  - GPIO 15 ---> Yaw encoder B       (RC low-passed, read for direction)
 *  - GPIO 10 ---> Elevation encoder A (IRQ on falling edge)
 *  - GPIO 11 ---> Elevation encoder B (RC low-passed, read for direction)
 *  - GPIO 12 ---> Zoom encoder A      (IRQ on falling edge)
 *  - GPIO 13 ---> Zoom encoder B      (RC low-passed, read for direction)
 *  - GPIO 4  ---> VL53L4CD SDA (I2C0)  \  Adafruit breakout: VIN -> 3V3(OUT),
 *  - GPIO 5  ---> VL53L4CD SCL (I2C0)  /  GND -> GND, XSHUT/GPIO1 unconnected
 *  - GPIO 2  ---> Turntable DRV8825 STEP (PWM); RESET/SLEEP high, DIR/MODE external
 *  - GPIO 6  ---> Carriage DRV8825 STEP
 *  - GPIO 7  ---> Carriage DRV8825 DIR;  RESET/SLEEP high, MODE external
 *
 * TURNTABLE (turntable.c): PWM frequency = step rate; the step count and angle
 * are computed from the exact PWM period and elapsed time, so none are missed.
 * It keeps spinning through carriage moves (no start/stop step loss); each
 * level waits >= 1 revolution after settling, until every 5 deg slot has a
 * reading or MAX_REVS_PER_LEVEL is reached.
 * CARRIAGE (carriage.c): timer-driven STEP pulses, counted, so moves are exact.
 * No limit switch: z = 0 is the power-up position (or set with "o"), so the
 * carriage must be at the bottom before power-up or reset.
 *
 * ROTARY ENCODERS -- the camera sits on a sphere, always aimed at the object
 *  - yaw:       moves the camera around the turntable axis (stops auto-spin;
 *               send 's' over serial to resume)
 *  - elevation: moves the camera up/down the sphere (-10 .. 89 deg)
 *  - zoom:      changes the sphere radius (180 .. 1500 mm)
 *
 * RESOURCES USED
 *  - PIO state machines 0, 1, and 2 on PIO instance 0 (VGA)
 *  - 4 DMA channels (VGA)
 *  - 2 x 153.6 kBytes of RAM (double-buffered frame)
 *  - ~70 kBytes of RAM for the point cloud
 *
 * SERIAL -- two consoles:
 *  UART0 (GPIO 0/1, 115200): display commands below
 *  USB serial: live ToF readings + statistics; keys t (timing budget),
 *              v (per-reading output), r (reset stats), h (help).
 *              USB also lets picotool reboot the board to flash it.
 *
 * DISPLAY COMMANDS (UART0)
 *  - s          toggle auto-spin of the view
 *  - r          clear the point cloud
 *  - y <deg>    set view yaw   (also stops auto-spin)
 *  - p <deg>    set view pitch (0 = side view, 90 = top view)
 *  - m          cycle display mode (dots / wireframe / wireframe + dots)
 *  - f <hz>     turntable step rate during scans (10-6000, default TURNTABLE_SCAN_HZ);
 *               the table only turns while a scan runs
 *  - q <mm>     skip readings with sigma >= mm (default SIGMA_CUTOFF_MM = 2; 0 = off)
 *  - a <mm>     sensor face -> turntable axis distance (clears the ring)
 *  - c <steps>  trim STEP pulses per turntable revolution (default TT_STEPS_PER_TABLE_REV)
 *  - g          start a scan
 *  - x          abort the scan and return the carriage to z = 0
 *  - u <mm>     jog the carriage (negative = down), no limits
 *  - o          call the current carriage position z = 0
 *  - z <s/mm>   carriage steps per mm
 *  - v <mm/s>   carriage speed (default CAR_SPEED_MM_S)
 *  - h          print the command list (also printed at reset)
 *  - t <mm>     top of the scan (0..Z_MAX_MM); lowering it mid-scan stops the climb
 *  - l <n>      levels per scan (1..Z_LEVELS), same thing in levels
 *
 * POINT STORAGE
 *  Samples live in a [height level][turntable step] grid, so every point
 *  knows its neighbors. The wireframe connects each point to the next angle
 *  (same ring) and to the next level up (same angle). Missed readings leave
 *  their cell invalid, which shows up as a gap instead of a bogus edge.
 */

#include "VGA/vga16_graphics_v3.h"
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/sync.h"
#include "pico/stdio_uart.h"
#include "hardware/sync.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/clocks.h"
#include "pt_cornell_rp2040_v1_4.h"
#include "tof_sensor.h"
#include "turntable.h"
#include "carriage.h"

#define PI_F      3.14159265f
#define DEG2RAD   (PI_F / 180.0f)
#define RAD2DEG   (180.0f / PI_F)

// ---- scan geometry ----
#define SENSOR_TO_AXIS_MM   235.0f  // default; change at run time with "a <mm>"
#define TURNTABLE_SCAN_HZ   100u    // step rate during a scan; "f <hz>" at run time
#define STEPS_PER_REV       72      // 5 deg per slot
#define Z_STEP_MM           5.0f
#define Z_LEVELS            61               // z = 0, 5, ... 300 mm
#define Z_MAX_MM            ((Z_LEVELS - 1) * Z_STEP_MM)
#define SCAN_TOP_MM_DEFAULT 50.0f            // limited by wire length for now; "t <mm>" at run time
#define SCAN_LEVELS_DEFAULT ((int)(SCAN_TOP_MM_DEFAULT / Z_STEP_MM) + 1)
#define SETTLE_US           200000           // after each carriage move
#define MAX_REVS_PER_LEVEL  3.0f             // stop waiting for missing slots after this
#define TOF_MISS            8190.0f          // forces add_scan_point to drop the cell
#define SIGMA_CUTOFF_MM     2                // skip readings with sigma >= this; "q <mm>", 0 = off

// ---- 3D view ----
#define SCREEN_CX       320
#define SCREEN_CY       255
#define CAM_DIST_MM     400.0f      // initial zoom
#define FOCAL_PX        700.0f
#define VIEW_CENTER_Z   100.0f
#define TABLE_RADIUS_MM 90.0f
#define SPIN_DEG_PER_FRAME 0.5f
#define DOT_SIZE        2

// ---- point cloud ----
typedef struct {
  float r ;       // mm from turntable axis
  float theta ;   // rad, turntable angle
  float z ;       // mm above turntable
  float x, y ;    // cached cartesian, so rendering needs no trig
  uint16_t sigma ; // sensor's std-dev estimate, mm
  char  color ;
  volatile bool valid ;   // false = not scanned yet, or a miss
} scan_point_t ;

static scan_point_t grid[Z_LEVELS][STEPS_PER_REV] ;
static volatile int   num_points = 0 ;           // valid cells
static volatile int   last_level = -1 ;
static volatile int   last_step  = -1 ;
static volatile float sensor_to_axis_mm = SENSOR_TO_AXIS_MM ;
static volatile bool  clear_request = false ;    // set on core 0, handled on core 1
static volatile int   sigma_cutoff_mm = SIGMA_CUTOFF_MM ;
static volatile uint32_t scan_hz = TURNTABLE_SCAN_HZ ;

enum { SCAN_IDLE, SCAN_RUN, SCAN_ABORT, SCAN_RETURN } ;
static const char *scan_state_names[] = { "idle", "scanning", "aborting", "returning" } ;
static volatile int   scan_state = SCAN_IDLE ;
static volatile bool  scan_start_request = false ;
static volatile int   scan_levels = SCAN_LEVELS_DEFAULT ;
static volatile int   scan_level = 0 ;
static volatile float scan_rev_frac = 0.0f ;     // progress through this level's revolution
static volatile bool  scan_hold = false ;        // finished scan is frozen until r or g
static volatile bool  level_seen[STEPS_PER_REV] ; // slot got a reading (valid or miss) this level
static volatile int   level_seen_count = 0 ;
static volatile int   level_tracked = -1 ;

// projected once per frame, shared by every edge touching the point
static short scr_x[Z_LEVELS][STEPS_PER_REV] ;
static short scr_y[Z_LEVELS][STEPS_PER_REV] ;
static bool  scr_ok[Z_LEVELS][STEPS_PER_REV] ;

enum { MODE_DOTS, MODE_WIRE, MODE_WIRE_DOTS, N_MODES } ;
static const char *mode_names[N_MODES] = { "dots", "wireframe", "wire+dots" } ;

static float view_yaw   = 30.0f ;   // deg
static float view_pitch = 25.0f ;   // deg, positive = looking down
static float cam_dist   = CAM_DIST_MM ;
static bool  auto_spin  = true ;
static int   view_mode  = MODE_WIRE_DOTS ;
static uint32_t draw_us = 0 ;
static uint32_t draw_max_us = 0 ;   // worst over the last second
static uint32_t overruns = 0 ;
static uint32_t t_clear, t_scene, t_proj, t_wire, t_dots, t_hud ;
static volatile uint32_t t_wire1 ;  // core 1's half of the wireframe

static semaphore_t sem_wire_start, sem_wire_done ;

// edges jumping more than this are outliers or depth discontinuities
#define EDGE_BREAK_MM   15.0f

// ---- rotary encoders: A falling edge -> IRQ, B (RC low-passed) gives direction ----
enum { ENC_YAW, ENC_ELEV, ENC_ZOOM, N_ENC } ;

typedef struct {
  uint a_pin, b_pin ;
  int  dir ;                    // -1 if the knob runs backwards
  volatile int count ;          // detents not yet consumed
  uint32_t last_edge_us ;
} encoder_t ;

static encoder_t encoders[N_ENC] = {
  [ENC_YAW]  = { .a_pin = 14, .b_pin = 15, .dir = 1 },
  [ENC_ELEV] = { .a_pin = 10, .b_pin = 11, .dir = 1 },
  [ENC_ZOOM] = { .a_pin = 12, .b_pin = 13, .dir = 1 },
} ;

#define ENC_LOCKOUT_US      500
#define YAW_DEG_PER_DETENT  5.0f
#define ELEV_DEG_PER_DETENT 3.0f
#define ZOOM_PER_DETENT     1.08f
#define PITCH_MIN_DEG      -10.0f
#define PITCH_MAX_DEG       89.0f   // 90+ would flip the view
#define CAM_DIST_MIN_MM    180.0f   // stays outside the object
#define CAM_DIST_MAX_MM   1500.0f

static void encoder_isr(uint gpio, uint32_t events)
{
  for (int i = 0; i < N_ENC; i++) {
    encoder_t *e = &encoders[i] ;
    if (gpio != e->a_pin) continue ;
    uint32_t now = time_us_32() ;
    if (now - e->last_edge_us < ENC_LOCKOUT_US) return ;
    e->last_edge_us = now ;
    e->count = e->count + (gpio_get(e->b_pin) ? e->dir : -e->dir) ;
    return ;
  }
}

static void encoder_init(void)
{
  for (int i = 0; i < N_ENC; i++) {
    encoder_t *e = &encoders[i] ;
    gpio_init(e->a_pin) ;
    gpio_set_dir(e->a_pin, GPIO_IN) ;
    gpio_pull_up(e->a_pin) ;
    gpio_init(e->b_pin) ;
    gpio_set_dir(e->b_pin, GPIO_IN) ;
    gpio_pull_up(e->b_pin) ;
    // one GPIO callback per core: register it once, then just enable pins
    if (i == 0)
      gpio_set_irq_enabled_with_callback(e->a_pin, GPIO_IRQ_EDGE_FALL, true,
                                         &encoder_isr) ;
    else
      gpio_set_irq_enabled(e->a_pin, GPIO_IRQ_EDGE_FALL, true) ;
  }
}

static int encoder_take(int which)
{
  uint32_t irq = save_and_disable_interrupts() ;
  int n = encoders[which].count ;
  encoders[which].count = 0 ;
  restore_interrupts(irq) ;
  return n ;
}

static const char radius_palette[] = {
  BLUE, LIGHT_BLUE, CYAN, GREEN, YELLOW, ORANGE, RED, MAGENTA
} ;
#define N_PALETTE (sizeof(radius_palette) / sizeof(radius_palette[0]))

static char color_for_radius(float r_mm) {
  int i = (int)(r_mm / TABLE_RADIUS_MM * N_PALETTE) ;
  if (i < 0) i = 0 ;
  if (i >= (int)N_PALETTE) i = N_PALETTE - 1 ;
  return radius_palette[i] ;
}

// Returns false (cell left invalid) for bad indices or a miss.
bool add_scan_point(int level, int step,
                    float height_mm, float angle_rad, float tof_mm, uint16_t sigma_mm)
{
  if (level < 0 || level >= Z_LEVELS || step < 0 || step >= STEPS_PER_REV)
    return false ;
  scan_point_t *p = &grid[level][step] ;
  bool was_valid = p->valid ;
  p->valid = false ;
  if (tof_mm <= 0.0f || tof_mm >= sensor_to_axis_mm) {
    if (was_valid) num_points = num_points - 1 ;
    return false ;
  }

  p->r     = sensor_to_axis_mm - tof_mm ;
  p->theta = angle_rad ;
  p->z     = height_mm ;
  // turntable at +theta means the fixed sensor sees the object at -theta
  p->x     =  p->r * cosf(angle_rad) ;
  p->y     = -p->r * sinf(angle_rad) ;
  p->sigma = sigma_mm ;
  p->color = color_for_radius(p->r) ;

  __dmb() ;   // point fully written before core 0 sees valid
  p->valid = true ;
  if (!was_valid) num_points = num_points + 1 ;
  last_level = level ;
  last_step  = step ;
  return true ;
}

static void clear_scan(void)
{
  for (int l = 0; l < Z_LEVELS; l++)
    for (int s = 0; s < STEPS_PER_REV; s++)
      grid[l][s].valid = false ;
  num_points = 0 ;
  last_level = -1 ;
  last_step  = -1 ;
}

// ---- projection ----
static float cos_yaw, sin_yaw, cos_pitch, sin_pitch ;

static void update_view(void)
{
  cos_yaw   = cosf(view_yaw * DEG2RAD) ;
  sin_yaw   = sinf(view_yaw * DEG2RAD) ;
  cos_pitch = cosf(view_pitch * DEG2RAD) ;
  sin_pitch = sinf(view_pitch * DEG2RAD) ;
}

static bool project(float x, float y, float z, short *sx, short *sy)
{
  float xr = x * cos_yaw - y * sin_yaw ;
  float yr = x * sin_yaw + y * cos_yaw ;     // + = away from camera
  float zc = z - VIEW_CENTER_Z ;
  float depth = yr * cos_pitch - zc * sin_pitch ;
  float up    = zc * cos_pitch + yr * sin_pitch ;
  float denom = cam_dist + depth ;
  if (denom < 10.0f) return false ;
  float s = FOCAL_PX / denom ;
  *sx = (short)(SCREEN_CX + xr * s) ;
  *sy = (short)(SCREEN_CY - up * s) ;
  return true ;
}

// ---- fast line drawing straight into the frame buffer ----
extern char * current_draw_buffer ;
static unsigned char *frame_buf ;

static inline void begin_frame_drawing(void)
{
  // DMA rewrites current_draw_buffer at every buffer swap
  frame_buf = (unsigned char *)(*(char * volatile *)&current_draw_buffer) ;
}

// Liang-Barsky clip to [0,639] x [ymin,ymax]
static bool clip_line(int *x0, int *y0, int *x1, int *y1, int ymin, int ymax)
{
  const int xmin = 0, xmax = 639 ;
  if (*x0 >= xmin && *x0 <= xmax && *x1 >= xmin && *x1 <= xmax &&
      *y0 >= ymin && *y0 <= ymax && *y1 >= ymin && *y1 <= ymax) return true ;
  if ((*x0 < xmin && *x1 < xmin) || (*x0 > xmax && *x1 > xmax) ||
      (*y0 < ymin && *y1 < ymin) || (*y0 > ymax && *y1 > ymax)) return false ;

  float dx = (float)(*x1 - *x0), dy = (float)(*y1 - *y0) ;
  float p[4] = { -dx, dx, -dy, dy } ;
  // clip to pixel edges (+/-0.5) so a line crossing the band seam isn't dropped by both bands
  float q[4] = { *x0 - (xmin - 0.5f), (xmax + 0.5f) - *x0,
                 *y0 - (ymin - 0.5f), (ymax + 0.5f) - *y0 } ;
  float t0 = 0.0f, t1 = 1.0f ;
  for (int i = 0; i < 4; i++) {
    if (p[i] == 0.0f) {
      if (q[i] < 0.0f) return false ;
    }
    else {
      float t = q[i] / p[i] ;
      if (p[i] < 0.0f) { if (t > t1) return false ; if (t > t0) t0 = t ; }
      else             { if (t < t0) return false ; if (t < t1) t1 = t ; }
    }
  }
  int nx0 = (int)lroundf(*x0 + t0 * dx), ny0 = (int)lroundf(*y0 + t0 * dy) ;
  int nx1 = (int)lroundf(*x0 + t1 * dx), ny1 = (int)lroundf(*y0 + t1 * dy) ;
  #define CLAMPI(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))
  *x0 = CLAMPI(nx0, xmin, xmax) ; *y0 = CLAMPI(ny0, ymin, ymax) ;
  *x1 = CLAMPI(nx1, xmin, xmax) ; *y1 = CLAMPI(ny1, ymin, ymax) ;
  return true ;
}

static void fast_line_band(int x0, int y0, int x1, int y1, char color,
                           int ymin, int ymax)
{
  if (!clip_line(&x0, &y0, &x1, &y1, ymin, ymax)) return ;
  // 2 pixels per byte: even x in the low nibble, odd x in the high nibble
  const unsigned char lo = color & 0x0F ;
  const unsigned char hi = (unsigned char)(color << 4) ;
  int dx =  abs(x1 - x0), sx = x0 < x1 ? 1 : -1 ;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1 ;
  int err = dx + dy ;
  while (1) {
    unsigned char *p = frame_buf + ((640 * y0 + x0) >> 1) ;
    if (x0 & 1) *p = (*p & 0x0F) | hi ;
    else        *p = (*p & 0xF0) | lo ;
    if (x0 == x1 && y0 == y1) break ;
    int e2 = 2 * err ;
    if (e2 >= dy) { err += dy ; x0 += sx ; }
    if (e2 <= dx) { err += dx ; y0 += sy ; }
  }
}

static inline void fast_line(int x0, int y0, int x1, int y1, char color)
{
  fast_line_band(x0, y0, x1, y1, color, 0, 479) ;
}

static void draw_line3d(float x0, float y0, float z0,
                        float x1, float y1, float z1, char color)
{
  short ax, ay, bx, by ;
  if (project(x0, y0, z0, &ax, &ay) && project(x1, y1, z1, &bx, &by))
    fast_line(ax, ay, bx, by, color) ;
}

static void draw_dot(short x, short y, char color)
{
  if (x < 0 || y < 0 || x > 640 - DOT_SIZE || y > 480 - DOT_SIZE) return ;
  for (int dy = 0; dy < DOT_SIZE; dy++)
    for (int dx = 0; dx < DOT_SIZE; dx++)
      drawPixel(x + dx, y + dy, color) ;
}

// turntable outline, 0-degree reference, rotation axis
static void draw_scene(void)
{
  #define TABLE_SEGS 48
  for (int i = 0; i < TABLE_SEGS; i++) {
    float a0 = (2.0f * PI_F * i)       / TABLE_SEGS ;
    float a1 = (2.0f * PI_F * (i + 1)) / TABLE_SEGS ;
    draw_line3d(TABLE_RADIUS_MM * cosf(a0), TABLE_RADIUS_MM * sinf(a0), 0.0f,
                TABLE_RADIUS_MM * cosf(a1), TABLE_RADIUS_MM * sinf(a1), 0.0f,
                DARK_GREEN) ;
  }
  draw_line3d(0, 0, 0, TABLE_RADIUS_MM, 0, 0, RED) ;
  draw_line3d(0, 0, 0, 0, 0, Z_MAX_MM, MED_GREEN) ;
}

#define SCREEN_GUARD 2000   // keeps projected coords well inside a short

// core 0 draws wireframe rows above split_y, core 1 the rest; rows never share a byte
static int split_y = 240 ;

static void project_points(void)
{
  int sum_y = 0, n = 0 ;
  for (int l = 0; l < Z_LEVELS; l++) {
    for (int s = 0; s < STEPS_PER_REV; s++) {
      scan_point_t *p = &grid[l][s] ;
      short sx, sy ;
      bool ok = p->valid && project(p->x, p->y, p->z, &sx, &sy)
                && sx > -SCREEN_GUARD && sx < SCREEN_GUARD
                && sy > -SCREEN_GUARD && sy < SCREEN_GUARD ;
      scr_ok[l][s] = ok ;
      scr_x[l][s]  = sx ;
      scr_y[l][s]  = sy ;
      if (ok) { sum_y += sy ; n++ ; }
    }
  }
  int y = n ? sum_y / n : 240 ;   // mean row balances the two cores
  split_y = y < 1 ? 1 : (y > 479 ? 479 : y) ;
}

// each point draws its edge to the next angle (wrapping) and to the level above
static void draw_wire_band(int ymin, int ymax)
{
  for (int l = 0; l < Z_LEVELS; l++) {
    for (int s = 0; s < STEPS_PER_REV; s++) {
      if (!scr_ok[l][s]) continue ;
      char c = grid[l][s].color ;
      float r0 = grid[l][s].r ;
      int x0 = scr_x[l][s], y0 = scr_y[l][s] ;
      int s_next = (s + 1 == STEPS_PER_REV) ? 0 : s + 1 ;
      if (scr_ok[l][s_next] && fabsf(grid[l][s_next].r - r0) < EDGE_BREAK_MM)
        fast_line_band(x0, y0, scr_x[l][s_next], scr_y[l][s_next], c,
                       ymin, ymax) ;
      if (l + 1 < Z_LEVELS && scr_ok[l + 1][s]
          && fabsf(grid[l + 1][s].r - r0) < EDGE_BREAK_MM)
        fast_line_band(x0, y0, scr_x[l + 1][s], scr_y[l + 1][s], c,
                       ymin, ymax) ;
    }
  }
}

static bool wire_mode(void)
{
  return view_mode == MODE_WIRE || view_mode == MODE_WIRE_DOTS ;
}

static void draw_dots_and_marker(void)
{
  uint32_t mark = time_us_32() ;

  if (view_mode == MODE_DOTS || view_mode == MODE_WIRE_DOTS) {
    for (int l = 0; l < Z_LEVELS; l++)
      for (int s = 0; s < STEPS_PER_REV; s++)
        if (scr_ok[l][s])
          draw_dot(scr_x[l][s], scr_y[l][s],
                   view_mode == MODE_WIRE_DOTS ? WHITE : grid[l][s].color) ;
  }

  t_dots = time_us_32() - mark ;

  int ll = last_level, ls = last_step ;
  if (ll >= 0 && ls >= 0 && scr_ok[ll][ls])
    drawCircle(scr_x[ll][ls], scr_y[ll][ls], 5, WHITE) ;
}

static void draw_hud(void)
{
  static char buf[96] ;
  drawTextGLCD(10, 6, "ToF 3D Scanner  (live)", WHITE, BLACK) ;
  if (sigma_cutoff_mm > 0)
    snprintf(buf, sizeof(buf), "points %4d/%d   sensor->axis %d mm   keep sigma < %d mm",
             num_points, scan_levels * STEPS_PER_REV, (int)sensor_to_axis_mm, sigma_cutoff_mm) ;
  else
    snprintf(buf, sizeof(buf), "points %4d/%d   sensor->axis %d mm   no sigma cutoff",
             num_points, scan_levels * STEPS_PER_REV, (int)sensor_to_axis_mm) ;
  drawTextGLCD(10, 18, buf, WHITE, BLACK) ;
  snprintf(buf, sizeof(buf), "view yaw %5.1f  elev %5.1f  dist %4d mm  %-10s  mode %s",
           view_yaw, view_pitch, (int)cam_dist, auto_spin ? "(spinning)" : "",
           mode_names[view_mode]) ;
  drawTextGLCD(10, 30, buf, WHITE, BLACK) ;
  snprintf(buf, sizeof(buf), "draw %5lu us  (max %5lu / 16667)  overruns %lu",
           (unsigned long)draw_us, (unsigned long)draw_max_us,
           (unsigned long)overruns) ;
  drawTextGLCD(10, 42, buf, draw_max_us > 16667 ? RED : WHITE, BLACK) ;
  snprintf(buf, sizeof(buf),
           "clear %4lu scene %4lu proj %4lu wire %5lu (c1 %5lu) dots %4lu hud %4lu",
           (unsigned long)t_clear, (unsigned long)t_scene,
           (unsigned long)t_proj,  (unsigned long)t_wire,
           (unsigned long)t_wire1, (unsigned long)t_dots,
           (unsigned long)t_hud) ;
  drawTextGLCD(10, 54, buf, WHITE, BLACK) ;
  float tt_hz = turntable_rate_hz() ;
  if (tt_hz > 0.0f)
    snprintf(buf, sizeof(buf), "turntable %6.1f Hz  %5.2f rpm  angle %5.1f deg  %.1f st/rev",
             tt_hz, turntable_rpm(), turntable_angle_deg(),
             turntable_steps_per_rev()) ;
  else
    snprintf(buf, sizeof(buf), "turntable stopped  angle %5.1f deg  %.1f st/rev  (scans at %lu Hz)",
             turntable_angle_deg(), turntable_steps_per_rev(), (unsigned long)scan_hz) ;
  drawTextGLCD(10, 66, buf, tt_hz > 0.0f ? GREEN : WHITE, BLACK) ;
  int st = scan_state ;
  if (st == SCAN_RUN)
    snprintf(buf, sizeof(buf), "carriage z %6.1f mm %s  level %d/%d (top %.0f mm)  rev %3d%%  slots %2d/%d",
             carriage_z_mm(), carriage_busy() ? "moving" : "      ",
             scan_level + 1, scan_levels, (scan_levels - 1) * Z_STEP_MM,
             (int)(scan_rev_frac * 100.0f), level_seen_count, STEPS_PER_REV) ;
  else
    snprintf(buf, sizeof(buf), "carriage z %6.1f mm %s  scan %s  (top %.0f mm, %.1f mm/s)",
             carriage_z_mm(), carriage_busy() ? "moving" : "      ",
             (st == SCAN_IDLE && scan_hold) ? "done (r = clear)" : scan_state_names[st],
             (scan_levels - 1) * Z_STEP_MM, carriage_speed_mm_s()) ;
  drawTextGLCD(10, 78, buf, st == SCAN_IDLE ? WHITE : YELLOW, BLACK) ;
  if (!tof_live.present)
    drawTextGLCD(10, 90, "ToF not detected (SDA=GPIO4 SCL=GPIO5), retrying", RED, BLACK) ;
  drawTextGLCD(10, 466, "g=scan x=abort t=top q=sigma u=jog v=speed f=hz a=axis h=help (UART)",
               MED_GREEN, BLACK) ;
  for (int i = 0; i < (int)N_PALETTE; i++) {
    fillRect(612, 440 - i * 16, 14, 14, radius_palette[i]) ;
  }
  drawTextGLCD(594, 443, "0", WHITE, BLACK) ;
  snprintf(buf, sizeof(buf), "%d", (int)TABLE_RADIUS_MM) ;
  drawTextGLCD(588, 443 - ((int)N_PALETTE - 1) * 16, buf, WHITE, BLACK) ;
  drawTextGLCD(588, 440 - (int)N_PALETTE * 16, "r mm", WHITE, BLACK) ;
}

// ---- render thread (core 0) ----
static PT_THREAD (protothread_render(struct pt *pt))
{
  PT_BEGIN(pt);
  static uint32_t t_start ;
  while (1) {
    PT_YIELD_UNTIL(pt, draw_start_signal()) ;
    t_start = time_us_32() ;
    int clicks = encoder_take(ENC_ELEV) ;
    if (clicks != 0) {
      view_pitch += clicks * ELEV_DEG_PER_DETENT ;
      if (view_pitch < PITCH_MIN_DEG) view_pitch = PITCH_MIN_DEG ;
      if (view_pitch > PITCH_MAX_DEG) view_pitch = PITCH_MAX_DEG ;
    }
    clicks = encoder_take(ENC_ZOOM) ;
    if (clicks != 0) {
      cam_dist *= powf(ZOOM_PER_DETENT, (float)-clicks) ;   // clockwise zooms in
      if (cam_dist < CAM_DIST_MIN_MM) cam_dist = CAM_DIST_MIN_MM ;
      if (cam_dist > CAM_DIST_MAX_MM) cam_dist = CAM_DIST_MAX_MM ;
    }
    clicks = encoder_take(ENC_YAW) ;
    if (clicks != 0) {
      auto_spin = false ;
      view_yaw += clicks * YAW_DEG_PER_DETENT ;
    }
    else if (auto_spin) {
      view_yaw += SPIN_DEG_PER_FRAME ;
    }
    view_yaw = fmodf(view_yaw, 360.0f) ;
    if (view_yaw < 0.0f) view_yaw += 360.0f ;
    update_view() ;
    begin_frame_drawing() ;
    static uint32_t mark ;
    mark = time_us_32() ;
    clearLowFrame(0, BLACK) ;
    t_clear = time_us_32() - mark ;
    mark = time_us_32() ;
    draw_scene() ;
    t_scene = time_us_32() - mark ;

    mark = time_us_32() ;
    project_points() ;
    t_proj = time_us_32() - mark ;

    mark = time_us_32() ;
    if (wire_mode()) {
      PT_SEM_SDK_SIGNAL(pt, &sem_wire_start) ;
      draw_wire_band(0, split_y - 1) ;
      PT_SEM_SDK_WAIT(pt, &sem_wire_done) ;
    }
    t_wire = time_us_32() - mark ;

    draw_dots_and_marker() ;
    mark = time_us_32() ;
    draw_hud() ;
    t_hud = time_us_32() - mark ;
    draw_us = time_us_32() - t_start ;

    static uint32_t window_max = 0 ;
    static int window_frames = 0 ;
    if (draw_us > window_max) window_max = draw_us ;
    if (++window_frames >= 60) {
      draw_max_us = window_max ;
      window_max = 0 ;
      window_frames = 0 ;
    }

    // swap already happened mid-draw: eat the stale flag so the next frame starts on a fresh buffer
    if (draw_start_signal()) overruns++ ;
  }
  PT_END(pt);
}

// ---- serial command thread (core 0, UART0) ----
static const char *help_lines[] = {
  "--- commands (UART0) ---",
  "scan:      g          start a scan",
  "           x          abort, return carriage to z = 0",
  "           t <mm>     scan top, 0-300 (5 mm levels)",
  "           l <n>      levels per scan (same as t, in levels)",
  "           q <mm>     skip readings with sigma >= mm (0 = off)",
  "           r          clear points",
  "carriage:  u <mm>     jog (negative = down)",
  "           o          call this height z = 0",
  "           v <mm/s>   carriage speed",
  "           z <s/mm>   carriage steps per mm",
  "turntable: f <hz>     step rate during scans (idle = stopped)",
  "           c <steps>  steps per table revolution",
  "           a <mm>     sensor face to turntable axis",
  "view:      s          toggle auto-spin",
  "           m          dots / wireframe / both",
  "           y <deg>    yaw     p <deg>  pitch",
  "           h          show this list",
} ;
#define N_HELP_LINES (sizeof(help_lines) / sizeof(help_lines[0]))

static PT_THREAD (protothread_serial(struct pt *pt))
{
  PT_BEGIN(pt);
  static char cmd ;
  static float val ;
  static int line ;
  static bool show_help = true ;
  PT_YIELD_usec(1000000) ;
  sprintf(pt_serial_out_buffer, "\n\rToF 3D Scanner -- VGA point cloud\n\r");
  serial_write ;
  while (1) {
    if (show_help) {
      for (line = 0; line < (int)N_HELP_LINES; line++) {
        sprintf(pt_serial_out_buffer, "%s\n\r", help_lines[line]) ;
        serial_write ;
      }
      show_help = false ;
    }
    sprintf(pt_serial_out_buffer, "cmd (h = help): ");
    serial_write ;
    serial_read ;
    cmd = 0 ;
    char *in = pt_serial_in_buffer ;
    while (*in && (*in < '!' || *in > '~')) in++ ;   // skip stray control chars
    int n = sscanf(in, "%c %f", &cmd, &val) ;
    switch (cmd) {
      case 's': auto_spin = !auto_spin ; break ;
      case 'r': clear_request = true ; scan_hold = false ; break ;
      case 'm': view_mode = (view_mode + 1) % N_MODES ; break ;
      case 'y':
        if (n == 2) { view_yaw = fmodf(val, 360.0f) ; auto_spin = false ; }
        break ;
      case 'p':
        if (n == 2) {
          if (val < PITCH_MIN_DEG) val = PITCH_MIN_DEG ;
          if (val > PITCH_MAX_DEG) val = PITCH_MAX_DEG ;
          view_pitch = val ;
        }
        break ;
      case 'f':
        if (n == 2 && val >= TT_MIN_STEP_HZ && val <= TT_MAX_STEP_HZ) {
          scan_hz = (uint32_t)val ;
          sprintf(pt_serial_out_buffer, "scan turntable rate %lu Hz\n\r", (unsigned long)scan_hz) ;
        }
        else {
          sprintf(pt_serial_out_buffer, "f <hz>: %u-%u (now %lu)\n\r",
                  TT_MIN_STEP_HZ, TT_MAX_STEP_HZ, (unsigned long)scan_hz) ;
        }
        serial_write ;
        break ;
      case 'h': show_help = true ; break ;
      case 'v':
        if (n == 2 && val >= CAR_MIN_STEP_HZ / carriage_steps_per_mm()
                   && val <= CAR_MAX_STEP_HZ / carriage_steps_per_mm()) {
          carriage_set_speed_mm_s(val) ;
          sprintf(pt_serial_out_buffer, "carriage speed %.2f mm/s (next move)\n\r", val) ;
        }
        else
          sprintf(pt_serial_out_buffer, "v <mm/s>: %.2f-%.1f (now %.2f)\n\r",
                  CAR_MIN_STEP_HZ / carriage_steps_per_mm(),
                  CAR_MAX_STEP_HZ / carriage_steps_per_mm(), carriage_speed_mm_s()) ;
        serial_write ;
        break ;
      case 'q':
        if (n == 2 && val >= 0.0f && val <= 1000.0f) {
          sigma_cutoff_mm = (int)val ;
          if (sigma_cutoff_mm > 0)
            sprintf(pt_serial_out_buffer, "keeping readings with sigma < %d mm\n\r", sigma_cutoff_mm) ;
          else
            sprintf(pt_serial_out_buffer, "sigma cutoff off\n\r") ;
        }
        else
          sprintf(pt_serial_out_buffer, "q <mm>: drop readings with sigma >= mm, 0 = off (now %d)\n\r",
                  sigma_cutoff_mm) ;
        serial_write ;
        break ;
      case 'a':
        if (n == 2 && val > 0.0f && val < 1300.0f) {
          sensor_to_axis_mm = val ;
          clear_request = true ;
          sprintf(pt_serial_out_buffer, "sensor->axis = %.0f mm (ring cleared)\n\r", val) ;
        }
        else {
          sprintf(pt_serial_out_buffer, "a <mm>: sensor face to turntable axis, 1-1299\n\r") ;
        }
        serial_write ;
        break ;
      case 'c':
        if (n == 2 && val >= 100.0f && val <= 100000.0f) {
          turntable_set_steps_per_rev(val) ;
          sprintf(pt_serial_out_buffer, "steps/rev = %.1f\n\r", val) ;
        }
        else {
          sprintf(pt_serial_out_buffer, "c <steps>: STEP pulses per table turn, 100-100000 (now %.1f)\n\r",
                  turntable_steps_per_rev()) ;
        }
        serial_write ;
        break ;
      case 'g':
        if (scan_state != SCAN_IDLE)
          sprintf(pt_serial_out_buffer, "scan already %s\n\r", scan_state_names[scan_state]) ;
        else {
          scan_start_request = true ;
          sprintf(pt_serial_out_buffer, "scan: %d levels x %.0f mm\n\r", scan_levels, Z_STEP_MM) ;
        }
        serial_write ;
        break ;
      case 'x':
        if (scan_state == SCAN_RUN) scan_state = SCAN_ABORT ;
        break ;
      case 'u':
        if (n == 2 && scan_state == SCAN_IDLE && carriage_jog_mm(val))
          sprintf(pt_serial_out_buffer, "jog %+.1f mm\n\r", val) ;
        else
          sprintf(pt_serial_out_buffer, "u <mm>: only while idle and not moving\n\r") ;
        serial_write ;
        break ;
      case 'o':
        if (scan_state == SCAN_IDLE && !carriage_busy()) {
          carriage_set_zero() ;
          sprintf(pt_serial_out_buffer, "carriage z = 0 here\n\r") ;
        }
        else
          sprintf(pt_serial_out_buffer, "o: only while idle and not moving\n\r") ;
        serial_write ;
        break ;
      case 'z':
        if (n == 2 && val >= 1.0f && val <= 20000.0f && scan_state == SCAN_IDLE) {
          carriage_set_steps_per_mm(val) ;
          sprintf(pt_serial_out_buffer, "carriage steps/mm = %.1f\n\r", val) ;
        }
        else
          sprintf(pt_serial_out_buffer, "z <steps/mm>: 1-20000, while idle (now %.1f)\n\r",
                  carriage_steps_per_mm()) ;
        serial_write ;
        break ;
      case 'l':
        if (n == 2 && val >= 1.0f && val <= Z_LEVELS) {
          scan_levels = (int)val ;
          sprintf(pt_serial_out_buffer, "%d levels, top %.0f mm\n\r",
                  scan_levels, (scan_levels - 1) * Z_STEP_MM) ;
        }
        else
          sprintf(pt_serial_out_buffer, "l <n>: 1-%d (now %d)\n\r", Z_LEVELS, scan_levels) ;
        serial_write ;
        break ;
      case 't':
        if (n == 2 && val >= 0.0f && val <= Z_MAX_MM) {
          scan_levels = (int)(val / Z_STEP_MM + 0.001f) + 1 ;
          sprintf(pt_serial_out_buffer, "scan top %.0f mm (%d levels)\n\r",
                  (scan_levels - 1) * Z_STEP_MM, scan_levels) ;
        }
        else
          sprintf(pt_serial_out_buffer, "t <mm>: 0-%.0f (now %.0f)\n\r",
                  Z_MAX_MM, (scan_levels - 1) * Z_STEP_MM) ;
        serial_write ;
        break ;
      default:
        sprintf(pt_serial_out_buffer, "unknown command\n\r");
        serial_write ;
    }
  }
  PT_END(pt);
}

// ---- wireframe helper (core 1): draws rows split_y..479 ----
static PT_THREAD (protothread_wire_helper(struct pt *pt))
{
  PT_BEGIN(pt);
  static uint32_t t0 ;
  while (1) {
    PT_SEM_SDK_WAIT(pt, &sem_wire_start) ;
    t0 = time_us_32() ;
    draw_wire_band(split_y, 479) ;
    t_wire1 = time_us_32() - t0 ;
    PT_SEM_SDK_SIGNAL(pt, &sem_wire_done) ;
  }
  PT_END(pt);
}

// ---- ToF thread (core 1): reads the sensor and files each reading into the ring ----
static void file_reading(void)
{
  if (carriage_busy() || turntable_rate_hz() <= 0.0f) return ;
  if (scan_hold || scan_state == SCAN_ABORT || scan_state == SCAN_RETURN) return ;
  float z = carriage_z_mm() ;
  int level = (int)lroundf(z / Z_STEP_MM) ;
  if (level < 0 || level >= Z_LEVELS) return ;

  // the reading spans the whole timing budget; tag it with the angle at its middle
  float deg_per_s = turntable_rpm() * 6.0f ;
  float angle = turntable_angle_deg() - deg_per_s * tof_live.budget_ms * 0.0005f ;
  angle = fmodf(angle + 360.0f, 360.0f) ;
  int step = (int)lroundf(angle * STEPS_PER_REV / 360.0f) % STEPS_PER_REV ;
  // doubtful readings (mixed edge returns) don't overwrite the slot, but still count as seen
  bool doubtful = sigma_cutoff_mm > 0 && tof_live.sigma_mm >= sigma_cutoff_mm ;
  if (!doubtful) {
    float tof = (tof_live.range_status == 0) ? (float)tof_live.distance_mm : TOF_MISS ;
    add_scan_point(level, step, z, step * (2.0f * PI_F / STEPS_PER_REV), tof,
                   tof_live.sigma_mm) ;
  }
  if (level == level_tracked && !level_seen[step]) {
    level_seen[step] = true ;
    level_seen_count = level_seen_count + 1 ;
  }
}

static PT_THREAD (protothread_tof(struct pt *pt))
{
  PT_BEGIN(pt);
  static uint32_t last_count = 0 ;
  while (1) {
    if (clear_request) { clear_request = false ; clear_scan() ; }
    tof_service() ;
    if (tof_live.count != last_count) {
      last_count = tof_live.count ;
      file_reading() ;
    }
    PT_YIELD_usec(2000) ;
  }
  PT_END(pt);
}

// ---- scan sequencer (core 1) ----
static PT_THREAD (protothread_scan(struct pt *pt))
{
  PT_BEGIN(pt);
  static uint32_t rev_start ;
  static uint32_t applied_hz ;
  while (1) {
    PT_YIELD_UNTIL(pt, scan_start_request) ;
    scan_start_request = false ;
    scan_hold = false ;
    scan_state = SCAN_RUN ;
    clear_scan() ;
    carriage_move_to_mm(0.0f) ;
    PT_YIELD_UNTIL(pt, !carriage_busy()) ;
    applied_hz = scan_hz ;
    turntable_set_rate(applied_hz) ;

    for (scan_level = 0; scan_level < scan_levels && scan_state == SCAN_RUN; scan_level++) {
      scan_rev_frac = 0.0f ;
      carriage_move_to_mm(scan_level * Z_STEP_MM) ;
      PT_YIELD_UNTIL(pt, !carriage_busy()) ;
      PT_YIELD_usec(SETTLE_US) ;
      for (int s = 0; s < STEPS_PER_REV; s++) level_seen[s] = false ;
      level_seen_count = 0 ;
      level_tracked = scan_level ;
      rev_start = turntable_steps() ;
      // at least one revolution, then until every slot has a reading (capped)
      while (scan_state == SCAN_RUN) {
        if (scan_hz != applied_hz) { applied_hz = scan_hz ; turntable_set_rate(applied_hz) ; }
        scan_rev_frac = (turntable_steps() - rev_start) / turntable_steps_per_rev() ;
        if (scan_rev_frac >= 1.0f && level_seen_count >= STEPS_PER_REV) break ;
        if (scan_rev_frac >= MAX_REVS_PER_LEVEL) break ;
        PT_YIELD_usec(10000) ;
      }
      level_tracked = -1 ;
    }

    turntable_set_rate(0) ;
    scan_hold = true ;
    scan_state = SCAN_RETURN ;
    PT_YIELD_UNTIL(pt, !carriage_busy()) ;
    carriage_move_to_mm(0.0f) ;
    PT_YIELD_UNTIL(pt, !carriage_busy()) ;
    scan_state = SCAN_IDLE ;
  }
  PT_END(pt);
}

void core1_main()
{
  pt_add_thread(protothread_wire_helper) ;
  pt_add_thread(protothread_tof) ;
  pt_add_thread(protothread_scan) ;
  pt_schedule_start ;
}

int main()
{
  set_sys_clock_khz(150000, true) ;
  stdio_init_all() ;
  // UART0 stays the protothreads console; printf/getchar go to USB only
  stdio_set_driver_enabled(&stdio_uart, false) ;

  initVGA() ;
  tof_init() ;   // blocks ~20 ms, so before the schedulers start
  encoder_init() ;
  turntable_init() ;
  carriage_init() ;   // z = 0 wherever the carriage is now

  sem_init(&sem_wire_start, 0, 1) ;
  sem_init(&sem_wire_done, 0, 1) ;

  multicore_reset_core1() ;
  multicore_launch_core1(&core1_main) ;

  pt_add_thread(protothread_serial) ;
  pt_add_thread(protothread_render) ;
  pt_schedule_start ;
}
