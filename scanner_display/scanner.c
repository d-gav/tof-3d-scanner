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
 * The point cloud is still a SIMULATED scan: core 1 scans a made-up
 * vase-shaped object and feeds fake ToF readings through the exact same
 * add_scan_point() path the real sensor will use. The real VL53L4CD is read
 * live (tof_sensor.c) and shown on the HUD + streamed over USB serial, but is
 * not plotted yet -- that comes with the motors. To switch to real hardware,
 * replace fake_tof_reading() and the "move motors" step in protothread_scan().
 *
 * GEOMETRY (top view)
 *
 *            turntable axis
 *                 (+)  <------ SENSOR_TO_AXIS_MM ------>  [ToF]
 *            object surface at radius r
 *
 *     tof reading = SENSOR_TO_AXIS_MM - r    =>    r = SENSOR_TO_AXIS_MM - tof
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
 *  - r          restart the scan
 *  - y <deg>    set view yaw   (also stops auto-spin)
 *  - p <deg>    set view pitch (0 = side view, 90 = top view)
 *  - m          cycle display mode (dots / wireframe / wireframe + dots)
 *  - n          cycle simulated sensor noise (ideal / typical / rough), rescans
 *
 * POINT STORAGE
 *  Samples live in a [height level][turntable step] grid, so every point
 *  knows its neighbors. The wireframe connects each point to the next angle
 *  (same ring) and to the next level up (same angle). Missed readings leave
 *  their cell invalid, which shows up as a gap instead of a bogus edge.
 */

// Include the VGA graphics library
#include "VGA/vga16_graphics_v3.h"
// Include standard libraries
#include <stdio.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <string.h>
// Include Pico libraries
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/sync.h"
#include "pico/stdio_uart.h"
// Include hardware libraries
#include "hardware/sync.h"
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/clocks.h"
// Include protothreads
#include "pt_cornell_rp2040_v1_4.h"
// Real ToF sensor (live readout only for now)
#include "tof_sensor.h"

#define PI_F      3.14159265f
#define DEG2RAD   (PI_F / 180.0f)
#define RAD2DEG   (180.0f / PI_F)

// ==================================================
// === Scanner geometry / scan resolution
// ==================================================
#define SENSOR_TO_AXIS_MM   150.0f  // ToF sensor face -> turntable center
#define STEPS_PER_REV       72      // turntable samples per revolution (5 deg)
#define Z_STEP_MM           4.0f    // carriage step between rings
#define Z_LEVELS            40      // number of rings (40 * 4 mm = 160 mm tall)
#define Z_MAX_MM            (Z_LEVELS * Z_STEP_MM)
#define MAX_POINTS          (STEPS_PER_REV * Z_LEVELS)
#define SAMPLE_PERIOD_US    2500    // simulated time per sample

// ==================================================
// === 3D view parameters
// ==================================================
#define SCREEN_CX       320         // screen position of the view center
#define SCREEN_CY       255
#define CAM_DIST_MM     400.0f      // initial camera distance from view center
#define FOCAL_PX        700.0f      // perspective scale (px at CAM_DIST)
#define VIEW_CENTER_Z   (Z_MAX_MM * 0.5f)  // look at middle of object
#define TABLE_RADIUS_MM 90.0f       // drawn turntable outline
#define SPIN_DEG_PER_FRAME 0.5f     // auto-spin speed (60 fps -> 30 deg/s)
#define DOT_SIZE        2           // 1 or 2 pixels square

// ==================================================
// === Point cloud storage
// ==================================================
typedef struct {
  // What the scanner measured, in cylindrical coords about the turntable axis
  float r ;       // mm from axis
  float theta ;   // rad, turntable angle
  float z ;       // mm above turntable
  // Cached cartesian (object frame) so we don't do trig every frame
  float x, y ;
  char  color ;   // color by height
  volatile bool valid ;   // false = not scanned yet, or a miss
} scan_point_t ;

// grid[level][step]: level = carriage height index, step = turntable index
static scan_point_t grid[Z_LEVELS][STEPS_PER_REV] ;
// Written by core 1 (scanner), read by core 0 (renderer)
static volatile int  num_points = 0 ;
static volatile bool restart_request = false ;
static volatile bool scan_done = false ;
static volatile float cur_z = 0.0f ;
static volatile float cur_angle = 0.0f ;
static volatile int  last_level = -1 ;   // most recent valid sample
static volatile int  last_step  = -1 ;

// Per-frame projection cache (core 0 only): each point is projected once,
// then reused by every edge that touches it.
static short scr_x[Z_LEVELS][STEPS_PER_REV] ;
static short scr_y[Z_LEVELS][STEPS_PER_REV] ;
static bool  scr_ok[Z_LEVELS][STEPS_PER_REV] ;

// Display modes
enum { MODE_DOTS, MODE_WIRE, MODE_WIRE_DOTS, N_MODES } ;
static const char *mode_names[N_MODES] = { "dots", "wireframe", "wire+dots" } ;

// View state (core 0 only)
static float view_yaw   = 30.0f ;   // degrees
static float view_pitch = 25.0f ;   // degrees, positive = looking down
static float cam_dist   = CAM_DIST_MM ;   // sphere radius (zoom), mm
static bool  auto_spin  = true ;
static int   view_mode  = MODE_WIRE ;
static uint32_t draw_us = 0 ;       // last frame's draw time (for the HUD)
static uint32_t draw_max_us = 0 ;   // worst draw time over the last second
static uint32_t overruns = 0 ;      // frames that blew the 60 fps budget
// Per-stage draw times (us) of the previous frame, for the HUD
static uint32_t t_clear, t_scene, t_proj, t_wire, t_dots, t_hud ;
static volatile uint32_t t_wire1 ;  // core 1's half of the wireframe

// Core 0 -> core 1: "draw your half of the wireframe" / "done"
static semaphore_t sem_wire_start, sem_wire_done ;

// Wireframe edges whose endpoints differ in radius by more than this are not
// drawn: they're depth discontinuities or outliers, and drawing them both
// misrepresents the surface and costs long, slow lines.
#define EDGE_BREAK_MM   15.0f

// ==================================================
// === Rotary encoders (camera on a sphere around the object)
// ==================================================
// Each encoder: A triggers an IRQ on its falling edge, B (RC low-passed) is
// read for direction -- same scheme as the Galton board.
//   yaw       : camera angle around the turntable axis
//   elevation : camera height on the sphere (view pitch)
//   zoom      : sphere radius (camera distance from the object)
// Flip an encoder's `dir` to -1 if it turns the wrong way.
enum { ENC_YAW, ENC_ELEV, ENC_ZOOM, N_ENC } ;

typedef struct {
  uint a_pin, b_pin ;
  int  dir ;
  volatile int count ;          // net detents not yet consumed (ISR writes)
  uint32_t last_edge_us ;
} encoder_t ;

static encoder_t encoders[N_ENC] = {
  [ENC_YAW]  = { .a_pin = 14, .b_pin = 15, .dir = 1 },
  [ENC_ELEV] = { .a_pin = 10, .b_pin = 11, .dir = 1 },
  [ENC_ZOOM] = { .a_pin = 12, .b_pin = 13, .dir = 1 },
} ;

#define ENC_LOCKOUT_US      500     // ignore A edges closer together than this
#define YAW_DEG_PER_DETENT  5.0f    // view rotation per click
#define ELEV_DEG_PER_DETENT 3.0f    // camera elevation per click
#define ZOOM_PER_DETENT     1.08f   // camera distance x / ÷ per click
#define PITCH_MIN_DEG      -10.0f   // slightly below the turntable plane
#define PITCH_MAX_DEG       89.0f   // straight down; 90+ would flip the view
#define CAM_DIST_MIN_MM    180.0f   // stays outside the object's bounding sphere
#define CAM_DIST_MAX_MM   1500.0f

static void encoder_isr(uint gpio, uint32_t events)
{
  for (int i = 0; i < N_ENC; i++) {
    encoder_t *e = &encoders[i] ;
    if (gpio != e->a_pin) continue ;
    uint32_t now = time_us_32() ;
    if (now - e->last_edge_us < ENC_LOCKOUT_US) return ;   // extra debounce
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
    // one shared GPIO callback per core; the first call registers it
    if (i == 0)
      gpio_set_irq_enabled_with_callback(e->a_pin, GPIO_IRQ_EDGE_FALL, true,
                                         &encoder_isr) ;
    else
      gpio_set_irq_enabled(e->a_pin, GPIO_IRQ_EDGE_FALL, true) ;
  }
}

// Atomically take an encoder's accumulated detents and reset its counter
static int encoder_take(int which)
{
  uint32_t irq = save_and_disable_interrupts() ;
  int n = encoders[which].count ;
  encoders[which].count = 0 ;
  restore_interrupts(irq) ;
  return n ;
}

// Height -> color gradient
static const char height_palette[] = {
  BLUE, LIGHT_BLUE, CYAN, GREEN, YELLOW, ORANGE, RED, MAGENTA
} ;
#define N_PALETTE (sizeof(height_palette) / sizeof(height_palette[0]))

static char color_for_height(float z) {
  int i = (int)(z / Z_MAX_MM * N_PALETTE) ;
  if (i < 0) i = 0 ;
  if (i >= (int)N_PALETTE) i = N_PALETTE - 1 ;
  return height_palette[i] ;
}

// ==================================================
// === Add one raw scanner sample to the point cloud
// ==================================================
// level, step : grid indices (carriage level, turntable step)
// height_mm   : carriage height above turntable
// angle_rad   : turntable angle
// tof_mm      : distance reported by the ToF sensor
// Returns false if the indices are out of range or the reading is a miss
// (nothing in front of the sensor); a miss leaves the cell invalid.
bool add_scan_point(int level, int step,
                    float height_mm, float angle_rad, float tof_mm)
{
  if (level < 0 || level >= Z_LEVELS || step < 0 || step >= STEPS_PER_REV)
    return false ;
  scan_point_t *p = &grid[level][step] ;
  p->valid = false ;
  // Reading at/after the axis means the beam missed the object
  if (tof_mm <= 0.0f || tof_mm >= SENSOR_TO_AXIS_MM) return false ;

  p->r     = SENSOR_TO_AXIS_MM - tof_mm ;
  p->theta = angle_rad ;
  p->z     = height_mm ;
  // When the turntable spins +theta (CCW from above), the fixed sensor sees
  // the part of the object at -theta in the object's own frame.
  p->x     =  p->r * cosf(angle_rad) ;
  p->y     = -p->r * sinf(angle_rad) ;
  p->color = color_for_height(height_mm) ;

  // Make sure the point is fully written before core 0 can see it
  __dmb() ;
  p->valid = true ;
  num_points = num_points + 1 ;
  last_level = level ;
  last_step  = step ;
  return true ;
}

// Forget every sample (core 1, at the start of a scan)
static void clear_scan(void)
{
  for (int l = 0; l < Z_LEVELS; l++)
    for (int s = 0; s < STEPS_PER_REV; s++)
      grid[l][s].valid = false ;
  num_points = 0 ;
  last_level = -1 ;
  last_step  = -1 ;
}

// ==================================================
// === Fake sensor (replace with real ToF driver)
// ==================================================
// Radius of an imaginary vase: bulges near the bottom, pinches, flares at
// the top, with 4 vertical ridges around it.
static float fake_object_radius(float z, float theta)
{
  float zn = z / Z_MAX_MM ;                       // 0..1
  float r  = 30.0f
           + 18.0f * sinf(zn * 1.6f * PI_F)       // belly
           + 14.0f * zn * zn * zn                 // flared lip
           +  5.0f * cosf(4.0f * theta) ;         // ridges
  return r ;
}

// ---- Simulated ToF error model ----
// Real ToF sensors (VL53L0X / VL53L1X class) are imperfect in several ways:
//  1. Gaussian range noise, growing with distance
//  2. Worse noise when the surface is tilted away from the beam (grazing
//     angle -> weak return), and eventually no return at all
//  3. A wide beam cone: the reading is an average over a patch of surface,
//     which blurs sharp features like the ridges
//  4. A fixed offset until the sensor is calibrated
//  5. Occasional outliers (multipath / stray reflections read long)
//  6. Dropouts: no valid return, sensor reports "out of range"
//  7. Integer-millimeter output
typedef struct {
  const char *name ;
  float sigma_mm ;       // base noise std dev at normal incidence
  float sigma_per_mm ;   // extra std dev per mm of range
  float bias_mm ;        // uncalibrated offset (+ reads long)
  float fov_half_deg ;   // beam half-angle (0 = ideal thin ray)
  float p_outlier ;      // chance a reading is a long multipath outlier
  float p_dropout ;      // chance of no return at normal incidence
  bool  quantize ;       // round to whole mm like the sensor's output
} tof_profile_t ;

static const tof_profile_t tof_profiles[] = {
  // name       sigma  /mm    bias  fov   outlier dropout quant
  { "ideal",    0.0f,  0.0f,  0.0f, 0.0f,  0.0f,   0.0f,  false },
  { "typical",  1.5f,  0.01f, 2.0f, 4.0f,  0.005f, 0.002f, true },
  { "rough",    3.0f,  0.03f, 5.0f, 10.0f, 0.03f,  0.01f,  true },
} ;
#define N_TOF_PROFILES (sizeof(tof_profiles) / sizeof(tof_profiles[0]))
static volatile int tof_profile = 1 ;   // start with "typical"

#define TOF_OUT_OF_RANGE 8190.0f        // what VL53 parts report on no return

static float rand_uniform(void)          // [0, 1]
{
  return rand() / (float)RAND_MAX ;
}

static float rand_gauss(void)            // mean 0, std dev 1 (Box-Muller)
{
  float u1 = (rand() + 1.0f) / ((float)RAND_MAX + 2.0f) ;   // never 0
  float u2 = rand_uniform() ;
  return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * PI_F * u2) ;
}

static float fake_tof_reading(float height_mm, float angle_rad)
{
  const tof_profile_t *tp = &tof_profiles[tof_profile] ;
  // object frame angle is -angle (see add_scan_point)
  float th = -angle_rad ;
  float r  = fake_object_radius(height_mm, th) ;
  float d  = SENSOR_TO_AXIS_MM - r ;            // true range along the beam

  // --- incidence angle from the surface slope (numerical derivatives) ---
  // The beam points straight at the axis, so cos(incidence) depends on how
  // fast r changes around the ring and up the side.
  float dr_dth = (fake_object_radius(height_mm, th + 0.01f)
                - fake_object_radius(height_mm, th - 0.01f)) / 0.02f ;
  float dr_dz  = (fake_object_radius(height_mm + 0.5f, th)
                - fake_object_radius(height_mm - 0.5f, th)) / 1.0f ;
  float t1 = dr_dth / r ;
  float cos_inc = 1.0f / sqrtf(1.0f + t1 * t1 + dr_dz * dr_dz) ;

  // --- dropouts: more likely at grazing angles ---
  float p_drop = tp->p_dropout ;
  if (tp->p_dropout > 0.0f && cos_inc < 0.5f) p_drop += (0.5f - cos_inc) ;
  if (rand_uniform() < p_drop) return TOF_OUT_OF_RANGE ;

  // --- beam cone: weighted average over a 3x3 fan of rays ---
  if (tp->fov_half_deg > 0.0f) {
    float spread = tanf(tp->fov_half_deg * DEG2RAD) * d ;   // footprint radius, mm
    float sum = 0.0f, wsum = 0.0f ;
    for (int i = -1; i <= 1; i++) {        // horizontal (around the ring)
      for (int j = -1; j <= 1; j++) {      // vertical
        float z_ray = height_mm + j * spread ;
        if (z_ray < 0.0f || z_ray > Z_MAX_MM) continue ;   // ray misses object
        float th_ray = th + (i * spread) / r ;
        float w = (i == 0 ? 2.0f : 1.0f) * (j == 0 ? 2.0f : 1.0f) ;
        sum  += w * (SENSOR_TO_AXIS_MM - fake_object_radius(z_ray, th_ray)) ;
        wsum += w ;
      }
    }
    if (wsum > 0.0f) d = sum / wsum ;
  }

  // --- outliers: multipath makes the reading long ---
  if (rand_uniform() < tp->p_outlier) {
    d += 20.0f + 150.0f * rand_uniform() ;
  }
  else {
    // --- gaussian noise, worse with range and grazing angle ---
    float c = cos_inc < 0.2f ? 0.2f : cos_inc ;
    float sigma = (tp->sigma_mm + tp->sigma_per_mm * d) / c ;
    d += sigma * rand_gauss() ;
  }

  d += tp->bias_mm ;
  if (tp->quantize) d = roundf(d) ;
  if (d < 0.0f) d = 0.0f ;
  return d ;
}

// ==================================================
// === 3D -> 2D projection
// ==================================================
static float cos_yaw, sin_yaw, cos_pitch, sin_pitch ;

static void update_view(void)
{
  cos_yaw   = cosf(view_yaw * DEG2RAD) ;
  sin_yaw   = sinf(view_yaw * DEG2RAD) ;
  cos_pitch = cosf(view_pitch * DEG2RAD) ;
  sin_pitch = sinf(view_pitch * DEG2RAD) ;
}

// Projects an object-frame point (mm) to screen pixels.
// Returns false if the point is behind / too close to the camera.
static bool project(float x, float y, float z, short *sx, short *sy)
{
  // rotate about vertical axis (view yaw)
  float xr = x * cos_yaw - y * sin_yaw ;
  float yr = x * sin_yaw + y * cos_yaw ;     // + = away from camera
  float zc = z - VIEW_CENTER_Z ;
  // tilt camera down by pitch
  float depth = yr * cos_pitch - zc * sin_pitch ;
  float up    = zc * cos_pitch + yr * sin_pitch ;
  float denom = cam_dist + depth ;
  if (denom < 10.0f) return false ;
  float s = FOCAL_PX / denom ;
  *sx = (short)(SCREEN_CX + xr * s) ;
  *sy = (short)(SCREEN_CY - up * s) ;
  return true ;
}

// ---- Fast line drawing ----
// The library's drawLine() calls drawPixel() per pixel, which re-checks the
// screen bounds and recomputes the address every time. Here we check once:
// if both endpoints are on screen, every pixel between them is too, so we
// can write nibbles straight into the frame buffer.
//
// current_draw_buffer lives in the VGA library and is rewritten by DMA at
// every buffer swap, so read it fresh (volatile) once per frame.
extern char * current_draw_buffer ;
static unsigned char *frame_buf ;

static inline void begin_frame_drawing(void)
{
  frame_buf = (unsigned char *)(*(char * volatile *)&current_draw_buffer) ;
}

// Clip a line to the rectangle [0,639] x [ymin,ymax] (Liang-Barsky).
// Returns false if no part of it is inside. Lines that are partly off
// screen get shortened to the visible piece, so zooming in never walks
// invisible pixels, and each core can be limited to its own band of rows.
static bool clip_line(int *x0, int *y0, int *x1, int *y1, int ymin, int ymax)
{
  const int xmin = 0, xmax = 639 ;
  // trivial accept
  if (*x0 >= xmin && *x0 <= xmax && *x1 >= xmin && *x1 <= xmax &&
      *y0 >= ymin && *y0 <= ymax && *y1 >= ymin && *y1 <= ymax) return true ;
  // trivial reject: both ends beyond the same edge
  if ((*x0 < xmin && *x1 < xmin) || (*x0 > xmax && *x1 > xmax) ||
      (*y0 < ymin && *y1 < ymin) || (*y0 > ymax && *y1 > ymax)) return false ;

  float dx = (float)(*x1 - *x0), dy = (float)(*y1 - *y0) ;
  float p[4] = { -dx, dx, -dy, dy } ;
  // Clip against the pixel *edges* (+/- 0.5): a shallow line crossing the
  // seam between two bands has a stretch whose true y lies between rows
  // ymax and ymax+1; this way each band takes the half that rounds into it
  // instead of neither band drawing it.
  float q[4] = { *x0 - (xmin - 0.5f), (xmax + 0.5f) - *x0,
                 *y0 - (ymin - 0.5f), (ymax + 0.5f) - *y0 } ;
  float t0 = 0.0f, t1 = 1.0f ;
  for (int i = 0; i < 4; i++) {
    if (p[i] == 0.0f) {
      if (q[i] < 0.0f) return false ;          // parallel and outside
    }
    else {
      float t = q[i] / p[i] ;
      if (p[i] < 0.0f) { if (t > t1) return false ; if (t > t0) t0 = t ; }
      else             { if (t < t0) return false ; if (t < t1) t1 = t ; }
    }
  }
  int nx0 = (int)lroundf(*x0 + t0 * dx), ny0 = (int)lroundf(*y0 + t0 * dy) ;
  int nx1 = (int)lroundf(*x0 + t1 * dx), ny1 = (int)lroundf(*y0 + t1 * dy) ;
  // rounding can land half a pixel outside; pull it back in
  #define CLAMPI(v, lo, hi) ((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v)))
  *x0 = CLAMPI(nx0, xmin, xmax) ; *y0 = CLAMPI(ny0, ymin, ymax) ;
  *x1 = CLAMPI(nx1, xmin, xmax) ; *y1 = CLAMPI(ny1, ymin, ymax) ;
  return true ;
}

// Draw the part of a line inside rows [ymin, ymax]
static void fast_line_band(int x0, int y0, int x1, int y1, char color,
                           int ymin, int ymax)
{
  if (!clip_line(&x0, &y0, &x1, &y1, ymin, ymax)) return ;
  // Both endpoints are now inside the band, so every pixel between them is
  // too: no per-pixel bounds checks needed.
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

// Whole-screen version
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

// Turntable outline, 0-degree reference, and rotation axis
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
  // theta = 0 reference (+x axis)
  draw_line3d(0, 0, 0, TABLE_RADIUS_MM, 0, 0, RED) ;
  // rotation axis
  draw_line3d(0, 0, 0, 0, 0, Z_MAX_MM, MED_GREEN) ;
}

// Points that project further off-screen than this are skipped, so
// drawLine's 16-bit math can't overflow when the camera gets close.
#define SCREEN_GUARD 2000

// Row where the screen is split between the cores for wireframe drawing:
// core 0 draws rows [0, split_y), core 1 draws [split_y, 479]. Rows never
// share a byte, so the two cores can't clobber each other's pixels.
static int split_y = 240 ;

// Pass 1 (core 0): project every valid point once. Also picks split_y as the
// average screen row of the points, so each core gets about half the mesh.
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
  int y = n ? sum_y / n : 240 ;
  split_y = y < 1 ? 1 : (y > 479 ? 479 : y) ;
}

// Pass 2 (both cores): wireframe edges inside rows [ymin, ymax]. Each point
// owns two edges: to the next angle on its ring (wrapping 359 deg -> 0) and
// to the same angle one level up.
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

// Pass 3 (core 0, after both cores finish the wireframe): dots and marker
static void draw_dots_and_marker(void)
{
  uint32_t mark = time_us_32() ;

  // dots on top
  if (view_mode == MODE_DOTS || view_mode == MODE_WIRE_DOTS) {
    for (int l = 0; l < Z_LEVELS; l++)
      for (int s = 0; s < STEPS_PER_REV; s++)
        if (scr_ok[l][s])
          draw_dot(scr_x[l][s], scr_y[l][s],
                   view_mode == MODE_WIRE_DOTS ? WHITE : grid[l][s].color) ;
  }

  t_dots = time_us_32() - mark ;

  // highlight the most recent sample while scanning
  int ll = last_level, ls = last_step ;
  if (!scan_done && ll >= 0 && ls >= 0 && scr_ok[ll][ls])
    drawCircle(scr_x[ll][ls], scr_y[ll][ls], 5, WHITE) ;
}

// ==================================================
// === ToF distance-vs-time plot (2D overlay, lower left)
// ==================================================
// Same idea as the PID helicopter's IMU plots: one pixel column per sample
// from a ring buffer, oldest on the left, newest on the right. Valid
// readings are joined with a green line; readings the sensor flags invalid
// are red dots (clamped to the top if they're beyond the axis).
#define TOFPLOT_LEFT    48                    // x of the first sample column
#define TOFPLOT_BOTTOM  446                   // y of 0 mm
#define TOFPLOT_HEIGHT  100                   // px for TOFPLOT_MAX_MM
#define TOFPLOT_MAX_MM  400                   // ~1/3 of the sensor's 1300 mm range
#define TOFPLOT_TOP     (TOFPLOT_BOTTOM - TOFPLOT_HEIGHT)

static int tofplot_y(uint16_t mm)
{
  int v = mm > TOFPLOT_MAX_MM ? TOFPLOT_MAX_MM : mm ;
  return TOFPLOT_BOTTOM - (v * TOFPLOT_HEIGHT) / TOFPLOT_MAX_MM ;
}

static void draw_tof_plot(void)
{
  static char buf[48] ;
  // black backing box so the plot reads over the wireframe
  fillRect(TOFPLOT_LEFT - 44, TOFPLOT_TOP - 14,
           TOF_HIST_LEN + 52, TOFPLOT_HEIGHT + 30, BLACK) ;

  // axes, ticks and labels
  drawVLine(TOFPLOT_LEFT - 2, TOFPLOT_TOP, TOFPLOT_HEIGHT + 1, CYAN) ;
  drawHLine(TOFPLOT_LEFT - 2, TOFPLOT_BOTTOM + 1, TOF_HIST_LEN + 2, CYAN) ;
  for (int i = 0; i <= 4; i++) {
    int mm = i * TOFPLOT_MAX_MM / 4 ;
    int y = tofplot_y(mm) ;
    drawHLine(TOFPLOT_LEFT - 6, y, 4, CYAN) ;
    snprintf(buf, sizeof(buf), "%4d", mm) ;
    drawTextGLCD(TOFPLOT_LEFT - 34, y - 3, buf, CYAN, BLACK) ;
  }
  // time span of the window: one sample per timing budget
  float span_s = TOF_HIST_LEN * (tof_live.budget_ms ? tof_live.budget_ms : 50) / 1000.0f ;
  snprintf(buf, sizeof(buf), "-%.0f s", span_s) ;
  drawTextGLCD(TOFPLOT_LEFT - 2, TOFPLOT_BOTTOM + 4, buf, CYAN, BLACK) ;
  drawTextGLCD(TOFPLOT_LEFT + TOF_HIST_LEN - 18, TOFPLOT_BOTTOM + 4, "now", CYAN, BLACK) ;

  if (!tof_live.present) {
    drawTextGLCD(TOFPLOT_LEFT, TOFPLOT_TOP - 12,
                 "ToF not detected (SDA=GPIO4 SCL=GPIO5)", RED, BLACK) ;
  }
  else {
    snprintf(buf, sizeof(buf), "ToF distance (mm)  now %u", tof_live.distance_mm) ;
    drawTextGLCD(TOFPLOT_LEFT, TOFPLOT_TOP - 12, buf, WHITE, BLACK) ;
  }

  // data, oldest -> newest
  int k = tof_hist_head ;              // oldest slot
  bool prev_ok = false ;
  int  prev_x = 0, prev_y = 0 ;
  for (int i = 0; i < TOF_HIST_LEN; i++) {
    uint8_t flag = tof_hist_flag[k] ;
    int x = TOFPLOT_LEFT + i ;
    if (flag == TOF_HIST_VALID) {
      int y = tofplot_y(tof_hist_mm[k]) ;
      if (prev_ok) fast_line(prev_x, prev_y, x, y, GREEN) ;
      else         drawPixel(x, y, GREEN) ;
      prev_ok = true ; prev_x = x ; prev_y = y ;
    }
    else {
      if (flag == TOF_HIST_BAD) drawPixel(x, tofplot_y(tof_hist_mm[k]), RED) ;
      prev_ok = false ;
    }
    k = (k + 1 == TOF_HIST_LEN) ? 0 : k + 1 ;
  }
}

static void draw_hud(void)
{
  static char buf[96] ;
  snprintf(buf, sizeof(buf), "ToF 3D Scanner  (simulated sensor: %s)",
           tof_profiles[tof_profile].name) ;
  drawTextGLCD(10, 6, buf, WHITE, BLACK) ;
  snprintf(buf, sizeof(buf), "points %4d/%d   z %5.1f mm   angle %5.1f deg   %s",
           num_points, MAX_POINTS, cur_z, cur_angle * RAD2DEG,
           scan_done ? "DONE" : "scanning") ;
  drawTextGLCD(10, 18, buf, WHITE, BLACK) ;
  snprintf(buf, sizeof(buf), "view yaw %5.1f  elev %5.1f  dist %4d mm  %-10s  mode %s",
           view_yaw, view_pitch, (int)cam_dist, auto_spin ? "(spinning)" : "",
           mode_names[view_mode]) ;
  drawTextGLCD(10, 30, buf, WHITE, BLACK) ;
  // last frame's draw time vs. the 60 fps budget
  snprintf(buf, sizeof(buf), "draw %5lu us  (max %5lu / 16667)  overruns %lu",
           (unsigned long)draw_us, (unsigned long)draw_max_us,
           (unsigned long)overruns) ;
  drawTextGLCD(10, 42, buf, draw_max_us > 16667 ? RED : WHITE, BLACK) ;
  // per-stage breakdown (hud is the previous frame's, since it's drawn last)
  snprintf(buf, sizeof(buf),
           "clear %4lu scene %4lu proj %4lu wire %5lu (c1 %5lu) dots %4lu hud %4lu",
           (unsigned long)t_clear, (unsigned long)t_scene,
           (unsigned long)t_proj,  (unsigned long)t_wire,
           (unsigned long)t_wire1, (unsigned long)t_dots,
           (unsigned long)t_hud) ;
  drawTextGLCD(10, 54, buf, WHITE, BLACK) ;
  // live distance-vs-time plot of the real ToF sensor
  draw_tof_plot() ;
  drawTextGLCD(10, 466, "knobs: yaw/elev/zoom   serial: s=spin r=rescan m=mode n=noise",
               MED_GREEN, BLACK) ;
  // height color legend
  for (int i = 0; i < (int)N_PALETTE; i++) {
    fillRect(612, 440 - i * 16, 14, 14, height_palette[i]) ;
  }
  drawTextGLCD(588, 456, "z=0", WHITE, BLACK) ;
  snprintf(buf, sizeof(buf), "%d", (int)Z_MAX_MM) ;
  drawTextGLCD(588, 316, buf, WHITE, BLACK) ;
}

// ==================================================
// === Render thread (core 0)
// ==================================================
static PT_THREAD (protothread_render(struct pt *pt))
{
  PT_BEGIN(pt);
  static uint32_t t_start ;
  while (1) {
    // Wait until the VGA driver has swapped buffers
    PT_YIELD_UNTIL(pt, draw_start_signal()) ;
    t_start = time_us_32() ;
    // --- camera controls ---
    int clicks = encoder_take(ENC_ELEV) ;
    if (clicks != 0) {
      view_pitch += clicks * ELEV_DEG_PER_DETENT ;
      if (view_pitch < PITCH_MIN_DEG) view_pitch = PITCH_MIN_DEG ;
      if (view_pitch > PITCH_MAX_DEG) view_pitch = PITCH_MAX_DEG ;
    }
    clicks = encoder_take(ENC_ZOOM) ;
    if (clicks != 0) {
      // multiplicative so each click feels the same near and far;
      // clockwise (positive) moves the camera in
      cam_dist *= powf(ZOOM_PER_DETENT, (float)-clicks) ;
      if (cam_dist < CAM_DIST_MIN_MM) cam_dist = CAM_DIST_MIN_MM ;
      if (cam_dist > CAM_DIST_MAX_MM) cam_dist = CAM_DIST_MAX_MM ;
    }
    clicks = encoder_take(ENC_YAW) ;
    if (clicks != 0) {
      auto_spin = false ;               // knob takes over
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

    // wireframe: core 1 draws the rows below split_y while we draw above it
    mark = time_us_32() ;
    if (wire_mode()) {
      PT_SEM_SDK_SIGNAL(pt, &sem_wire_start) ;
      draw_wire_band(0, split_y - 1) ;
      PT_SEM_SDK_WAIT(pt, &sem_wire_done) ;   // both halves finished
    }
    t_wire = time_us_32() - mark ;

    draw_dots_and_marker() ;
    mark = time_us_32() ;
    draw_hud() ;
    t_hud = time_us_32() - mark ;
    draw_us = time_us_32() - t_start ;   // shown on the next frame

    // worst case over ~1 s (60 frames)
    static uint32_t window_max = 0 ;
    static int window_frames = 0 ;
    if (draw_us > window_max) window_max = draw_us ;
    if (++window_frames >= 60) {
      draw_max_us = window_max ;
      window_max = 0 ;
      window_frames = 0 ;
    }

    // If the buffers already swapped while we were drawing, we overran.
    // Consuming the stale flag makes us wait for the *next* swap, so the
    // following frame starts at the top of a fresh buffer instead of
    // drawing into the one being displayed.
    if (draw_start_signal()) overruns++ ;
  }
  PT_END(pt);
}

// ==================================================
// === Serial command thread (core 0)
// ==================================================
static PT_THREAD (protothread_serial(struct pt *pt))
{
  PT_BEGIN(pt);
  static char cmd ;
  static float val ;
  PT_YIELD_usec(1000000) ;
  sprintf(pt_serial_out_buffer, "ToF 3D Scanner -- VGA point cloud\n\r");
  serial_write ;
  while (1) {
    sprintf(pt_serial_out_buffer, "cmd (s | r | m | n | y <deg> | p <deg>): ");
    serial_write ;
    serial_read ;
    cmd = 0 ;
    int n = sscanf(pt_serial_in_buffer, " %c %f", &cmd, &val) ;
    switch (cmd) {
      case 's': auto_spin = !auto_spin ; break ;
      case 'r': restart_request = true ; break ;
      case 'm': view_mode = (view_mode + 1) % N_MODES ; break ;
      case 'n':   // new noise profile takes effect on a fresh scan
        tof_profile = (tof_profile + 1) % N_TOF_PROFILES ;
        restart_request = true ;
        break ;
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
      default:
        sprintf(pt_serial_out_buffer, "unknown command\n\r");
        serial_write ;
    }
  }
  PT_END(pt);
}

// ==================================================
// === Scan thread (core 1)
// ==================================================
// Sweeps the turntable through a full revolution, steps the carriage up,
// repeats. Each sample goes through add_scan_point().
static PT_THREAD (protothread_scan(struct pt *pt))
{
  PT_BEGIN(pt);
  static int level, step ;
  while (1) {
    restart_request = false ;
    scan_done = false ;
    clear_scan() ;

    for (level = 0; level < Z_LEVELS && !restart_request; level++) {
      for (step = 0; step < STEPS_PER_REV && !restart_request; step++) {
        float z     = level * Z_STEP_MM ;
        float angle = step * (2.0f * PI_F / STEPS_PER_REV) ;

        // --- REAL HARDWARE GOES HERE ---
        // move turntable stepper to `angle`, carriage stepper to `z`,
        // wait for them to settle, then take a ToF reading.
        float tof = fake_tof_reading(z, angle) ;

        add_scan_point(level, step, z, angle, tof) ;
        cur_z = z ;
        cur_angle = angle ;
        PT_YIELD_usec(SAMPLE_PERIOD_US) ;
      }
    }

    if (!restart_request) {
      scan_done = true ;
      PT_YIELD_UNTIL(pt, restart_request) ;
    }
  }
  PT_END(pt);
}

// ========================================
// === core 1 main -- started in main below
// ========================================
// ==================================================
// === Wireframe helper thread (core 1)
// ==================================================
// Core 1 is idle most of the time between scan samples, so it draws the
// bottom part of the wireframe (rows split_y..479) each frame.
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

// ==================================================
// === ToF sensor thread (core 1)
// ==================================================
// Polls the VL53L4CD for new readings; tof_service() never waits for a
// measurement. A read costs ~0.5 ms of I2C traffic every timing budget
// (50 ms default), which can briefly delay the wireframe helper.
static PT_THREAD (protothread_tof(struct pt *pt))
{
  PT_BEGIN(pt);
  while (1) {
    tof_service() ;
    PT_YIELD_usec(2000) ;
  }
  PT_END(pt);
}

void core1_main()
{
  pt_add_thread(protothread_wire_helper) ;
  pt_add_thread(protothread_scan) ;
  pt_add_thread(protothread_tof) ;
  pt_schedule_start ;
}

// ========================================
// === main
// ========================================
int main()
{
  set_sys_clock_khz(150000, true) ;
  stdio_init_all() ;
  // Keep UART0 for the display command console (protothreads talks to the
  // UART directly) and send printf/getchar to USB only, so the ToF stream
  // doesn't flood the command prompt.
  stdio_set_driver_enabled(&stdio_uart, false) ;

  // initialize VGA
  initVGA() ;

  // bring up the ToF sensor before the schedulers start (init blocks ~20 ms)
  tof_init() ;

  // rotary encoder IRQ is registered on core 0 (same core as the renderer)
  encoder_init() ;

  // core 0 <-> core 1 wireframe hand-off
  sem_init(&sem_wire_start, 0, 1) ;
  sem_init(&sem_wire_done, 0, 1) ;

  // start core 1
  multicore_reset_core1() ;
  multicore_launch_core1(&core1_main) ;

  // add threads
  pt_add_thread(protothread_serial) ;
  pt_add_thread(protothread_render) ;

  // start scheduler
  pt_schedule_start ;
}
