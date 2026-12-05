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
 * live (tof_sensor.c), drawn as a distance-vs-time plot and streamed over USB
 * serial, but is not added to the point cloud yet -- that comes with the
 * motors. To switch to real hardware, replace fake_tof_reading() and the
 * "move motors" step in protothread_scan().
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
 *  - GPIO 2  ---> Turntable DRV8825 STEP (PWM); RESET/SLEEP high, DIR/MODE external
 *
 * TURNTABLE (turntable.c): PWM frequency = step rate; a PWM wrap interrupt
 * counts steps to track the angle. The carriage (z) motor is fixed for now.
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
 *  - f <hz>     turntable step rate (10-6000, 0 = stop; starts stopped)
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

#define PI_F      3.14159265f
#define DEG2RAD   (PI_F / 180.0f)
#define RAD2DEG   (180.0f / PI_F)

// ---- scan geometry ----
#define SENSOR_TO_AXIS_MM   150.0f  // ToF sensor face -> turntable center
#define STEPS_PER_REV       72      // 5 deg per step
#define Z_STEP_MM           4.0f
#define Z_LEVELS            40
#define Z_MAX_MM            (Z_LEVELS * Z_STEP_MM)
#define MAX_POINTS          (STEPS_PER_REV * Z_LEVELS)
#define SAMPLE_PERIOD_US    2500    // simulated time per sample

// ---- 3D view ----
#define SCREEN_CX       320
#define SCREEN_CY       255
#define CAM_DIST_MM     400.0f      // initial zoom
#define FOCAL_PX        700.0f
#define VIEW_CENTER_Z   (Z_MAX_MM * 0.5f)
#define TABLE_RADIUS_MM 90.0f
#define SPIN_DEG_PER_FRAME 0.5f
#define DOT_SIZE        2

// ---- point cloud ----
typedef struct {
  float r ;       // mm from turntable axis
  float theta ;   // rad, turntable angle
  float z ;       // mm above turntable
  float x, y ;    // cached cartesian, so rendering needs no trig
  char  color ;
  volatile bool valid ;   // false = not scanned yet, or a miss
} scan_point_t ;

static scan_point_t grid[Z_LEVELS][STEPS_PER_REV] ;
static volatile int  num_points = 0 ;
static volatile bool restart_request = false ;
static volatile bool scan_done = false ;
static volatile float cur_z = 0.0f ;
static volatile float cur_angle = 0.0f ;
static volatile int  last_level = -1 ;
static volatile int  last_step  = -1 ;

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
static int   view_mode  = MODE_WIRE ;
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

// Returns false (cell left invalid) for bad indices or a miss.
bool add_scan_point(int level, int step,
                    float height_mm, float angle_rad, float tof_mm)
{
  if (level < 0 || level >= Z_LEVELS || step < 0 || step >= STEPS_PER_REV)
    return false ;
  scan_point_t *p = &grid[level][step] ;
  p->valid = false ;
  if (tof_mm <= 0.0f || tof_mm >= SENSOR_TO_AXIS_MM) return false ;

  p->r     = SENSOR_TO_AXIS_MM - tof_mm ;
  p->theta = angle_rad ;
  p->z     = height_mm ;
  // turntable at +theta means the fixed sensor sees the object at -theta
  p->x     =  p->r * cosf(angle_rad) ;
  p->y     = -p->r * sinf(angle_rad) ;
  p->color = color_for_height(height_mm) ;

  __dmb() ;   // point fully written before core 0 sees valid
  p->valid = true ;
  num_points = num_points + 1 ;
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

// ---- simulated object + ToF sensor ----
static float fake_object_radius(float z, float theta)
{
  float zn = z / Z_MAX_MM ;
  float r  = 30.0f
           + 18.0f * sinf(zn * 1.6f * PI_F)       // belly
           + 14.0f * zn * zn * zn                 // flared lip
           +  5.0f * cosf(4.0f * theta) ;         // ridges
  return r ;
}

typedef struct {
  const char *name ;
  float sigma_mm ;       // noise std dev at normal incidence
  float sigma_per_mm ;   // extra std dev per mm of range
  float bias_mm ;        // uncalibrated offset
  float fov_half_deg ;   // beam half-angle (0 = thin ray)
  float p_outlier ;      // chance of a long multipath reading
  float p_dropout ;      // chance of no return at normal incidence
  bool  quantize ;       // whole-mm output like the real sensor
} tof_profile_t ;

static const tof_profile_t tof_profiles[] = {
  // name       sigma  /mm    bias  fov   outlier dropout quant
  { "ideal",    0.0f,  0.0f,  0.0f, 0.0f,  0.0f,   0.0f,  false },
  { "typical",  1.5f,  0.01f, 2.0f, 4.0f,  0.005f, 0.002f, true },
  { "rough",    3.0f,  0.03f, 5.0f, 10.0f, 0.03f,  0.01f,  true },
} ;
#define N_TOF_PROFILES (sizeof(tof_profiles) / sizeof(tof_profiles[0]))
static volatile int tof_profile = 1 ;

#define TOF_OUT_OF_RANGE 8190.0f        // what VL53 parts report on no return

static float rand_uniform(void)
{
  return rand() / (float)RAND_MAX ;
}

static float rand_gauss(void)            // Box-Muller
{
  float u1 = (rand() + 1.0f) / ((float)RAND_MAX + 2.0f) ;   // never 0
  float u2 = rand_uniform() ;
  return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * PI_F * u2) ;
}

static float fake_tof_reading(float height_mm, float angle_rad)
{
  const tof_profile_t *tp = &tof_profiles[tof_profile] ;
  float th = -angle_rad ;
  float r  = fake_object_radius(height_mm, th) ;
  float d  = SENSOR_TO_AXIS_MM - r ;

  // cos(incidence) from the surface slope (numerical derivatives)
  float dr_dth = (fake_object_radius(height_mm, th + 0.01f)
                - fake_object_radius(height_mm, th - 0.01f)) / 0.02f ;
  float dr_dz  = (fake_object_radius(height_mm + 0.5f, th)
                - fake_object_radius(height_mm - 0.5f, th)) / 1.0f ;
  float t1 = dr_dth / r ;
  float cos_inc = 1.0f / sqrtf(1.0f + t1 * t1 + dr_dz * dr_dz) ;

  float p_drop = tp->p_dropout ;
  if (tp->p_dropout > 0.0f && cos_inc < 0.5f) p_drop += (0.5f - cos_inc) ;
  if (rand_uniform() < p_drop) return TOF_OUT_OF_RANGE ;

  // wide beam: weighted average over a 3x3 fan of rays
  if (tp->fov_half_deg > 0.0f) {
    float spread = tanf(tp->fov_half_deg * DEG2RAD) * d ;
    float sum = 0.0f, wsum = 0.0f ;
    for (int i = -1; i <= 1; i++) {
      for (int j = -1; j <= 1; j++) {
        float z_ray = height_mm + j * spread ;
        if (z_ray < 0.0f || z_ray > Z_MAX_MM) continue ;
        float th_ray = th + (i * spread) / r ;
        float w = (i == 0 ? 2.0f : 1.0f) * (j == 0 ? 2.0f : 1.0f) ;
        sum  += w * (SENSOR_TO_AXIS_MM - fake_object_radius(z_ray, th_ray)) ;
        wsum += w ;
      }
    }
    if (wsum > 0.0f) d = sum / wsum ;
  }

  if (rand_uniform() < tp->p_outlier) {
    d += 20.0f + 150.0f * rand_uniform() ;
  }
  else {
    float c = cos_inc < 0.2f ? 0.2f : cos_inc ;
    float sigma = (tp->sigma_mm + tp->sigma_per_mm * d) / c ;
    d += sigma * rand_gauss() ;
  }

  d += tp->bias_mm ;
  if (tp->quantize) d = roundf(d) ;
  if (d < 0.0f) d = 0.0f ;
  return d ;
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
  if (!scan_done && ll >= 0 && ls >= 0 && scr_ok[ll][ls])
    drawCircle(scr_x[ll][ls], scr_y[ll][ls], 5, WHITE) ;
}

// ---- ToF distance-vs-time plot (lower left) ----
#define TOFPLOT_LEFT    48
#define TOFPLOT_BOTTOM  446                   // y of 0 mm
#define TOFPLOT_HEIGHT  100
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
  fillRect(TOFPLOT_LEFT - 44, TOFPLOT_TOP - 14,
           TOF_HIST_LEN + 52, TOFPLOT_HEIGHT + 30, BLACK) ;

  drawVLine(TOFPLOT_LEFT - 2, TOFPLOT_TOP, TOFPLOT_HEIGHT + 1, CYAN) ;
  drawHLine(TOFPLOT_LEFT - 2, TOFPLOT_BOTTOM + 1, TOF_HIST_LEN + 2, CYAN) ;
  for (int i = 0; i <= 4; i++) {
    int mm = i * TOFPLOT_MAX_MM / 4 ;
    int y = tofplot_y(mm) ;
    drawHLine(TOFPLOT_LEFT - 6, y, 4, CYAN) ;
    snprintf(buf, sizeof(buf), "%4d", mm) ;
    drawTextGLCD(TOFPLOT_LEFT - 34, y - 3, buf, CYAN, BLACK) ;
  }
  // one sample per timing budget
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
    snprintf(buf, sizeof(buf), "turntable %6.1f Hz  %5.1f rpm  angle %5.1f deg  steps %lu",
             tt_hz, turntable_rpm(), turntable_angle_deg(),
             (unsigned long)turntable_steps()) ;
  else
    snprintf(buf, sizeof(buf), "turntable stopped  angle %5.1f deg  steps %lu  (f <hz> to run)",
             turntable_angle_deg(), (unsigned long)turntable_steps()) ;
  drawTextGLCD(10, 66, buf, tt_hz > 0.0f ? GREEN : WHITE, BLACK) ;
  draw_tof_plot() ;
  drawTextGLCD(10, 466, "knobs: yaw/elev/zoom   serial: s=spin r=rescan m=mode n=noise f=turntable",
               MED_GREEN, BLACK) ;
  for (int i = 0; i < (int)N_PALETTE; i++) {
    fillRect(612, 440 - i * 16, 14, 14, height_palette[i]) ;
  }
  drawTextGLCD(588, 456, "z=0", WHITE, BLACK) ;
  snprintf(buf, sizeof(buf), "%d", (int)Z_MAX_MM) ;
  drawTextGLCD(588, 316, buf, WHITE, BLACK) ;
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
static PT_THREAD (protothread_serial(struct pt *pt))
{
  PT_BEGIN(pt);
  static char cmd ;
  static float val ;
  PT_YIELD_usec(1000000) ;
  sprintf(pt_serial_out_buffer, "ToF 3D Scanner -- VGA point cloud\n\r");
  serial_write ;
  while (1) {
    sprintf(pt_serial_out_buffer, "cmd (s | r | m | n | y <deg> | p <deg> | f <hz>): ");
    serial_write ;
    serial_read ;
    cmd = 0 ;
    int n = sscanf(pt_serial_in_buffer, " %c %f", &cmd, &val) ;
    switch (cmd) {
      case 's': auto_spin = !auto_spin ; break ;
      case 'r': restart_request = true ; break ;
      case 'm': view_mode = (view_mode + 1) % N_MODES ; break ;
      case 'n':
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
      case 'f':
        if (n == 2 && (val == 0.0f ||
                       (val >= TT_MIN_STEP_HZ && val <= TT_MAX_STEP_HZ))) {
          sprintf(pt_serial_out_buffer, "STEP output: %.3f Hz\n\r",
                  turntable_set_rate((uint32_t)val)) ;
        }
        else {
          sprintf(pt_serial_out_buffer, "f <hz>: %u-%u, or 0 to stop\n\r",
                  TT_MIN_STEP_HZ, TT_MAX_STEP_HZ) ;
        }
        serial_write ;
        break ;
      default:
        sprintf(pt_serial_out_buffer, "unknown command\n\r");
        serial_write ;
    }
  }
  PT_END(pt);
}

// ---- scan thread (core 1) ----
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

        // REAL HARDWARE GOES HERE: move steppers to angle / z, settle, read ToF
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

// ---- ToF sensor thread (core 1) ----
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

int main()
{
  set_sys_clock_khz(150000, true) ;
  stdio_init_all() ;
  // UART0 stays the protothreads console; printf/getchar go to USB only
  stdio_set_driver_enabled(&stdio_uart, false) ;

  initVGA() ;
  tof_init() ;   // blocks ~20 ms, so before the schedulers start
  encoder_init() ;
  turntable_init() ;   // PWM wrap IRQ lands on core 0

  sem_init(&sem_wire_start, 0, 1) ;
  sem_init(&sem_wire_done, 0, 1) ;

  multicore_reset_core1() ;
  multicore_launch_core1(&core1_main) ;

  pt_add_thread(protothread_serial) ;
  pt_add_thread(protothread_render) ;
  pt_schedule_start ;
}
