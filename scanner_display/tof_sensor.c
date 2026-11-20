/**
 * ToF sensor service for the scanner -- see tof_sensor.h.
 *
 * Same behaviour as vl53l4cd_test (per-reading lines + rolling statistics on
 * USB serial), restructured so it never blocks waiting for a measurement and
 * can share a core with the scan and wireframe threads.
 */

#include "tof_sensor.h"
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "vl53l4cd.h"

#define TOF_I2C_PORT      i2c0
#define TOF_I2C_BAUD      400000
#define RETRY_PERIOD_US   2000000   // look for a missing sensor every 2 s
#define STATS_WINDOW      50        // valid readings per statistics line

volatile tof_live_t tof_live ;

volatile uint16_t tof_hist_mm[TOF_HIST_LEN] ;
volatile uint8_t  tof_hist_flag[TOF_HIST_LEN] ;   // all TOF_HIST_EMPTY at boot
volatile int      tof_hist_head = 0 ;

static VL53L4CD_Dev_t dev = { .i2c = TOF_I2C_PORT,
                              .addr = VL53L4CD_DEFAULT_I2C_ADDR_7BIT } ;

static const uint32_t budgets_ms[] = { 10, 20, 33, 50, 100, 200 } ;
#define N_BUDGETS (sizeof(budgets_ms) / sizeof(budgets_ms[0]))
static int  budget_idx = 3 ;          // 50 ms (ST default)
static bool verbose = true ;
static uint32_t last_retry_us ;

// ---- rolling statistics (Welford), same as vl53l4cd_test ----
static int    n_valid, n_total ;
static double s_mean, s_m2 ;
static int    d_min, d_max ;
static int    status_counts[256] ;
static uint32_t window_start_us ;

static void stats_reset(void)
{
  n_valid = n_total = 0 ;
  s_mean = s_m2 = 0.0 ;
  d_min = 1 << 30 ; d_max = -1 ;
  for (int i = 0; i < 256; i++) status_counts[i] = 0 ;
  window_start_us = time_us_32() ;
}

static void stats_add(const VL53L4CD_Result_t *r)
{
  n_total++ ;
  status_counts[r->range_status]++ ;
  if (r->range_status != 0) return ;
  n_valid++ ;
  double x = r->distance_mm ;
  double delta = x - s_mean ;
  s_mean += delta / n_valid ;
  s_m2 += delta * (x - s_mean) ;
  if (r->distance_mm < d_min) d_min = r->distance_mm ;
  if (r->distance_mm > d_max) d_max = r->distance_mm ;
}

static void stats_print(void)
{
  float secs = (time_us_32() - window_start_us) / 1e6f ;
  float rate = secs > 0 ? n_total / secs : 0.0f ;
  tof_live.rate_hz = rate ;
  double sd = n_valid > 1 ? sqrt(s_m2 / (n_valid - 1)) : 0.0 ;
  printf("== stats: %d valid / %d total (%.1f%%)  mean %.1f mm  std %.2f mm"
         "  min %d  max %d  rate %.1f Hz  budget %lu ms\n",
         n_valid, n_total, n_total ? 100.0 * n_valid / n_total : 0.0,
         s_mean, sd, d_min, d_max, rate,
         (unsigned long)budgets_ms[budget_idx]) ;
  for (int s = 1; s < 256; s++)
    if (status_counts[s])
      printf("   status %3d x%-4d (%s)\n", s, status_counts[s],
             vl53l4cd_status_str(s)) ;
}

const char *tof_status_str(uint8_t s)
{
  return vl53l4cd_status_str(s) ;
}

// Detect + initialise + start ranging. Blocks ~20 ms when the sensor is
// there; returns quickly (I2C NACK) when it isn't.
static bool bring_up(void)
{
  uint16_t id = 0 ;
  if (VL53L4CD_GetSensorId(&dev, &id) != 0 || id != VL53L4CD_EXPECTED_SENSOR_ID) {
    printf("ToF: no VL53L4CD at 0x%02x (id 0x%04x) -- check SDA=GPIO%d SCL=GPIO%d\n",
           dev.addr, id, TOF_I2C_SDA_PIN, TOF_I2C_SCL_PIN) ;
    return false ;
  }
  if (VL53L4CD_SensorInit(&dev) ||
      VL53L4CD_SetRangeTiming(&dev, budgets_ms[budget_idx], 0) ||   // continuous
      VL53L4CD_StartRanging(&dev)) {
    printf("ToF: sensor found but init failed\n") ;
    return false ;
  }
  int16_t offset = 0 ;
  VL53L4CD_GetOffset(&dev, &offset) ;
  printf("ToF: VL53L4CD ready, budget %lu ms, offset %d mm\n",
         (unsigned long)budgets_ms[budget_idx], offset) ;
  printf("ToF keys (USB serial): t = timing budget  v = verbose  r = reset stats  h = help\n") ;
  tof_live.budget_ms = budgets_ms[budget_idx] ;
  stats_reset() ;
  return true ;
}

bool tof_init(void)
{
  i2c_init(TOF_I2C_PORT, TOF_I2C_BAUD) ;
  gpio_set_function(TOF_I2C_SDA_PIN, GPIO_FUNC_I2C) ;
  gpio_set_function(TOF_I2C_SCL_PIN, GPIO_FUNC_I2C) ;
  gpio_pull_up(TOF_I2C_SDA_PIN) ;      // breakout has its own pull-ups too
  gpio_pull_up(TOF_I2C_SCL_PIN) ;
  sleep_ms(10) ;                       // sensor boot time after power-up

  tof_live.present = bring_up() ;
  last_retry_us = time_us_32() ;
  return tof_live.present ;
}

static void set_budget(int idx)
{
  budget_idx = idx ;
  VL53L4CD_StopRanging(&dev) ;
  VL53L4CD_SetRangeTiming(&dev, budgets_ms[budget_idx], 0) ;
  VL53L4CD_StartRanging(&dev) ;
  tof_live.budget_ms = budgets_ms[budget_idx] ;
  stats_reset() ;
  printf("ToF: timing budget -> %lu ms\n", (unsigned long)budgets_ms[budget_idx]) ;
}

static void handle_keys(void)
{
  int c = getchar_timeout_us(0) ;      // USB serial only (see main)
  if (c == PICO_ERROR_TIMEOUT) return ;
  switch (c) {
    case 't': if (tof_live.present) set_budget((budget_idx + 1) % N_BUDGETS) ; break ;
    case 'v': verbose = !verbose ; printf("ToF: verbose %s\n", verbose ? "on" : "off") ; break ;
    case 'r': stats_reset() ; printf("ToF: stats reset\n") ; break ;
    case 'h': printf("ToF keys: t = timing budget  v = verbose  r = reset stats  h = help\n") ; break ;
    default: break ;
  }
}

void tof_service(void)
{
  handle_keys() ;

  if (!tof_live.present) {
    if (time_us_32() - last_retry_us >= RETRY_PERIOD_US) {
      last_retry_us = time_us_32() ;
      tof_live.present = bring_up() ;
    }
    return ;
  }

  uint8_t ready = 0 ;
  if (VL53L4CD_CheckForDataReady(&dev, &ready) != 0) {
    printf("ToF: I2C error -- sensor unplugged? retrying every 2 s\n") ;
    tof_live.present = false ;
    last_retry_us = time_us_32() ;
    return ;
  }
  if (!ready) return ;

  VL53L4CD_Result_t r ;
  VL53L4CD_GetResult(&dev, &r) ;
  VL53L4CD_ClearInterrupt(&dev) ;      // arms the next measurement

  tof_live.distance_mm  = r.distance_mm ;
  tof_live.range_status = r.range_status ;
  tof_live.sigma_mm     = r.sigma_mm ;
  tof_live.signal_kcps  = r.signal_rate_kcps ;
  tof_live.ambient_kcps = r.ambient_rate_kcps ;
  tof_live.count        = tof_live.count + 1 ;

  // append to the plot history
  int h = tof_hist_head ;
  tof_hist_mm[h]   = r.distance_mm ;
  tof_hist_flag[h] = (r.range_status == 0) ? TOF_HIST_VALID : TOF_HIST_BAD ;
  tof_hist_head    = (h + 1 == TOF_HIST_LEN) ? 0 : h + 1 ;

  if (verbose) {
    printf("%5u mm  status %3u %-24s sigma %3u mm  signal %5u kcps  ambient %4u kcps\n",
           r.distance_mm, r.range_status, vl53l4cd_status_str(r.range_status),
           r.sigma_mm, r.signal_rate_kcps, r.ambient_rate_kcps) ;
  }

  stats_add(&r) ;
  if (n_valid >= STATS_WINDOW || n_total >= 4 * STATS_WINDOW) {
    stats_print() ;
    stats_reset() ;
  }
}
