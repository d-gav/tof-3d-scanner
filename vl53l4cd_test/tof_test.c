/**
 * VL53L4CD bring-up / characterization test (RP2350, Pico SDK)
 *
 * Talks to an Adafruit VL53L4CD breakout over I2C and streams readings over
 * USB serial (and UART0). Every STATS_WINDOW valid readings it prints mean,
 * std dev, min/max and the valid-reading rate -- point it at a flat target at
 * a known distance to measure the real noise, offset and dropout numbers for
 * the scanner_display simulation's sensor model.
 *
 * WIRING (Adafruit VL53L4CD breakout, 3.3 V logic, on-board pull-ups)
 *  - Pico 3V3(OUT) ---> VIN
 *  - Pico GND      ---> GND
 *  - GPIO 4        ---> SDA   (I2C0)
 *  - GPIO 5        ---> SCL   (I2C0)
 *  - XSHUT, GPIO1  ---> leave unconnected for now (XSHUT is pulled up on
 *                       the breakout, so the sensor is always on)
 *  These pins don't collide with scanner_display (VGA 16-21, encoders
 *  10-15, UART 0-1).
 *
 * SERIAL COMMANDS (single keys, USB serial or UART0 at 115200)
 *  - t   cycle timing budget: 10 / 20 / 33 / 50 / 100 / 200 ms
 *  - v   toggle printing every reading (stats are always printed)
 *  - r   reset statistics
 *  - h   help
 */

#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"
#include "vl53l4cd.h"

#define I2C_PORT      i2c0
#define I2C_SDA_PIN   4
#define I2C_SCL_PIN   5
#define I2C_BAUD      400000

#define STATS_WINDOW  50      // valid readings per statistics line

static VL53L4CD_Dev_t tof = { .i2c = I2C_PORT, .addr = VL53L4CD_DEFAULT_I2C_ADDR_7BIT } ;

static const uint32_t budgets_ms[] = { 10, 20, 33, 50, 100, 200 } ;
#define N_BUDGETS (sizeof(budgets_ms) / sizeof(budgets_ms[0]))
static int budget_idx = 3 ;           // start at 50 ms (ST default)
static bool verbose = true ;

// running statistics (Welford) over the current window
static int    n_valid, n_total ;
static double mean, m2 ;
static int    d_min, d_max ;
static int    status_counts[256] ;
static uint32_t window_start_us ;

static void stats_reset(void)
{
  n_valid = n_total = 0 ;
  mean = m2 = 0.0 ;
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
  double delta = x - mean ;
  mean += delta / n_valid ;
  m2 += delta * (x - mean) ;
  if (r->distance_mm < d_min) d_min = r->distance_mm ;
  if (r->distance_mm > d_max) d_max = r->distance_mm ;
}

static void stats_print(void)
{
  float secs = (time_us_32() - window_start_us) / 1e6f ;
  double sd = n_valid > 1 ? sqrt(m2 / (n_valid - 1)) : 0.0 ;
  printf("== stats: %d valid / %d total (%.1f%%)  mean %.1f mm  std %.2f mm"
         "  min %d  max %d  rate %.1f Hz  budget %lu ms\n",
         n_valid, n_total, n_total ? 100.0 * n_valid / n_total : 0.0,
         mean, sd, d_min, d_max, secs > 0 ? n_total / secs : 0.0f,
         (unsigned long)budgets_ms[budget_idx]) ;
  // non-valid statuses seen in this window
  for (int s = 1; s < 256; s++)
    if (status_counts[s])
      printf("   status %3d x%-4d (%s)\n", s, status_counts[s], vl53l4cd_status_str(s)) ;
}

static void i2c_scan(void)
{
  printf("I2C scan (SDA=GPIO%d SCL=GPIO%d):", I2C_SDA_PIN, I2C_SCL_PIN) ;
  int found = 0 ;
  for (int addr = 0x08; addr < 0x78; addr++) {
    uint8_t dummy ;
    if (i2c_read_timeout_us(I2C_PORT, addr, &dummy, 1, false, 2000) >= 0) {
      printf(" 0x%02x", addr) ;
      found++ ;
    }
  }
  printf(found ? "\n" : " nothing found -- check wiring and power\n") ;
}

static void print_help(void)
{
  printf("keys: t = timing budget  v = verbose on/off  r = reset stats  h = help\n") ;
}

static bool sensor_bring_up(void)
{
  uint16_t id = 0 ;
  if (VL53L4CD_GetSensorId(&tof, &id) != 0) {
    printf("no response from VL53L4CD at 0x%02x\n", tof.addr) ;
    return false ;
  }
  printf("sensor id 0x%04x (expect 0x%04x)\n", id, VL53L4CD_EXPECTED_SENSOR_ID) ;
  if (id != VL53L4CD_EXPECTED_SENSOR_ID) return false ;

  VL53L4CD_ERROR st = VL53L4CD_SensorInit(&tof) ;
  if (st) { printf("SensorInit failed (%u)\n", st) ; return false ; }

  st = VL53L4CD_SetRangeTiming(&tof, budgets_ms[budget_idx], 0) ;   // continuous
  if (st) { printf("SetRangeTiming failed (%u)\n", st) ; return false ; }

  int16_t offset = 0 ;
  VL53L4CD_GetOffset(&tof, &offset) ;
  printf("init ok, timing budget %lu ms, offset %d mm\n",
         (unsigned long)budgets_ms[budget_idx], offset) ;

  st = VL53L4CD_StartRanging(&tof) ;
  if (st) { printf("StartRanging failed (%u)\n", st) ; return false ; }
  return true ;
}

static void set_budget(int idx)
{
  budget_idx = idx ;
  VL53L4CD_StopRanging(&tof) ;
  VL53L4CD_SetRangeTiming(&tof, budgets_ms[budget_idx], 0) ;
  VL53L4CD_StartRanging(&tof) ;
  stats_reset() ;
  printf("timing budget -> %lu ms\n", (unsigned long)budgets_ms[budget_idx]) ;
}

static void handle_keys(void)
{
  int c = getchar_timeout_us(0) ;
  if (c == PICO_ERROR_TIMEOUT) return ;
  switch (c) {
    case 't': set_budget((budget_idx + 1) % N_BUDGETS) ; break ;
    case 'v': verbose = !verbose ; printf("verbose %s\n", verbose ? "on" : "off") ; break ;
    case 'r': stats_reset() ; printf("stats reset\n") ; break ;
    case 'h': print_help() ; break ;
    default: break ;
  }
}

int main(void)
{
  stdio_init_all() ;

  // give a USB serial terminal a moment to attach so the banner isn't lost
  for (int i = 0; i < 30 && !stdio_usb_connected(); i++) sleep_ms(100) ;
  printf("\n=== VL53L4CD test (RP2350) ===\n") ;

  i2c_init(I2C_PORT, I2C_BAUD) ;
  gpio_set_function(I2C_SDA_PIN, GPIO_FUNC_I2C) ;
  gpio_set_function(I2C_SCL_PIN, GPIO_FUNC_I2C) ;
  gpio_pull_up(I2C_SDA_PIN) ;   // breakout has its own pull-ups too
  gpio_pull_up(I2C_SCL_PIN) ;

  // the sensor needs ~1.2 ms after power-up before it answers
  sleep_ms(10) ;

  while (true) {
    i2c_scan() ;
    if (sensor_bring_up()) break ;
    printf("retrying in 2 s...\n") ;
    sleep_ms(2000) ;
  }

  print_help() ;
  stats_reset() ;

  VL53L4CD_Result_t r ;
  while (true) {
    handle_keys() ;

    uint8_t ready = 0 ;
    if (VL53L4CD_CheckForDataReady(&tof, &ready) != 0) {
      printf("I2C error while polling -- sensor unplugged?\n") ;
      sleep_ms(500) ;
      continue ;
    }
    if (!ready) { sleep_ms(1) ; continue ; }

    VL53L4CD_GetResult(&tof, &r) ;
    VL53L4CD_ClearInterrupt(&tof) ;   // arms the next measurement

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
}
