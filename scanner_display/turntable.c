/**
 * Turntable stepper -- see turntable.h.
 * set_step_frequency() is from motor_code/pwm-demo.c (after V. Hunter Adams'
 * PWM demo). The step count is computed from elapsed time instead of counted
 * in an interrupt: the PWM period is exact and shares the timer's crystal,
 * so no step can be missed however busy the CPU is.
 */

#include "turntable.h"
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

static volatile float steps_per_table_rev = TT_STEPS_PER_TABLE_REV ;
static uint slice_num ;
static uint pwm_channel ;
static volatile float actual_hz ;

// current run segment: steps = seg_base + pulses since seg_t0_us
static volatile uint32_t seq ;          // odd while a writer is updating (seqlock)
static volatile uint64_t seg_t0_us ;
static volatile uint64_t seg_base ;
static volatile uint64_t seg_div ;      // 0 = stopped
static volatile uint64_t seg_period ;
static uint32_t clock_hz ;

static uint64_t steps_at(uint64_t now_us, uint64_t t0, uint64_t base, uint64_t div, uint64_t period)
{
  if (div == 0) return base ;
  // the first pulse starts at t0, so a run of length 0 has already produced one
  return base + ((now_us - t0) * clock_hz) / (div * period * 1000000ull) + 1 ;
}

static uint64_t read_steps(void)
{
  uint32_t s ;
  uint64_t t0, base, div, period ;
  do {
    s = seq ;
    t0 = seg_t0_us ; base = seg_base ; div = seg_div ; period = seg_period ;
    __dmb() ;
  } while ((s & 1u) || s != seq) ;
  return steps_at(time_us_64(), t0, base, div, period) ;
}

static float set_step_frequency(uint32_t step_hz)
{
  uint64_t steps_now = read_steps() ;

  // DRV8825 needs >= 1.9 us high and low, so hold each level 3 us while reconfiguring
  pwm_set_enabled(slice_num, false) ;
  sleep_us(3) ;
  pwm_set_chan_level(slice_num, pwm_channel, 0) ;
  sleep_us(3) ;

  uint64_t div = 0, period = 0, t0 = 0 ;
  float hz = 0.0f ;
  if (step_hz != 0) {
    // smallest integer divider that fits the 16-bit counter
    const uint32_t divider =
        (clock_hz + step_hz * 65536u - 1u) / (step_hz * 65536u) ;
    const uint32_t period_counts =
        (clock_hz + divider * step_hz / 2u) / (divider * step_hz) ;

    pwm_config config = pwm_get_default_config() ;
    pwm_config_set_clkdiv_int(&config, divider) ;
    pwm_config_set_wrap(&config, period_counts - 1u) ;
    pwm_init(slice_num, &config, false) ;
    pwm_set_chan_level(slice_num, pwm_channel, period_counts / 2u) ;
    pwm_set_enabled(slice_num, true) ;
    t0 = time_us_64() ;
    div = divider ;
    period = period_counts ;
    hz = (float)clock_hz / (divider * period_counts) ;
  }

  seq = seq + 1 ;
  __dmb() ;
  seg_base = steps_now ;
  seg_t0_us = t0 ;
  seg_div = div ;
  seg_period = period ;
  __dmb() ;
  seq = seq + 1 ;
  return hz ;
}

void turntable_init(void)
{
  clock_hz = clock_get_hz(clk_sys) ;
  gpio_set_function(TT_STEP_PIN, GPIO_FUNC_PWM) ;
  slice_num   = pwm_gpio_to_slice_num(TT_STEP_PIN) ;
  pwm_channel = pwm_gpio_to_channel(TT_STEP_PIN) ;

  sleep_ms(3) ;   // DRV8825 wake-up (1.7 ms) before the first pulse
  actual_hz = set_step_frequency(0) ;
}

float turntable_set_rate(uint32_t step_hz)
{
  if (step_hz != 0 && step_hz < TT_MIN_STEP_HZ) step_hz = TT_MIN_STEP_HZ ;
  if (step_hz > TT_MAX_STEP_HZ) step_hz = TT_MAX_STEP_HZ ;
  actual_hz = set_step_frequency(step_hz) ;
  return actual_hz ;
}

float turntable_rate_hz(void)
{
  return actual_hz ;
}

float turntable_rpm(void)
{
  return actual_hz * 60.0f / steps_per_table_rev ;
}

void turntable_set_steps_per_rev(float s)
{
  steps_per_table_rev = s ;
}

float turntable_steps_per_rev(void)
{
  return steps_per_table_rev ;
}

uint32_t turntable_steps(void)
{
  return (uint32_t)read_steps() ;
}

float turntable_angle_deg(void)
{
  uint64_t s = read_steps() ;
  uint64_t per_rev = (uint64_t)steps_per_table_rev ;
  float frac_steps = steps_per_table_rev - (float)per_rev ;
  if (frac_steps == 0.0f && per_rev > 0)
    s %= per_rev ;   // exact for whole-step calibrations, no float precision loss
  return fmodf((float)s * (360.0f / steps_per_table_rev), 360.0f) ;
}
