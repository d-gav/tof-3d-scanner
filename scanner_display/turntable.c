/**
 * Turntable stepper -- see turntable.h.
 * set_step_frequency() is from motor_code/pwm-demo.c (after V. Hunter Adams'
 * PWM demo); step counting and the angle are new.
 */

#include "turntable.h"
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/pwm.h"
#include "hardware/clocks.h"
#include "hardware/irq.h"
#include "hardware/sync.h"

#define STEPS_PER_TABLE_REV \
  ((float)TT_MOTOR_STEPS_PER_REV * TT_MICROSTEPS * TT_GEAR_RATIO)

static uint slice_num ;
static uint pwm_channel ;
static volatile uint32_t steps ;
static volatile float actual_hz ;

static void pwm_wrap_isr(void)
{
  pwm_clear_irq(slice_num) ;
  steps = steps + 1 ;
}

static float set_step_frequency(uint32_t step_hz)
{
  // DRV8825 needs >= 1.9 us high and low, so hold each level 3 us while reconfiguring
  pwm_set_enabled(slice_num, false) ;
  // stopped mid-period: that pulse already started but its wrap never came
  if (actual_hz > 0.0f && pwm_get_counter(slice_num) > 0) steps = steps + 1 ;
  sleep_us(3) ;
  pwm_set_chan_level(slice_num, pwm_channel, 0) ;
  sleep_us(3) ;

  if (step_hz == 0) return 0.0f ;   // driver keeps holding torque

  const uint32_t clock_hz = clock_get_hz(clk_sys) ;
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

  return (float)clock_hz / (divider * period_counts) ;
}

void turntable_init(void)
{
  gpio_set_function(TT_STEP_PIN, GPIO_FUNC_PWM) ;
  slice_num   = pwm_gpio_to_slice_num(TT_STEP_PIN) ;
  pwm_channel = pwm_gpio_to_channel(TT_STEP_PIN) ;

  pwm_clear_irq(slice_num) ;
  pwm_set_irq_enabled(slice_num, true) ;
  irq_set_exclusive_handler(PWM_DEFAULT_IRQ_NUM(), pwm_wrap_isr) ;
  irq_set_enabled(PWM_DEFAULT_IRQ_NUM(), true) ;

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
  return actual_hz * 60.0f / STEPS_PER_TABLE_REV ;
}

uint32_t turntable_steps(void)
{
  return steps ;
}

float turntable_angle_deg(void)
{
  uint32_t s = steps ;
  return fmodf((float)s * (360.0f / STEPS_PER_TABLE_REV), 360.0f) ;
}
