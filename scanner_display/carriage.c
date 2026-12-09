/**
 * Carriage (z) stepper -- see carriage.h.
 */

#include "carriage.h"
#include <math.h>
#include "pico/stdlib.h"
#include "hardware/sync.h"

static repeating_timer_t timer ;
static volatile int32_t pos_steps ;     // + = up
static volatile int32_t remaining ;
static volatile int     dir ;           // +1 up, -1 down
static volatile bool    step_high ;
static volatile bool    busy ;
static volatile float   steps_per_mm = CAR_STEPS_PER_MM ;
static volatile float   speed_mm_s = CAR_SPEED_MM_S ;

// one call per half period: rising edge, then falling edge counts the step
static bool step_cb(repeating_timer_t *t)
{
  if (!step_high) {
    if (remaining <= 0) { busy = false ; return false ; }
    gpio_put(CAR_STEP_PIN, 1) ;
    step_high = true ;
    return true ;
  }
  gpio_put(CAR_STEP_PIN, 0) ;
  step_high = false ;
  pos_steps = pos_steps + dir ;
  remaining = remaining - 1 ;
  if (remaining <= 0) { busy = false ; return false ; }
  return true ;
}

static bool move_steps(int32_t n)
{
  if (busy) return false ;
  if (n == 0) return true ;
  dir = n > 0 ? 1 : -1 ;
  gpio_put(CAR_DIR_PIN, n > 0 ? CAR_DIR_UP : !CAR_DIR_UP) ;
  sleep_us(2) ;                         // DRV8825 DIR setup time
  float hz = speed_mm_s * steps_per_mm ;
  if (hz < CAR_MIN_STEP_HZ) hz = CAR_MIN_STEP_HZ ;
  if (hz > CAR_MAX_STEP_HZ) hz = CAR_MAX_STEP_HZ ;
  remaining = n > 0 ? n : -n ;
  step_high = false ;
  busy = true ;
  add_repeating_timer_us(-(int64_t)(500000.0f / hz), step_cb, NULL, &timer) ;
  return true ;
}

void carriage_init(void)
{
  gpio_init(CAR_STEP_PIN) ;
  gpio_set_dir(CAR_STEP_PIN, GPIO_OUT) ;
  gpio_put(CAR_STEP_PIN, 0) ;
  gpio_init(CAR_DIR_PIN) ;
  gpio_set_dir(CAR_DIR_PIN, GPIO_OUT) ;
  gpio_put(CAR_DIR_PIN, CAR_DIR_UP) ;
  pos_steps = 0 ;
  busy = false ;
}

bool carriage_move_to_mm(float z_mm)
{
  int32_t target = (int32_t)lroundf(z_mm * steps_per_mm) ;
  return move_steps(target - pos_steps) ;
}

bool carriage_jog_mm(float dz_mm)
{
  return move_steps((int32_t)lroundf(dz_mm * steps_per_mm)) ;
}

void carriage_stop(void)
{
  uint32_t irq = save_and_disable_interrupts() ;
  if (busy) {
    cancel_repeating_timer(&timer) ;
    if (step_high) {                    // that pulse already reached the driver
      gpio_put(CAR_STEP_PIN, 0) ;
      step_high = false ;
      pos_steps = pos_steps + dir ;
    }
    remaining = 0 ;
    busy = false ;
  }
  restore_interrupts(irq) ;
}

bool carriage_busy(void)
{
  return busy ;
}

float carriage_z_mm(void)
{
  return pos_steps / steps_per_mm ;
}

void carriage_set_zero(void)
{
  if (!busy) pos_steps = 0 ;
}

void carriage_set_steps_per_mm(float s)
{
  steps_per_mm = s ;
}

float carriage_steps_per_mm(void)
{
  return steps_per_mm ;
}

void carriage_set_speed_mm_s(float v)
{
  speed_mm_s = v ;
}

float carriage_speed_mm_s(void)
{
  return speed_mm_s ;
}
