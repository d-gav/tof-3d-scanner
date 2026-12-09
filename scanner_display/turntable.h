/**
 * Turntable stepper (DRV8825), driven by a hardware-PWM STEP signal.
 *
 * Based on motor_code/pwm-demo.c: the PWM frequency is the step rate, ~50%
 * duty. Each PWM period is exactly one STEP pulse, so the step count (and the
 * turntable angle) is computed from the exact PWM period and elapsed time.
 *
 * WIRING
 *  - GPIO 2 ---> DRV8825 STEP
 *  - Pico GND ---> DRV8825 GND
 *  - DRV8825 RESET and SLEEP held high (3.3 V)
 *  - DIR and MODE0/1/2 set externally (unconnected MODE = full steps)
 */

#ifndef TURNTABLE_H_
#define TURNTABLE_H_

#include <stdint.h>

#define TT_STEP_PIN            2
#define TT_STEPS_PER_TABLE_REV 1600.0f // default, trimmed by eye; change at run time with "c <steps>"
#define TT_MIN_STEP_HZ         10u
#define TT_MAX_STEP_HZ         6000u

void     turntable_init(void) ;
float    turntable_set_rate(uint32_t step_hz) ;   // 0 stops; returns actual Hz
float    turntable_rate_hz(void) ;
float    turntable_rpm(void) ;
uint32_t turntable_steps(void) ;
float    turntable_angle_deg(void) ;              // 0..360, from the step count
void     turntable_set_steps_per_rev(float steps) ;
float    turntable_steps_per_rev(void) ;

#endif // TURNTABLE_H_
