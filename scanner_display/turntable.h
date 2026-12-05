/**
 * Turntable stepper (DRV8825), driven by a hardware-PWM STEP signal.
 *
 * Based on motor_code/pwm-demo.c: the PWM frequency is the step rate, ~50%
 * duty. Each PWM period is exactly one STEP pulse, so a PWM wrap interrupt
 * counts steps and gives the turntable angle.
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
#define TT_MOTOR_STEPS_PER_REV 200     // 1.8 deg motor
#define TT_MICROSTEPS          1       // match the DRV8825 MODE pins
#define TT_GEAR_RATIO          1.0f    // motor turns per turntable turn
#define TT_MIN_STEP_HZ         10u
#define TT_MAX_STEP_HZ         6000u

void     turntable_init(void) ;
float    turntable_set_rate(uint32_t step_hz) ;   // 0 stops; returns actual Hz
float    turntable_rate_hz(void) ;
float    turntable_rpm(void) ;
uint32_t turntable_steps(void) ;
float    turntable_angle_deg(void) ;              // 0..360, from the step count

#endif // TURNTABLE_H_
