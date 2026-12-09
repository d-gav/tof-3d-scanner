/**
 * Carriage (z) stepper, DRV8825 with STEP + DIR.
 *
 * Moves are an exact number of steps: a repeating timer toggles STEP and
 * counts each pulse, so the position is known and the carriage can return to
 * the bottom. There is no limit switch: z = 0 is wherever the carriage was at
 * power-up, or wherever carriage_set_zero() was last called.
 *
 * WIRING
 *  - GPIO 6 ---> DRV8825 STEP
 *  - GPIO 7 ---> DRV8825 DIR
 *  - Pico GND ---> DRV8825 GND
 *  - DRV8825 RESET and SLEEP held high (3.3 V); MODE pins set externally
 */

#ifndef CARRIAGE_H_
#define CARRIAGE_H_

#include <stdbool.h>
#include <stdint.h>

#define CAR_STEP_PIN       6
#define CAR_DIR_PIN        7
#define CAR_DIR_UP         0          // DIR level that moves the carriage up (checked on hardware)
#define CAR_STEPS_PER_MM   200.0f     // checked: u 5 moves exactly 5 mm
#define CAR_SPEED_MM_S     4.0f       // default speed (800 steps/s); "v <mm/s>" at run time
#define CAR_MIN_STEP_HZ    10.0f
#define CAR_MAX_STEP_HZ    5000.0f

void    carriage_init(void) ;
bool    carriage_move_to_mm(float z_mm) ;   // false if already moving
bool    carriage_jog_mm(float dz_mm) ;      // relative, no limits
void    carriage_stop(void) ;
bool    carriage_busy(void) ;
float   carriage_z_mm(void) ;
void    carriage_set_zero(void) ;
void    carriage_set_steps_per_mm(float s) ;
float   carriage_steps_per_mm(void) ;
void    carriage_set_speed_mm_s(float v) ;   // takes effect on the next move
float   carriage_speed_mm_s(void) ;

#endif // CARRIAGE_H_
