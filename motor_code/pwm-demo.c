/**
 * V. Hunter Adams (vha3@cornell.edu)
 * DRV8825 STEP pulse demo with serial speed input
 * 
 * Serial input sets the STEP frequency in Hz; duty cycle stays near 50%.
 * 
 * HARDWARE CONNECTIONS
 *   - GPIO 4 ---> DRV8825 STEP
 *   - Pico GND ---> DRV8825 GND
 *   - DRV8825 RESET and SLEEP must be held high (e.g. 3.3 V).
 *   - DIR and MODE0/1/2 are set externally. Unconnected MODE pins select
 *     full steps; unconnected DIR selects one fixed direction.
 * 
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <errno.h>

#include "pico/stdlib.h"
#include "pico/multicore.h"

#include "hardware/pwm.h"
#include "hardware/clocks.h"

#include "pt_cornell_rp2040_v1_4.h"

// These are STEP rates, not duty-cycle counts or motor speed limits.
#define INITIAL_STEP_HZ 200u
#define MIN_STEP_HZ 10u
#define MAX_STEP_HZ 6000u
// For this 1.8-degree motor: RPM = STEP_Hz * 60 / (200 * microsteps).

// GPIO we're using for PWM
#define PWM_OUT 4

static uint slice_num;
static uint pwm_channel;

static float set_step_frequency(uint32_t step_hz) {
    // Freeze the output, then hold each level for at least 3 us while
    // reconfiguring. The DRV8825 requires at least 1.9 us high and low.
    pwm_set_enabled(slice_num, false);
    sleep_us(3);
    pwm_set_chan_level(slice_num, pwm_channel, 0);
    sleep_us(3);

    if (step_hz == 0) return 0.0f; // Stop pulses; the driver retains holding torque.

    const uint32_t clock_hz = clock_get_hz(clk_sys);
    // Use the smallest integer divider that fits the 16-bit PWM counter.
    const uint32_t divider =
        (clock_hz + step_hz * 65536u - 1u) / (step_hz * 65536u);
    const uint32_t period_counts =
        (clock_hz + divider * step_hz / 2u) / (divider * step_hz);

    pwm_config config = pwm_get_default_config();
    // f_STEP = clk_sys / (divider * (TOP + 1)), counting upwards only.
    pwm_config_set_clkdiv_int(&config, divider);
    pwm_config_set_wrap(&config, period_counts - 1u);
    pwm_init(slice_num, &config, false);
    pwm_set_chan_level(slice_num, pwm_channel, period_counts / 2u);
    pwm_set_enabled(slice_num, true);

    return (float)clock_hz / (divider * period_counts);
}

// User input thread
static PT_THREAD (protothread_serial(struct pt *pt))
{
    PT_BEGIN(pt) ;
    static long requested_hz;
    static char *end;
    static bool valid_input;
    static float actual_hz;
    while(1) {
        sprintf(pt_serial_out_buffer, "STEP frequency in Hz (%u-%u, 0 = stop): ",
                MIN_STEP_HZ, MAX_STEP_HZ);
        serial_write ;
        // spawn a thread to do the non-blocking serial read
        serial_read ;
        errno = 0;
        requested_hz = strtol(pt_serial_in_buffer, &end, 10);
        valid_input = errno != ERANGE && end != pt_serial_in_buffer;
        while (isspace((unsigned char)*end)) ++end;
        if (!valid_input || *end != '\0' || requested_hz < 0 ||
            (requested_hz != 0 &&
             (requested_hz < MIN_STEP_HZ || requested_hz > MAX_STEP_HZ))) {
            sprintf(pt_serial_out_buffer, "Invalid STEP frequency.\r\n");
            serial_write;
            continue;
        }
        actual_hz = set_step_frequency((uint32_t)requested_hz);
        sprintf(pt_serial_out_buffer, "STEP output: %.3f Hz\r\n", actual_hz);
        serial_write;
    }
    PT_END(pt) ;
}

int main() {

    // Initialize stdio
    stdio_init_all();

    ////////////////////////////////////////////////////////////////////////
    ///////////////////////// PWM CONFIGURATION ////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    // Tell GPIO PWM_OUT that it is allocated to the PWM
    gpio_set_function(PWM_OUT, GPIO_FUNC_PWM);

    // Find the slice and channel connected to the STEP pin.
    slice_num = pwm_gpio_to_slice_num(PWM_OUT);
    pwm_channel = pwm_gpio_to_channel(PWM_OUT);

    // Allow the DRV8825's 1.7 ms wake-up time before the first STEP pulse.
    sleep_ms(3);
    set_step_frequency(INITIAL_STEP_HZ);

    ////////////////////////////////////////////////////////////////////////
    ///////////////////////////// ROCK AND ROLL ////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    pt_add_thread(protothread_serial) ;
    pt_schedule_start ;

}
