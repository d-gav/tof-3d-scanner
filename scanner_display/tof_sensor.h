/**
 * ToF sensor service for the scanner (VL53L4CD on I2C0, GPIO 4 = SDA, 5 = SCL)
 *
 * - tof_init()     : set up I2C and bring the sensor up (call once from main,
 *                    before the cores start their schedulers -- sensor init
 *                    blocks for ~20 ms)
 * - tof_service()  : call every few ms from a protothread. Never waits for a
 *                    measurement: it polls "data ready", reads a result when
 *                    there is one, streams it over USB serial, and retries
 *                    detection every 2 s if the sensor is missing.
 * - tof_live       : latest reading, for the VGA HUD (written by the core
 *                    that runs tof_service, read by the renderer)
 *
 * USB serial keys (handled inside tof_service):
 *   t  cycle timing budget 10 / 20 / 33 / 50 / 100 / 200 ms
 *   v  per-reading output on/off (statistics always print)
 *   r  reset statistics
 *   h  help
 */

#ifndef TOF_SENSOR_H_
#define TOF_SENSOR_H_

#include <stdint.h>
#include <stdbool.h>

#define TOF_I2C_SDA_PIN  4
#define TOF_I2C_SCL_PIN  5

typedef struct {
  bool     present ;
  uint32_t count ;
  uint16_t distance_mm ;
  uint8_t  range_status ;   // 0 = valid
  uint16_t sigma_mm ;       // sensor's own std-dev estimate
  uint16_t signal_kcps ;
  uint16_t ambient_kcps ;
  float    rate_hz ;
  uint32_t budget_ms ;
} tof_live_t ;

extern volatile tof_live_t tof_live ;

// ring buffer for the plot; tof_hist_head is the oldest slot (next to be written)
#define TOF_HIST_LEN  240
#define TOF_HIST_EMPTY  0
#define TOF_HIST_VALID  1
#define TOF_HIST_BAD    2
extern volatile uint16_t tof_hist_mm[TOF_HIST_LEN] ;
extern volatile uint8_t  tof_hist_flag[TOF_HIST_LEN] ;
extern volatile int      tof_hist_head ;

bool tof_init(void) ;
void tof_service(void) ;
const char *tof_status_str(uint8_t range_status) ;

#endif // TOF_SENSOR_H_
