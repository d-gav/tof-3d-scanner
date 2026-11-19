/**
 * VL53L4CD ultra-lite driver for the Raspberry Pi Pico SDK.
 *
 * Port of STMicroelectronics' VL53L4CD ULD API (as distributed in the
 * stm32duino/VL53L4CD library, V1.0.0) from an Arduino C++ class to plain C
 * using the Pico SDK's hardware_i2c. Register map, default configuration and
 * the API logic are ST's; only the I2C/timing platform layer is new.
 *
 ******************************************************************************
 * COPYRIGHT(c) 2021 STMicroelectronics
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted provided that the following conditions are met:
 *   1. Redistributions of source code must retain the above copyright notice,
 *      this list of conditions and the following disclaimer.
 *   2. Redistributions in binary form must reproduce the above copyright notice,
 *      this list of conditions and the following disclaimer in the documentation
 *      and/or other materials provided with the distribution.
 *   3. Neither the name of STMicroelectronics nor the names of its contributors
 *      may be used to endorse or promote products derived from this software
 *      without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
 * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 ******************************************************************************
 */

#ifndef VL53L4CD_H_
#define VL53L4CD_H_

#include <stdint.h>
#include "hardware/i2c.h"

// ---- Device handle (replaces ST's `dev` + Arduino TwoWire pointer) ----
typedef struct {
  i2c_inst_t *i2c ;     // i2c0 or i2c1
  uint8_t     addr ;    // 7-bit I2C address (default 0x29 == ST's 0x52 >> 1)
} VL53L4CD_Dev_t ;

#define VL53L4CD_DEFAULT_I2C_ADDR_7BIT  0x29
#define VL53L4CD_EXPECTED_SENSOR_ID     0xEBAA

// ---- Driver version / errors (ST) ----
#define VL53L4CD_IMPLEMENTATION_VER_MAJOR       1
#define VL53L4CD_IMPLEMENTATION_VER_MINOR       0
#define VL53L4CD_IMPLEMENTATION_VER_BUILD       0
#define VL53L4CD_IMPLEMENTATION_VER_REVISION    0

typedef uint8_t VL53L4CD_ERROR ;

#define VL53L4CD_ERROR_NONE               ((uint8_t)0U)
#define VL53L4CD_ERROR_INVALID_ARGUMENT   ((uint8_t)254U)
#define VL53L4CD_ERROR_TIMEOUT            ((uint8_t)255U)

// ---- Register map (ST) ----
#define VL53L4CD_I2C_SLAVE_DEVICE_ADDRESS               ((uint16_t)0x0001)
#define VL53L4CD_VHV_CONFIG_TIMEOUT_MACROP_LOOP_BOUND   ((uint16_t)0x0008)
#define VL53L4CD_XTALK_PLANE_OFFSET_KCPS                ((uint16_t)0x0016)
#define VL53L4CD_XTALK_X_PLANE_GRADIENT_KCPS            ((uint16_t)0x0018)
#define VL53L4CD_XTALK_Y_PLANE_GRADIENT_KCPS            ((uint16_t)0x001A)
#define VL53L4CD_RANGE_OFFSET_MM                        ((uint16_t)0x001E)
#define VL53L4CD_INNER_OFFSET_MM                        ((uint16_t)0x0020)
#define VL53L4CD_OUTER_OFFSET_MM                        ((uint16_t)0x0022)
#define VL53L4CD_I2C_FAST_MODE_PLUS                     ((uint16_t)0x002D)
#define VL53L4CD_GPIO_HV_MUX_CTRL                       ((uint16_t)0x0030)
#define VL53L4CD_GPIO_TIO_HV_STATUS                     ((uint16_t)0x0031)
#define VL53L4CD_SYSTEM_INTERRUPT                       ((uint16_t)0x0046)
#define VL53L4CD_RANGE_CONFIG_A                         ((uint16_t)0x005E)
#define VL53L4CD_RANGE_CONFIG_B                         ((uint16_t)0x0061)
#define VL53L4CD_RANGE_CONFIG_SIGMA_THRESH              ((uint16_t)0x0064)
#define VL53L4CD_MIN_COUNT_RATE_RTN_LIMIT_MCPS          ((uint16_t)0x0066)
#define VL53L4CD_INTERMEASUREMENT_MS                    ((uint16_t)0x006C)
#define VL53L4CD_THRESH_HIGH                            ((uint16_t)0x0072)
#define VL53L4CD_THRESH_LOW                             ((uint16_t)0x0074)
#define VL53L4CD_SYSTEM_INTERRUPT_CLEAR                 ((uint16_t)0x0086)
#define VL53L4CD_SYSTEM_START                           ((uint16_t)0x0087)
#define VL53L4CD_RESULT_RANGE_STATUS                    ((uint16_t)0x0089)
#define VL53L4CD_RESULT_SPAD_NB                         ((uint16_t)0x008C)
#define VL53L4CD_RESULT_SIGNAL_RATE                     ((uint16_t)0x008E)
#define VL53L4CD_RESULT_AMBIENT_RATE                    ((uint16_t)0x0090)
#define VL53L4CD_RESULT_SIGMA                           ((uint16_t)0x0092)
#define VL53L4CD_RESULT_DISTANCE                        ((uint16_t)0x0096)
#define VL53L4CD_RESULT_OSC_CALIBRATE_VAL               ((uint16_t)0x00DE)
#define VL53L4CD_FIRMWARE_SYSTEM_STATUS                 ((uint16_t)0x00E5)
#define VL53L4CD_IDENTIFICATION_MODEL_ID                ((uint16_t)0x010F)

typedef struct {
  uint8_t  major ;
  uint8_t  minor ;
  uint8_t  build ;
  uint32_t revision ;
} VL53L4CD_Version_t ;

// One ranging result
typedef struct {
  uint8_t  range_status ;          // 0 = valid; see vl53l4cd_status_str()
  uint16_t distance_mm ;           // measured distance
  uint16_t ambient_rate_kcps ;     // ambient (background light) rate
  uint16_t ambient_per_spad_kcps ;
  uint16_t signal_rate_kcps ;      // return signal strength
  uint16_t signal_per_spad_kcps ;
  uint16_t number_of_spad ;        // SPADs enabled
  uint16_t sigma_mm ;              // sensor's own std-dev estimate
} VL53L4CD_Result_t ;

// ---- API (same names/semantics as ST's ULD, plus a device handle) ----
VL53L4CD_ERROR VL53L4CD_GetSWVersion(VL53L4CD_Version_t *p_Version) ;
VL53L4CD_ERROR VL53L4CD_SetI2CAddress(VL53L4CD_Dev_t *dev, uint8_t new_address_7bit) ;
VL53L4CD_ERROR VL53L4CD_GetSensorId(VL53L4CD_Dev_t *dev, uint16_t *p_id) ;
VL53L4CD_ERROR VL53L4CD_SensorInit(VL53L4CD_Dev_t *dev) ;
VL53L4CD_ERROR VL53L4CD_ClearInterrupt(VL53L4CD_Dev_t *dev) ;
VL53L4CD_ERROR VL53L4CD_StartRanging(VL53L4CD_Dev_t *dev) ;
VL53L4CD_ERROR VL53L4CD_StopRanging(VL53L4CD_Dev_t *dev) ;
VL53L4CD_ERROR VL53L4CD_CheckForDataReady(VL53L4CD_Dev_t *dev, uint8_t *p_is_data_ready) ;
// timing_budget_ms: 10..200. inter_measurement_ms: 0 = continuous, otherwise
// > timing budget (autonomous low-power mode).
VL53L4CD_ERROR VL53L4CD_SetRangeTiming(VL53L4CD_Dev_t *dev, uint32_t timing_budget_ms,
                                       uint32_t inter_measurement_ms) ;
VL53L4CD_ERROR VL53L4CD_GetRangeTiming(VL53L4CD_Dev_t *dev, uint32_t *p_timing_budget_ms,
                                       uint32_t *p_inter_measurement_ms) ;
VL53L4CD_ERROR VL53L4CD_GetResult(VL53L4CD_Dev_t *dev, VL53L4CD_Result_t *p_result) ;
VL53L4CD_ERROR VL53L4CD_SetOffset(VL53L4CD_Dev_t *dev, int16_t OffsetValueInMm) ;
VL53L4CD_ERROR VL53L4CD_GetOffset(VL53L4CD_Dev_t *dev, int16_t *p_offset) ;
VL53L4CD_ERROR VL53L4CD_SetXtalk(VL53L4CD_Dev_t *dev, uint16_t XtalkValueKcps) ;
VL53L4CD_ERROR VL53L4CD_GetXtalk(VL53L4CD_Dev_t *dev, uint16_t *p_xtalk_kcps) ;
VL53L4CD_ERROR VL53L4CD_SetDetectionThresholds(VL53L4CD_Dev_t *dev, uint16_t distance_low_mm,
                                               uint16_t distance_high_mm, uint8_t window) ;
VL53L4CD_ERROR VL53L4CD_GetDetectionThresholds(VL53L4CD_Dev_t *dev, uint16_t *p_distance_low_mm,
                                               uint16_t *p_distance_high_mm, uint8_t *p_window) ;
VL53L4CD_ERROR VL53L4CD_SetSignalThreshold(VL53L4CD_Dev_t *dev, uint16_t signal_kcps) ;
VL53L4CD_ERROR VL53L4CD_GetSignalThreshold(VL53L4CD_Dev_t *dev, uint16_t *p_signal_kcps) ;
VL53L4CD_ERROR VL53L4CD_SetSigmaThreshold(VL53L4CD_Dev_t *dev, uint16_t sigma_mm) ;
VL53L4CD_ERROR VL53L4CD_GetSigmaThreshold(VL53L4CD_Dev_t *dev, uint16_t *p_sigma_mm) ;
VL53L4CD_ERROR VL53L4CD_StartTemperatureUpdate(VL53L4CD_Dev_t *dev) ;

// Short human-readable meaning of a range_status value
const char *vl53l4cd_status_str(uint8_t range_status) ;

#endif // VL53L4CD_H_
