/**
 * @file lis3dsh.h
 * @brief LIS3DSH accelerometer driver (I2C).
 *        - Awake: software motion detection at 50 Hz
 *        - Deep sleep: on-chip state machine raises INT1 to wake the ESP32
 */

#pragma once

#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Callback runs in the driver task: keep it short (post to a queue). */
typedef void (*lis3dsh_motion_cb_t)(void);

/** Call BEFORE lis3dsh_init after deep sleep to reuse the stored gravity baseline. */
void      lis3dsh_preset_baseline(int16_t x, int16_t y, int16_t z);

/**
 * @param addr  7-bit address: 0x1E (SEL/SDO = VDD) or 0x1D (= GND).
 *              The driver falls back to the other address if not found.
 */
esp_err_t lis3dsh_init(int sda_pin, int scl_pin, int i2c_num, int freq_hz, uint8_t addr);
/** Deviation threshold from the static baseline, in mg */
void      lis3dsh_set_motion_threshold_mg(uint16_t mg);
/** Consecutive samples above threshold before reporting (1 sample = 20 ms at 50 Hz) */
void      lis3dsh_set_motion_samples(uint8_t n);
void      lis3dsh_set_motion_callback(lis3dsh_motion_cb_t cb);
/** Acceleration in mg (+-2 g range) */
esp_err_t lis3dsh_read_accel(int16_t *x, int16_t *y, int16_t *z);
bool      lis3dsh_is_ready(void);

/**
 * @brief Prepare for deep sleep: stop the task, measure gravity, load the wake-up state machine.
 * @param delta_mg  Minimum deviation that triggers a wake-up
 * @param baseline  [out] gravity vector at sleep (mg), stored in RTC memory and restored on wake
 */
esp_err_t lis3dsh_prepare_sleep(uint16_t delta_mg, int16_t baseline[3]);
/** Cancel sleep: restore awake configuration and resume the task. */
esp_err_t lis3dsh_resume(void);

#ifdef __cplusplus
}
#endif
