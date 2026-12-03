/**
 * @file ignition.h
 * @brief Debounced ignition key sense via PC817 opto-coupler.
 */

#pragma once

#include "esp_err.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Callback runs in the esp_timer task: keep it short (post to a queue). */
typedef void (*ignition_change_cb_t)(bool ignition_on);

/**
 * @param gpio_pin     GPIO connected to the PC817 collector (GPIO34..39 need an external pull-up)
 * @param active_level GPIO level when the ignition is ON (PC817 pulls low -> 0)
 */
esp_err_t ignition_init(int gpio_pin, int active_level);
bool      ignition_is_on(void);
void      ignition_set_callback(ignition_change_cb_t cb);

#ifdef __cplusplus
}
#endif
