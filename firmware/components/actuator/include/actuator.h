/**
 * @file actuator.h
 * @brief Ignition-cut relay and 12 V siren relay control.
 */

#pragma once

#include "esp_err.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @param relay_pin       GPIO driving the ignition/starter cut relay
 * @param siren_relay_pin GPIO driving the siren relay
 * @param active_level    GPIO level that energizes a relay (0 for active-low modules)
 */
esp_err_t actuator_init(int relay_pin, int siren_relay_pin, int active_level);
esp_err_t actuator_relay_set(bool on);   /* true = ignition cut */
esp_err_t actuator_siren_on(void);
esp_err_t actuator_siren_off(void);
bool      actuator_siren_is_on(void);

/* Status LED: GPIO -> 330R -> LED -> GND (high = on) */
typedef enum {
    STATUS_LED_OFF,      /* DISARMED */
    STATUS_LED_ON,       /* ARMED */
    STATUS_LED_BLINK,    /* ALARM: fast blink */
    STATUS_LED_SLOW,     /* Entry delay (waiting for RFID): slow blink */
} status_led_mode_t;

esp_err_t actuator_status_led_init(int pin);
void      actuator_status_led_set(status_led_mode_t mode);
/** Prepare for deep sleep: LED off, relays released and latched. */
void      actuator_prepare_sleep(void);

#ifdef __cplusplus
}
#endif
