/**
 * @file actuator.c
 * @brief Ignition-cut relay, 12 V siren relay and status LED driver.
 */

#include "actuator.h"

#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "ACT";

static int  s_relay_pin = -1;
static int  s_siren_pin = -1;
static int  s_on_level  = 0;
static bool s_siren_on  = false;

/* Preload the inactive level before enabling the output to avoid relay chatter at boot. */
static esp_err_t config_output(int pin)
{
    ESP_RETURN_ON_ERROR(gpio_set_level(pin, !s_on_level), TAG, "set level");
    gpio_hold_dis(pin);                  /* Pin may still be latched from deep sleep: release the hold without glitching. */
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << pin,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    return gpio_config(&io);
}

/* ------------------------------------------------------------------ */
esp_err_t actuator_init(int relay_pin, int siren_relay_pin, int active_level)
{
    s_relay_pin = relay_pin;
    s_siren_pin = siren_relay_pin;
    s_on_level  = active_level ? 1 : 0;

    ESP_RETURN_ON_ERROR(config_output(s_relay_pin), TAG, "relay pin");
    ESP_RETURN_ON_ERROR(config_output(s_siren_pin), TAG, "siren pin");
    s_siren_on = false;

    ESP_LOGI(TAG, "Relay cut=GPIO%d, siren=GPIO%d, active level=%d",
             s_relay_pin, s_siren_pin, s_on_level);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
esp_err_t actuator_relay_set(bool on)
{
    ESP_RETURN_ON_FALSE(s_relay_pin >= 0, ESP_ERR_INVALID_STATE, TAG, "not initialized");
    ESP_LOGI(TAG, "Relay IC: %s", on ? "CUT" : "closed");
    return gpio_set_level(s_relay_pin, on ? s_on_level : !s_on_level);
}

/* ------------------------------------------------------------------ */
esp_err_t actuator_siren_on(void)
{
    ESP_RETURN_ON_FALSE(s_siren_pin >= 0, ESP_ERR_INVALID_STATE, TAG, "not initialized");
    s_siren_on = true;
    ESP_LOGI(TAG, "Siren ON");
    return gpio_set_level(s_siren_pin, s_on_level);
}

/* ------------------------------------------------------------------ */
esp_err_t actuator_siren_off(void)
{
    ESP_RETURN_ON_FALSE(s_siren_pin >= 0, ESP_ERR_INVALID_STATE, TAG, "not initialized");
    s_siren_on = false;
    ESP_LOGI(TAG, "Siren OFF");
    return gpio_set_level(s_siren_pin, !s_on_level);
}

/* ------------------------------------------------------------------ */
bool actuator_siren_is_on(void)
{
    return s_siren_on;
}

/* ============================ Status LED ============================ */
#define BLINK_FAST_US     150000   /* ALARM: toggle every 150 ms */
#define BLINK_SLOW_US     500000   /* Waiting for RFID: toggle every 500 ms */

static int                s_led_pin   = -1;
static esp_timer_handle_t s_led_timer = NULL;
static bool               s_led_level = false;

static void led_blink_cb(void *arg)
{
    s_led_level = !s_led_level;
    gpio_set_level(s_led_pin, s_led_level);
}

esp_err_t actuator_status_led_init(int pin)
{
    if (pin < 0) return ESP_OK;
    s_led_pin = pin;
    gpio_set_level(pin, 0);
    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << pin,
        .mode         = GPIO_MODE_OUTPUT,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "led pin");

    const esp_timer_create_args_t targs = { .callback = led_blink_cb, .name = "led" };
    ESP_RETURN_ON_ERROR(esp_timer_create(&targs, &s_led_timer), TAG, "led timer");
    ESP_LOGI(TAG, "Status LED=GPIO%d", pin);
    return ESP_OK;
}

void actuator_status_led_set(status_led_mode_t mode)
{
    if (s_led_pin < 0) return;
    esp_timer_stop(s_led_timer);          /* Timer not running: error is harmless */
    switch (mode) {
    case STATUS_LED_OFF:   s_led_level = false; gpio_set_level(s_led_pin, 0); break;
    case STATUS_LED_ON:    s_led_level = true;  gpio_set_level(s_led_pin, 1); break;
    case STATUS_LED_BLINK: esp_timer_start_periodic(s_led_timer, BLINK_FAST_US); break;
    case STATUS_LED_SLOW:  esp_timer_start_periodic(s_led_timer, BLINK_SLOW_US); break;
    }
}

/* ------------------------------------------------------------------ */
void actuator_prepare_sleep(void)
{
    if (s_led_pin >= 0) { esp_timer_stop(s_led_timer); gpio_set_level(s_led_pin, 0); }
    /* Release both relays and hold the level through deep sleep (~70 mA per energized coil).
     * If the ignition cut is latched, turning the key wakes the MCU (ext0) and re-cuts. */
    if (s_relay_pin >= 0) { gpio_set_level(s_relay_pin, !s_on_level); gpio_hold_en(s_relay_pin); }
    if (s_siren_pin >= 0) { gpio_set_level(s_siren_pin, !s_on_level); gpio_hold_en(s_siren_pin); }
}
