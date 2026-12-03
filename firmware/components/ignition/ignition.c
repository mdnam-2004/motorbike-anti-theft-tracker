/**
 * @file ignition.c
 * @brief Ignition key sense through a PC817 opto-coupler.
 *
 * A 10 ms periodic timer samples the GPIO; a new level must be stable for
 * IGN_STABLE_SAMPLES consecutive samples (~200 ms) to be accepted. This rejects
 * contact bounce and RF-induced glitches from the modem.
 */

#include "ignition.h"

#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_rom_sys.h"

static const char *TAG = "IGN";

#define IGN_SAMPLE_US        10000   /* 10 ms */
#define IGN_STABLE_SAMPLES   20      /* 20 x 10 ms = 200 ms */

static int  s_pin          = -1;
static int  s_active_level = 0;
static volatile bool s_on  = false;
static int  s_stable_cnt   = 0;
static esp_timer_handle_t   s_timer = NULL;
static ignition_change_cb_t s_cb    = NULL;

static bool read_on(void)
{
    return gpio_get_level(s_pin) == s_active_level;
}

/* Runs in the esp_timer task */
static void sample_cb(void *arg)
{
    bool now = read_on();
    if (now == s_on) {
        s_stable_cnt = 0;
        return;
    }
    if (++s_stable_cnt < IGN_STABLE_SAMPLES) return;

    s_stable_cnt = 0;
    s_on = now;
    ESP_LOGI(TAG, "Ignition: %s", now ? "ON" : "off");
    if (s_cb) s_cb(now);
}

/* ------------------------------------------------------------------ */
esp_err_t ignition_init(int gpio_pin, int active_level)
{
    s_pin          = gpio_pin;
    s_active_level = active_level ? 1 : 0;

    const gpio_config_t io = {
        .pin_bit_mask = 1ULL << gpio_pin,
        .mode         = GPIO_MODE_INPUT,
        /* GPIO34..39 have no internal pulls: external 10k required */
        .pull_up_en   = (gpio_pin < 34) ? GPIO_PULLUP_ENABLE : GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "gpio_config");

    /* Initial state is ON only if all 20 samples (40 ms) agree, so a single glitch
     * at boot cannot trigger a false alarm while armed. */
    int act = 0;
    for (int i = 0; i < 20; i++) {
        if (read_on()) act++;
        esp_rom_delay_us(2000);
    }
    s_on = (act == 20);
    if (act > 0 && act < 20) ESP_LOGW(TAG, "GPIO%d unstable at boot (%d/20 samples active), assuming off", gpio_pin, act);

    const esp_timer_create_args_t targs = {
        .callback = sample_cb,
        .name     = "ign",
    };
    ESP_RETURN_ON_ERROR(esp_timer_create(&targs, &s_timer), TAG, "timer create");
    ESP_RETURN_ON_ERROR(esp_timer_start_periodic(s_timer, IGN_SAMPLE_US), TAG, "timer start");

    ESP_LOGI(TAG, "GPIO%d level=%d, initial ignition: %s",
             gpio_pin, gpio_get_level(gpio_pin), s_on ? "ON" : "off");
    if (gpio_pin >= 34)
        ESP_LOGW(TAG, "GPIO%d has no internal pull-up: add an external pull-up to 3V3 or the input floats", gpio_pin);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
bool ignition_is_on(void)
{
    return s_on;
}

/* ------------------------------------------------------------------ */
void ignition_set_callback(ignition_change_cb_t cb)
{
    s_cb = cb;
}
