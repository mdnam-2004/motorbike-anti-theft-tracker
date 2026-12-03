/**
 * @file main.c
 * @brief Entry point: driver initialization and task creation.
 *
 * Every wake-up from deep sleep restarts app_main(). The FSM state, ignition-cut
 * latch and last processed web command are restored from NVS; the gravity
 * baseline and last position come from RTC memory (power_mgr).
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "app_config.h"
#include "alarm_task.h"
#include "power_mgr.h"
#include "ota_mgr.h"
#include "actuator.h"
#include "gps_bz251.h"
#include "lis3dsh.h"
#include "rc522.h"
#include "ignition.h"

static const char *TAG = "MAIN";

void app_main(void)
{
    ESP_LOGI(TAG, "=== Anti-theft tracker v%s boot ===", FW_VERSION);

    /* 0. NVS, wake-up cause, saved state */
    power_boot();

    /* 1. Actuators first: relays/siren released */
    ESP_ERROR_CHECK(actuator_init(RELAY_CUT_PIN, SIREN_RELAY_PIN, RELAY_ACTIVE_LEVEL));
    actuator_status_led_init(STATUS_LED_PIN);

    /* 2. Alarm task (FSM + queue) and notify task (modem, MQTT) with restored state */
    alarm_task_start(power_saved_state(), power_alarm_latched());

    /* 3. Sensors: a single failure does not stop the others */
    if (ignition_init(IGNITION_GPIO_PIN, IGNITION_ACTIVE_LEVEL) == ESP_OK) {
        ignition_set_callback(alarm_on_ignition);
    } else {
        ESP_LOGE(TAG, "Ignition init FAILED");
    }

    int16_t base[3];
    if (power_sleep_baseline(base)) lis3dsh_preset_baseline(base[0], base[1], base[2]);
    if (lis3dsh_init(ACCEL_I2C_SDA_PIN, ACCEL_I2C_SCL_PIN, ACCEL_I2C_NUM,
                     ACCEL_I2C_FREQ_HZ, ACCEL_I2C_ADDR) == ESP_OK) {
        lis3dsh_set_motion_threshold_mg(MOTION_THRESHOLD_MG);
        lis3dsh_set_motion_samples(MOTION_SAMPLES);
        lis3dsh_set_motion_callback(alarm_on_motion);
    } else {
        ESP_LOGE(TAG, "LIS3DSH init FAILED");
    }

    if (rc522_init(RC522_PIN_MISO, RC522_PIN_MOSI, RC522_PIN_CLK,
                   RC522_PIN_CS, RC522_PIN_RST, RC522_SPI_HOST) == ESP_OK) {
        rc522_set_tag_callback(alarm_on_rfid);
        rc522_start_scan();
    } else {
        ESP_LOGE(TAG, "RC522 init FAILED");
    }

    if (gps_init(GPS_UART_TX_PIN, GPS_UART_RX_PIN,
                 GPS_UART_NUM, GPS_UART_BAUDRATE) != ESP_OK) {
        ESP_LOGE(TAG, "GPS init FAILED");
    }

    /* 4. Replay events that happened during sleep / power loss */
    if (power_saved_state() == FSM_STATE_ARMED) {
        if (ignition_is_on()) {
            alarm_task_post(FSM_EVT_IGNITION_ON);   /* Ignition turned on while armed */
        } else if (power_wake_source() == WAKE_MOTION) {
            alarm_task_post(FSM_EVT_MOTION_RAW);    /* Vibration -> entry delay */
        } else if (power_wake_source() == WAKE_BUTTON) {
            alarm_task_post(FSM_EVT_BUTTON);        /* Button -> RFID window */
        }
    }

    /* 5. Sleep manager + OTA button */
    power_start();
    if (ota_pending_verify()) ESP_LOGW(TAG, "New firmware after OTA, pending validation");

    ESP_LOGI(TAG, "=== Init complete (wake: %s) ===", power_wake_name());
}
