/**
 * @file modem_a7682s.h
 * @brief SIMCom A7682S LTE modem driver (UART + AT commands).
 *
 * Hardware layer only; alarm logic lives in alarm_task.
 *
 * Main API:
 *   modem_init()           - UART setup, power-on, wait for ready
 *   modem_wait_network()   - set APN, wait for LTE registration (CEREG)
 *   modem_send_sms()       - send SMS
 *   modem_call()           - voice call
 *   modem_hangup()         - hang up
 *   modem_mqtt_connect()   - MQTT over AT
 *   modem_mqtt_publish()   - publish
 *   modem_mqtt_subscribe() - subscribe with message callback
 *
 * All functions are thread-safe (mutex held for a whole transaction).
 */

#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * MQTT message callback.
 * Runs in the modem RX task: do NOT call modem_* here, only copy data / post to a queue.
 */
typedef void (*modem_mqtt_msg_cb_t)(const char *topic, const char *payload, int payload_len);

/**
 * Incoming call callback (+CLIP). Same constraints as above.
 */
typedef void (*modem_ring_cb_t)(const char *caller_number);

/** New SMS stored at index (called from rx_task: post to a queue only) */
typedef void (*modem_sms_cb_t)(int index);
/** Body of a read SMS (called from the reading task: AT commands allowed) */
typedef void (*modem_sms_text_cb_t)(const char *number, const char *text);

/**
 * @brief Set up the UART, power the module if needed and wait for "OK".
 *
 * @param tx_pin        TX GPIO
 * @param rx_pin        RX GPIO
 * @param uart_num      UART port (0, 1, 2)
 * @param baudrate      Baud rate
 * @param pwrkey_pin    PWRKEY GPIO, -1 if not controlled
 * @param pwrkey_active GPIO level asserting PWRKEY (0 direct, 1 via NPN)
 * @return ESP_OK when the module is ready
 */
esp_err_t modem_init(int tx_pin, int rx_pin, int uart_num,
                     int baudrate, int pwrkey_pin, int pwrkey_active);

/**
 * @brief Check SIM, set APN (if not ""), wait for LTE registration.
 */
esp_err_t modem_wait_network(const char *apn, uint32_t timeout_ms);

/**
 * @brief Send a raw AT command and wait for the final result (OK / ERROR / +CME ERROR / +CMS ERROR).
 *
 * @param cmd        AT command without CRLF
 * @param response   Response buffer (may be NULL)
 * @param resp_len   Buffer size
 * @param timeout_ms Timeout
 * @return ESP_OK on "OK", ESP_FAIL on error, ESP_ERR_TIMEOUT on timeout
 */
esp_err_t modem_send_at(const char *cmd, char *response,
                        size_t resp_len, uint32_t timeout_ms);

/**
 * @brief Send an SMS (text mode, GSM charset, <= 160 chars).
 */
esp_err_t modem_send_sms(const char *phone_number, const char *message);

/**
 * @brief Dial a voice call (returns right after dialing).
 */
esp_err_t modem_call(const char *phone_number);

/**
 * @brief Hang up (ATH).
 */
esp_err_t modem_hangup(void);

/**
 * @brief Register the incoming call callback.
 */
void modem_set_ring_callback(modem_ring_cb_t cb);

/* --------------- SMS receive --------------- */
void      modem_set_sms_callback(modem_sms_cb_t cb);
/** Read the SMS at index, invoke cb, then delete it from the SIM */
esp_err_t modem_sms_read(int index, modem_sms_text_cb_t cb);
/** Read all unread SMS (received during deep sleep), invoke cb for each, delete. Returns count. */
int       modem_sms_read_unread(modem_sms_text_cb_t cb);

/* --------------- MQTT qua AT commands --------------- */

/**
 * @brief Connect to an MQTT broker, broker_uri = "tcp://host:port".
 */
esp_err_t modem_mqtt_connect(const char *broker_uri, const char *client_id);

/**
 * @brief Publish an MQTT message (waits for +CMQTTPUB).
 */
esp_err_t modem_mqtt_publish(const char *topic, const char *payload, int qos);

/**
 * @brief Publish with retain flag so the dashboard sees the last message immediately.
 */
esp_err_t modem_mqtt_publish_ex(const char *topic, const char *payload, int qos, bool retain);

/**
 * @brief Keep-alive (s) for the next connect. Default 60.
 */
void modem_mqtt_set_keepalive(int seconds);

/**
 * @brief Set the ESP32 GPIO wired to modem DTR (call BEFORE modem_init).
 *        Drives DTR low to wake the module. -1 = unused.
 */
void modem_set_dtr_pin(int pin);

/**
 * @brief Put the module to sleep (DTR=1, held through deep sleep); network registration is kept.
 *        Call AFTER disconnecting MQTT. ESP_ERR_NOT_SUPPORTED without DTR.
 */
esp_err_t modem_sleep(void);

/**
 * @brief Subscribe to a topic with a message callback.
 */
esp_err_t modem_mqtt_subscribe(const char *topic, int qos, modem_mqtt_msg_cb_t cb);

/**
 * @brief Disconnect MQTT.
 */
esp_err_t modem_mqtt_disconnect(void);

/**
 * @brief MQTT connection state (false after +CMQTTCONNLOST).
 */
bool modem_mqtt_is_connected(void);

/**
 * @brief Liveness check (AT -> OK).
 */
bool modem_is_alive(void);

/**
 * @brief Handle a modem self-reboot ("*ATREADY" seen at runtime, usually brown-out)
 *        or a module that did not answer at init: wait for ready and reconfigure
 *        (ATE0, CMGF, CSCLK, ...). MQTT is lost; caller must reconnect.
 *        Returns true if a recovery was performed.
 */
bool modem_recover_if_rebooted(void);

/** Number of modem self-reboots since the ESP32 woke up */
uint32_t modem_reboot_count(void);

/**
 * @brief Read the module IMEI.
 */
esp_err_t modem_get_imei(char *imei_buf, size_t buf_len);

/**
 * @brief Read signal quality (CSQ).
 */
esp_err_t modem_get_signal_quality(int *rssi, int *ber);

#ifdef __cplusplus
}
#endif
