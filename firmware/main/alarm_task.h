/**
 * @file alarm_task.h
 * @brief Event coordination: sensor events -> FSM -> siren/relay, call, SMS, MQTT.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "fsm.h"

/**
 * @brief Create the alarm task, notify (modem) task and internal queues.
 *        Call once from app_main() AFTER actuator_init().
 * @param initial  Restored state (DISARMED/ARMED) after deep sleep / power loss
 * @param latched  true = previous alarm not disarmed, keep ignition cut
 */
void alarm_task_start(fsm_state_t initial, bool latched);

/**
 * @brief Prepare for deep sleep: publish "sleep", disconnect MQTT, put modem to sleep.
 *        Blocks until done (max 25 s). Called from power_mgr.
 */
void alarm_prepare_sleep(uint32_t sleep_s);

/** Auto-arm (called by power_mgr after the vehicle has been idle long enough) */
void alarm_auto_arm(void);

/** Publish status now (e.g. OTA entered via the BOOT button) */
void alarm_request_status(void);

/**
 * @brief Queue handle for drivers to post events (fsm_event_t items).
 */
QueueHandle_t alarm_task_get_queue(void);

/**
 * @brief Post an event (non-blocking). Returns false if the queue is full.
 */
bool alarm_task_post(fsm_event_t evt);

/* Driver callbacks (registered in main.c) */
void alarm_on_rfid(uint8_t *uid, uint8_t uid_len);
void alarm_on_motion(void);
void alarm_on_ignition(bool ignition_on);
