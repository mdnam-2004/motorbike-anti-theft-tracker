/**
 * @file evt_queue.h
 * @brief Store-and-forward of security events while the network is down.
 *
 * Every arm / disarm / alarm / tip-over is appended to a ring buffer kept in NVS,
 * so it survives a reset or power loss. When MQTT is connected, notify_task
 * publishes the queue oldest-first to tracker/<id>/event (QoS 1) and removes each
 * record only after the publish succeeds (at-least-once; the dashboard
 * de-duplicates by id).
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "evt_ring.h"

/** Load the queue from NVS (call after nvs_flash_init, i.e. after power_boot) */
void     evt_queue_init(void);
/** Record an event with the current (or last known) position and GPS time */
void     evt_queue_add(evt_type_t type, evt_cause_t cause);
/** Records waiting for delivery */
uint16_t evt_queue_count(void);
/** Records lost because the queue was full */
uint32_t evt_queue_dropped(void);

/** Publish callback: return true when the broker accepted the message */
typedef bool (*evt_publish_fn)(const char *json);
/**
 * @brief Publish up to max_n records oldest-first; stops at the first failure.
 * @return number of records delivered
 */
int      evt_queue_flush(evt_publish_fn publish, int max_n);
