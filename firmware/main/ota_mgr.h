/**
 * @file ota_mgr.h
 * @brief WiFi OTA: ESP32 SoftAP with an upload page at 192.168.4.1.
 *
 * No internet or server required; WiFi is enabled only in OTA mode.
 * Rollback-protected: the new image must run ~15 s (power_mgr calls
 * ota_mark_valid), otherwise the bootloader reverts to the previous image.
 */

#pragma once

#include <stdbool.h>
#include "esp_err.h"

/** Start SoftAP + upload server. reason is for logging only. */
esp_err_t ota_start(const char *reason);
bool      ota_is_active(void);
/** Seconds left before OTA auto-exit (0 if not in OTA) */
int       ota_seconds_left(void);
/** True if the running image is a fresh, unvalidated OTA image */
bool      ota_pending_verify(void);
/** Mark the running image valid (cancel rollback). Idempotent. */
void      ota_mark_valid(void);
