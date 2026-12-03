/**
 * @file rc522.h
 * @brief MFRC522 RFID driver: SPI, ISO 14443A UID read.
 */

#pragma once

#include "esp_err.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Called once per card presentation from the scan task: keep it short. */
typedef void (*rc522_tag_cb_t)(uint8_t *uid, uint8_t uid_len);

/** @param spi_host spi_host_device_t (ESP32: SPI2_HOST=1, SPI3_HOST=2) */
esp_err_t rc522_init(int miso, int mosi, int clk, int cs, int rst, int spi_host);
void      rc522_set_tag_callback(rc522_tag_cb_t cb);
/** Start the 100 ms scan task */
esp_err_t rc522_start_scan(void);
/** Before deep sleep: stop scanning, antenna off, hold RST low (hard power-down) */
esp_err_t rc522_power_down(void);

#ifdef __cplusplus
}
#endif
