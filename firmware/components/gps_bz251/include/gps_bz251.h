/**
 * @file gps_bz251.h
 * @brief BZ-251 GPS driver: UART transport and NMEA (RMC, GGA) parser.
 */

#pragma once

#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    double latitude;        /* Decimal degrees, + = North */
    double longitude;       /* Decimal degrees, + = East */
    float  speed_knots;
    float  altitude;        /* Metres, from GGA */
    int    satellites;      /* Satellites in use, from GGA */
    bool   fix_valid;
    int    hour, minute, second;   /* UTC */
    int    day, month, year;       /* UTC, 4-digit year; 0 if unknown */
} gps_data_t;

esp_err_t gps_init(int tx_pin, int rx_pin, int uart_num, int baudrate);
/** Copy the latest data. ESP_ERR_INVALID_STATE if no sentence received yet. */
esp_err_t gps_get_data(gps_data_t *data);
/** True if fixed and the last valid RMC is younger than 5 s. */
bool      gps_has_fix(void);
/** Write a Google Maps link for the current position. ESP_ERR_INVALID_STATE without fix. */
esp_err_t gps_make_maps_link(char *buf, size_t len);
/** Current Unix time (UTC) extrapolated from the last valid RMC; 0 if unknown. */
uint32_t  gps_get_epoch(void);
/** Put the receiver in backup mode (requires ESP32 TX -> GPS RX). Next gps_init wakes it. */
esp_err_t gps_sleep(void);

#ifdef __cplusplus
}
#endif
