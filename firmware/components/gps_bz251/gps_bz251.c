/**
 * @file gps_bz251.c
 * @brief BZ-251 (u-blox M10) GPS driver: NMEA over UART.
 *
 * An internal task assembles sentences, validates checksums and parses
 * $xxRMC (time, fix, position, speed) and $xxGGA (satellites, altitude).
 */

#include "gps_bz251.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "GPS";

#define GPS_RX_BUF_SIZE   1024
#define NMEA_MAX_LEN      100     /* NMEA max sentence length is 82 chars */
#define NMEA_MAX_FIELDS   20
#define FIX_STALE_US      (5 * 1000000LL)

static int               s_uart_num = -1;
static int               s_tx_pin   = -1;
static int               s_cfg_baud = 0;     /* Baud trong app_config.h */
static SemaphoreHandle_t s_lock     = NULL;
static gps_data_t        s_data;
static bool              s_has_data = false;
static int64_t           s_last_fix_us = 0;
static uint32_t          s_epoch_at_fix = 0;   /* Unix time at s_last_fix_us */
/* Diagnostics counters */
static uint32_t s_rx_bytes = 0, s_ok_cnt = 0, s_bad_cnt = 0;
#define GPS_STATUS_US     (5 * 1000000LL)
/* Baud auto-detect: try the next rate after 5 s without a valid sentence */
static const int s_bauds[] = { 115200, 9600, 38400, 57600, 230400 };
static int  s_baud_idx  = 0;
static bool s_baud_lock = false;     /* Valid sentence seen: lock baud rate */
static uint8_t s_peek[16];           /* First 16 bytes of each window, for hex dump */
static int     s_peek_n = 0;

/* ============================ NMEA parsing ============================ */

/* Civil date to Unix time (days-from-civil algorithm) */
static uint32_t to_epoch(int y, int mo, int d, int h, int mi, int sec)
{
    y -= (mo <= 2);
    int era = y / 400;
    int yoe = y - era * 400;
    int doy = (153 * (mo + (mo > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    int doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    int64_t days = (int64_t)era * 146097 + doe - 719468;
    return (uint32_t)(days * 86400 + h * 3600 + mi * 60 + sec);
}

/* Validate trailing "*hh" checksum */
static bool nmea_checksum_ok(const char *s)
{
    if (*s != '$') return false;
    uint8_t sum = 0;
    const char *p = s + 1;
    while (*p && *p != '*') sum ^= (uint8_t)*p++;
    if (*p != '*' || !p[1] || !p[2]) return false;
    return (uint8_t)strtol(p + 1, NULL, 16) == sum;
}

/* Split fields on ',' in place, keeping empty fields */
static int nmea_split(char *s, char *fields[], int max)
{
    char *star = strchr(s, '*');
    if (star) *star = '\0';

    int n = 0;
    fields[n++] = s;
    for (char *p = s; *p && n < max; p++) {
        if (*p == ',') {
            *p = '\0';
            fields[n++] = p + 1;
        }
    }
    return n;
}

/* "ddmm.mmmm" + "N/S" -> decimal degrees */
static double nmea_to_deg(const char *val, const char *hemi)
{
    if (!*val) return 0.0;
    double v   = atof(val);
    int    deg = (int)(v / 100);
    double d   = deg + (v - deg * 100) / 60.0;
    if (*hemi == 'S' || *hemi == 'W') d = -d;
    return d;
}

static void parse_rmc(char *f[], int n)
{
    /* $xxRMC,hhmmss.ss,A,llll.ll,a,yyyyy.yy,a,x.x,x.x,ddmmyy,... */
    if (n < 8) return;
    bool valid = (f[2][0] == 'A');

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (strlen(f[1]) >= 6) {
        s_data.hour   = (f[1][0] - '0') * 10 + (f[1][1] - '0');
        s_data.minute = (f[1][2] - '0') * 10 + (f[1][3] - '0');
        s_data.second = (f[1][4] - '0') * 10 + (f[1][5] - '0');
    }
    s_data.fix_valid = valid;
    /* f[9] = ddmmyy */
    if (n > 9 && strlen(f[9]) == 6) {
        s_data.day   = (f[9][0] - '0') * 10 + (f[9][1] - '0');
        s_data.month = (f[9][2] - '0') * 10 + (f[9][3] - '0');
        s_data.year  = 2000 + (f[9][4] - '0') * 10 + (f[9][5] - '0');
    }
    if (valid) {
        if (s_data.year >= 2024)
            s_epoch_at_fix = to_epoch(s_data.year, s_data.month, s_data.day,
                                      s_data.hour, s_data.minute, s_data.second);
        s_data.latitude    = nmea_to_deg(f[3], f[4]);
        s_data.longitude   = nmea_to_deg(f[5], f[6]);
        s_data.speed_knots = atof(f[7]);
        s_last_fix_us      = esp_timer_get_time();
    }
    s_has_data = true;
    xSemaphoreGive(s_lock);
}

static void parse_gga(char *f[], int n)
{
    /* $xxGGA,time,lat,N,lon,E,quality,numSV,HDOP,alt,M,... */
    if (n < 10) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_data.satellites = atoi(f[7]);
    if (f[9][0]) s_data.altitude = atof(f[9]);
    xSemaphoreGive(s_lock);
}

static void nmea_handle(char *line)
{
    if (!nmea_checksum_ok(line)) {
        s_bad_cnt++;
        ESP_LOGD(TAG, "Sai checksum: %s", line);
        return;
    }
    s_ok_cnt++;
    char *f[NMEA_MAX_FIELDS];
    int n = nmea_split(line, f, NMEA_MAX_FIELDS);

    /* f[0] = "$GNRMC": compare sentence type, ignore talker ID */
    if (strlen(f[0]) != 6) return;
    const char *type = f[0] + 3;
    if (strcmp(type, "RMC") == 0)      parse_rmc(f, n);
    else if (strcmp(type, "GGA") == 0) parse_gga(f, n);
}

/* Wake the receiver from backup: the M10 wakes on a falling edge on its RX.
 * The first bytes are lost during start-up, so send two bursts 100 ms apart. */
static void gps_send_wake(void)
{
    if (s_tx_pin < 0) return;
    static const uint8_t wake[16] = { [0 ... 15] = 0xFF };
    for (int i = 0; i < 2; i++) {
        uart_write_bytes(s_uart_num, wake, sizeof(wake));
        uart_wait_tx_done(s_uart_num, pdMS_TO_TICKS(50));
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

/* ========================== Task ===================================== */
static void gps_task(void *arg)
{
    uint8_t buf[128];
    char    line[NMEA_MAX_LEN + 1];
    int     pos = 0;
    int64_t t_status = esp_timer_get_time();

    for (;;) {
        int len = uart_read_bytes(s_uart_num, buf, sizeof(buf), pdMS_TO_TICKS(200));
        if (len > 0) s_rx_bytes += len;
        for (int i = 0; i < len && s_peek_n < (int)sizeof(s_peek); i++) s_peek[s_peek_n++] = buf[i];

        /* Status log every 5 s */
        if (esp_timer_get_time() - t_status >= GPS_STATUS_US) {
            t_status = esp_timer_get_time();
            gps_data_t d;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            d = s_data;
            xSemaphoreGive(s_lock);
            if (s_rx_bytes == 0) {
                /* Receiver may still be in backup (initial wake-up lost): wake it again */
                gps_send_wake();
                ESP_LOGW(TAG, "No bytes received, re-sending wake-up. If this persists check"
                              "GPS TX -> GPIO25, VCC and common GND, or set GPS_BACKUP_ENABLE 0");
            } else if (s_ok_cnt == 0) {
                ESP_LOGW(TAG, "@%d: %lu bytes received but no valid sentence (%lu errors)",
                         s_bauds[s_baud_idx], (unsigned long)s_rx_bytes, (unsigned long)s_bad_cnt);
                ESP_LOG_BUFFER_HEX_LEVEL(TAG, s_peek, s_peek_n, ESP_LOG_WARN);
                if (!s_baud_lock) {
                    s_baud_idx = (s_baud_idx + 1) % (int)(sizeof(s_bauds) / sizeof(s_bauds[0]));
                    uart_set_baudrate(s_uart_num, s_bauds[s_baud_idx]);
                    uart_flush_input(s_uart_num);
                    pos = 0;
                    len = 0;                     /* Drop bytes read at the previous baud rate */
                    ESP_LOGW(TAG, "Trying baud %d", s_bauds[s_baud_idx]);
                }
            } else if (!d.fix_valid) {
                ESP_LOGI(TAG, "No fix | ok=%lu err=%lu | sats=%d | UTC %02d:%02d:%02d",
                         (unsigned long)s_ok_cnt, (unsigned long)s_bad_cnt,
                         d.satellites, d.hour, d.minute, d.second);
            } else {
                ESP_LOGI(TAG, "FIX %.6f, %.6f | sats=%d | alt %.1f m | %.1f km/h",
                         d.latitude, d.longitude, d.satellites, d.altitude,
                         d.speed_knots * 1.852f);
            }
            if (s_ok_cnt > 0 && !s_baud_lock) {
                s_baud_lock = true;
                if (s_bauds[s_baud_idx] != s_cfg_baud)
                    ESP_LOGW(TAG, "Detected baud = %d, update GPS_UART_BAUDRATE in app_config.h", s_bauds[s_baud_idx]);
            }
            s_rx_bytes = s_ok_cnt = s_bad_cnt = 0;
            s_peek_n = 0;
        }
        for (int i = 0; i < len; i++) {
            char c = (char)buf[i];
            if (c == '$') pos = 0;              /* Start of a new sentence */
            if (c == '\r' || c == '\n') {
                if (pos > 0) {
                    line[pos] = '\0';
                    nmea_handle(line);
                }
                pos = 0;
            } else if (pos < NMEA_MAX_LEN) {
                line[pos++] = c;
            } else {
                pos = 0;                         /* Too long: discard */
            }
        }
    }
}

/* ============================ Public API ============================== */
esp_err_t gps_init(int tx_pin, int rx_pin, int uart_num, int baudrate)
{
    s_uart_num = uart_num;
    s_tx_pin   = tx_pin;
    s_cfg_baud = baudrate;
    if (tx_pin >= 0) gpio_hold_dis(tx_pin);   /* TX pin may be latched high from deep sleep */

    const uart_config_t cfg = {
        .baud_rate  = baudrate,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_RETURN_ON_ERROR(uart_driver_install(uart_num, GPS_RX_BUF_SIZE * 2, 0, 0, NULL, 0),
                        TAG, "uart_driver_install");
    ESP_RETURN_ON_ERROR(uart_param_config(uart_num, &cfg), TAG, "uart_param_config");
    ESP_RETURN_ON_ERROR(uart_set_pin(uart_num, tx_pin, rx_pin,
                                     UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE),
                        TAG, "uart_set_pin");

    for (int i = 0; i < (int)(sizeof(s_bauds) / sizeof(s_bauds[0])); i++)
        if (s_bauds[i] == baudrate) s_baud_idx = i;

    s_lock = xSemaphoreCreateMutex();
    configASSERT(s_lock);
    memset(&s_data, 0, sizeof(s_data));

    /* Wake receiver if it was put in backup (UBX-RXM-PMREQ, UART RX wake source) */
    gps_send_wake();

    xTaskCreate(gps_task, "gps", 4096, NULL, 6, NULL);
    ESP_LOGI(TAG, "GPS UART%d @%d, RX=GPIO%d", uart_num, baudrate, rx_pin);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
esp_err_t gps_get_data(gps_data_t *data)
{
    ESP_RETURN_ON_FALSE(data && s_lock, ESP_ERR_INVALID_ARG, TAG, "arg");
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *data = s_data;
    bool has = s_has_data;
    xSemaphoreGive(s_lock);
    return has ? ESP_OK : ESP_ERR_INVALID_STATE;
}

/* ------------------------------------------------------------------ */
bool gps_has_fix(void)
{
    if (!s_lock) return false;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool fix = s_data.fix_valid &&
               (esp_timer_get_time() - s_last_fix_us) < FIX_STALE_US;
    xSemaphoreGive(s_lock);
    return fix;
}

/* ------------------------------------------------------------------ */
esp_err_t gps_make_maps_link(char *buf, size_t len)
{
    ESP_RETURN_ON_FALSE(buf && len, ESP_ERR_INVALID_ARG, TAG, "arg");
    if (!gps_has_fix()) return ESP_ERR_INVALID_STATE;

    gps_data_t d;
    gps_get_data(&d);
    snprintf(buf, len, "https://maps.google.com/?q=%.6f,%.6f", d.latitude, d.longitude);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
uint32_t gps_get_epoch(void)
{
    if (!s_lock) return 0;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint32_t e = s_epoch_at_fix;
    int64_t  t = s_last_fix_us;
    xSemaphoreGive(s_lock);
    if (e == 0) return 0;
    /* Extrapolate time from esp_timer when the fix is lost */
    return e + (uint32_t)((esp_timer_get_time() - t) / 1000000);
}

/* ------------------------------------------------------------------ */
/* UBX frame: B5 62 | class | id | len (LE) | payload | CK_A CK_B */
static void ubx_send(uint8_t cls, uint8_t id, const uint8_t *payload, uint16_t len)
{
    uint8_t hdr[6] = { 0xB5, 0x62, cls, id, (uint8_t)(len & 0xFF), (uint8_t)(len >> 8) };
    uint8_t ck_a = 0, ck_b = 0;
    for (int i = 2; i < 6; i++)   { ck_a += hdr[i];     ck_b += ck_a; }
    for (int i = 0; i < len; i++) { ck_a += payload[i]; ck_b += ck_a; }
    uint8_t ck[2] = { ck_a, ck_b };
    uart_write_bytes(s_uart_num, hdr, sizeof(hdr));
    if (len) uart_write_bytes(s_uart_num, payload, len);
    uart_write_bytes(s_uart_num, ck, sizeof(ck));
}

esp_err_t gps_sleep(void)
{
    ESP_RETURN_ON_FALSE(s_uart_num >= 0 && s_tx_pin >= 0, ESP_ERR_INVALID_STATE, TAG,
                        "GPS RX not wired to an ESP32 TX pin");
    /* UBX-RXM-PMREQ (0x02 0x41), 16 bytes:
     *   version=0, reserved[3], duration=0 (infinite),
     *   flags=0x02 (backup), wakeupSources=0x08 (UART RX) */
    const uint8_t pl[16] = { 0, 0, 0, 0,  0, 0, 0, 0,  0x02, 0, 0, 0,  0x08, 0, 0, 0 };
    ubx_send(0x02, 0x41, pl, sizeof(pl));
    uart_wait_tx_done(s_uart_num, pdMS_TO_TICKS(100));

    /* Keep TX at idle-high during sleep; a floating line can wake the receiver */
    gpio_config_t io = { .pin_bit_mask = 1ULL << s_tx_pin, .mode = GPIO_MODE_OUTPUT };
    gpio_set_level(s_tx_pin, 1);
    gpio_config(&io);
    gpio_set_level(s_tx_pin, 1);
    gpio_hold_en(s_tx_pin);
    ESP_LOGI(TAG, "GPS -> backup mode (ephemeris retained for fast re-acquisition)");
    return ESP_OK;
}
