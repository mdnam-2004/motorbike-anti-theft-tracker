/**
 * @file evt_queue.c
 * @brief Store-and-forward of security events (see evt_queue.h).
 *
 * The ring (~660 bytes) is written to NVS as one blob on every change. Events are
 * rare (a few per day), so flash wear is negligible against NVS wear levelling.
 */

#include "evt_queue.h"
#include "power_mgr.h"

#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "nvs.h"

#include "gps_bz251.h"

static const char *TAG = "EVQ";

#define NVS_NS  "evq"
#define NVS_KEY "ring"

static evt_ring_t        s_ring;
static SemaphoreHandle_t s_lock = NULL;
static nvs_handle_t      s_nvs  = 0;

static void save_locked(void)
{
    if (!s_nvs) return;
    if (nvs_set_blob(s_nvs, NVS_KEY, &s_ring, sizeof(s_ring)) != ESP_OK ||
        nvs_commit(s_nvs) != ESP_OK) {
        ESP_LOGW(TAG, "NVS save failed (queue kept in RAM only)");
    }
}

void evt_queue_init(void)
{
    if (!s_lock) s_lock = xSemaphoreCreateMutex();
    evt_ring_init(&s_ring);
    if (nvs_open(NVS_NS, NVS_READWRITE, &s_nvs) != ESP_OK) {
        s_nvs = 0;
        ESP_LOGW(TAG, "NVS unavailable, events kept in RAM only");
        return;
    }
    size_t len = sizeof(s_ring);
    if (nvs_get_blob(s_nvs, NVS_KEY, &s_ring, &len) != ESP_OK || len != sizeof(s_ring) ||
        !evt_ring_valid(&s_ring)) {
        evt_ring_init(&s_ring);      /* First boot or layout change */
    }
    if (s_ring.count) ESP_LOGW(TAG, "%u undelivered event(s) restored from flash", s_ring.count);
}

void evt_queue_add(evt_type_t type, evt_cause_t cause)
{
    evt_rec_t e = { .type = (uint8_t)type, .cause = (uint8_t)cause, .ts = gps_get_epoch() };
    gps_data_t g;
    double lat, lon;
    uint32_t ep;
    if (gps_has_fix() && gps_get_data(&g) == ESP_OK) {
        e.pos = 1; lat = g.latitude; lon = g.longitude;
    } else if (power_last_fix(&lat, &lon, &ep)) {
        e.pos = 2;                   /* Last known position (e.g. just woke up) */
    }
    if (e.pos) {
        e.lat_e6 = (int32_t)lround(lat * 1e6);
        e.lon_e6 = (int32_t)lround(lon * 1e6);
    }

    if (!s_lock) return;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    uint32_t id = evt_ring_push(&s_ring, &e);
    save_locked();
    uint16_t n = s_ring.count;
    xSemaphoreGive(s_lock);
    ESP_LOGI(TAG, "Event #%lu %s %s queued (%u pending)", (unsigned long)id,
             evt_type_name(e.type), evt_cause_name(e.cause), n);
}

uint16_t evt_queue_count(void)
{
    return s_ring.count;      /* Single 16-bit read: atomic on Xtensa */
}

uint32_t evt_queue_dropped(void)
{
    return s_ring.dropped;
}

int evt_queue_flush(evt_publish_fn publish, int max_n)
{
    if (!s_lock || !publish) return 0;
    int sent = 0;
    while (sent < max_n) {
        evt_rec_t e;
        char json[160];
        /* Copy the record, then publish WITHOUT the lock (publish blocks on the modem) */
        xSemaphoreTake(s_lock, portMAX_DELAY);
        bool have = evt_ring_peek(&s_ring, &e);
        xSemaphoreGive(s_lock);
        if (!have || evt_to_json(&e, json, sizeof(json)) < 0) break;
        if (!publish(json)) break;   /* Network lost: keep it for the next attempt */

        xSemaphoreTake(s_lock, portMAX_DELAY);
        evt_rec_t head;
        /* Pop only if the head is still the record we sent (it may have been overwritten) */
        if (evt_ring_peek(&s_ring, &head) && head.id == e.id) {
            evt_ring_pop(&s_ring);
            save_locked();
        }
        xSemaphoreGive(s_lock);
        sent++;
    }
    if (sent) ESP_LOGI(TAG, "Delivered %d event(s), %u pending", sent, s_ring.count);
    return sent;
}
