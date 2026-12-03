/**
 * @file ota_mgr.c
 * @brief OTA qua WiFi SoftAP (xem ota_mgr.h)
 */

#include "ota_mgr.h"
#include "app_config.h"
#include "power_mgr.h"

#include <string.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"
#include "esp_ota_ops.h"
#include "esp_app_desc.h"

static const char *TAG = "OTA";

static volatile bool     s_active = false;
static volatile bool     s_uploading = false;
static esp_timer_handle_t s_timeout = NULL;
static httpd_handle_t    s_httpd = NULL;
static int64_t           s_deadline_us = 0;      /* OTA auto-exit deadline */

/* ===================== Trang upload ===================== */
static const char PAGE_HEAD[] =
"<!doctype html><html lang=vi><head><meta charset=utf-8>"
"<meta name=viewport content='width=device-width,initial-scale=1'><title>Tracker OTA</title>"
"<style>body{font:16px system-ui,sans-serif;max-width:480px;margin:24px auto;padding:0 16px}"
"h1{font-size:20px}.box{border:1px solid #ccc;border-radius:12px;padding:16px;margin:12px 0}"
"button{font:inherit;padding:10px 16px;border:0;border-radius:10px;background:#1d1f23;color:#fff}"
"progress{width:100%;height:18px}#msg{margin-top:10px;font-weight:600}</style></head><body>"
"<h1>Firmware update</h1><div class=box>";

static const char PAGE_TAIL[] =
"</div><div class=box><p>Select <b>build/motorbike_anti_theft_tracker.bin</b>.</p>"
"<input type=file id=f accept='.bin'><p><button onclick=up()>Upload</button></p>"
"<progress id=p value=0 max=100></progress><div id=msg></div></div>"
"<script>function up(){const f=document.getElementById('f').files[0];const m=document.getElementById('msg');"
"if(!f){m.textContent='No file selected';return}const x=new XMLHttpRequest();x.open('POST','/update');"
"x.upload.onprogress=e=>{if(e.lengthComputable)document.getElementById('p').value=e.loaded*100/e.total};"
"x.onload=()=>{m.textContent=x.status==200?'Done, rebooting...':'Error: '+x.responseText};"
"x.onerror=()=>{m.textContent='Connection lost'};m.textContent='Uploading...';x.send(f)}</script></body></html>";

static esp_err_t page_get(httpd_req_t *req)
{
    const esp_app_desc_t *d = esp_app_get_description();
    const esp_partition_t *run = esp_ota_get_running_partition();
    const esp_partition_t *next = esp_ota_get_next_update_partition(NULL);
    char info[256];
    snprintf(info, sizeof(info),
             "<p>Running version: <b>%s</b> (%s)</p><p>Partition: %s -> target %s</p>",
             FW_VERSION, d->date, run ? run->label : "?", next ? next->label : "?");
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_sendstr_chunk(req, PAGE_HEAD);
    httpd_resp_sendstr_chunk(req, info);
    httpd_resp_sendstr_chunk(req, PAGE_TAIL);
    return httpd_resp_sendstr_chunk(req, NULL);
}

static void restart_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1500));
    esp_restart();
}

static esp_err_t update_post(httpd_req_t *req)
{
    const esp_partition_t *part = esp_ota_get_next_update_partition(NULL);
    if (!part) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "No OTA partition (check partitions.csv)");
        return ESP_FAIL;
    }
    if (req->content_len <= 0 || req->content_len > (int)part->size) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid file size");
        return ESP_FAIL;
    }

    s_uploading = true;
    esp_timer_stop(s_timeout);
    s_deadline_us = 0;
    ESP_LOGI(TAG, "Receiving firmware %d bytes -> %s", req->content_len, part->label);

    esp_ota_handle_t h;
    esp_err_t err = esp_ota_begin(part, OTA_WITH_SEQUENTIAL_WRITES, &h);
    if (err != ESP_OK) goto fail_noabort;

    static char buf[2048];
    int remain = req->content_len, done = 0, last_pct = -10;
    while (remain > 0) {
        int n = httpd_req_recv(req, buf, remain < (int)sizeof(buf) ? remain : (int)sizeof(buf));
        if (n == HTTPD_SOCK_ERR_TIMEOUT) continue;
        if (n <= 0) { err = ESP_FAIL; goto fail; }
        /* First byte must be 0xE9 (ESP32 app image magic) */
        if (done == 0 && (uint8_t)buf[0] != 0xE9) { err = ESP_ERR_INVALID_ARG; goto fail; }
        if ((err = esp_ota_write(h, buf, n)) != ESP_OK) goto fail;
        remain -= n;
        done += n;
        int pct = (int)((int64_t)done * 100 / req->content_len);
        if (pct - last_pct >= 10) { ESP_LOGI(TAG, "%d%%", pct); last_pct = pct; }
    }
    if ((err = esp_ota_end(h)) != ESP_OK) goto fail_noabort;
    if ((err = esp_ota_set_boot_partition(part)) != ESP_OK) goto fail_noabort;

    httpd_resp_sendstr(req, "OK");
    ESP_LOGI(TAG, "Update complete, rebooting into %s", part->label);
    xTaskCreate(restart_task, "ota_rst", 2048, NULL, 5, NULL);
    return ESP_OK;

fail:
    esp_ota_abort(h);
fail_noabort:
    s_uploading = false;
    ESP_LOGE(TAG, "OTA error: %s", esp_err_to_name(err));
    httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                        err == ESP_ERR_INVALID_ARG ? "Not an ESP32 firmware image (.bin)" : esp_err_to_name(err));
    esp_timer_start_once(s_timeout, (uint64_t)OTA_TIMEOUT_S * 1000000ULL);
    s_deadline_us = esp_timer_get_time() + (int64_t)OTA_TIMEOUT_S * 1000000;
    return ESP_FAIL;
}

static void timeout_cb(void *arg)
{
    if (s_uploading) return;
    ESP_LOGW(TAG, "No upload for %d s, leaving OTA and rebooting", OTA_TIMEOUT_S);
    esp_restart();   /* Clean reboot: WiFi off, normal operation */
}

/* ===================== API ===================== */
esp_err_t ota_start(const char *reason)
{
    if (s_active) return ESP_OK;
    ESP_LOGW(TAG, "Entering OTA mode (%s)", reason);
    s_active = true;
    power_busy_set(PWR_BUSY_OTA);

    esp_err_t err = esp_netif_init();
    if (err == ESP_OK || err == ESP_ERR_INVALID_STATE) err = esp_event_loop_create_default();
    if (err == ESP_ERR_INVALID_STATE) err = ESP_OK;
    if (err != ESP_OK) goto fail;
    esp_netif_create_default_wifi_ap();

    wifi_init_config_t wcfg = WIFI_INIT_CONFIG_DEFAULT();
    if ((err = esp_wifi_init(&wcfg)) != ESP_OK) goto fail;

    wifi_config_t ap = { 0 };
    strlcpy((char *)ap.ap.ssid, OTA_AP_SSID, sizeof(ap.ap.ssid));
    strlcpy((char *)ap.ap.password, OTA_AP_PASS, sizeof(ap.ap.password));
    ap.ap.ssid_len       = strlen(OTA_AP_SSID);
    ap.ap.channel        = 6;
    ap.ap.max_connection = 2;
    ap.ap.authmode       = strlen(OTA_AP_PASS) >= 8 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    esp_wifi_set_mode(WIFI_MODE_AP);
    esp_wifi_set_config(WIFI_IF_AP, &ap);
    if ((err = esp_wifi_start()) != ESP_OK) goto fail;
    /* TX power 8 dBm (0.25 dBm units) instead of ~20 dBm: enough at close range and
     * lowers peak current, avoiding 3V3 sag and brown-out resets. */
    esp_wifi_set_max_tx_power(32);

    httpd_config_t hcfg = HTTPD_DEFAULT_CONFIG();
    hcfg.recv_wait_timeout = 15;
    if ((err = httpd_start(&s_httpd, &hcfg)) != ESP_OK) goto fail;
    const httpd_uri_t get = { .uri = "/",       .method = HTTP_GET,  .handler = page_get };
    const httpd_uri_t post = { .uri = "/update", .method = HTTP_POST, .handler = update_post };
    httpd_register_uri_handler(s_httpd, &get);
    httpd_register_uri_handler(s_httpd, &post);

    const esp_timer_create_args_t targs = { .callback = timeout_cb, .name = "ota_to" };
    esp_timer_create(&targs, &s_timeout);
    esp_timer_start_once(s_timeout, (uint64_t)OTA_TIMEOUT_S * 1000000ULL);
    s_deadline_us = esp_timer_get_time() + (int64_t)OTA_TIMEOUT_S * 1000000;

    ESP_LOGW(TAG, "WiFi \"%s\" (password \"%s\") -> open http://192.168.4.1 (max %d s)",
             OTA_AP_SSID, OTA_AP_PASS, OTA_TIMEOUT_S);
    return ESP_OK;

fail:
    ESP_LOGE(TAG, "Failed to start OTA: %s", esp_err_to_name(err));
    s_active = false;
    power_busy_clear(PWR_BUSY_OTA);
    return err;
}

bool ota_is_active(void) { return s_active; }

int ota_seconds_left(void)
{
    if (!s_active) return 0;
    if (s_uploading || !s_deadline_us) return OTA_TIMEOUT_S;   /* Upload in progress: pause countdown */
    int64_t left = (s_deadline_us - esp_timer_get_time()) / 1000000;
    return left > 0 ? (int)left : 0;
}

bool ota_pending_verify(void)
{
    esp_ota_img_states_t st;
    const esp_partition_t *run = esp_ota_get_running_partition();
    return run && esp_ota_get_state_partition(run, &st) == ESP_OK && st == ESP_OTA_IMG_PENDING_VERIFY;
}

void ota_mark_valid(void)
{
    if (!ota_pending_verify()) return;
    if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK)
        ESP_LOGI(TAG, "New firmware healthy, marked valid (rollback cancelled)");
}
