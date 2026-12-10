/**
 * @file alarm_task.c
 * @brief Central coordination tasks.
 *
 * alarm_task  - consumes the event queue, filters vibration through the entry
 *               delay, feeds the FSM and acts only on real state changes
 *               (siren, relay, LED, NVS).
 * notify_task - all modem I/O (SMS, call, MQTT, modem sleep), which blocks for
 *               long periods; an RFID disarm therefore silences the siren
 *               immediately even during a call.
 */

#include "alarm_task.h"
#include "fsm.h"
#include "app_config.h"
#include "power_mgr.h"
#include "ota_mgr.h"
#include "evt_queue.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <ctype.h>

#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_timer.h"
#include "esp_log.h"

#include "modem_a7682s.h"
#include "actuator.h"
#include "gps_bz251.h"
#include "ignition.h"
#include "lis3dsh.h"

static const char *TAG = "ALARM";

#define ALARM_QUEUE_LEN    16
#define NOTIFY_QUEUE_LEN   8
#define NET_RETRY_MS       60000   /* Retry every 60 s when the network is lost while awake */
#define SMS_RETRY_MS       60000   /* Retry a failed alarm SMS every 60 s */
#define SMS_RETRY_MAX      10      /* ... at most this many times (~10 min) */
#define EVT_FLUSH_PER_LOOP 4       /* Queued events published per 1 s loop */

/* Requests for notify_task */
typedef enum {
    NOTIFY_ALARM,      /* Alarm: MQTT + SMS + call */
    NOTIFY_STATUS,     /* MQTT status only */
    NOTIFY_SLEEP,      /* Publish "sleep", disconnect MQTT, put modem to sleep */
    NOTIFY_SMS_IN,     /* New SMS (arg = SIM index) */
    NOTIFY_CALL_IN,    /* Owner calling: hang up, reply with location */
    NOTIFY_FALL,       /* Vehicle tipped over: SMS */
} notify_type_t;

typedef struct {
    notify_type_t type;
    fsm_state_t   state;
    fsm_event_t   cause;
    uint32_t      arg;         /* NOTIFY_SLEEP: sleep duration in seconds */
} notify_req_t;

static QueueHandle_t      s_evt_queue    = NULL;
static QueueHandle_t      s_notify_queue = NULL;
static SemaphoreHandle_t  s_sleep_done   = NULL;
static esp_timer_handle_t s_siren_timer  = NULL;
static esp_timer_handle_t s_verify_timer = NULL;

static volatile bool        s_abort_call   = false;           /* DISARM: hang up early */
static volatile fsm_event_t s_last_cause   = FSM_EVT_MOTION;  /* Most recent alarm cause */
static volatile bool        s_verifying    = false;           /* Entry delay running */
static volatile int         s_verify_hits  = 0;
static volatile bool        s_need_pos_sms = false;           /* Alarm raised without GPS fix: send location later */
static volatile uint64_t    s_ack_seq      = 0;               /* Last processed web command */
static const char *volatile s_ack_res      = "";
static volatile bool        s_auto_pending = false;           /* Next ARM is automatic */
static volatile bool        s_auto_armed   = false;           /* Currently auto-armed */
static volatile bool        s_fallen       = false;           /* Vehicle currently tipped over */
static volatile int         s_geo_dist     = -1;              /* Distance from parking spot (m), -1 = unknown */
static volatile bool        s_geo_tripped  = false;           /* Geofence alarm already raised for this arming */
static char                 s_caller[24];                     /* Last caller number */
static char                 s_sms_retry[160];                 /* Alarm SMS that failed (no network), "" = none */
static int                  s_sms_tries    = 0;
static int64_t              s_sms_last_try = 0;
static volatile int64_t     s_last_call_us = 0;

static const uint8_t s_auth_uids[][4] = RFID_AUTH_UIDS;

/* ============================ Utilities =============================== */

static const char *cause_text(fsm_event_t cause)
{
    if (cause == FSM_EVT_IGNITION_ON) return "Khoa dien bi bat";
    if (cause == FSM_EVT_GEOFENCE)    return "Xe bi di chuyen khoi cho do";
    return "Xe bi rung/dat";
}

static evt_cause_t evt_cause_of(fsm_event_t cause)
{
    if (cause == FSM_EVT_IGNITION_ON) return EVT_CAUSE_IGNITION;
    if (cause == FSM_EVT_GEOFENCE)    return EVT_CAUSE_MOVED;
    return EVT_CAUSE_MOTION;
}

/* Great-circle distance between two GPS points (m), haversine */
static double distance_m(double lat1, double lon1, double lat2, double lon2)
{
    const double R = 6371000.0, d2r = M_PI / 180.0;
    double dlat = (lat2 - lat1) * d2r, dlon = (lon2 - lon1) * d2r;
    double a = sin(dlat / 2) * sin(dlat / 2) +
               cos(lat1 * d2r) * cos(lat2 * d2r) * sin(dlon / 2) * sin(dlon / 2);
    return 2 * R * atan2(sqrt(a), sqrt(1 - a));
}

/* Is the number authorized? Compare the last 9 digits so "+84xxxxxxxxx" matches "0xxxxxxxxx" */
static bool phone_match(const char *a, const char *b)
{
    char da[16], db[16];
    int na = 0, nb = 0;
    for (; *a && na < 15; a++) if (isdigit((unsigned char)*a)) da[na++] = *a;
    for (; *b && nb < 15; b++) if (isdigit((unsigned char)*b)) db[nb++] = *b;
    if (na < 9 || nb < 9) return false;
    return memcmp(da + na - 9, db + nb - 9, 9) == 0;
}
static bool phone_authorized(const char *n)
{
    return (PHONE_NUMBER_PRIMARY[0]   && phone_match(n, PHONE_NUMBER_PRIMARY)) ||
           (PHONE_NUMBER_SECONDARY[0] && phone_match(n, PHONE_NUMBER_SECONDARY));
}

static void notify(notify_type_t type, fsm_state_t state, fsm_event_t cause, uint32_t arg)
{
    notify_req_t req = { .type = type, .state = state, .cause = cause, .arg = arg };
    if (xQueueSend(s_notify_queue, &req, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Notify queue full");
    }
}

/* Runs in the esp_timer task: post to the queue only */
static void siren_timeout_cb(void *arg)  { alarm_task_post(FSM_EVT_TIMEOUT); }
static void verify_timeout_cb(void *arg) { alarm_task_post(FSM_EVT_VERIFY_END); }

/* ========================== Alarm task ================================ */

static void verify_cancel(void)
{
    if (!s_verifying) return;
    esp_timer_stop(s_verify_timer);
    s_verifying = false;
    power_busy_clear(PWR_BUSY_VERIFY);
}

static void on_state_change(fsm_state_t prev, fsm_state_t now, fsm_event_t evt)
{
    power_activity();
    if (now != FSM_STATE_ARMED) verify_cancel();

    switch (now) {
    case FSM_STATE_ALARM:
        s_last_cause = evt;
        ESP_LOGE(TAG, "ALARM! (%s)", cause_text(evt));
        power_busy_set(PWR_BUSY_ALARM);
        actuator_siren_on();
        actuator_relay_set(true);               /* Cut ignition/starter */
        actuator_status_led_set(STATUS_LED_BLINK);
        esp_timer_stop(s_siren_timer);
        esp_timer_start_once(s_siren_timer, (uint64_t)ALARM_SIREN_DURATION_MS * 1000);
        s_abort_call = false;
        power_persist_state(now, true);         /* Stay armed and cut after a power loss */
        evt_queue_add(EVT_TYPE_ALARM, evt_cause_of(evt));
        notify(NOTIFY_ALARM, now, evt, 0);
        break;

    case FSM_STATE_DISARMED:
        ESP_LOGI(TAG, "Disarmed");
        esp_timer_stop(s_siren_timer);
        actuator_siren_off();
        actuator_relay_set(false);              /* Restore ignition */
        actuator_status_led_set(STATUS_LED_OFF);
        s_abort_call = true;
        s_need_pos_sms = false;
        s_auto_armed = false;
        s_fallen = false;
        s_geo_tripped = false;
        s_geo_dist = -1;
        power_park_clear();
        power_upright_clear();
        power_persist_state(now, false);
        evt_queue_add(EVT_TYPE_DISARM, EVT_CAUSE_NONE);
        notify(NOTIFY_STATUS, now, evt, 0);
        break;

    case FSM_STATE_ARMED:
        if (prev == FSM_STATE_ALARM) {
            /* Siren timeout: silence siren, keep ignition cut until DISARM */
            ESP_LOGI(TAG, "Siren timeout, still armed (ignition cut latched)");
            actuator_siren_off();
            power_persist_state(now, true);
        } else {
            s_auto_armed = s_auto_pending;
            s_auto_pending = false;
            /* Parking spot and resting orientation are captured on the next GPS fix / sensor read */
            power_park_clear();
            power_upright_clear();
            s_geo_tripped = false;
            s_geo_dist = -1;
            s_fallen = false;
            if (s_auto_armed) ESP_LOGI(TAG, "Stationary for %d s, AUTO-ARMED", AUTO_ARM_S);
            else              ESP_LOGI(TAG, "Armed");
            if (ignition_is_on()) ESP_LOGW(TAG, "Armed while ignition is ON");
            power_persist_state(now, false);
            evt_queue_add(EVT_TYPE_ARM, EVT_CAUSE_NONE);
        }
        actuator_status_led_set(STATUS_LED_ON);
        /* arg = 1: also send an "auto-armed" SMS */
        notify(NOTIFY_STATUS, now, evt, (prev != FSM_STATE_ALARM && s_auto_armed && AUTO_ARM_SMS) ? 1 : 0);
        break;
    }
}

static void run_fsm(fsm_event_t evt)
{
    fsm_state_t prev = fsm_get_state();
    fsm_state_t now  = fsm_handle_event(evt);
    if (now != prev) on_state_change(prev, now, evt);
}

static void start_verify(int ms)
{
    s_verifying = true;
    s_verify_hits = 0;
    power_busy_set(PWR_BUSY_VERIFY);
    actuator_status_led_set(STATUS_LED_SLOW);
    esp_timer_start_once(s_verify_timer, (uint64_t)ms * 1000);
}

/* Wake button opens an RFID window only. Vibration inside the window is still
 * counted, so pressing the button and pushing the bike away still alarms. */
static void handle_button(void)
{
    if (fsm_get_state() != FSM_STATE_ARMED || s_verifying) return;
    start_verify(WAKE_BUTTON_WINDOW_MS);
    ESP_LOGW(TAG, "Wake button: present card within %d s to disarm", WAKE_BUTTON_WINDOW_MS / 1000);
}

/* Find vehicle: short beeps + LED blink in a separate task so alarm_task is not blocked */
static void find_task(void *arg)
{
    ESP_LOGI(TAG, "Find vehicle");
    actuator_status_led_set(STATUS_LED_BLINK);
    for (int i = 0; i < FIND_BEEPS && fsm_get_state() != FSM_STATE_ALARM; i++) {
        actuator_siren_on();
        vTaskDelay(pdMS_TO_TICKS(FIND_BEEP_MS));
        actuator_siren_off();
        vTaskDelay(pdMS_TO_TICKS(FIND_BEEP_MS));
    }
    vTaskDelay(pdMS_TO_TICKS(3000));
    fsm_state_t st = fsm_get_state();
    if (st != FSM_STATE_ALARM)   /* Restore LED to the current state */
        actuator_status_led_set(st == FSM_STATE_ARMED ? (s_verifying ? STATUS_LED_SLOW : STATUS_LED_ON)
                                                      : STATUS_LED_OFF);
    vTaskDelete(NULL);
}

/* Vibration while armed starts the entry delay (see ENTRY_DELAY_MS) */
static void handle_motion_raw(void)
{
    if (fsm_get_state() != FSM_STATE_ARMED) return;
    if (ENTRY_DELAY_MS <= 0) { run_fsm(FSM_EVT_MOTION); return; }

    if (!s_verifying) {
        start_verify(ENTRY_DELAY_MS);
        ESP_LOGW(TAG, "Vibration while armed, waiting %d s for card", ENTRY_DELAY_MS / 1000);
    } else {
        s_verify_hits++;
        ESP_LOGW(TAG, "Vibration continues (%d)", s_verify_hits);
    }
}

static void handle_verify_end(void)
{
    if (!s_verifying) return;
    s_verifying = false;
    power_busy_clear(PWR_BUSY_VERIFY);
    if (fsm_get_state() != FSM_STATE_ARMED) return;

    if (s_verify_hits >= MOTION_CONFIRM_HITS) {
        run_fsm(FSM_EVT_MOTION);
    } else {
        ESP_LOGI(TAG, "Single impact and no card: ignored (false-alarm filter)");
        actuator_status_led_set(STATUS_LED_ON);
    }
}

static void alarm_task(void *arg)
{
    fsm_event_t evt;
    for (;;) {
        if (xQueueReceive(s_evt_queue, &evt, portMAX_DELAY) != pdTRUE) continue;
        if (evt == FSM_EVT_MOTION_RAW)  { handle_motion_raw();  continue; }
        if (evt == FSM_EVT_VERIFY_END)  { handle_verify_end();  continue; }
        if (evt == FSM_EVT_BUTTON)      { handle_button();      continue; }
        if (evt == FSM_EVT_FIND) {
            if (fsm_get_state() != FSM_STATE_ALARM) xTaskCreate(find_task, "find", 3072, NULL, 4, NULL);
            continue;
        }
        run_fsm(evt);
    }
}

/* ========================== Notify task (modem) ====================== */

/* Awake: report fast during alarm / after theft (cut latched), slowly otherwise */
static uint32_t publish_period_s(fsm_state_t state)
{
    if (ota_is_active()) return 30;    /* Update remaining OTA window on the dashboard */
    return (state == FSM_STATE_ALARM || power_alarm_latched()) ? MQTT_PERIOD_ALARM_S
                                                               : MQTT_PERIOD_IDLE_S;
}

/*
 * Status JSON (retained so the dashboard shows the last message immediately):
 *  state, cause, ign, lt (ignition cut latched), csq, up (uptime s), per (report period),
 *  ts (Unix UTC, 0 = unknown), pwr ("awake"/"sleep"), nw (s until next wake-up),
 *  wk (wake reason), fw, ota, vb (battery mV, optional), ack/res (processed web command),
 *  fix, lat, lon, spd (km/h), sats
 */
static void build_status_json(char *buf, size_t len, fsm_state_t state, uint32_t sleep_s)
{
    int csq = -1, ber = 0;
    modem_get_signal_quality(&csq, &ber);

    const char *cause = "";
    if (state == FSM_STATE_ALARM)
        cause = (s_last_cause == FSM_EVT_IGNITION_ON) ? "IGNITION" :
                (s_last_cause == FSM_EVT_GEOFENCE)    ? "MOVED"    : "MOTION";

    int n = snprintf(buf, len,
        "{\"state\":\"%s\",\"cause\":\"%s\",\"ign\":%s,\"lt\":%s,\"csq\":%d,"
        "\"up\":%lu,\"per\":%lu,\"ts\":%lu,\"pwr\":\"%s\",\"nw\":%lu,\"wk\":\"%s\","
        "\"fw\":\"%s\",\"ota\":%s,\"aa\":%s,\"rr\":\"%s\",\"rc\":%lu",
        fsm_state_name(state), cause, ignition_is_on() ? "true" : "false",
        power_alarm_latched() ? "true" : "false", csq,
        (unsigned long)(esp_timer_get_time() / 1000000),
        (unsigned long)publish_period_s(state), (unsigned long)gps_get_epoch(),
        sleep_s ? "sleep" : "awake", (unsigned long)sleep_s, power_wake_name(),
        FW_VERSION, ota_is_active() ? "true" : "false", s_auto_armed ? "true" : "false",
        power_reset_reason(), (unsigned long)power_reset_count());
    if (n < (int)len)
        n += snprintf(buf + n, len - n, ",\"slept\":%lu,\"btn_off\":%s,\"ign_off\":%s,\"mr\":%lu",
                      (unsigned long)power_last_sleep_s(), power_button_disabled() ? "true" : "false",
                      power_ign_wake_disabled() ? "true" : "false", (unsigned long)modem_reboot_count());

    if (n < (int)len) n += snprintf(buf + n, len - n, ",\"fall\":%s,\"evq\":%u",
                                    s_fallen ? "true" : "false", (unsigned)evt_queue_count());
    double plat, plon;
    if (n < (int)len && power_park_get(&plat, &plon))
        n += snprintf(buf + n, len - n, ",\"pk\":[%.6f,%.6f],\"dist\":%d", plat, plon, s_geo_dist);

    /* OTA active: include AP details so the dashboard can show the upload link.
     * The AP password is never published: the status topic is on a public broker. */
    if (ota_is_active() && n < (int)len)
        n += snprintf(buf + n, len - n,
                      ",\"ota_ssid\":\"%s\",\"ota_url\":\"http://192.168.4.1\",\"ota_left\":%d",
                      OTA_AP_SSID, ota_seconds_left());

    int vb = power_battery_mv();
    if (vb > 0 && n < (int)len) n += snprintf(buf + n, len - n, ",\"vb\":%d", vb);
    if (s_ack_seq && n < (int)len)
        n += snprintf(buf + n, len - n, ",\"ack\":%llu,\"res\":\"%s\"",
                      (unsigned long long)s_ack_seq, s_ack_res);

    gps_data_t g;
    if (n < (int)len && gps_has_fix() && gps_get_data(&g) == ESP_OK) {
        snprintf(buf + n, len - n, ",\"fix\":true,\"lat\":%.6f,\"lon\":%.6f,\"spd\":%.1f,\"sats\":%d}",
                 g.latitude, g.longitude, g.speed_knots * 1.852f, g.satellites);
    } else if (n < (int)len) {
        snprintf(buf + n, len - n, ",\"fix\":false}");
    }
}

static void publish_status_ex(fsm_state_t state, uint32_t sleep_s)
{
    if (!modem_mqtt_is_connected()) return;
    char json[720];
    build_status_json(json, sizeof(json), state, sleep_s);
    if (modem_mqtt_publish_ex(MQTT_TOPIC_STATUS, json, 1, true) == ESP_OK) {
        ESP_LOGI(TAG, "MQTT -> %s", json);
    }
}
static void publish_status(fsm_state_t state) { publish_status_ex(state, 0); }

/* Queued security event -> tracker/<id>/event (QoS 1, not retained) */
static bool publish_event(const char *json)
{
    if (!modem_mqtt_is_connected()) return false;
    if (modem_mqtt_publish_ex(MQTT_TOPIC_EVENT, json, 1, false) != ESP_OK) return false;
    ESP_LOGI(TAG, "MQTT event -> %s", json);
    return true;
}

/* -------------------- Web commands -------------------- */

/* Extract a string / number value from flat JSON (sufficient for short web commands) */
static bool json_str(const char *js, const char *key, char *out, size_t n)
{
    char pat[16];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(js, pat);
    if (!p || !(p = strchr(p + strlen(pat), ':'))) return false;
    while (*++p == ' ') {}
    if (*p != '"') return false;
    size_t i = 0;
    for (p++; *p && *p != '"' && i + 1 < n; p++) out[i++] = *p;
    out[i] = '\0';
    return true;
}

static uint64_t json_u64(const char *js, const char *key)
{
    char pat[16];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(js, pat);
    if (!p || !(p = strchr(p + strlen(pat), ':'))) return 0;
    return strtoull(p + 1, NULL, 10);
}

static void ota_task(void *arg)
{
    if (ota_start("web command") == ESP_OK) alarm_request_status();   /* Dashboard shows the upload link immediately */
    vTaskDelete(NULL);
}

/* Execute a command and return the result for the dashboard: "ok" / "pin" (wrong PIN) / "bad" (unknown) */
static const char *exec_cmd(const char *cmd, const char *pin)
{
    bool need_pin = strcmp(cmd, "LOCATE") != 0;
    if (need_pin && MQTT_CMD_PIN[0] && strcmp(pin, MQTT_CMD_PIN) != 0) {
        ESP_LOGW(TAG, "Command %s: wrong PIN", cmd);
        return "pin";
    }
    if (strcmp(cmd, "ARM") == 0)         alarm_task_post(FSM_EVT_ARM);
    else if (strcmp(cmd, "DISARM") == 0) alarm_task_post(FSM_EVT_DISARM);
    else if (strcmp(cmd, "LOCATE") == 0) { /* Status is published right below */ }
    else if (strcmp(cmd, "OTA") == 0)    xTaskCreate(ota_task, "ota_start", 8192, NULL, 4, NULL);
    else if (strcmp(cmd, "FIND") == 0)   alarm_task_post(FSM_EVT_FIND);
    else if (strcmp(cmd, "SLEEP") == 0) {
        if (!power_request_sleep()) { ESP_LOGW(TAG, "Cannot sleep: ignition on / alarm / OTA"); return "busy"; }
        ESP_LOGI(TAG, "Sleep requested from web");
    }
    else return "bad";
    return "ok";
}

/*
 * Web command (retained, with seq so a sleeping device still receives it exactly once):
 *   {"seq":1730000000000,"cmd":"ARM|DISARM|LOCATE|OTA","pin":"<pin>"}
 * Legacy text "ARM:<pin>", "DISARM:<pin>", "LOCATE" is still accepted.
 * Runs in the modem RX task: no AT commands here, post to a queue only.
 */
static void mqtt_cmd_cb(const char *topic, const char *payload, int len)
{
    char cmd[12] = "", pin[20] = "";
    uint64_t seq = 0;

    if (len > 0 && payload[0] == '{') {
        seq = json_u64(payload, "seq");
        json_str(payload, "cmd", cmd, sizeof(cmd));
        json_str(payload, "pin", pin, sizeof(pin));
        if (!seq || !cmd[0]) return;
        if (seq <= power_cmd_seq()) {
            ESP_LOGD(TAG, "Stale retained command (seq %llu), ignored", (unsigned long long)seq);
            return;
        }
    } else {
        const char *colon = memchr(payload, ':', len);
        int clen = colon ? (int)(colon - payload) : len;
        if (clen <= 0 || clen >= (int)sizeof(cmd)) return;
        memcpy(cmd, payload, clen);
        if (colon) {
            int plen = len - clen - 1;
            if (plen >= (int)sizeof(pin)) plen = sizeof(pin) - 1;
            memcpy(pin, colon + 1, plen);
        }
    }

    power_activity();
    const char *res;
    uint32_t now_s = gps_get_epoch();
    if (seq && now_s && seq / 1000 + CMD_MAX_AGE_S < now_s) {
        ESP_LOGW(TAG, "Command %s too old, ignored", cmd);
        res = "old";
    } else {
        ESP_LOGI(TAG, "Web command: %s", cmd);
        res = exec_cmd(cmd, pin);
    }
    if (seq) {
        power_set_cmd_seq(seq);
        s_ack_res = res;
        s_ack_seq = seq;
    }
    notify(NOTIFY_STATUS, fsm_get_state(), FSM_EVT_ARM, 0);   /* Acknowledge to the dashboard */
}

/* -------------------- Incoming SMS / call -------------------- */

/* Reply: state + location (GSM charset, <= 160 chars) */
static void build_reply(char *buf, size_t len)
{
    static const char *st_txt[] = { "DISARMED", "ARMED", "ALARM" };
    fsm_state_t st = fsm_get_state();
    int n = snprintf(buf, len, "TRACKER: %s. Ignition %s.%s", st_txt[st],
                     ignition_is_on() ? "ON" : "off", s_fallen ? " TIPPED OVER!" : "");
    int vb = power_battery_mv();
    if (vb > 0) n += snprintf(buf + n, len - n, " Batt %d.%02dV.", vb / 1000, (vb % 1000) / 10);

    char link[80];
    double lat, lon;
    uint32_t ep;
    if (gps_make_maps_link(link, sizeof(link)) == ESP_OK) {
        snprintf(buf + n, len - n, " %s", link);
    } else if (power_last_fix(&lat, &lon, &ep)) {
        snprintf(buf + n, len - n, " Last fix: https://maps.google.com/?q=%.6f,%.6f", lat, lon);
    } else {
        snprintf(buf + n, len - n, " No GPS fix.");
    }
}

static void reply_to(const char *number)
{
    char sms[160];
    build_reply(sms, sizeof(sms));
    modem_send_sms(number, sms);
}

/* True if t is exactly kw or kw followed by a space-separated argument */
static bool cmd_is(const char *t, const char *kw)
{
    size_t n = strlen(kw);
    return strncmp(t, kw, n) == 0 && (t[n] == ' ' || t[n] == '\0');
}

/* Handle one SMS (runs in notify_task, AT allowed) */
static void handle_sms_text(const char *number, const char *text)
{
    if (!SMS_CMD_ENABLE) return;
    if (!phone_authorized(number)) { ESP_LOGW(TAG, "SMS from unknown number %s, ignored", number); return; }
    power_activity();

    /* Normalize: upper case, trim */
    char t[48];
    size_t i = 0;
    while (*text == ' ') text++;
    for (; *text && i + 1 < sizeof(t); text++) t[i++] = (char)toupper((unsigned char)*text);
    while (i && t[i - 1] == ' ') i--;
    t[i] = '\0';

    char pin[20] = "";
    const char *sp = strchr(t, ' ');
    if (sp) { strlcpy(pin, sp + 1, sizeof(pin)); }
    bool pin_ok = !MQTT_CMD_PIN[0] || strcmp(pin, MQTT_CMD_PIN) == 0;

    /* English keywords; legacy Vietnamese keywords kept as aliases */
    if (cmd_is(t, "LOCATE") || cmd_is(t, "VITRI") || strcmp(t, "?") == 0) {
        reply_to(number);
    } else if (cmd_is(t, "ARM") || cmd_is(t, "BAT")) {
        if (!pin_ok) { modem_send_sms(number, "TRACKER: wrong PIN."); return; }
        alarm_task_post(FSM_EVT_ARM);
        modem_send_sms(number, "TRACKER: armed.");
    } else if (cmd_is(t, "DISARM") || cmd_is(t, "TAT")) {
        if (!pin_ok) { modem_send_sms(number, "TRACKER: wrong PIN."); return; }
        alarm_task_post(FSM_EVT_DISARM);
        modem_send_sms(number, "TRACKER: disarmed.");
    } else if (cmd_is(t, "FIND") || cmd_is(t, "TIMXE")) {
        alarm_task_post(FSM_EVT_FIND);
    } else {
        modem_send_sms(number, "TRACKER commands: LOCATE | ARM <pin> | DISARM <pin> | FIND");
    }
}

/* Runs in the modem rx_task: post to the queue only */
static void on_sms_index(int idx) { notify(NOTIFY_SMS_IN, fsm_get_state(), FSM_EVT_ARM, (uint32_t)idx); }

static void on_ring(const char *number)
{
    if (!CALL_LOCATE_ENABLE || !phone_authorized(number)) return;
    int64_t now = esp_timer_get_time();
    if (now - s_last_call_us < 20000000) return;      /* One call produces several RINGs */
    s_last_call_us = now;
    strlcpy(s_caller, number, sizeof(s_caller));
    notify(NOTIFY_CALL_IN, fsm_get_state(), FSM_EVT_ARM, 0);
}

/* -------------------- Geofence + tip-over (1 Hz from notify_task) -------------------- */
static void check_geofence(void)
{
    static int over = 0, tick = 0;
    if (GEOFENCE_M <= 0 || ++tick < 5) return;        /* Check every 5 s */
    tick = 0;
    fsm_state_t st = fsm_get_state();
    if (st == FSM_STATE_DISARMED) { over = 0; return; }

    gps_data_t g;
    if (!gps_has_fix() || gps_get_data(&g) != ESP_OK || g.satellites < GEOFENCE_MIN_SATS) return;

    double plat, plon;
    if (!power_park_get(&plat, &plon)) {
        power_park_set(g.latitude, g.longitude);
        ESP_LOGI(TAG, "Parking spot stored: %.6f, %.6f", g.latitude, g.longitude);
        s_geo_dist = 0;
        return;
    }
    int d = (int)distance_m(plat, plon, g.latitude, g.longitude);
    s_geo_dist = d;
    if (st != FSM_STATE_ARMED || s_geo_tripped) return;
    if (d > GEOFENCE_M) {
        if (++over >= 3) {                           /* 3 consecutive readings: not GPS drift */
            ESP_LOGE(TAG, "Vehicle %d m from parking spot (> %d m)", d, GEOFENCE_M);
            s_geo_tripped = true;
            over = 0;
            alarm_task_post(FSM_EVT_GEOFENCE);
        }
    } else {
        over = 0;
    }
}

static void check_fall(void)
{
    static int cnt = 0;
    if (FALL_ANGLE_DEG <= 0 || !lis3dsh_is_ready() || fsm_get_state() == FSM_STATE_DISARMED) {
        cnt = 0;
        return;
    }
    int16_t a[3];
    if (lis3dsh_read_accel(&a[0], &a[1], &a[2]) != ESP_OK) return;

    int16_t r[3];
    if (!power_upright_get(r)) { power_upright_set(a); return; }   /* Orientation at arming */

    double dot = (double)a[0] * r[0] + (double)a[1] * r[1] + (double)a[2] * r[2];
    double na = sqrt((double)a[0] * a[0] + (double)a[1] * a[1] + (double)a[2] * a[2]);
    double nr = sqrt((double)r[0] * r[0] + (double)r[1] * r[1] + (double)r[2] * r[2]);
    if (na < 300 || nr < 300) return;                /* Free fall / strong vibration: drop sample */
    double deg = acos(fmax(-1.0, fmin(1.0, dot / (na * nr)))) * 180.0 / M_PI;

    if (!s_fallen) {
        cnt = (deg > FALL_ANGLE_DEG) ? cnt + 1 : 0;
        if (cnt >= 3) {
            s_fallen = true;
            cnt = 0;
            ESP_LOGE(TAG, "VEHICLE TIPPED OVER (tilt %.0f deg)", deg);
            notify(NOTIFY_FALL, fsm_get_state(), FSM_EVT_ARM, 0);
        }
    } else {
        cnt = (deg < FALL_ANGLE_DEG - 15) ? cnt + 1 : 0;   /* 15 deg hysteresis against repeated alerts */
        if (cnt >= 3) { s_fallen = false; cnt = 0; ESP_LOGI(TAG, "Vehicle upright again"); }
    }
}

/* Network registration + MQTT. Returns true when MQTT is ready. */
static bool net_connect(void)
{
    modem_recover_if_rebooted();        /* Modem rebooted: reconfigure first */
    if (!modem_is_alive()) return false;
    if (modem_wait_network(MODEM_APN, MODEM_NET_TIMEOUT_MS) != ESP_OK) return false;

    char imei[20] = "unknown";
    modem_get_imei(imei, sizeof(imei));
    char client_id[40];
    snprintf(client_id, sizeof(client_id), "%s-%s", MQTT_DEVICE_ID, imei);

    modem_mqtt_set_keepalive(MQTT_KEEPALIVE_S);
    if (modem_mqtt_connect(MQTT_BROKER_URI, client_id) != ESP_OK) return false;
    /* Subscribing makes the broker deliver any retained command sent while asleep */
    modem_mqtt_subscribe(MQTT_TOPIC_CMD, 1, mqtt_cmd_cb);
    publish_status(fsm_get_state());
    return true;
}

/* Ring for ALARM_CALL_RING_MS then hang up; DISARM hangs up immediately */
static void call_and_hangup(const char *number)
{
    if (!number[0] || s_abort_call) return;
    if (modem_call(number) != ESP_OK) return;

    for (int t = 0; t < ALARM_CALL_RING_MS && !s_abort_call; t += 200) {
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    modem_hangup();
}

/* Returns false if the SMS to the primary number failed (e.g. no network) */
static bool send_sms_all(const char *sms)
{
    bool ok = true;
    if (PHONE_NUMBER_PRIMARY[0]) ok = modem_send_sms(PHONE_NUMBER_PRIMARY, sms) == ESP_OK;
    else ESP_LOGW(TAG, "PHONE_NUMBER_PRIMARY not set, skipping SMS/call");
    if (PHONE_NUMBER_SECONDARY[0]) modem_send_sms(PHONE_NUMBER_SECONDARY, sms);
    return ok;
}

/* Keep an alarm SMS that could not be sent and retry it from notify_task */
static void sms_retry_set(const char *sms)
{
    strlcpy(s_sms_retry, sms, sizeof(s_sms_retry));
    s_sms_tries = 0;
    s_sms_last_try = esp_timer_get_time();
    ESP_LOGW(TAG, "Alarm SMS failed, will retry every %d s", SMS_RETRY_MS / 1000);
}

static void handle_alarm(const notify_req_t *req)
{
    /* 1. MQTT first (fast) */
    if (!modem_mqtt_is_connected()) net_connect();
    publish_status(req->state);

    /* 2. SMS with Google Maps link (GSM charset) */
    char link[80], sms[160];
    double lat, lon;
    uint32_t ep;
    s_need_pos_sms = false;
    if (gps_make_maps_link(link, sizeof(link)) == ESP_OK) {
        snprintf(sms, sizeof(sms), "CANH BAO CHONG TROM! %s. Vi tri: %s", cause_text(req->cause), link);
    } else if (power_last_fix(&lat, &lon, &ep)) {
        /* Just woke, no fix yet: send parking location now, follow up once fixed */
        snprintf(sms, sizeof(sms),
                 "CANH BAO CHONG TROM! %s. Vi tri luc do: https://maps.google.com/?q=%.6f,%.6f",
                 cause_text(req->cause), lat, lon);
        s_need_pos_sms = true;
    } else {
        snprintf(sms, sizeof(sms), "CANH BAO CHONG TROM! %s. Chua co vi tri GPS.", cause_text(req->cause));
        s_need_pos_sms = true;
    }
    if (!send_sms_all(sms)) sms_retry_set(sms);
    else s_sms_retry[0] = '\0';

    /* 3. Voice call */
    call_and_hangup(PHONE_NUMBER_PRIMARY);
    power_busy_clear(PWR_BUSY_ALARM);
}

static void handle_sleep(const notify_req_t *req)
{
    if (modem_mqtt_is_connected()) {
        publish_status_ex(fsm_get_state(), req->arg);  /* Tell the dashboard the device is sleeping and when it wakes */
        modem_mqtt_disconnect();
    }
    if (modem_sleep() != ESP_OK) {
        ESP_LOGW(TAG, "DTR not wired (MODEM_DTR_PIN = -1): modem stays awake while the ESP32 sleeps");
    }
    xSemaphoreGive(s_sleep_done);
    vTaskDelay(portMAX_DELAY);      /* ESP32 is about to deep sleep: nothing else to do */
}

static void notify_task(void *arg)
{
    const int64_t t_boot = esp_timer_get_time();
    power_busy_set(PWR_BUSY_NET);
    if (power_wake_source() == WAKE_TIMER) power_busy_set(PWR_BUSY_GPS);

    modem_set_dtr_pin(MODEM_DTR_PIN);          /* DTR low wakes the modem */
    esp_err_t err = modem_init(MODEM_UART_TX_PIN, MODEM_UART_RX_PIN,
                               MODEM_UART_NUM, MODEM_UART_BAUDRATE,
                               MODEM_PWRKEY_PIN, MODEM_PWRKEY_ACTIVE_LEVEL);
    modem_set_ring_callback(on_ring);
    modem_set_sms_callback(on_sms_index);
    if (err == ESP_OK) {
        net_connect();
        /* SMS received during deep sleep are stored on the SIM: process now */
        if (SMS_CMD_ENABLE) modem_sms_read_unread(handle_sms_text);
    } else {
        ESP_LOGE(TAG, "Modem init FAILED, will retry");
    }

    notify_req_t req;
    int64_t last_pub = esp_timer_get_time(), last_try = last_pub, t_conn = 0;
    bool fix_published = false;

    for (;;) {
        if (xQueueReceive(s_notify_queue, &req, pdMS_TO_TICKS(1000)) == pdTRUE) {
            switch (req.type) {
            case NOTIFY_ALARM:  handle_alarm(&req); break;
            case NOTIFY_STATUS:
                publish_status(req.state);
                if (req.arg == 1) send_sms_all("Xe da dung yen, he thong da TU BAT chong trom.");
                break;
            case NOTIFY_SLEEP:  handle_sleep(&req); break;
            case NOTIFY_SMS_IN: modem_sms_read((int)req.arg, handle_sms_text); break;
            case NOTIFY_CALL_IN:
                vTaskDelay(pdMS_TO_TICKS(1500));
                modem_hangup();
                ESP_LOGI(TAG, "Call from %s: replying with state + location", s_caller);
                reply_to(s_caller);
                break;
            case NOTIFY_FALL: {
                evt_queue_add(EVT_TYPE_FALL, EVT_CAUSE_NONE);
                char sms[160], body[128];
                build_reply(body, sizeof(body));
                snprintf(sms, sizeof(sms), "WARNING: VEHICLE TIPPED OVER! %s", body + 9);  /* strip "TRACKER: " */
                send_sms_all(sms);
                publish_status(fsm_get_state());
                break;
            }
            }
            last_pub = esp_timer_get_time();
            continue;
        }

        /* Modem rebooted mid-session (brown-out): reconfigure and reconnect MQTT */
        if (modem_recover_if_rebooted() && modem_reboot_count() <= 3)
            last_try = -(int64_t)NET_RETRY_MS * 1000;      /* Immediate retry (max 3) */

        int64_t now = esp_timer_get_time();
        check_geofence();
        check_fall();
        bool connected = modem_mqtt_is_connected();
        if (connected && !t_conn) t_conn = now;

        /* Network work for this wake cycle done: connected and retained command checked, or NET_WAIT_S elapsed */
        if ((connected && now - t_conn >= (int64_t)CMD_WAIT_S * 1000000) ||
            now - t_boot >= (int64_t)NET_WAIT_S * 1000000) {
            power_busy_clear(PWR_BUSY_NET);
        }

        /* First fix after wake-up: publish location immediately */
        if (!fix_published && connected && gps_has_fix()) {
            publish_status(fsm_get_state());
            fix_published = true;
            last_pub = now;
        }
        if (fix_published || now - t_boot >= (int64_t)HEARTBEAT_GPS_WAIT_S * 1000000) {
            power_busy_clear(PWR_BUSY_GPS);
        }

        /* Alarm without fix: send the location SMS once fixed */
        if (s_need_pos_sms && gps_has_fix()) {
            char link[80], sms[160];
            if (gps_make_maps_link(link, sizeof(link)) == ESP_OK) {
                snprintf(sms, sizeof(sms), "CAP NHAT VI TRI XE: %s", link);
                send_sms_all(sms);
            }
            s_need_pos_sms = false;
        }

        /* Alarm SMS that failed while out of coverage: retry */
        if (s_sms_retry[0] && now - s_sms_last_try >= (int64_t)SMS_RETRY_MS * 1000) {
            s_sms_last_try = now;
            if (send_sms_all(s_sms_retry)) {
                ESP_LOGI(TAG, "Alarm SMS delivered on retry %d", s_sms_tries + 1);
                s_sms_retry[0] = '\0';
            } else if (++s_sms_tries >= SMS_RETRY_MAX) {
                ESP_LOGE(TAG, "Alarm SMS dropped after %d retries (event kept in MQTT queue)", SMS_RETRY_MAX);
                s_sms_retry[0] = '\0';
            }
        }

        /* Store-and-forward: deliver events queued while the network was down */
        if (connected && evt_queue_count()) {
            if (evt_queue_flush(publish_event, EVT_FLUSH_PER_LOOP) > 0) last_pub = esp_timer_get_time();
        }

        if (!connected) {
            if (now - last_try >= (int64_t)NET_RETRY_MS * 1000) {
                last_try = now;
                if (net_connect()) last_pub = esp_timer_get_time();
            }
            continue;
        }

        fsm_state_t st = fsm_get_state();
        if (now - last_pub >= (int64_t)publish_period_s(st) * 1000000) {
            publish_status(st);
            last_pub = now;
        }
    }
}

/* ============================ Public API ============================== */

void alarm_task_start(fsm_state_t initial, bool latched)
{
    s_evt_queue    = xQueueCreate(ALARM_QUEUE_LEN, sizeof(fsm_event_t));
    s_notify_queue = xQueueCreate(NOTIFY_QUEUE_LEN, sizeof(notify_req_t));
    s_sleep_done   = xSemaphoreCreateBinary();
    configASSERT(s_evt_queue && s_notify_queue && s_sleep_done);

    const esp_timer_create_args_t siren = { .callback = siren_timeout_cb,  .name = "siren" };
    const esp_timer_create_args_t verify = { .callback = verify_timeout_cb, .name = "verify" };
    ESP_ERROR_CHECK(esp_timer_create(&siren, &s_siren_timer));
    ESP_ERROR_CHECK(esp_timer_create(&verify, &s_verify_timer));

    evt_queue_init();
    fsm_init();
    if (initial != FSM_STATE_DISARMED) fsm_restore(initial);
    if (initial == FSM_STATE_ARMED) actuator_status_led_set(STATUS_LED_ON);
    if (latched) {
        actuator_relay_set(true);               /* Theft not yet disarmed: keep ignition cut */
        ESP_LOGW(TAG, "Ignition cut latched (previous alarm not cleared by card)");
    }

    xTaskCreatePinnedToCore(alarm_task,  "alarm",  6144, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(notify_task, "notify", 10240, NULL, 4, NULL, 1);
    ESP_LOGI(TAG, "Alarm task started");
}

void alarm_prepare_sleep(uint32_t sleep_s)
{
    xSemaphoreTake(s_sleep_done, 0);
    notify(NOTIFY_SLEEP, fsm_get_state(), FSM_EVT_ARM, sleep_s);
    if (xSemaphoreTake(s_sleep_done, pdMS_TO_TICKS(25000)) != pdTRUE) {
        ESP_LOGW(TAG, "Modem sleep preparation timed out (25 s), sleeping anyway");
    }
}

/* ------------------------------------------------------------------ */
QueueHandle_t alarm_task_get_queue(void)
{
    return s_evt_queue;
}

bool alarm_task_post(fsm_event_t evt)
{
    if (!s_evt_queue) return false;
    return xQueueSend(s_evt_queue, &evt, 0) == pdTRUE;
}

/* ============================ Driver callbacks ======================== */

void alarm_on_rfid(uint8_t *uid, uint8_t uid_len)
{
    power_activity();
    if (uid_len < 4) return;

    for (size_t i = 0; i < sizeof(s_auth_uids) / sizeof(s_auth_uids[0]); i++) {
        static const uint8_t zero[4] = {0};
        if (memcmp(s_auth_uids[i], zero, 4) == 0) continue;   /* Empty slot {0,0,0,0} */
        if (memcmp(uid, s_auth_uids[i], 4) == 0) {
            /* Valid card: DISARMED -> ARM; ARMED / entry delay / ALARM -> DISARM */
            alarm_task_post(fsm_get_state() == FSM_STATE_DISARMED ? FSM_EVT_ARM : FSM_EVT_DISARM);
            return;
        }
    }
    ESP_LOGW(TAG, "Unknown card %02X%02X%02X%02X, ignored", uid[0], uid[1], uid[2], uid[3]);
}

void alarm_on_motion(void)
{
    power_activity();
    /* Post only while armed to avoid flooding the queue */
    if (fsm_get_state() == FSM_STATE_ARMED) alarm_task_post(FSM_EVT_MOTION_RAW);
}

void alarm_on_ignition(bool ignition_on)
{
    power_activity();
    if (ignition_on && fsm_get_state() == FSM_STATE_ARMED) {
        alarm_task_post(FSM_EVT_IGNITION_ON);   /* Ignition ON while armed: alarm immediately */
    }
}

void alarm_auto_arm(void)
{
    if (fsm_get_state() != FSM_STATE_DISARMED) return;
    s_auto_pending = true;
    alarm_task_post(FSM_EVT_ARM);
}

void alarm_request_status(void)
{
    if (s_notify_queue) notify(NOTIFY_STATUS, fsm_get_state(), FSM_EVT_ARM, 0);
}
