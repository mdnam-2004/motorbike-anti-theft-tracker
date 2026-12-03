/**
 * @file fsm.c
 * @brief ARM / DISARM / ALARM state machine.
 *
 * Transitions:
 *   DISARMED + ARM         -> ARMED
 *   ARMED    + DISARM      -> DISARMED
 *   ARMED    + MOTION      -> ALARM
 *   ARMED    + IGNITION_ON -> ALARM
 *   ARMED    + GEOFENCE    -> ALARM
 *   ALARM    + DISARM      -> DISARMED
 *   ALARM    + TIMEOUT     -> ARMED  (siren off, keep monitoring)
 */

#include "fsm.h"
#include "esp_log.h"

static const char *TAG = "FSM";

static fsm_state_t s_state = FSM_STATE_DISARMED;

/* ------------------------------------------------------------------ */
void fsm_init(void)
{
    s_state = FSM_STATE_DISARMED;
    ESP_LOGI(TAG, "FSM init -> %s", fsm_state_name(s_state));
}

/* ------------------------------------------------------------------ */
void fsm_restore(fsm_state_t state)
{
    s_state = state;
    ESP_LOGI(TAG, "State restored -> %s", fsm_state_name(s_state));
}

/* ------------------------------------------------------------------ */
fsm_state_t fsm_handle_event(fsm_event_t event)
{
    fsm_state_t prev = s_state;

    switch (s_state) {

    /* ---------- DISARMED ---------- */
    case FSM_STATE_DISARMED:
        if (event == FSM_EVT_ARM) {
            s_state = FSM_STATE_ARMED;
        }
        break;

    /* ---------- ARMED ---------- */
    case FSM_STATE_ARMED:
        if (event == FSM_EVT_DISARM) {
            s_state = FSM_STATE_DISARMED;
        } else if (event == FSM_EVT_MOTION || event == FSM_EVT_IGNITION_ON ||
                   event == FSM_EVT_GEOFENCE) {
            s_state = FSM_STATE_ALARM;
        }
        break;

    /* ---------- ALARM ---------- */
    case FSM_STATE_ALARM:
        if (event == FSM_EVT_DISARM) {
            s_state = FSM_STATE_DISARMED;
        } else if (event == FSM_EVT_TIMEOUT) {
            s_state = FSM_STATE_ARMED;  /* Siren off, keep monitoring */
        }
        break;
    }

    if (s_state != prev) {
        ESP_LOGW(TAG, "%s -> %s", fsm_state_name(prev), fsm_state_name(s_state));
    }
    return s_state;
}

/* ------------------------------------------------------------------ */
fsm_state_t fsm_get_state(void)
{
    return s_state;
}

/* ------------------------------------------------------------------ */
const char *fsm_state_name(fsm_state_t state)
{
    switch (state) {
    case FSM_STATE_DISARMED: return "DISARMED";
    case FSM_STATE_ARMED:    return "ARMED";
    case FSM_STATE_ALARM:    return "ALARM";
    default:                 return "UNKNOWN";
    }
}
