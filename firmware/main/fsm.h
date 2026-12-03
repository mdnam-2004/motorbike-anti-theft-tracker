/**
 * @file fsm.h
 * @brief ARM / DISARM / ALARM state machine.
 */

#pragma once

#include <stdbool.h>

/**
 * System states
 */
typedef enum {
    FSM_STATE_DISARMED = 0, /* Protection off */
    FSM_STATE_ARMED,        /* Protection on, sensors monitored */
    FSM_STATE_ALARM,        /* Alarm active */
} fsm_state_t;

/**
 * Input events
 */
typedef enum {
    FSM_EVT_ARM,            /* ARM request (RFID, SMS, MQTT) */
    FSM_EVT_DISARM,         /* DISARM request */
    FSM_EVT_MOTION,         /* Confirmed motion */
    FSM_EVT_IGNITION_ON,    /* Ignition turned on while armed */
    FSM_EVT_TIMEOUT,        /* Siren timeout */
    FSM_EVT_GEOFENCE,       /* Vehicle moved beyond GEOFENCE_M while armed */
    /* Events below are pre-processed by alarm_task and never reach the FSM */
    FSM_EVT_MOTION_RAW,     /* Raw vibration -> start entry delay */
    FSM_EVT_VERIFY_END,     /* Entry delay expired -> alarm or ignore */
    FSM_EVT_BUTTON,         /* Wake button -> open RFID window */
    FSM_EVT_FIND,           /* "Find vehicle" -> short beeps, LED blink */
} fsm_event_t;

/**
 * @brief Initialize the FSM in DISARMED.
 */
void fsm_init(void);

/**
 * @brief Restore a saved state (after deep sleep / power loss) without logging a transition.
 */
void fsm_restore(fsm_state_t state);

/**
 * @brief Feed an event and return the new state.
 */
fsm_state_t fsm_handle_event(fsm_event_t event);

/**
 * @brief Current state.
 */
fsm_state_t fsm_get_state(void);

/**
 * @brief State name for logging.
 */
const char *fsm_state_name(fsm_state_t state);
