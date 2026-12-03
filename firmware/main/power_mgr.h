/**
 * @file power_mgr.h
 * @brief Power management: deep sleep, wake sources and state retention across sleep / power loss.
 *
 * Parked lifecycle (ignition off):
 *   awake -> no pending work and no activity for AWAKE_IDLE_S -> prepare sleep:
 *     LIS3DSH: on-chip state machine monitors vibration (INT1 -> GPIO34)
 *     Modem:   publish "sleep", disconnect MQTT, DTR sleep (network kept)
 *     GPS:     backup mode (ephemeris kept for fast fix)
 *     RC522:   hard power-down (RST = 0)
 *     Relays:  released and latched
 *   -> ESP32 deep sleep. Wake-up on:
 *     ext0  GPIO4  = 0 : ignition on
 *     ext1  GPIO34 = 1 : vibration
 *     timer            : heartbeat (publish position, poll web commands), then sleep again
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "fsm.h"

typedef enum {
    WAKE_POWERON = 0,   /* Power-on, flash, reset */
    WAKE_TIMER,         /* Heartbeat */
    WAKE_MOTION,        /* LIS3DSH INT1 */
    WAKE_IGNITION,      /* Ignition on */
    WAKE_BUTTON,        /* Wake button -> RFID window */
    WAKE_OTHER,
} wake_src_t;

/* Reasons preventing sleep (bit flags) */
#define PWR_BUSY_NET      (1u << 0)   /* Network / heartbeat / waiting for retained command */
#define PWR_BUSY_GPS      (1u << 1)   /* Waiting for a GPS fix to report */
#define PWR_BUSY_VERIFY   (1u << 2)   /* Entry delay running */
#define PWR_BUSY_ALARM    (1u << 3)   /* SMS / call in progress */
#define PWR_BUSY_OTA      (1u << 4)   /* OTA mode */
#define PWR_BUSY_BOOT     (1u << 5)   /* Minimum awake time after power-on */
#define PWR_BUSY_VALIDATE (1u << 6)   /* New image not yet validated (rollback) */

/** Call FIRST in app_main: NVS, release held pins, read wake-up cause */
void        power_boot(void);
/** Start the sleep manager task (after drivers and alarm_task are up) */
void        power_start(void);

wake_src_t  power_wake_source(void);
/** Reset reason of this boot: POWERON/DEEPSLEEP/SW/EXT/BROWNOUT/PANIC/TASK_WDT/INT_WDT/WDT */
const char *power_reset_reason(void);
/** Abnormal resets (brown-out, panic, watchdog) since power-on */
uint32_t    power_reset_count(void);
/** Wake button disabled because a floating pin kept waking the ESP32 */
bool        power_button_disabled(void);
/** Ignition wake (GPIO4) disabled because a noisy pin kept waking the ESP32 */
bool        power_ign_wake_disabled(void);
/** Duration of the last sleep in seconds */
uint32_t    power_last_sleep_s(void);
const char *power_wake_name(void);

/* NVS state (survives power loss): DISARMED/ARMED + ignition-cut latch after an alarm */
fsm_state_t power_saved_state(void);
bool        power_alarm_latched(void);
void        power_persist_state(fsm_state_t state, bool latched);

/* Sequence number of the last processed web command (prevents replay of retained commands) */
uint64_t    power_cmd_seq(void);
void        power_set_cmd_seq(uint64_t seq);

/* Gravity baseline at sleep (lets LIS3DSH detect motion immediately after wake-up) */
bool        power_sleep_baseline(int16_t out[3]);

/* Last GPS position (RTC) used right after wake-up before a new fix */
bool        power_last_fix(double *lat, double *lon, uint32_t *epoch);

/* Parking spot (geofence) and gravity at arming (tip-over detection), stored in RTC */
bool        power_park_get(double *lat, double *lon);
void        power_park_set(double lat, double lon);
void        power_park_clear(void);
bool        power_upright_get(int16_t g[3]);
void        power_upright_set(const int16_t g[3]);
void        power_upright_clear(void);

/** Activity (vibration, card, command, ignition) postpones sleep */
void        power_activity(void);
void        power_busy_set(uint32_t bits);
void        power_busy_clear(uint32_t bits);

/** Web "sleep now". false if ignition on / alarm / OTA */
bool        power_request_sleep(void);

/** Sleep duration (s) for this state, accounting for low battery */
uint32_t    power_sleep_seconds(fsm_state_t state);
/** Battery voltage (mV), -1 if the divider is not fitted */
int         power_battery_mv(void);
