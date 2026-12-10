/**
 * @file app_config.h
 * @brief Board pin map, thresholds, timing and feature switches.
 *
 * Credentials and per-device identifiers live in app_secrets.h (git-ignored,
 * copy app_secrets.h.example). Safe placeholders are used when it is absent.
 *
 * ESP32-WROOM DevKit pin notes:
 *   - GPIO34..39 are input-only with no internal pull-up/down.
 *   - GPIO16/17 are used by PSRAM on WROVER modules (move the modem UART there).
 *   - Pins held or used as wake sources in deep sleep must be RTC GPIOs:
 *     0, 2, 4, 12-15, 25-27, 32-39.
 */

#pragma once

#if defined(__has_include)
#if __has_include("app_secrets.h")
#include "app_secrets.h"
#endif
#endif

#define FW_VERSION "1.4.0"

/* ============================ Secrets (defaults) ===================== */
#ifndef PHONE_NUMBER_PRIMARY
#define PHONE_NUMBER_PRIMARY ""   /* Alert recipient, "" = SMS/call disabled */
#endif
#ifndef PHONE_NUMBER_SECONDARY
#define PHONE_NUMBER_SECONDARY "" /* Optional second recipient */
#endif
#ifndef RFID_AUTH_UIDS
/* Authorized 4-byte card UIDs; read the UID from the log and add it here */
#define RFID_AUTH_UIDS {{0x00, 0x00, 0x00, 0x00}, {0x00, 0x00, 0x00, 0x00}}
#endif
#ifndef OTA_AP_PASS
#define OTA_AP_PASS "change-me-123" /* WPA2 needs >= 8 characters */
#endif
#ifndef MQTT_DEVICE_ID
#define MQTT_DEVICE_ID "tracker-000000" /* Use a hard-to-guess ID on public brokers */
#endif
#ifndef MQTT_CMD_PIN
#define MQTT_CMD_PIN "0000" /* PIN required for ARM/DISARM/OTA commands */
#endif

/* ============================ LTE modem A7682S (UART) ================ */
#define MODEM_UART_NUM 1      /* UART_NUM_1 */
#define MODEM_UART_TX_PIN 17  /* ESP TX -> modem RXD */
#define MODEM_UART_RX_PIN 16  /* ESP RX <- modem TXD */
#define MODEM_UART_BAUDRATE 115200
/* Breakout exposes RI, DTR, RST, TX, RX only; no PWRKEY, module auto-starts on power. */
#define MODEM_PWRKEY_PIN -1
#define MODEM_PWRKEY_ACTIVE_LEVEL 0
/* DTR (e.g. GPIO14): DTR=1 lets the modem sleep while staying registered, so
 * alarms can still send SMS/calls instantly. -1 = not wired, modem always awake. */
#define MODEM_DTR_PIN -1
#define MODEM_APN ""                /* "" = carrier default APN */
#define MODEM_NET_TIMEOUT_MS 60000  /* LTE registration timeout */

/* ============================ GPS BZ-251 (UART) ====================== */
#define GPS_UART_NUM 2          /* UART_NUM_2 */
#define GPS_UART_TX_PIN 26      /* ESP TX -> GPS RX, needed for UBX power commands */
#define GPS_UART_RX_PIN 25      /* ESP RX <- GPS TX */
#define GPS_UART_BAUDRATE 38400 /* Measured with the driver's baud auto-detect */
/* 1 = put the GPS in backup (UBX-RXM-PMREQ, ~0.1 mA) during deep sleep and wake it
 * on boot. 0 = GPS always on (~25 mA). */
#define GPS_BACKUP_ENABLE 0

/* ============================ Accelerometer LIS3DSH (I2C) ============ */
#define ACCEL_I2C_NUM 0           /* I2C_NUM_0 */
#define ACCEL_I2C_SDA_PIN 21
#define ACCEL_I2C_SCL_PIN 22
#define ACCEL_I2C_FREQ_HZ 100000  /* 100 kHz for long jumper wires */
#define ACCEL_I2C_ADDR 0x1E       /* 0x1D if SDO/SEL tied to GND; driver probes both */
#define ACCEL_INT1_PIN 34         /* LIS3DSH INT1 -> deep-sleep wake on vibration */

/* ============================ RFID RC522 (SPI) ======================= */
#define RC522_SPI_HOST 2  /* SPI3_HOST (VSPI) */
#define RC522_PIN_MISO 19
#define RC522_PIN_MOSI 23
#define RC522_PIN_CLK 18
#define RC522_PIN_CS 5
#define RC522_PIN_RST 27  /* Held low in sleep = RC522 hard power-down */

/* ============================ Ignition sense (PC817) ================= */
/* GPIO4 uses the RTC pull-up in sleep; ignition ON pulls it low and wakes the ESP32. */
#define IGNITION_GPIO_PIN 4
#define IGNITION_ACTIVE_LEVEL 0

/* ============================ Actuators (4-channel relay) ============ */
/* CH1: ignition/starter cut on the NC contact, so the vehicle runs normally if
 * the relay is released (including MCU failure or sleep). CH2: 12 V siren, NO. */
#define RELAY_CUT_PIN 33
#define SIREN_RELAY_PIN 32
#define RELAY_ACTIVE_LEVEL 0  /* Active-low relay module */

/* Status LED: GPIO -> 330R -> LED -> GND.
 * Off = DISARMED, on = ARMED, slow blink = waiting for card, fast blink = ALARM. */
#define STATUS_LED_PIN 15

/* ============================ Alarm ================================== */
#define ALARM_SIREN_DURATION_MS 30000 /* Siren time before returning to ARMED (cut kept) */
#define ALARM_CALL_RING_MS 25000      /* Ring time before hang-up */
#define MOTION_THRESHOLD_MG 150       /* Awake: deviation from static baseline (mg) */
#define MOTION_SAMPLES 3              /* Consecutive samples above threshold (20 ms each) */

/* Entry delay: vibration while armed starts a slow-blink window to present the card.
 *   - Valid card within the window -> disarm, no alarm.
 *   - Further vibration (>= MOTION_CONFIRM_HITS) at expiry -> ALARM.
 *   - A single impact -> ignored (false-alarm filter).
 * Needed because the RC522 is off in deep sleep: the owner touches the vehicle to
 * wake it, then presents the card. Ignition ON while armed alarms immediately.
 * 0 = alarm on first vibration. */
#define ENTRY_DELAY_MS 5000
#define MOTION_CONFIRM_HITS 1

/* Auto-arm after AUTO_ARM_S with ignition off and no vibration/card. 0 = disabled. */
#define AUTO_ARM_S 120
#define AUTO_ARM_SMS 0  /* 1 = send an "auto-armed" SMS */

/* Wake button: 3V3 - button - GPIO35, GPIO35 - 10k - GND (no internal pull).
 * Avoid strapping pins 2/12/15. Pressing it during sleep opens a
 * WAKE_BUTTON_WINDOW_MS card window; it never disarms by itself. -1 = unused. */
#define WAKE_BUTTON_GPIO -1
#define WAKE_BUTTON_WINDOW_MS 10000

/* Geofence: while armed, > GEOFENCE_M from the parking spot on 3 consecutive fixes
 * with >= GEOFENCE_MIN_SATS satellites -> ALARM (catches low-vibration theft such
 * as lifting onto a truck). Increase indoors where GPS drifts. 0 = disabled. */
#define GEOFENCE_M 50
#define GEOFENCE_MIN_SATS 5

/* Tip-over: tilt > FALL_ANGLE_DEG from the armed orientation for 3 s -> SMS. 0 = disabled. */
#define FALL_ANGLE_DEG 45

/* SMS / call control, accepted only from PHONE_NUMBER_PRIMARY / SECONDARY:
 *   Call the device              -> hang up, reply with state + location
 *   "LOCATE"                     -> reply with state + location
 *   "ARM <pin>" / "DISARM <pin>" -> arm / disarm
 *   "FIND"                       -> short siren beeps
 * SMS received during deep sleep are kept on the SIM and handled on wake-up. */
#define SMS_CMD_ENABLE 1
#define CALL_LOCATE_ENABLE 1

/* Find vehicle: FIND_BEEPS short siren beeps + LED blink */
#define FIND_BEEPS 2
#define FIND_BEEP_MS 300

/* ============================ Power saving =========================== */
/* 1 = deep sleep enabled (each wake-up restarts app_main).
 * 0 = DEMO mode: never deep sleeps; modem, MQTT, GPS, RFID and accelerometer run
 *     continuously and idling only turns the LED off. Requires a stable supply. */
#define POWER_SAVE_ENABLE 0
#define AWAKE_IDLE_S 30           /* Idle time (ignition off, no alarm, no activity) before sleep */
#define BOOT_AWAKE_S 60           /* Minimum awake time after power-on / flashing */
#define HEARTBEAT_ARMED_S 1800    /* Timer wake-up while armed: report position, poll commands */
#define HEARTBEAT_DISARMED_S 3600 /* Timer wake-up while disarmed */
#define HEARTBEAT_GPS_WAIT_S 45   /* Max GPS fix wait per wake-up */
#define NET_WAIT_S 90             /* Max network + MQTT wait, then sleep again */
#define CMD_WAIT_S 4              /* Wait for a retained web command after connecting */
#define CMD_MAX_AGE_S 21600       /* Drop commands older than 6 h */
#define SLEEP_MOTION_MG 120       /* LIS3DSH wake-up threshold during sleep (mg) */

/* Battery voltage (optional): 12V -> R_TOP -> GPIO36/39 -> R_BOT -> GND.
 * 100k/22k maps 14.4 V to 2.6 V. -1 = not fitted. */
#define VBAT_ADC_GPIO -1
#define VBAT_R_TOP_K 100
#define VBAT_R_BOT_K 22
#define VBAT_LOW_MV 11800 /* Below this: 4x longer heartbeat and dashboard warning */

/* ============================ OTA over WiFi ========================== */
/* Triggered from the dashboard or by holding BOOT for 3 s. The ESP32 starts a
 * SoftAP (OTA_AP_SSID); open http://192.168.4.1 and upload the .bin image. */
#define OTA_AP_SSID "TRACKER-OTA"
#define OTA_TIMEOUT_S 300  /* Leave OTA after 5 min without upload */
#define OTA_BUTTON_GPIO 0  /* DevKit BOOT button */

/* ============================ MQTT =================================== */
#define MQTT_BROKER_URI "tcp://broker.emqx.io:1883"
#define MQTT_TOPIC_STATUS "tracker/" MQTT_DEVICE_ID "/status"
#define MQTT_TOPIC_CMD "tracker/" MQTT_DEVICE_ID "/cmd"
/* Security events (arm/disarm/alarm/tip-over), queued in NVS while offline */
#define MQTT_TOPIC_EVENT "tracker/" MQTT_DEVICE_ID "/event"
#define MQTT_PERIOD_IDLE_S 300  /* Awake, normal: report every 5 min */
#define MQTT_PERIOD_ALARM_S 10  /* ALARM / after theft: every 10 s for tracking */
#define MQTT_KEEPALIVE_S 120
