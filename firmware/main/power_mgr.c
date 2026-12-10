/**
 * @file power_mgr.c
 * @brief Deep sleep, wake-up sources and state retention (see power_mgr.h).
 *
 * POWER_SAVE_ENABLE = 0 (demo mode): never deep sleeps. When the sleep condition
 * is met (AWAKE_IDLE_S idle or a web "sleep" command) only the status LED is
 * turned off; modem/MQTT/GPS/RFID/accelerometer keep running.
 */

#include "power_mgr.h"
#include "alarm_task.h"
#include "app_config.h"
#include "ota_mgr.h"

#include <string.h>
#include <sys/time.h>

#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_attr.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "actuator.h"
#include "gps_bz251.h"
#include "ignition.h"
#include "lis3dsh.h"
#include "rc522.h"

static const char *TAG = "PWR";

#define NVS_NS "tracker"
#define RTC_MAGIC 0xC7A5EE02u /* Bump when rtc_state_t layout changes */
#define LOOP_MS 500
#define VALIDATE_S 15 /* New image healthy for 15 s: mark valid, cancel rollback */
#define BAT_PERIOD_S 60
/* & 63 avoids a negative shift warning when WAKE_BUTTON_GPIO = -1 */
#define BTN_MASK                                                               \
  (WAKE_BUTTON_GPIO >= 0 ? (1ULL << (WAKE_BUTTON_GPIO & 63)) : 0ULL)

/* ============ Data retained across deep sleep (RTC SRAM) ============ */
typedef struct {
  uint32_t magic;
  bool has_base;
  int16_t base[3]; /* Gravity at sleep (mg) */
  bool has_fix;
  double lat, lon;
  uint32_t fix_epoch;  /* Unix time of the position, 0 = unknown */
  uint32_t sleeps;     /* Sleep count (statistics) */
  uint32_t resets;     /* Abnormal reset count (brown-out, panic, watchdog) */
  int64_t sleep_at_us; /* System time at sleep entry (RTC keeps running) */
  uint8_t quick_btn, quick_motion; /* Consecutive wake-ups within 3 s of sleeping */
  bool btn_off;      /* Floating button: temporarily removed from wake sources */
  uint8_t quick_ign; /* Consecutive spurious GPIO4 (ignition) wake-ups */
  bool ign_off;      /* Noisy GPIO4: ext0 temporarily disabled (motion + heartbeat remain) */
  uint16_t
      extra_motion_mg;   /* Auto-raised sleep motion threshold after repeated wake-ups */
  uint32_t last_sleep_s; /* Duration of the last sleep */
  bool has_park;
  double park_lat, park_lon; /* Parking spot at arming */
  bool has_up;
  int16_t up[3]; /* Gravity vector at arming */
} rtc_state_t;
RTC_DATA_ATTR static rtc_state_t s_rtc;

/* ============ Runtime state ============ */
static wake_src_t s_wake = WAKE_POWERON;
static fsm_state_t s_saved_state = FSM_STATE_DISARMED;
static bool s_latched = false;
static uint64_t s_cmd_seq = 0;
static nvs_handle_t s_nvs = 0;

static volatile uint32_t s_busy = 0;
static volatile int64_t s_last_activity_us = 0;
static volatile bool s_activity_seen = false;
static volatile int s_bat_mv = -1;
static volatile bool s_force_sleep = false; /* "Sleep now" requested from web */
static const char *s_rr = "POWERON";        /* Reset reason of this boot */

/* Demo mode: "sleep" = LED off only */
static bool s_led_idle = false;
static int64_t s_idle_at_us = 0; /* Time LED-off mode was entered */

/* ============ NVS persistence ============ */
static void nvs_load(void) {
  if (nvs_open(NVS_NS, NVS_READWRITE, &s_nvs) != ESP_OK) {
    s_nvs = 0;
    return;
  }
  uint8_t st = 0, lt = 0;
  if (nvs_get_u8(s_nvs, "st", &st) == ESP_OK && st == FSM_STATE_ARMED)
    s_saved_state = FSM_STATE_ARMED;
  if (nvs_get_u8(s_nvs, "lt", &lt) == ESP_OK)
    s_latched = lt != 0;
  nvs_get_u64(s_nvs, "seq", &s_cmd_seq);
}

void power_persist_state(fsm_state_t state, bool latched) {
  /* ALARM is stored as ARMED + latch so protection and ignition cut survive a power loss */
  fsm_state_t st = (state == FSM_STATE_ALARM) ? FSM_STATE_ARMED : state;
  if (st == s_saved_state && latched == s_latched)
    return;
  s_saved_state = st;
  s_latched = latched;
  if (!s_nvs)
    return;
  nvs_set_u8(s_nvs, "st", (uint8_t)st);
  nvs_set_u8(s_nvs, "lt", latched ? 1 : 0);
  nvs_commit(s_nvs);
}

fsm_state_t power_saved_state(void) { return s_saved_state; }
bool power_alarm_latched(void) { return s_latched; }
uint64_t power_cmd_seq(void) { return s_cmd_seq; }

void power_set_cmd_seq(uint64_t seq) {
  if (seq <= s_cmd_seq)
    return;
  s_cmd_seq = seq;
  if (!s_nvs)
    return;
  nvs_set_u64(s_nvs, "seq", seq);
  nvs_commit(s_nvs);
}

/* ============ Activity / busy tracking ============ */
void power_activity(void) {
  s_last_activity_us = esp_timer_get_time();
  s_activity_seen = true;
}
void power_busy_set(uint32_t bits) { s_busy |= bits; }
void power_busy_clear(uint32_t bits) { s_busy &= ~bits; }

wake_src_t power_wake_source(void) { return s_wake; }
const char *power_reset_reason(void) { return s_rr; }
bool power_button_disabled(void) { return s_rtc.btn_off; }
bool power_ign_wake_disabled(void) { return s_rtc.ign_off; }
uint32_t power_last_sleep_s(void) { return s_rtc.last_sleep_s; }
uint32_t power_reset_count(void) { return s_rtc.resets; }
const char *power_wake_name(void) {
  static const char *n[] = {"POWERON",  "TIMER",  "MOTION",
                            "IGNITION", "BUTTON", "OTHER"};
  return n[s_wake];
}

bool power_sleep_baseline(int16_t out[3]) {
  if (s_wake == WAKE_POWERON || !s_rtc.has_base)
    return false;
  memcpy(out, s_rtc.base, sizeof(s_rtc.base));
  return true;
}

bool power_last_fix(double *lat, double *lon, uint32_t *epoch) {
  if (!s_rtc.has_fix)
    return false;
  *lat = s_rtc.lat;
  *lon = s_rtc.lon;
  *epoch = s_rtc.fix_epoch;
  return true;
}

bool power_park_get(double *lat, double *lon) {
  if (!s_rtc.has_park)
    return false;
  *lat = s_rtc.park_lat;
  *lon = s_rtc.park_lon;
  return true;
}
void power_park_set(double lat, double lon) {
  s_rtc.park_lat = lat;
  s_rtc.park_lon = lon;
  s_rtc.has_park = true;
}
void power_park_clear(void) { s_rtc.has_park = false; }

bool power_upright_get(int16_t g[3]) {
  if (!s_rtc.has_up)
    return false;
  memcpy(g, s_rtc.up, sizeof(s_rtc.up));
  return true;
}
void power_upright_set(const int16_t g[3]) {
  memcpy(s_rtc.up, g, sizeof(s_rtc.up));
  s_rtc.has_up = true;
}
void power_upright_clear(void) { s_rtc.has_up = false; }

/* ============ Battery voltage ============ */
static adc_oneshot_unit_handle_t s_adc = NULL;
static adc_cali_handle_t s_cali = NULL;
static adc_channel_t s_adc_ch;

static void battery_init(void) {
  if (VBAT_ADC_GPIO < 0)
    return;
  adc_unit_t unit;
  if (adc_oneshot_io_to_channel(VBAT_ADC_GPIO, &unit, &s_adc_ch) != ESP_OK ||
      unit != ADC_UNIT_1) {
    ESP_LOGE(TAG, "VBAT_ADC_GPIO must be an ADC1 pin (32..39)");
    return;
  }
  adc_oneshot_unit_init_cfg_t ucfg = {.unit_id = ADC_UNIT_1};
  if (adc_oneshot_new_unit(&ucfg, &s_adc) != ESP_OK) {
    s_adc = NULL;
    return;
  }
  adc_oneshot_chan_cfg_t ccfg = {.atten = ADC_ATTEN_DB_12,
                                 .bitwidth = ADC_BITWIDTH_DEFAULT};
  adc_oneshot_config_channel(s_adc, s_adc_ch, &ccfg);
  adc_cali_line_fitting_config_t cal = {
      .unit_id = ADC_UNIT_1,
      .atten = ADC_ATTEN_DB_12,
      .bitwidth = ADC_BITWIDTH_DEFAULT,
  };
  if (adc_cali_create_scheme_line_fitting(&cal, &s_cali) != ESP_OK)
    s_cali = NULL;
}

static void battery_read(void) {
  if (!s_adc)
    return;
  int sum = 0, n = 0;
  for (int i = 0; i < 16; i++) {
    int raw, mv;
    if (adc_oneshot_read(s_adc, s_adc_ch, &raw) != ESP_OK)
      continue;
    if (s_cali && adc_cali_raw_to_voltage(s_cali, raw, &mv) == ESP_OK)
      sum += mv;
    else
      sum += raw * 3100 / 4095; /* No calibration: estimate */
    n++;
  }
  if (!n)
    return;
  /* V_bat = V_adc * (R_top + R_bot) / R_bot */
  s_bat_mv = (sum / n) * (VBAT_R_TOP_K + VBAT_R_BOT_K) / VBAT_R_BOT_K;
}

int power_battery_mv(void) { return s_bat_mv; }

uint32_t power_sleep_seconds(fsm_state_t state) {
  uint32_t s =
      (state == FSM_STATE_DISARMED) ? HEARTBEAT_DISARMED_S : HEARTBEAT_ARMED_S;
  if (s_bat_mv > 0 && s_bat_mv < VBAT_LOW_MV)
    s *= 4; /* Low battery: wake less often */
  return s;
}

/* ============ Boot ============ */
void power_boot(void) {
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES ||
      err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
    nvs_flash_erase();
    nvs_flash_init();
  }
  nvs_load();

  /* IDF v6: wake-up cause bitmask, bit n = esp_sleep_wakeup_cause_t n */
  uint32_t causes = esp_sleep_get_wakeup_causes();
  if (causes & (1UL << ESP_SLEEP_WAKEUP_EXT0)) {
    s_wake = WAKE_IGNITION; /* Ignition takes priority when several sources fire */
  } else if (causes & (1UL << ESP_SLEEP_WAKEUP_EXT1)) {
    /* ext1 is shared by INT1 and the button: check which pin is high */
    s_wake = (esp_sleep_get_ext1_wakeup_status() & BTN_MASK) ? WAKE_BUTTON
                                                             : WAKE_MOTION;
  } else if (causes & (1UL << ESP_SLEEP_WAKEUP_TIMER)) {
    s_wake = WAKE_TIMER;
  } else {
    s_wake =
        (esp_reset_reason() == ESP_RST_DEEPSLEEP) ? WAKE_OTHER : WAKE_POWERON;
  }

  /* Reset reason is published so brown-outs and crashes are visible on the dashboard */
  esp_reset_reason_t rr = esp_reset_reason();
  bool abnormal = true;
  switch (rr) {
  case ESP_RST_POWERON:
    s_rr = "POWERON";
    abnormal = false;
    break;
  case ESP_RST_DEEPSLEEP:
    s_rr = "DEEPSLEEP";
    abnormal = false;
    break;
  case ESP_RST_SW:
    s_rr = "SW";
    abnormal = false;
    break; /* esp_restart (sau OTA...) */
  case ESP_RST_EXT:
    s_rr = "EXT";
    abnormal = false;
    break; /* EN button / flashing */
  case ESP_RST_BROWNOUT:
    s_rr = "BROWNOUT";
    break;
  case ESP_RST_PANIC:
    s_rr = "PANIC";
    break;
  case ESP_RST_INT_WDT:
    s_rr = "INT_WDT";
    break;
  case ESP_RST_TASK_WDT:
    s_rr = "TASK_WDT";
    break;
  case ESP_RST_WDT:
    s_rr = "WDT";
    break;
  default:
    s_rr = "OTHER";
    break;
  }
  /* RTC SRAM survives soft resets (panic, watchdog, usually brown-out) so they can be counted */
  if (s_rtc.magic != RTC_MAGIC || rr == ESP_RST_POWERON) {
    memset(&s_rtc, 0, sizeof(s_rtc));
    s_rtc.magic = RTC_MAGIC;
  } else if (s_wake == WAKE_POWERON && !abnormal) {
    uint32_t keep =
        s_rtc.resets; /* Flash / manual reset: clear sleep data, keep counters */
    memset(&s_rtc, 0, sizeof(s_rtc));
    s_rtc.magic = RTC_MAGIC;
    s_rtc.resets = keep;
  }
  if (abnormal) {
    s_rtc.resets++;
    ESP_LOGE(TAG, "Previous reset was abnormal: %s (total %lu)", s_rr,
             (unsigned long)s_rtc.resets);
  }

  /* Ignition wake-up: is GPIO4 still active? If not it was a glitch */
  bool ign_glitch = false;
  if (s_wake == WAKE_IGNITION) {
    int act = 0;
    for (int i = 0; i < 10; i++) { /* 10 samples over 20 ms */
      if (rtc_gpio_get_level(IGNITION_GPIO_PIN) == IGNITION_ACTIVE_LEVEL)
        act++;
      esp_rom_delay_us(2000);
    }
    ign_glitch = act < 8;
    if (ign_glitch)
      ESP_LOGW(TAG,
               "Woken by GPIO%d but ignition is off (%d/10 samples): glitch",
               IGNITION_GPIO_PIN, act);
  }

  /* ext0 pin is still in RTC IO mode after sleep: return it to digital GPIO */
  rtc_gpio_deinit(IGNITION_GPIO_PIN);
  rtc_gpio_deinit(ACCEL_INT1_PIN);
  if (WAKE_BUTTON_GPIO >= 0)
    rtc_gpio_deinit(WAKE_BUTTON_GPIO);

  if (s_wake == WAKE_POWERON)
    power_busy_set(PWR_BUSY_BOOT);
  if (s_wake == WAKE_MOTION || s_wake == WAKE_BUTTON ||
      (s_wake == WAKE_IGNITION && !ign_glitch))
    power_activity();

  /* Break "sleep then wake immediately" loops: floating wake pin / motion threshold too low */
  if (s_wake != WAKE_POWERON && s_rtc.sleep_at_us) {
    struct timeval tv;
    gettimeofday(&tv, NULL);
    int64_t slept =
        (int64_t)tv.tv_sec * 1000000 + tv.tv_usec - s_rtc.sleep_at_us;
    s_rtc.last_sleep_s = slept > 0 ? (uint32_t)(slept / 1000000) : 0;
    bool quick = slept < 3000000;
    if (quick && s_wake == WAKE_BUTTON) {
      if (++s_rtc.quick_btn >= 3 && !s_rtc.btn_off) {
        s_rtc.btn_off = true;
        ESP_LOGE(TAG,
                 "GPIO%d keeps waking the ESP32: wake button TEMPORARILY DISABLED."
                 "Check the 10k pull-down from GPIO%d to GND",
                 WAKE_BUTTON_GPIO, WAKE_BUTTON_GPIO);
      }
    } else if (quick && s_wake == WAKE_MOTION) {
      if (++s_rtc.quick_motion >= 3) {
        s_rtc.quick_motion = 0;
        if (s_rtc.extra_motion_mg < 400)
          s_rtc.extra_motion_mg += 80;
        ESP_LOGW(TAG,
                 "Repeated motion wake-ups: sleep threshold raised to %d mg",
                 SLEEP_MOTION_MG + s_rtc.extra_motion_mg);
      }
    }
    if (ign_glitch && slept < 60000000) {
      if (++s_rtc.quick_ign >= 3 && !s_rtc.ign_off) {
        s_rtc.ign_off = true;
        ESP_LOGE(TAG,
                 "GPIO%d (ignition) noise keeps waking the ESP32: TEMPORARILY DISABLING"
                 "wake-up on"
                 "ignition (motion wake still active). GPIO%d with key off should read ~"
                 "3.3 V, "
                 "add a 4.7k-10k pull-up from GPIO%d to 3V3",
                 IGNITION_GPIO_PIN, IGNITION_GPIO_PIN, IGNITION_GPIO_PIN);
      }
    } else if (s_wake == WAKE_IGNITION || !quick) {
      s_rtc.quick_ign = 0;
    }
    if (!quick)
      s_rtc.quick_btn = s_rtc.quick_motion = 0;
  }

  ESP_LOGI(
      TAG,
      "Wake: %s | slept %lu s | saved state: %s%s | sleep count %lu",
      power_wake_name(), (unsigned long)s_rtc.last_sleep_s,
      fsm_state_name(s_saved_state), s_latched ? " (ignition cut latched)" : "",
      (unsigned long)s_rtc.sleeps);
}

/* ============ Sleep ============ */
/* "Sleep now": skip idle timeout, keep safety conditions only */
#define FORCE_IGNORE_BUSY (PWR_BUSY_NET | PWR_BUSY_GPS | PWR_BUSY_BOOT)

bool power_request_sleep(void) {
  if (ignition_is_on() || fsm_get_state() == FSM_STATE_ALARM || ota_is_active())
    return false;
  s_force_sleep = true;
  return true;
}

/* Sleep condition (shared by deep sleep and demo LED-off mode) */
static bool sleep_ready(void) {
  if (ota_is_active())
    return false;
  if (ignition_is_on()) {
    s_force_sleep = false;
    return false;
  }
  if (fsm_get_state() == FSM_STATE_ALARM) {
    s_force_sleep = false;
    return false;
  }

  if (WAKE_BUTTON_GPIO >= 0 && !s_rtc.btn_off &&
      gpio_get_level(WAKE_BUTTON_GPIO) == 1)
    return false; /* Button held */

  if (s_force_sleep)
    return (s_busy & ~FORCE_IGNORE_BUSY) == 0;
  if (s_busy)
    return false;

  /* Auto-arm enabled: while disarmed, wait for auto-arm before sleeping (see power_task) */
  if (AUTO_ARM_S > 0 && fsm_get_state() == FSM_STATE_DISARMED)
    return false;

  int64_t idle_need_us = (int64_t)AWAKE_IDLE_S * 1000000;
  if (s_wake == WAKE_TIMER && !s_activity_seen)
    idle_need_us = 0; /* Heartbeat wake: sleep as soon as work is done */
  return esp_timer_get_time() - s_last_activity_us >= idle_need_us;
}

/* ----- Demo mode: "sleep" = LED off, everything else keeps running ----- */
static void led_idle_enter(void) {
  if (s_led_idle)
    return;
  s_led_idle = true;
  s_idle_at_us = esp_timer_get_time();
  actuator_status_led_set(STATUS_LED_OFF);
  ESP_LOGI(TAG, "Idle: LED off (no deep sleep, modem/GPS/RFID running)");
}

static void led_idle_exit(void) {
  if (!s_led_idle)
    return;
  s_led_idle = false;
  fsm_state_t st = fsm_get_state();
  ESP_LOGI(TAG, "Activity: LED on");
  /* ALARM / entry delay: alarm_task owns the LED blink, do not override */
  if (st == FSM_STATE_ALARM || (s_busy & PWR_BUSY_VERIFY))
    return;
  actuator_status_led_set(st == FSM_STATE_ARMED ? STATUS_LED_ON
                                                : STATUS_LED_OFF);
}

static void enable_ext1(uint64_t mask) {
  if (!mask)
    return;
#if ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 3, 0)
  esp_sleep_enable_ext1_wakeup_io(mask, ESP_EXT1_WAKEUP_ANY_HIGH);
#else
  esp_sleep_enable_ext1_wakeup(mask, ESP_EXT1_WAKEUP_ANY_HIGH);
#endif
}

static void do_sleep(void) {
  fsm_state_t st = fsm_get_state();
  uint32_t sleep_s = power_sleep_seconds(st);

  /* 1. LIS3DSH: load the wake-up state machine; INT1 must be low, otherwise raise the threshold */
  bool accel_ok = false;
  int16_t base[3] = {0};
  if (lis3dsh_is_ready()) {
    for (int i = 0; i < 3 && !accel_ok; i++) {
      if (lis3dsh_prepare_sleep(
              SLEEP_MOTION_MG + s_rtc.extra_motion_mg + i * 60, base) != ESP_OK)
        break;
      vTaskDelay(pdMS_TO_TICKS(200));
      if (gpio_get_level(ACCEL_INT1_PIN) == 0)
        accel_ok = true;
      else
        ESP_LOGW(TAG, "INT1 asserted right after configuration, trying a higher threshold");
    }
    if (!accel_ok) {
      lis3dsh_resume();
      ESP_LOGE(TAG, "Not sleeping: INT1 (GPIO%d) stuck high, check INT1 wiring",
               ACCEL_INT1_PIN);
      power_activity();
      return;
    }
  } else if (st == FSM_STATE_ARMED) {
    ESP_LOGE(TAG,
             "Not sleeping: LIS3DSH fault, motion could not wake the device");
    power_activity();
    return;
  }

  ESP_LOGI(TAG, "Preparing to sleep %lu s (%s)", (unsigned long)sleep_s,
           fsm_state_name(st));

  /* 2. Publish "sleep", disconnect MQTT, modem sleep (runs in notify_task) */
  alarm_prepare_sleep(sleep_s);

  /* 3. GPS backup, RC522 power-down, relays released */
  if (GPS_BACKUP_ENABLE)
    gps_sleep();
  rc522_power_down();
  actuator_prepare_sleep();

  /* 4. Save RTC state */
  s_rtc.has_base = accel_ok;
  memcpy(s_rtc.base, base, sizeof(base));
  s_rtc.sleeps++;
  struct timeval tv;
  gettimeofday(&tv, NULL);
  s_rtc.sleep_at_us = (int64_t)tv.tv_sec * 1000000 + tv.tv_usec;

  /* 5. Wake sources (level, not edge: wakes immediately if motion/ignition is active) */
  esp_sleep_enable_timer_wakeup((uint64_t)sleep_s * 1000000ULL);
  if (!s_rtc.ign_off) {
    esp_sleep_enable_ext0_wakeup(IGNITION_GPIO_PIN, IGNITION_ACTIVE_LEVEL);
    rtc_gpio_pullup_en(IGNITION_GPIO_PIN); /* Digital pull-ups are off in sleep: use RTC pull-up */
    rtc_gpio_pulldown_dis(IGNITION_GPIO_PIN);
  }
  /* ext1: INT1 (motion) + wake button, any pin high */
  uint64_t ext1 = accel_ok ? (1ULL << ACCEL_INT1_PIN) : 0;
  if (!s_rtc.btn_off)
    ext1 |= BTN_MASK;
  enable_ext1(ext1);

  ESP_LOGI(TAG, "Deep sleep. Wake on:%s%s%s, or after %lu s",
           s_rtc.ign_off ? "" : " ignition on", accel_ok ? ", motion" : "",
           (WAKE_BUTTON_GPIO >= 0 && !s_rtc.btn_off) ? ", button" : "",
           (unsigned long)sleep_s);
  vTaskDelay(pdMS_TO_TICKS(30)); /* Flush UART log */
  esp_deep_sleep_start();
}

static void ota_btn_task(void *arg) {
  if (ota_start("BOOT button") == ESP_OK)
    alarm_request_status();
  vTaskDelete(NULL);
}

static void power_task(void *arg) {
  const int64_t t0 = esp_timer_get_time();
  int64_t btn_t0 = 0, t_bat = -BAT_PERIOD_S * 1000000LL, t_fix = 0;
  bool validated = false;

  if (OTA_BUTTON_GPIO >= 0) {
    const gpio_config_t io = {.pin_bit_mask = 1ULL << (OTA_BUTTON_GPIO & 63), /* & 63: no shift warning when -1 */
                              .mode = GPIO_MODE_INPUT,
                              .pull_up_en = GPIO_PULLUP_ENABLE};
    gpio_config(&io);
  }
  if (ota_pending_verify())
    power_busy_set(PWR_BUSY_VALIDATE);

  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(LOOP_MS));
    int64_t now = esp_timer_get_time();

    /* New OTA image healthy: mark valid, otherwise the bootloader rolls back */
    if (!validated && now - t0 >= VALIDATE_S * 1000000LL) {
      ota_mark_valid();
      power_busy_clear(PWR_BUSY_VALIDATE);
      validated = true;
    }
    if ((s_busy & PWR_BUSY_BOOT) && now - t0 >= BOOT_AWAKE_S * 1000000LL) {
      power_busy_clear(PWR_BUSY_BOOT);
    }

    /* Hold BOOT for 3 s -> OTA */
    if (OTA_BUTTON_GPIO >= 0) {
      if (gpio_get_level(OTA_BUTTON_GPIO) == 0) {
        if (!btn_t0)
          btn_t0 = now;
        else if (now - btn_t0 >= 3000000 && !ota_is_active()) {
          xTaskCreate(ota_btn_task, "ota_start", 8192, NULL, 4,
                      NULL); /* WiFi needs a large stack */
          btn_t0 = 0;
        }
      } else {
        btn_t0 = 0;
      }
    }

    if (now - t_bat >= BAT_PERIOD_S * 1000000LL) {
      battery_read();
      t_bat = now;
    }

    /* Store last position in RTC; moving (> 5 km/h) counts as activity */
    gps_data_t g;
    if (gps_has_fix() && gps_get_data(&g) == ESP_OK) {
      if (now - t_fix >= 5000000) {
        s_rtc.has_fix = true;
        s_rtc.lat = g.latitude;
        s_rtc.lon = g.longitude;
        s_rtc.fix_epoch = gps_get_epoch();
        t_fix = now;
      }
      if (g.speed_knots * 1.852f > 5.0f)
        power_activity();
    }

    /* Auto-arm: ignition off and stationary (no vibration, no card, GPS < 5 km/h) for AUTO_ARM_S */
    if (AUTO_ARM_S > 0 && fsm_get_state() == FSM_STATE_DISARMED &&
        !ignition_is_on() && !ota_is_active() &&
        now - s_last_activity_us >= (int64_t)AUTO_ARM_S * 1000000) {
      alarm_auto_arm();
      power_activity(); /* Restart AWAKE_IDLE_S countdown before sleeping */
    }

    if (POWER_SAVE_ENABLE) {
      if (sleep_ready()) {
        s_force_sleep = false;
        do_sleep();
      }
    } else {
      /* Demo mode: no deep sleep, LED on/off only */
      if (s_led_idle) {
        if (s_last_activity_us > s_idle_at_us || ignition_is_on() ||
            fsm_get_state() == FSM_STATE_ALARM || ota_is_active()) {
          led_idle_exit();
        }
      } else if (sleep_ready()) {
        s_force_sleep = false;
        led_idle_enter();
      }
    }
  }
}

void power_start(void) {
  const gpio_config_t io = {.pin_bit_mask = 1ULL << ACCEL_INT1_PIN,
                            .mode = GPIO_MODE_INPUT};
  gpio_config(&io); /* GPIO34 is input-only without internal pulls */
  if (WAKE_BUTTON_GPIO >= 0) {
    const gpio_config_t b = {.pin_bit_mask = BTN_MASK, .mode = GPIO_MODE_INPUT};
    gpio_config(&b); /* External 10k pull-down required */
  }
  battery_init();
  battery_read();
  xTaskCreate(power_task, "power", 6144, NULL, 3, NULL);
  if (!POWER_SAVE_ENABLE)
    ESP_LOGW(TAG,
             "DEMO mode (POWER_SAVE_ENABLE = 0): no deep sleep, idle %d s ->"
             "LED off only",
             AWAKE_IDLE_S);
}