/**
 * @file modem_a7682s.c
 * @brief SIMCom A7682S LTE Cat-1 modem driver: UART AT command layer.
 *
 * modem_rx_task continuously reads the UART, dispatches URCs and hands
 * responses to the pending AT command.
 *
 * Design rules:
 *   - Hardware only; no alarm logic.
 *   - s_at_mutex is held for a whole transaction (e.g. CMGS + '>' + body + OK)
 *     so other tasks cannot interleave commands.
 *   - s_buf_mutex protects buffers/flags shared between the caller and rx_task.
 *   - The '>' prompt (no line terminator) is detected byte by byte.
 *   - MQTT commands wait for the result URC (+CMQTTSTART:, +CMQTTCONNECT: ...), not just OK.
 *   - Publish error / +CMQTTCONNLOST / +CMQTTNONET clears s_mqtt_connected so
 *     the upper layer (notify_task) reconnects.
 */

#include "modem_a7682s.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "esp_check.h"
#include "esp_log.h"

static const char *TAG = "MODEM";

/* ============================ Configuration =========================== */
#define RX_BUF_SIZE 2048
#define AT_RESP_BUF_SIZE 1024
#define AT_LINE_MAX 512
#define URC_LINE_MAX 128
#define AT_DEFAULT_TIMEOUT 3000 /* ms */
#define PROMPT_TIMEOUT_MS 5000
#define PWRKEY_PULSE_MS                                                        \
  1500 /* PWRKEY assert time (see A7682S Hardware Design) */
#define BOOT_WAIT_MS 30000 /* Boot time after PWRKEY pulse */
#define SMS_MAX_LEN 160
#define MQTT_PAYLOAD_MAX 512 /* Max received payload */

/* ============================ State =================================== */
static int s_uart_num = -1;

/* AT transaction mutex (held from first command to final result) */
static SemaphoreHandle_t s_at_mutex = NULL;
/* Shared buffer/flag mutex between caller and rx_task */
static SemaphoreHandle_t s_buf_mutex = NULL;
/* Signals final result, '>' prompt or awaited URC */
static SemaphoreHandle_t s_resp_sem = NULL;
static SemaphoreHandle_t s_prompt_sem = NULL;
static SemaphoreHandle_t s_urc_sem = NULL;

/* --- Protected by s_buf_mutex --- */
static char s_resp_buf[AT_RESP_BUF_SIZE];
static int s_resp_len = 0;
static bool s_waiting_response = false;
static bool s_resp_ok = false; /* Final result was OK */
static volatile bool s_wait_prompt =
    false; /* Set byte-wise by rx_task */
static volatile bool s_prompt_ok = false;
static char s_expect_urc[32]; /* Awaited URC prefix, "" = none */
static char s_urc_line[URC_LINE_MAX];

/* MQTT receive state (rx_task only) */
typedef enum { MQ_IDLE, MQ_TOPIC, MQ_PAYLOAD } mq_rx_state_t;
static mq_rx_state_t s_mq_state = MQ_IDLE;
static char s_mq_topic[128];
static char s_mq_payload[MQTT_PAYLOAD_MAX + 1];
static int s_mq_payload_len = 0, s_mq_payload_expect = 0;

static volatile bool s_mqtt_connected = false;
static int s_dtr_pin = -1; /* -1 = modem sleep not used */

/* Modem rebooted on its own (brown-out): ATE0/CMGF/CSCLK and MQTT are lost */
static volatile bool s_cfg_done = false; /* Configured at least once */
static volatile bool s_need_cfg = false; /* Reconfiguration required */
static volatile uint32_t s_reboots = 0;
static uint32_t s_boot_generation = 0; /* Protected by s_buf_mutex */
static volatile bool s_quiet = false; /* Suppress AT error logs (stale MQTT session cleanup) */

/* Callbacks */
static modem_ring_cb_t s_ring_cb = NULL;
static modem_sms_cb_t s_sms_cb = NULL;
static modem_mqtt_msg_cb_t s_mqtt_cb = NULL;

/* ============================ Internal ================================ */

static bool starts_with(const char *s, const char *prefix) {
  return strncmp(s, prefix, strlen(prefix)) == 0;
}

/* Is the line a final AT result? *ok = true for OK */
static bool is_final_result(const char *line, bool *ok) {
  if (strcmp(line, "OK") == 0) {
    *ok = true;
    return true;
  }
  *ok = false;
  return strcmp(line, "ERROR") == 0 || starts_with(line, "+CME ERROR") ||
         starts_with(line, "+CMS ERROR") || strcmp(line, "NO CARRIER") == 0 ||
         strcmp(line, "BUSY") == 0 || strcmp(line, "NO ANSWER") == 0;
}

/**
 * @brief Parse a URC. Returns true if the line was consumed (not part of a response).
 */
static bool modem_process_urc(const char *line) {
  /* Boot indication must not be swallowed as an unfinished MQTT payload. */
  if (strcmp(line, "*ATREADY") == 0) {
    ++s_boot_generation;
    s_mq_state = MQ_IDLE;
    s_mq_topic[0] = s_mq_payload[0] = '\0';
    s_mq_payload_len = s_mq_payload_expect = 0;
    if (s_cfg_done) {
      ++s_reboots;
      ESP_LOGW(TAG,
               "Modem boot indication #%lu; cause unknown: check supply, RST "
               "and modem log",
               (unsigned long)s_reboots);
    } else {
      ESP_LOGI(TAG, "Modem boot indication (startup/configuration pending)");
    }
    s_need_cfg = true;
    s_mqtt_connected = false;
    if (s_expect_urc[0]) {
      s_expect_urc[0] = '\0';
      strlcpy(s_urc_line, "REBOOT,-1", sizeof(s_urc_line));
      xSemaphoreGive(s_urc_sem);
    }
    if (s_wait_prompt) {
      s_wait_prompt = false;
      s_prompt_ok = false;
      xSemaphoreGive(s_prompt_sem);
    }
    if (s_waiting_response) {
      s_waiting_response = false;
      s_resp_ok = false;
      strlcpy(s_resp_buf, "*ATREADY (boot indication)", AT_RESP_BUF_SIZE);
      s_resp_len = strlen(s_resp_buf);
      xSemaphoreGive(s_resp_sem);
    }
    return true;
  }
  /* Receiving MQTT topic/payload: line is raw data */
  if (s_mq_state == MQ_TOPIC) {
    strlcpy(s_mq_topic, line, sizeof(s_mq_topic));
    s_mq_state = MQ_IDLE;
    return true;
  }
  if (s_mq_state == MQ_PAYLOAD) {
    if (s_mq_payload_len > 0 && s_mq_payload_len < MQTT_PAYLOAD_MAX) {
      s_mq_payload[s_mq_payload_len++] = '\n'; /* Multi-line payload */
    }
    int room = MQTT_PAYLOAD_MAX - s_mq_payload_len;
    int n = strlen(line);
    if (n > room)
      n = room;
    memcpy(s_mq_payload + s_mq_payload_len, line, n);
    s_mq_payload_len += n;
    s_mq_payload[s_mq_payload_len] = '\0';
    if (s_mq_payload_len >= s_mq_payload_expect ||
        s_mq_payload_len >= MQTT_PAYLOAD_MAX) {
      s_mq_state = MQ_IDLE;
    }
    return true;
  }

  /* Incoming call */
  if (strcmp(line, "RING") == 0) {
    ESP_LOGI(TAG, "RING");
    return true;
  }
  /* New SMS: +CMTI: "SM",3 carries only the index; the body is read from another
   * task (no AT commands inside rx_task) */
  if (starts_with(line, "+CMTI:")) {
    const char *c = strrchr(line, ',');
    int idx = c ? atoi(c + 1) : -1;
    ESP_LOGI(TAG, "New SMS (index %d)", idx);
    if (s_sms_cb && idx >= 0)
      s_sms_cb(idx);
    return true;
  }
  if (starts_with(line, "+CLIP:")) {
    /* +CLIP: "0912345678",129,... */
    char number[24] = {0};
    const char *q1 = strchr(line, '"');
    const char *q2 = q1 ? strchr(q1 + 1, '"') : NULL;
    if (q1 && q2 && (size_t)(q2 - q1 - 1) < sizeof(number)) {
      memcpy(number, q1 + 1, q2 - q1 - 1);
    }
    ESP_LOGI(TAG, "Incoming call: %s", number);
    if (s_ring_cb)
      s_ring_cb(number);
    return true;
  }

  /* MQTT receive sequence:
   *   +CMQTTRXSTART: 0,<topic_len>,<payload_len>
   *   +CMQTTRXTOPIC: 0,<len>     -> next line is the topic
   *   +CMQTTRXPAYLOAD: 0,<len>   -> next line is the payload
   *   +CMQTTRXEND: 0
   */
  if (starts_with(line, "+CMQTTRXSTART:")) {
    s_mq_topic[0] = '\0';
    s_mq_payload[0] = '\0';
    s_mq_payload_len = 0;
    return true;
  }
  if (starts_with(line, "+CMQTTRXTOPIC:")) {
    s_mq_state = MQ_TOPIC;
    return true;
  }
  if (starts_with(line, "+CMQTTRXPAYLOAD:")) {
    int cid = 0, len = 0;
    sscanf(line, "+CMQTTRXPAYLOAD: %d,%d", &cid, &len);
    s_mq_payload_expect = len;
    s_mq_payload_len = 0;
    s_mq_state = (len > 0) ? MQ_PAYLOAD : MQ_IDLE;
    return true;
  }
  if (starts_with(line, "+CMQTTRXEND:")) {
    ESP_LOGI(TAG, "MQTT RX [%s] %s", s_mq_topic, s_mq_payload);
    if (s_mqtt_cb)
      s_mqtt_cb(s_mq_topic, s_mq_payload, s_mq_payload_len);
    return true;
  }
  if (starts_with(line, "+CMQTTCONNLOST:")) {
    ESP_LOGW(TAG, "MQTT connection lost: %s", line);
    s_mqtt_connected = false;
    return true;
  }
  if (starts_with(line, "+CMQTTNONET")) {
    ESP_LOGW(TAG, "MQTT data network lost: %s", line);
    s_mqtt_connected = false;
    return true;
  }

  /* Status notifications: log only */
  if (starts_with(line, "VOICE CALL:") || strcmp(line, "PB DONE") == 0 ||
      strcmp(line, "SMS DONE") == 0) {
    ESP_LOGI(TAG, "URC: %s", line);
    return true;
  }
  return false;
}

/* Handle one complete line from the modem */
static void modem_handle_line(const char *line) {
  ESP_LOGD(TAG, "RX: %s", line);

  xSemaphoreTake(s_buf_mutex, portMAX_DELAY);

  /* 1. Result URC the caller is waiting for */
  if (s_expect_urc[0] && starts_with(line, s_expect_urc)) {
    strlcpy(s_urc_line, line, sizeof(s_urc_line));
    s_expect_urc[0] = '\0';
    xSemaphoreGive(s_buf_mutex);
    xSemaphoreGive(s_urc_sem);
    return;
  }

  /* 2. Other URCs (RING, MQTT RX, ...), even while a response is pending */
  if (modem_process_urc(line)) {
    xSemaphoreGive(s_buf_mutex);
    return;
  }

  /* 3. Response to the pending command */
  if (s_waiting_response) {
    int space = AT_RESP_BUF_SIZE - s_resp_len - 2;
    if (space > 0) {
      int n = strlen(line);
      if (n > space)
        n = space;
      memcpy(s_resp_buf + s_resp_len, line, n);
      s_resp_len += n;
      s_resp_buf[s_resp_len++] = '\n';
      s_resp_buf[s_resp_len] = '\0';
    }

    bool ok;
    if (is_final_result(line, &ok)) {
      s_waiting_response = false;
      s_resp_ok = ok;
      bool was_wait_prompt = s_wait_prompt;
      s_wait_prompt = false;
      xSemaphoreGive(s_buf_mutex);
      if (was_wait_prompt) { /* Error instead of '>': release the prompt waiter */
        s_prompt_ok = false;
        xSemaphoreGive(s_prompt_sem);
      }
      xSemaphoreGive(s_resp_sem);
      return;
    }
  } else {
    ESP_LOGD(TAG, "Ignored: %s", line);
  }

  xSemaphoreGive(s_buf_mutex);
}

/**
 * @brief Continuous UART reader: splits lines and detects '>' byte by byte.
 */
static void modem_rx_task(void *arg) {
  /* Single RX task: fixed buffers avoid a runtime allocation/assert on boot. */
  static uint8_t rx_data[RX_BUF_SIZE];
  static char line[AT_LINE_MAX];
  int line_pos = 0;

  for (;;) {
    int len =
        uart_read_bytes(s_uart_num, rx_data, RX_BUF_SIZE, pdMS_TO_TICKS(100));
    for (int i = 0; i < len; i++) {
      char c = (char)rx_data[i];

      /* "> " prompt at line start, not followed by CRLF */
      if (line_pos == 0 && c == '>' && s_wait_prompt) {
        s_wait_prompt = false;
        s_prompt_ok = true;
        xSemaphoreGive(s_prompt_sem);
        continue;
      }
      if (line_pos == 0 && c == ' ')
        continue; /* Strip leading whitespace */

      if (c == '\n' || c == '\r') {
        if (line_pos == 0)
          continue; /* Skip empty lines */
        line[line_pos] = '\0';
        modem_handle_line(line);
        line_pos = 0;
      } else if (line_pos < AT_LINE_MAX - 1) {
        line[line_pos++] = c;
      }
    }
  }
}

/* ---------- *_locked helpers: caller must hold s_at_mutex ---------- */

/* Arm a new response wait; expect_urc = URC prefix to wait for (NULL if none) */
static void begin_cmd(bool want_prompt, const char *expect_urc) {
  xSemaphoreTake(s_buf_mutex, portMAX_DELAY);
  s_resp_len = 0;
  s_resp_buf[0] = '\0';
  s_resp_ok = false;
  s_waiting_response = true;
  s_prompt_ok = false;
  s_wait_prompt = want_prompt;
  /* Always overwrite to clear a stale URC wait from a failed transaction */
  strlcpy(s_expect_urc, expect_urc ? expect_urc : "", sizeof(s_expect_urc));
  s_urc_line[0] = '\0';
  /* Drain stale signals (late response to a timed-out command) */
  xSemaphoreTake(s_resp_sem, 0);
  xSemaphoreTake(s_prompt_sem, 0);
  xSemaphoreTake(s_urc_sem, 0);
  xSemaphoreGive(s_buf_mutex);
}

static void cancel_wait(void) {
  xSemaphoreTake(s_buf_mutex, portMAX_DELAY);
  s_waiting_response = false;
  s_wait_prompt = false;
  s_expect_urc[0] = '\0';
  xSemaphoreGive(s_buf_mutex);
}

static void uart_send_cmd(const char *cmd) {
  uart_write_bytes(s_uart_num, cmd, strlen(cmd));
  uart_write_bytes(s_uart_num, "\r\n", 2);
  ESP_LOGD(TAG, "TX: %s", cmd);
}

/* Wait for the final result and copy the response */
static esp_err_t wait_final(const char *cmd, char *response, size_t resp_len,
                            uint32_t timeout_ms) {
  if (xSemaphoreTake(s_resp_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
    cancel_wait();
    ESP_LOGW(TAG, "AT timeout: %s", cmd);
    return ESP_ERR_TIMEOUT;
  }

  xSemaphoreTake(s_buf_mutex, portMAX_DELAY);
  if (response && resp_len > 0) {
    strlcpy(response, s_resp_buf, resp_len);
  }
  bool ok = s_resp_ok;
  if (!ok && !s_quiet)
    ESP_LOGW(TAG, "AT error: %s -> %s", cmd, s_resp_buf);
  xSemaphoreGive(s_buf_mutex);

  return ok ? ESP_OK : ESP_FAIL;
}

static esp_err_t at_cmd_locked(const char *cmd, char *response, size_t resp_len,
                               uint32_t timeout_ms, const char *expect_urc) {
  begin_cmd(false, expect_urc);
  uart_send_cmd(cmd);
  return wait_final(cmd, response, resp_len, timeout_ms);
}

/* Prompted command: send cmd, wait '>', send data (+Ctrl-Z if needed), wait result */
static esp_err_t at_cmd_data_locked(const char *cmd, const char *data,
                                    size_t data_len, bool ctrl_z,
                                    uint32_t timeout_ms,
                                    const char *expect_urc) {
  begin_cmd(true, expect_urc);
  uart_send_cmd(cmd);

  if (xSemaphoreTake(s_prompt_sem, pdMS_TO_TICKS(PROMPT_TIMEOUT_MS)) !=
          pdTRUE ||
      !s_prompt_ok) {
    /* Log the modem reply (ERROR / +CME ERROR / timeout) */
    char why[96];
    xSemaphoreTake(s_buf_mutex, portMAX_DELAY);
    strlcpy(why, s_resp_len ? s_resp_buf : "timeout", sizeof(why));
    xSemaphoreGive(s_buf_mutex);
    for (char *p = why; *p; p++)
      if (*p == '\n')
        *p = ' '; /* Single-line log */
    ESP_LOGW(TAG, "No '>' prompt: %s -> %s", cmd, why);
    if (ctrl_z)
      uart_write_bytes(s_uart_num, "\x1B", 1); /* ESC aborts CMGS */
    cancel_wait();
    return ESP_FAIL;
  }

  uart_write_bytes(s_uart_num, data, data_len);
  if (ctrl_z)
    uart_write_bytes(s_uart_num, "\x1A", 1);
  return wait_final(cmd, NULL, 0, timeout_ms);
}

/* Wait for the URC registered in begin_cmd; return the trailing result code
 * (after the last ',' or ':') */
static esp_err_t wait_urc_result(const char *what, uint32_t timeout_ms,
                                 int *code) {
  if (xSemaphoreTake(s_urc_sem, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
    cancel_wait();
    ESP_LOGW(TAG, "URC %s not received", what);
    return ESP_ERR_TIMEOUT;
  }
  xSemaphoreTake(s_buf_mutex, portMAX_DELAY);
  const char *p = strrchr(s_urc_line, ',');
  if (!p)
    p = strchr(s_urc_line, ':');
  *code = p ? atoi(p + 1) : -1;
  xSemaphoreGive(s_buf_mutex);
  return ESP_OK;
}

static bool at_lock(uint32_t timeout_ms) {
  if (!s_at_mutex)
    return false; /* modem_init not run or failed early */
  return xSemaphoreTake(s_at_mutex, pdMS_TO_TICKS(timeout_ms)) == pdTRUE;
}

static void at_unlock(void) { xSemaphoreGive(s_at_mutex); }

/**
 * @brief Power the module on with a PWRKEY pulse (only if it is not responding).
 */
static void modem_power_pulse(int pwrkey_pin, int active) {
  ESP_LOGI(TAG, "PWRKEY pulse %d ms", PWRKEY_PULSE_MS);
  gpio_set_level(pwrkey_pin, active);
  vTaskDelay(pdMS_TO_TICKS(PWRKEY_PULSE_MS));
  gpio_set_level(pwrkey_pin, !active);
}

static bool wait_alive(uint32_t timeout_ms) {
  const TickType_t start = xTaskGetTickCount();
  const TickType_t budget = pdMS_TO_TICKS(timeout_ms);
  while (xTaskGetTickCount() - start < budget) {
    if (modem_send_at("AT", NULL, 0, 1000) == ESP_OK)
      return true;
    vTaskDelay(pdMS_TO_TICKS(500));
  }
  return false;
}

/* Post-boot configuration (re-run whenever the module reboots) */
static esp_err_t modem_apply_config(void) {
  if (!at_lock(10000))
    return ESP_ERR_TIMEOUT;
  xSemaphoreTake(s_buf_mutex, portMAX_DELAY);
  const uint32_t generation = s_boot_generation;
  s_need_cfg = true;
  xSemaphoreGive(s_buf_mutex);

  /* Critical UART configuration: never announce success after AT failures. */
  const char *critical[] = {"ATE0", "AT+CMEE=2",
                            s_dtr_pin >= 0 ? "AT+CSCLK=1" : "AT+CSCLK=0"};
  esp_err_t err = ESP_OK;
  for (size_t i = 0; i < sizeof(critical) / sizeof(critical[0]); ++i) {
    err = at_cmd_locked(critical[i], NULL, 0, 2000, NULL);
    if (err != ESP_OK)
      goto done;
  }

  /* SIM services can be unavailable before CPIN READY. Report separately;
   * do not turn a SIM/storage error into an apparent UART/modem failure. */
  const char *optional[] = {"AT+CLIP=1", "AT+CMGF=1", "AT+CSCS=\"GSM\"",
                            "AT+CPMS=\"SM\",\"SM\",\"SM\"",
                            "AT+CNMI=2,1,0,0,0"};
  for (size_t i = 0; i < sizeof(optional) / sizeof(optional[0]); ++i) {
    if (at_cmd_locked(optional[i], NULL, 0, 2000, NULL) != ESP_OK)
      ESP_LOGW(TAG,
               "SIM service configuration failed: %s; check CPIN/SIM storage",
               optional[i]);
  }
done:
  xSemaphoreTake(s_buf_mutex, portMAX_DELAY);
  if (generation != s_boot_generation)
    err = ESP_ERR_INVALID_STATE;
  if (err == ESP_OK) {
    s_cfg_done = true;
    s_need_cfg = false;
  }
  xSemaphoreGive(s_buf_mutex);
  at_unlock();
  return err;
}

/* ============================ Public API ============================== */

/* Called only before RX task creation succeeds. Leave public AT API disabled.
 */
static void init_cleanup(void) {
  if (s_urc_sem)
    vSemaphoreDelete(s_urc_sem);
  if (s_prompt_sem)
    vSemaphoreDelete(s_prompt_sem);
  if (s_resp_sem)
    vSemaphoreDelete(s_resp_sem);
  if (s_buf_mutex)
    vSemaphoreDelete(s_buf_mutex);
  if (s_at_mutex)
    vSemaphoreDelete(s_at_mutex);
  s_at_mutex = s_buf_mutex = s_resp_sem = s_prompt_sem = s_urc_sem = NULL;
  uart_driver_delete(s_uart_num);
  s_uart_num = -1;
}

esp_err_t modem_init(int tx_pin, int rx_pin, int uart_num, int baudrate,
                     int pwrkey_pin, int pwrkey_active) {
  if (s_at_mutex)
    return ESP_ERR_INVALID_STATE; /* Prevent duplicate RX tasks. */
  s_uart_num = uart_num;

  /* UART setup */
  const uart_config_t uart_cfg = {
      .baud_rate = baudrate,
      .data_bits = UART_DATA_8_BITS,
      .parity = UART_PARITY_DISABLE,
      .stop_bits = UART_STOP_BITS_1,
      .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
      .source_clk = UART_SCLK_DEFAULT,
  };

  ESP_RETURN_ON_ERROR(
      uart_driver_install(uart_num, RX_BUF_SIZE * 2, RX_BUF_SIZE, 0, NULL, 0),
      TAG, "uart_driver_install failed");
  ESP_RETURN_ON_ERROR(uart_param_config(uart_num, &uart_cfg), TAG,
                      "uart_param_config failed");
  ESP_RETURN_ON_ERROR(uart_set_pin(uart_num, tx_pin, rx_pin, UART_PIN_NO_CHANGE,
                                   UART_PIN_NO_CHANGE),
                      TAG, "uart_set_pin failed");

  /* Sync primitives */
  s_at_mutex = xSemaphoreCreateMutex();
  s_buf_mutex = xSemaphoreCreateMutex();
  s_resp_sem = xSemaphoreCreateBinary();
  s_prompt_sem = xSemaphoreCreateBinary();
  s_urc_sem = xSemaphoreCreateBinary();
  if (!(s_at_mutex && s_buf_mutex && s_resp_sem && s_prompt_sem && s_urc_sem)) {
    ESP_LOGE(TAG, "Not enough memory for modem synchronization");
    init_cleanup();
    return ESP_ERR_NO_MEM;
  }

  /* Start RX task first to probe whether the module is already on */
  if (xTaskCreatePinnedToCore(modem_rx_task, "modem_rx", 6144, NULL, 10, NULL,
                              0) != pdPASS) {
    ESP_LOGE(TAG, "Cannot create modem_rx task");
    init_cleanup();
    return ESP_ERR_NO_MEM;
  }

  /* PWRKEY idle level */
  if (pwrkey_pin >= 0) {
    gpio_set_level(pwrkey_pin, !pwrkey_active);
    const gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << pwrkey_pin),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
  }

  /* Module may still be running (ESP32-only reset): pulsing PWRKEY would turn it off */
  /* Auto-power boards also need the full boot window (no PWRKEY available). */
  bool alive = wait_alive(pwrkey_pin >= 0 ? 2000 : BOOT_WAIT_MS);
  if (!alive && pwrkey_pin >= 0) {
    modem_power_pulse(pwrkey_pin, pwrkey_active);
    alive = wait_alive(BOOT_WAIT_MS);
  }
  if (!alive) {
    ESP_LOGE(TAG, "Module not responding");
    s_need_cfg = true; /* Configured later by modem_recover_if_rebooted once it responds */
    return ESP_ERR_TIMEOUT;
  }

  esp_err_t cfg_err = modem_apply_config();
  if (cfg_err == ESP_OK)
    ESP_LOGI(TAG, "Module AT/UART ready");
  return cfg_err;
}

/* ------------------------------------------------------------------ */
bool modem_recover_if_rebooted(void) {
  static TickType_t s_last_try = 0;
  if (!s_need_cfg || !s_at_mutex)
    return false;
  /* Bounded 5 s attempt so a missing modem does not stall the caller */
  if (s_last_try && xTaskGetTickCount() - s_last_try < pdMS_TO_TICKS(5000))
    return false;
  s_last_try = xTaskGetTickCount();
  if (modem_send_at("AT", NULL, 0, 1000) != ESP_OK)
    return false; /* "*ATREADY" = command accepted */
  ESP_LOGW(TAG, "Modem rebooted, reconfiguring");
  return modem_apply_config() == ESP_OK;
}

uint32_t modem_reboot_count(void) { return s_reboots; }

/* ------------------------------------------------------------------ */
esp_err_t modem_wait_network(const char *apn, uint32_t timeout_ms) {
  char resp[128] = "";
  if (s_need_cfg)
    return ESP_ERR_INVALID_STATE;
  const TickType_t start = xTaskGetTickCount();
  const TickType_t budget = pdMS_TO_TICKS(timeout_ms);

  /* SIM ready? */
  while (modem_send_at("AT+CPIN?", resp, sizeof(resp), 2000) != ESP_OK ||
         !strstr(resp, "READY")) {
    if (s_need_cfg || xTaskGetTickCount() - start >= budget) {
      ESP_LOGE(TAG, "SIM not ready: %s", resp);
      return ESP_ERR_INVALID_STATE;
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }

  if (apn && apn[0]) {
    char cmd[96];
    snprintf(cmd, sizeof(cmd), "AT+CGDCONT=1,\"IP\",\"%s\"", apn);
    modem_send_at(cmd, NULL, 0, 3000);
  }

  /* Wait for LTE registration: +CEREG: <n>,<stat>, stat 1 = home, 5 = roaming */
  for (;;) {
    int n = 0, stat = 0;
    if (modem_send_at("AT+CEREG?", resp, sizeof(resp), 2000) == ESP_OK) {
      const char *p = strstr(resp, "+CEREG:");
      if (p && sscanf(p, "+CEREG: %d,%d", &n, &stat) == 2 &&
          (stat == 1 || stat == 5)) {
        int rssi = 99, ber = 99;
        modem_get_signal_quality(&rssi, &ber);
        ESP_LOGI(TAG, "LTE registered (stat=%d, CSQ=%d)", stat, rssi);
        return ESP_OK;
      }
    }
    if (s_need_cfg || xTaskGetTickCount() - start >= budget)
      break;
    vTaskDelay(pdMS_TO_TICKS(2000));
  }

  ESP_LOGE(TAG, "LTE registration failed");
  return ESP_ERR_TIMEOUT;
}

/* ------------------------------------------------------------------ */
esp_err_t modem_send_at(const char *cmd, char *response, size_t resp_len,
                        uint32_t timeout_ms) {
  if (response && resp_len)
    response[0] = '\0';
  if (!at_lock(timeout_ms + 1000))
    return ESP_ERR_TIMEOUT;
  esp_err_t ret = at_cmd_locked(cmd, response, resp_len, timeout_ms, NULL);
  at_unlock();
  return ret;
}

/* ------------------------------------------------------------------ */
esp_err_t modem_send_sms(const char *phone_number, const char *message) {
  ESP_LOGI(TAG, "SMS -> %s: %s", phone_number, message);

  char cmd[64];
  snprintf(cmd, sizeof(cmd), "AT+CMGS=\"%s\"", phone_number);
  size_t len = strnlen(message, SMS_MAX_LEN);

  if (!at_lock(30000))
    return ESP_ERR_TIMEOUT;
  /* CMGS -> '>' -> body + Ctrl-Z -> +CMGS: n, OK (may take tens of seconds) */
  esp_err_t err = at_cmd_data_locked(cmd, message, len, true, 60000, NULL);
  at_unlock();

  if (err == ESP_OK)
    ESP_LOGI(TAG, "SMS sent");
  else
    ESP_LOGE(TAG, "SMS failed");
  return err;
}

/* ------------------------------------------------------------------ */
esp_err_t modem_call(const char *phone_number) {
  ESP_LOGI(TAG, "Calling %s", phone_number);

  char cmd[64];
  snprintf(cmd, sizeof(cmd), "ATD%s;", phone_number);
  return modem_send_at(cmd, NULL, 0, 10000);
}

/* ------------------------------------------------------------------ */
esp_err_t modem_hangup(void) {
  esp_err_t err = modem_send_at("ATH", NULL, 0, 3000);
  if (err != ESP_OK)
    err = modem_send_at("AT+CHUP", NULL, 0, 3000);
  return err;
}

/* ------------------------------------------------------------------ */
void modem_set_ring_callback(modem_ring_cb_t cb) { s_ring_cb = cb; }

/* ========================== MQTT qua AT ============================== */

/* Drop any stale MQTT session (kept by the module across ESP32 resets). Errors ignored. */
static void mqtt_cleanup_locked(void) {
  int code;
  s_quiet = true; /* ERROR is expected when no session exists */
  if (at_cmd_locked("AT+CMQTTDISC=0,60", NULL, 0, 3000, "+CMQTTDISC:") ==
      ESP_OK) {
    wait_urc_result("DISC", 5000, &code);
  }
  at_cmd_locked("AT+CMQTTREL=0", NULL, 0, 3000, NULL);
  if (at_cmd_locked("AT+CMQTTSTOP", NULL, 0, 3000, "+CMQTTSTOP:") == ESP_OK) {
    wait_urc_result("STOP", 5000, &code);
  }
  cancel_wait();
  s_quiet = false;
}

static int s_keepalive_s = 60;

void modem_mqtt_set_keepalive(int seconds) {
  if (seconds >= 30 && seconds <= 3600)
    s_keepalive_s = seconds;
}

esp_err_t modem_mqtt_connect(const char *broker_uri, const char *client_id) {
  char cmd[256];
  int code = -1;
  esp_err_t err;

  if (!at_lock(10000))
    return ESP_ERR_TIMEOUT;
  s_mqtt_connected = false;
  mqtt_cleanup_locked();

  /* 1. Start MQTT service -> +CMQTTSTART: 0 */
  err = at_cmd_locked("AT+CMQTTSTART", NULL, 0, 5000, "+CMQTTSTART:");
  if (err == ESP_OK)
    err = wait_urc_result("CMQTTSTART", 15000, &code);
  if (err != ESP_OK || code != 0) {
    ESP_LOGE(TAG, "CMQTTSTART failed (err=%d, code=%d)", err, code);
    err = ESP_FAIL;
    goto out;
  }

  /* 2. Acquire client (0 = plain TCP) */
  snprintf(cmd, sizeof(cmd), "AT+CMQTTACCQ=0,\"%s\",0", client_id);
  err = at_cmd_locked(cmd, NULL, 0, 3000, NULL);
  if (err != ESP_OK)
    goto out;

  /* 3. Connect to broker -> +CMQTTCONNECT: 0,0 */
  /* Long keep-alive -> fewer PINGREQs -> less radio-on time */
  snprintf(cmd, sizeof(cmd), "AT+CMQTTCONNECT=0,\"%s\",%d,1", broker_uri,
           s_keepalive_s);
  err = at_cmd_locked(cmd, NULL, 0, 5000, "+CMQTTCONNECT:");
  if (err == ESP_OK)
    err = wait_urc_result("CMQTTCONNECT", 30000, &code);
  if (err != ESP_OK || code != 0) {
    ESP_LOGE(TAG, "MQTT connect failed (err=%d, code=%d)", err, code);
    err = ESP_FAIL;
    goto out;
  }

  s_mqtt_connected = true;
  ESP_LOGI(TAG, "MQTT connected -> %s", broker_uri);

out:
  at_unlock();
  return err;
}

/* ------------------------------------------------------------------ */
esp_err_t modem_mqtt_publish(const char *topic, const char *payload, int qos) {
  return modem_mqtt_publish_ex(topic, payload, qos, false);
}

esp_err_t modem_mqtt_publish_ex(const char *topic, const char *payload, int qos,
                                bool retain) {
  char cmd[64];
  int code = -1;
  esp_err_t err;
  size_t topic_len = strlen(topic);
  size_t payload_len = strlen(payload);

  if (!s_mqtt_connected)
    return ESP_ERR_INVALID_STATE;
  if (!at_lock(10000))
    return ESP_ERR_TIMEOUT;

  /* Topic: command -> '>' -> data -> OK */
  snprintf(cmd, sizeof(cmd), "AT+CMQTTTOPIC=0,%u", (unsigned)topic_len);
  err = at_cmd_data_locked(cmd, topic, topic_len, false, 3000, NULL);
  if (err != ESP_OK)
    goto out;

  /* Payload */
  snprintf(cmd, sizeof(cmd), "AT+CMQTTPAYLOAD=0,%u", (unsigned)payload_len);
  err = at_cmd_data_locked(cmd, payload, payload_len, false, 3000, NULL);
  if (err != ESP_OK)
    goto out;

  /* Publish -> +CMQTTPUB: 0,0 */
  /* AT+CMQTTPUB=<client>,<qos>,<timeout>,<retained> */
  snprintf(cmd, sizeof(cmd), "AT+CMQTTPUB=0,%d,60,%d", qos, retain ? 1 : 0);
  err = at_cmd_locked(cmd, NULL, 0, 5000, "+CMQTTPUB:");
  if (err == ESP_OK)
    err = wait_urc_result("CMQTTPUB", 15000, &code);
  if (err == ESP_OK && code != 0) {
    ESP_LOGW(TAG, "Publish failed code=%d", code);
    err = ESP_FAIL;
  }

out:
  if (err != ESP_OK) {
    /* Topic/payload/publish failure means the modem MQTT session is broken:
     * let notify_task reconnect */
    s_mqtt_connected = false;
    ESP_LOGW(TAG, "Publish failed, marking MQTT down for reconnect");
  }
  at_unlock();
  return err;
}

/* ------------------------------------------------------------------ */
esp_err_t modem_mqtt_subscribe(const char *topic, int qos,
                               modem_mqtt_msg_cb_t cb) {
  char cmd[64];
  int code = -1;
  esp_err_t err;
  size_t topic_len = strlen(topic);

  s_mqtt_cb = cb;
  if (!s_mqtt_connected)
    return ESP_ERR_INVALID_STATE;
  if (!at_lock(10000))
    return ESP_ERR_TIMEOUT;

  snprintf(cmd, sizeof(cmd), "AT+CMQTTSUBTOPIC=0,%u,%d", (unsigned)topic_len,
           qos);
  err = at_cmd_data_locked(cmd, topic, topic_len, false, 3000, NULL);
  if (err != ESP_OK)
    goto out;

  /* -> +CMQTTSUB: 0,0 */
  err = at_cmd_locked("AT+CMQTTSUB=0", NULL, 0, 5000, "+CMQTTSUB:");
  if (err == ESP_OK)
    err = wait_urc_result("CMQTTSUB", 15000, &code);
  if (err == ESP_OK && code != 0) {
    ESP_LOGW(TAG, "Subscribe failed code=%d", code);
    err = ESP_FAIL;
  }
  if (err == ESP_OK)
    ESP_LOGI(TAG, "Subscribed %s", topic);

out:
  at_unlock();
  return err;
}

/* ------------------------------------------------------------------ */
esp_err_t modem_mqtt_disconnect(void) {
  if (!at_lock(10000))
    return ESP_ERR_TIMEOUT;
  mqtt_cleanup_locked();
  s_mqtt_connected = false;
  at_unlock();
  return ESP_OK;
}

/* ------------------------------------------------------------------ */
bool modem_mqtt_is_connected(void) { return s_mqtt_connected; }

/* ============================ Utilities =============================== */

bool modem_is_alive(void) {
  return modem_send_at("AT", NULL, 0, 1000) == ESP_OK;
}

/* ------------------------------------------------------------------ */
esp_err_t modem_get_imei(char *imei_buf, size_t buf_len) {
  char resp[128];
  esp_err_t err = modem_send_at("AT+GSN", resp, sizeof(resp), 2000);
  if (err != ESP_OK)
    return err;

  /* Response format: "86xxxxxxxxxxxxxxx\nOK\n" */
  char *p = resp;
  while (*p && (*p < '0' || *p > '9'))
    p++; /* Skip first char */
  int i = 0;
  while (*p >= '0' && *p <= '9' && i < (int)buf_len - 1) {
    imei_buf[i++] = *p++;
  }
  imei_buf[i] = '\0';

  return (i > 0) ? ESP_OK : ESP_FAIL;
}

/* ------------------------------------------------------------------ */
esp_err_t modem_get_signal_quality(int *rssi, int *ber) {
  char resp[128];
  esp_err_t err = modem_send_at("AT+CSQ", resp, sizeof(resp), 2000);
  if (err != ESP_OK)
    return err;

  /* Response: +CSQ: 18,0 */
  char *p = strstr(resp, "+CSQ:");
  if (!p)
    return ESP_FAIL;

  if (sscanf(p, "+CSQ: %d,%d", rssi, ber) == 2) {
    return ESP_OK;
  }
  return ESP_FAIL;
}

/* ============================ DTR sleep =============================== */
void modem_set_dtr_pin(int pin) {
  s_dtr_pin = pin;
  if (pin < 0)
    return;
  gpio_hold_dis(pin); /* DTR may be latched high from deep sleep */
  gpio_set_level(pin, 0);
  const gpio_config_t io = {.pin_bit_mask = 1ULL << pin,
                            .mode = GPIO_MODE_OUTPUT};
  gpio_config(&io);
  gpio_set_level(pin, 0);         /* DTR low wakes the module */
  vTaskDelay(pdMS_TO_TICKS(100)); /* Module needs ~50 ms before accepting commands */
}

esp_err_t modem_sleep(void) {
  if (s_dtr_pin < 0)
    return ESP_ERR_NOT_SUPPORTED;
  if (!at_lock(10000))
    return ESP_ERR_TIMEOUT;
  gpio_set_level(s_dtr_pin, 1); /* Module sleeps by itself when idle */
  gpio_hold_en(s_dtr_pin);      /* Hold high through ESP32 deep sleep */
  at_unlock();                  /* No AT commands after this point: module UART is off */
  ESP_LOGI(TAG, "Modem -> sleep (DTR=1), network registration kept");
  return ESP_OK;
}

/* ============================ SMS read ================================ */
void modem_set_sms_callback(modem_sms_cb_t cb) { s_sms_cb = cb; }

/* Return the n-th (0-based) double-quoted field of a line */
static bool quoted_field(const char *line, int n, char *out, size_t len) {
  const char *p = line;
  for (int i = 0;; i++) {
    const char *q1 = strchr(p, '"');
    if (!q1)
      return false;
    const char *q2 = strchr(q1 + 1, '"');
    if (!q2)
      return false;
    if (i == n) {
      size_t l = (size_t)(q2 - q1 - 1);
      if (l >= len)
        l = len - 1;
      memcpy(out, q1 + 1, l);
      out[l] = '\0';
      return true;
    }
    p = q2 + 1;
  }
}

/* Walk a response of the form: <header with number>\n<body>\n ... OK */
static int parse_sms_list(char *resp, const char *hdr, int num_field,
                          modem_sms_text_cb_t cb) {
  int count = 0;
  char *save = NULL;
  for (char *line = strtok_r(resp, "\n", &save); line;
       line = strtok_r(NULL, "\n", &save)) {
    if (!starts_with(line, hdr))
      continue;
    char number[24] = "";
    quoted_field(line, num_field, number, sizeof(number));
    char *text = strtok_r(NULL, "\n", &save);
    if (!text || strcmp(text, "OK") == 0)
      break;
    ESP_LOGI(TAG, "SMS from %s: %s", number, text);
    if (cb)
      cb(number, text);
    count++;
  }
  return count;
}

esp_err_t modem_sms_read(int index, modem_sms_text_cb_t cb) {
  char cmd[24];
  static char resp[AT_RESP_BUF_SIZE];
  modem_send_at("AT+CMGF=1", NULL, 0,
                1000); /* Force text mode (modem may have just rebooted) */
  snprintf(cmd, sizeof(cmd), "AT+CMGR=%d", index);
  esp_err_t err = modem_send_at(cmd, resp, sizeof(resp), 5000);
  if (err != ESP_OK)
    return err;
  parse_sms_list(resp, "+CMGR:", 1, cb); /* "REC UNREAD","<number>",... */
  snprintf(cmd, sizeof(cmd), "AT+CMGD=%d", index);
  modem_send_at(cmd, NULL, 0, 5000); /* Delete to keep SIM storage free */
  return ESP_OK;
}

int modem_sms_read_unread(modem_sms_text_cb_t cb) {
  static char resp[AT_RESP_BUF_SIZE];
  modem_send_at("AT+CMGF=1", NULL, 0, 1000);
  if (modem_send_at("AT+CMGL=\"REC UNREAD\"", resp, sizeof(resp), 8000) !=
      ESP_OK)
    return 0;
  int n =
      parse_sms_list(resp, "+CMGL:", 1, cb); /* <idx>,"REC UNREAD","<number>",... */
  modem_send_at("AT+CMGD=1,3", NULL, 0, 8000); /* Delete read / sent messages */
  return n;
}