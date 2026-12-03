/**
 * @file lis3dsh.c
 * @brief LIS3DSH accelerometer driver (ESP-IDF i2c_master API).
 *
 * Awake: 50 Hz ODR, +-2 g, BDU, auto-increment. Software motion detection:
 *   - Baseline b = EMA of acceleration (alpha 1/32, ~0.64 s), tracks gravity/tilt.
 *   - d = max |a - b| over 3 axes; d > threshold for N consecutive samples -> callback.
 *   - Baseline is frozen while above threshold; after each event it is re-learned for 0.5 s.
 *
 * Deep sleep: on-chip state machine SM1 at 25 Hz ignores the gravity axis and
 * latches INT1 when either remaining axis exceeds |baseline| + delta, waking
 * the ESP32 via ext1. Sensor current in this mode is a few tens of uA.
 */

#include "lis3dsh.h"

#include <stdlib.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "LIS3DSH";

/* ========================== Thanh ghi ================================ */
#define REG_WHO_AM_I   0x0F
#define REG_CTRL_REG4  0x20   /* ODR[7:4] BDU Zen Yen Xen */
#define REG_CTRL_REG1  0x21   /* SM1: HYST1[7:5] SM1_PIN(3) SM1_EN(0) */
#define REG_CTRL_REG2  0x22   /* SM2 */
#define REG_CTRL_REG3  0x23   /* DR_EN IEA IEL INT2_EN INT1_EN VFILT - STRT */
#define REG_CTRL_REG5  0x24   /* BW[7:6] FSCALE[5:3] */
#define REG_CTRL_REG6  0x25   /* BOOT FIFO_EN WTM_EN ADD_INC ... */
#define REG_OUT_X_L    0x28
#define REG_ST1_1      0x40   /* SM1 program: 0x40..0x4F */
#define REG_THRS1_1    0x57
#define REG_MASK1_B    0x59
#define REG_MASK1_A    0x5A
#define REG_SETT1      0x5B
#define REG_OUTS1      0x5F   /* Read clears the SM1 latched interrupt */

#define WHO_AM_I_VALUE 0x3F
#define I2C_TIMEOUT_MS 50

#define CTRL4_AWAKE    0x5F    /* 50 Hz, BDU, XYZ */
#define CTRL4_SLEEP    0x4F    /* 25 Hz, BDU, XYZ: enough for vibration, lower current */
#define THRS_LSB_MG    15.625f /* SM compares the data MSB: +-2 g -> 2000/128 mg/LSB */

#define SAMPLE_MS      20      /* 50 Hz */
#define EMA_SHIFT      5       /* alpha = 1/32 */
#define COOLDOWN_MS    500
#define WARMUP_SAMPLES 50      /* Learn baseline only during the first 1 s */
#define RELEARN_FROM   25      /* Re-learn baseline for 0.5 s after each event */

/* ============================ State =================================== */
static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;
static TaskHandle_t        s_task    = NULL;
static lis3dsh_motion_cb_t s_cb      = NULL;
static volatile uint16_t   s_thr_mg  = 256;
static volatile uint8_t    s_need    = 2;

/* Pause the task safely (never mid I2C transaction) */
static volatile bool       s_pause_req = false;
static SemaphoreHandle_t   s_paused    = NULL;
static SemaphoreHandle_t   s_resume    = NULL;

/* Baseline restored after deep sleep: detect motion immediately, skip the 1 s learning */
static bool    s_has_preset = false;
static int16_t s_preset[3];

/* ============================ Internal ================================ */
static esp_err_t reg_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

static esp_err_t reg_read(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, data, len, I2C_TIMEOUT_MS);
}

/* Awake-mode configuration. Called at init, after a chip reset and on sleep cancel. */
static esp_err_t config_awake(void)
{
    uint8_t dummy;
    esp_err_t e = reg_write(REG_CTRL_REG1, 0x00);          /* Disable SM1 (stale sleep program) */
    if (e == ESP_OK) e = reg_write(REG_CTRL_REG2, 0x00);   /* Disable SM2 */
    if (e == ESP_OK) e = reg_write(REG_CTRL_REG6, 0x10);   /* ADD_INC */
    if (e == ESP_OK) e = reg_write(REG_CTRL_REG5, 0x00);   /* +-2 g, 800 Hz bandwidth */
    if (e == ESP_OK) e = reg_write(REG_CTRL_REG3, 0x00);   /* Interrupts off */
    if (e == ESP_OK) e = reg_write(REG_CTRL_REG4, CTRL4_AWAKE);
    if (e == ESP_OK) reg_read(REG_OUTS1, &dummy, 1);       /* Clear any pending latched interrupt */
    return e;
}

static void motion_task(void *arg)
{
    int32_t bx = 0, by = 0, bz = 0;   /* Baseline scaled by 2^EMA_SHIFT to keep the fractional part */
    int warm = 0, over = 0;
    int d_max = 0, n_log = 0, n_chk = 0;
    uint32_t n_reinit = 0;

    if (s_has_preset) {
        bx = s_preset[0] * (1 << EMA_SHIFT);
        by = s_preset[1] * (1 << EMA_SHIFT);
        bz = s_preset[2] * (1 << EMA_SHIFT);
        warm = WARMUP_SAMPLES;
    }
    TickType_t last = xTaskGetTickCount();

    for (;;) {
        if (s_pause_req) {
            xSemaphoreGive(s_paused);
            xSemaphoreTake(s_resume, portMAX_DELAY);
            warm = 0;
            last = xTaskGetTickCount();
            continue;
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(SAMPLE_MS));

        /* Every 1 s verify the configuration survived (brown-out resets CTRL4 to 0x07, power-down) */
        if (++n_chk >= 1000 / SAMPLE_MS) {
            n_chk = 0;
            uint8_t c4 = 0;
            if (reg_read(REG_CTRL_REG4, &c4, 1) == ESP_OK && c4 != CTRL4_AWAKE) {
                config_awake();
                warm = 0;
                if (++n_reinit <= 5 || n_reinit % 20 == 0)
                    ESP_LOGW(TAG, "Configuration lost (CTRL4=0x%02X, chip reset?), reconfiguring, count %lu",
                             c4, (unsigned long)n_reinit);
                vTaskDelay(pdMS_TO_TICKS(30));
                last = xTaskGetTickCount();
                continue;
            }
        }

        int16_t x, y, z;
        if (lis3dsh_read_accel(&x, &y, &z) != ESP_OK) continue;

        if (warm == 0) { bx = x * (1 << EMA_SHIFT); by = y * (1 << EMA_SHIFT); bz = z * (1 << EMA_SHIFT); }

        int dx = abs(x - (bx >> EMA_SHIFT));
        int dy = abs(y - (by >> EMA_SHIFT));
        int dz = abs(z - (bz >> EMA_SHIFT));
        int d  = dx > dy ? dx : dy;
        if (dz > d) d = dz;

        if (warm >= WARMUP_SAMPLES && d > d_max) d_max = d;
        if (++n_log >= 5000 / SAMPLE_MS) {
            ESP_LOGD(TAG, "Peak motion in 5 s: %d mg (threshold %u) | a=%d,%d,%d",
                     d_max, (unsigned)s_thr_mg, x, y, z);
            d_max = 0;
            n_log = 0;
        }

        bool exceed = (warm >= WARMUP_SAMPLES) && (d > s_thr_mg);
        if (!exceed) {
            bx += x - (bx >> EMA_SHIFT);   /* EMA: b += (a - b) / 32 */
            by += y - (by >> EMA_SHIFT);
            bz += z - (bz >> EMA_SHIFT);
            if (warm < WARMUP_SAMPLES) warm++;
            over = 0;
            continue;
        }

        if (++over < s_need) continue;

        ESP_LOGW(TAG, "Motion detected: d=%d mg (x=%d y=%d z=%d)", d, x, y, z);
        if (s_cb) s_cb();
        over = 0;
        vTaskDelay(pdMS_TO_TICKS(COOLDOWN_MS));
        last = xTaskGetTickCount();
        warm = RELEARN_FROM;           /* Fast baseline re-learn (0.5 s) */
    }
}

static bool pause_task(void)
{
    if (!s_task) return true;
    s_pause_req = true;
    return xSemaphoreTake(s_paused, pdMS_TO_TICKS(500)) == pdTRUE;
}

static void resume_task(void)
{
    if (!s_task) return;
    s_pause_req = false;
    xSemaphoreGive(s_resume);
}

/* ============================ Public API ============================== */
void lis3dsh_preset_baseline(int16_t x, int16_t y, int16_t z)
{
    s_preset[0] = x; s_preset[1] = y; s_preset[2] = z;
    s_has_preset = true;
}

esp_err_t lis3dsh_init(int sda_pin, int scl_pin, int i2c_num, int freq_hz, uint8_t addr)
{
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port          = i2c_num,
        .sda_io_num        = sda_pin,
        .scl_io_num        = scl_pin,
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_cfg, &s_bus), TAG, "i2c bus");

    uint8_t other = (addr == 0x1E) ? 0x1D : 0x1E;
    if (i2c_master_probe(s_bus, addr, I2C_TIMEOUT_MS) != ESP_OK) {
        if (i2c_master_probe(s_bus, other, I2C_TIMEOUT_MS) != ESP_OK) {
            ESP_LOGE(TAG, "LIS3DSH not found at 0x%02X/0x%02X", addr, other);
            i2c_del_master_bus(s_bus);
            s_bus = NULL;
            return ESP_ERR_NOT_FOUND;
        }
        ESP_LOGW(TAG, "LIS3DSH found at 0x%02X, update ACCEL_I2C_ADDR", other);
        addr = other;
    }

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr,
        .scl_speed_hz    = freq_hz,
    };
    ESP_RETURN_ON_ERROR(i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev), TAG, "add dev");

    uint8_t id = 0;
    ESP_RETURN_ON_ERROR(reg_read(REG_WHO_AM_I, &id, 1), TAG, "WHO_AM_I");
    if (id != WHO_AM_I_VALUE) {
        ESP_LOGE(TAG, "WHO_AM_I=0x%02X (mong 0x3F)", id);
        return ESP_ERR_INVALID_RESPONSE;
    }

    ESP_RETURN_ON_ERROR(config_awake(), TAG, "config");
    vTaskDelay(pdMS_TO_TICKS(50));

    int16_t x, y, z;
    ESP_RETURN_ON_ERROR(lis3dsh_read_accel(&x, &y, &z), TAG, "read");
    ESP_LOGI(TAG, "LIS3DSH OK @0x%02X | a = %d, %d, %d mg%s", addr, x, y, z,
             s_has_preset ? " | using sleep baseline" : "");

    s_paused = xSemaphoreCreateBinary();
    s_resume = xSemaphoreCreateBinary();
    configASSERT(s_paused && s_resume);
    xTaskCreate(motion_task, "lis3dsh", 3072, NULL, 8, &s_task);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
esp_err_t lis3dsh_prepare_sleep(uint16_t delta_mg, int16_t baseline[3])
{
    ESP_RETURN_ON_FALSE(s_dev, ESP_ERR_INVALID_STATE, TAG, "not initialized");
    if (!pause_task()) return ESP_ERR_TIMEOUT;

    /* 1. Measure gravity while stationary: mean of 8 samples */
    int32_t sx = 0, sy = 0, sz = 0;
    int n = 0;
    for (int i = 0; i < 8; i++) {
        int16_t x, y, z;
        if (lis3dsh_read_accel(&x, &y, &z) == ESP_OK) { sx += x; sy += y; sz += z; n++; }
        vTaskDelay(pdMS_TO_TICKS(25));
    }
    if (n == 0) { resume_task(); return ESP_FAIL; }
    int16_t g[3] = { (int16_t)(sx / n), (int16_t)(sy / n), (int16_t)(sz / n) };
    for (int i = 0; i < 3; i++) baseline[i] = g[i];

    /* 2. Ignore the gravity axis (largest |g|), monitor the other two */
    int dom = 0;
    for (int i = 1; i < 3; i++) if (abs(g[i]) > abs(g[dom])) dom = i;
    static const uint8_t axis_mask[3] = { 0xC0, 0x30, 0x0C };   /* X, Y, Z positive/negative */
    uint8_t mask = 0xFC & ~axis_mask[dom];

    int rest = 0;
    for (int i = 0; i < 3; i++) if (i != dom && abs(g[i]) > rest) rest = abs(g[i]);
    int thr = (int)((rest + delta_mg) / THRS_LSB_MG + 0.999f);
    if (thr < 2) thr = 2;
    if (thr > 127) thr = 127;

    /* 3. Load SM1: state 1 waits for GNTH1 (any axis above threshold),
     *    state 2 = CONT (raise interrupt and restart) */
    uint8_t dummy;
    esp_err_t e = reg_write(REG_CTRL_REG1, 0x00);
    if (e == ESP_OK) e = reg_write(REG_CTRL_REG4, CTRL4_SLEEP);
    if (e == ESP_OK) e = reg_write(REG_CTRL_REG5, 0x00);
    if (e == ESP_OK) e = reg_write(REG_THRS1_1, (uint8_t)thr);
    if (e == ESP_OK) e = reg_write(REG_ST1_1, 0x05);       /* NOP | GNTH1 */
    if (e == ESP_OK) e = reg_write(REG_ST1_1 + 1, 0x11);   /* CONT */
    if (e == ESP_OK) e = reg_write(REG_ST1_1 + 2, 0x00);
    if (e == ESP_OK) e = reg_write(REG_MASK1_B, mask);
    if (e == ESP_OK) e = reg_write(REG_MASK1_A, mask);
    if (e == ESP_OK) e = reg_write(REG_SETT1, 0x01);       /* SITR: CONT raises interrupt */
    if (e == ESP_OK) e = reg_write(REG_CTRL_REG3, 0x48);   /* INT1_EN, active high, latched */
    if (e == ESP_OK) reg_read(REG_OUTS1, &dummy, 1);       /* Clear stale interrupt */
    if (e == ESP_OK) e = reg_write(REG_CTRL_REG1, 0x01);   /* Enable SM1 routed to INT1 */

    if (e != ESP_OK) { config_awake(); resume_task(); return e; }
    ESP_LOGI(TAG, "Sleep: g=%d,%d,%d mg, ignore axis %c, threshold %d mg (THRS=%d)",
             g[0], g[1], g[2], "XYZ"[dom], (int)(thr * THRS_LSB_MG), thr);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
esp_err_t lis3dsh_resume(void)
{
    ESP_RETURN_ON_FALSE(s_dev, ESP_ERR_INVALID_STATE, TAG, "not initialized");
    esp_err_t e = config_awake();
    resume_task();
    return e;
}

/* ------------------------------------------------------------------ */
void lis3dsh_set_motion_threshold_mg(uint16_t mg) { s_thr_mg = mg; }
void lis3dsh_set_motion_samples(uint8_t n)        { s_need = n ? n : 1; }
void lis3dsh_set_motion_callback(lis3dsh_motion_cb_t cb) { s_cb = cb; }
bool lis3dsh_is_ready(void) { return s_dev != NULL; }

/* ------------------------------------------------------------------ */
esp_err_t lis3dsh_read_accel(int16_t *x, int16_t *y, int16_t *z)
{
    ESP_RETURN_ON_FALSE(s_dev, ESP_ERR_INVALID_STATE, TAG, "not initialized");

    uint8_t raw[6];
    ESP_RETURN_ON_ERROR(reg_read(REG_OUT_X_L, raw, sizeof(raw)), TAG, "read");

    /* +-2 g: 0.06 mg/digit */
    *x = (int16_t)(((int16_t)(raw[0] | (raw[1] << 8))) * 6 / 100);
    *y = (int16_t)(((int16_t)(raw[2] | (raw[3] << 8))) * 6 / 100);
    *z = (int16_t)(((int16_t)(raw[4] | (raw[5] << 8))) * 6 / 100);
    return ESP_OK;
}
