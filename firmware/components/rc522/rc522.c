/**
 * @file rc522.c
 * @brief MFRC522 SPI driver: REQA + cascade level 1 anti-collision (4-byte UID).
 *
 * 7-byte UID cards return 0x88 (cascade tag) as the first byte; the driver still
 * reports 4 bytes, which is sufficient to tell cards apart but is not the full UID.
 * The callback fires once per card presentation (card must be removed to re-trigger).
 */

#include "rc522.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "RC522";

/* ========================== Thanh ghi MFRC522 ======================== */
#define REG_COMMAND      0x01
#define REG_COM_IRQ      0x04
#define REG_ERROR        0x06
#define REG_FIFO_DATA    0x09
#define REG_FIFO_LEVEL   0x0A
#define REG_CONTROL      0x0C
#define REG_BIT_FRAMING  0x0D
#define REG_COLL         0x0E
#define REG_MODE         0x11
#define REG_TX_CONTROL   0x14
#define REG_TX_ASK       0x15
#define REG_RF_CFG       0x26
#define REG_T_MODE       0x2A
#define REG_T_PRESCALER  0x2B
#define REG_T_RELOAD_H   0x2C
#define REG_T_RELOAD_L   0x2D
#define REG_VERSION      0x37

#define CMD_IDLE         0x00
#define CMD_TRANSCEIVE   0x0C
#define CMD_SOFT_RESET   0x0F

#define PICC_REQA        0x26
#define PICC_ANTICOLL_1  0x93

#define SCAN_PERIOD_MS   100
#define REMOVE_MISSES    3       /* Card absent for 3 consecutive scans = removed */

static spi_device_handle_t s_spi = NULL;
static rc522_tag_cb_t      s_cb  = NULL;
static TaskHandle_t        s_task = NULL;

/* Diagnostics (logged every 5 s) */
static uint32_t st_scan, st_atqa, st_err, st_ac_fail, st_bcc_fail;
static uint8_t  st_last_err;

/* ============================ Low-level SPI =========================== */
static esp_err_t reg_write(uint8_t reg, uint8_t val)
{
    spi_transaction_t t = {
        .length    = 16,
        .flags     = SPI_TRANS_USE_TXDATA,
        .tx_data   = { (uint8_t)((reg << 1) & 0x7E), val },
    };
    return spi_device_polling_transmit(s_spi, &t);
}

static uint8_t reg_read(uint8_t reg)
{
    spi_transaction_t t = {
        .length    = 16,
        .flags     = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA,
        .tx_data   = { (uint8_t)(((reg << 1) & 0x7E) | 0x80), 0x00 },
    };
    if (spi_device_polling_transmit(s_spi, &t) != ESP_OK) return 0;
    return t.rx_data[1];
}

static void reg_set_bits(uint8_t reg, uint8_t mask)
{
    reg_write(reg, reg_read(reg) | mask);
}

static void reg_clear_bits(uint8_t reg, uint8_t mask)
{
    reg_write(reg, reg_read(reg) & ~mask);
}

/* ============================ Card transceive ========================= */
/**
 * Send tx through the FIFO and receive rx. tx_last_bits: valid bits in the last byte (0 = 8).
 * Returns bytes received, <0 on error/timeout.
 */
static int transceive(const uint8_t *tx, int tx_len, uint8_t tx_last_bits,
                      uint8_t *rx, int rx_max)
{
    reg_write(REG_COMMAND, CMD_IDLE);
    reg_write(REG_COM_IRQ, 0x7F);           /* Clear IRQ flags */
    reg_write(REG_FIFO_LEVEL, 0x80);        /* Flush FIFO */
    for (int i = 0; i < tx_len; i++) reg_write(REG_FIFO_DATA, tx[i]);
    reg_write(REG_BIT_FRAMING, tx_last_bits & 0x07);
    reg_write(REG_COMMAND, CMD_TRANSCEIVE);
    reg_set_bits(REG_BIT_FRAMING, 0x80);    /* StartSend */

    /* ~15 ms hardware timer (TPrescaler/TReload) raises TimerIRq */
    uint8_t irq = 0;
    int guard = 0;
    for (;;) {
        irq = reg_read(REG_COM_IRQ);
        if (irq & 0x30) break;              /* RxIRq | IdleIRq */
        if (irq & 0x01) goto fail;          /* TimerIRq: no card */
        if (++guard > 2000) goto fail;      /* Guard against an SPI fault hang */
    }
    reg_clear_bits(REG_BIT_FRAMING, 0x80);

    uint8_t err = reg_read(REG_ERROR);
    if (err & 0x13) {                            /* BufferOvfl|Parity|Protocol */
        st_err++; st_last_err = err;
        return -1;
    }

    int n = reg_read(REG_FIFO_LEVEL);
    if (n > rx_max) n = rx_max;
    for (int i = 0; i < n; i++) rx[i] = reg_read(REG_FIFO_DATA);
    return n;

fail:
    reg_clear_bits(REG_BIT_FRAMING, 0x80);
    return -1;
}

/* REQA + anti-collision level 1 -> 4-byte UID */
static bool read_uid(uint8_t uid[4])
{
    uint8_t buf[5];

    reg_clear_bits(REG_COLL, 0x80);              /* ValuesAfterColl */
    uint8_t req = PICC_REQA;
    st_scan++;
    if (transceive(&req, 1, 7, buf, sizeof(buf)) != 2) return false;  /* ATQA 2 byte */
    st_atqa++;

    uint8_t ac[2] = { PICC_ANTICOLL_1, 0x20 };
    if (transceive(ac, 2, 0, buf, sizeof(buf)) != 5) { st_ac_fail++; return false; }

    uint8_t bcc = buf[0] ^ buf[1] ^ buf[2] ^ buf[3];
    if (bcc != buf[4]) { st_bcc_fail++; return false; }

    memcpy(uid, buf, 4);
    return true;
}

/* Timer/RF/antenna configuration. Called at init and after a detected chip reset. */
static void rc522_config(void)
{
    reg_write(REG_T_MODE, 0x8D);        /* TAuto, prescaler cao */
    reg_write(REG_T_PRESCALER, 0x3E);   /* 13.56 MHz / (2*0xD3E+1) = ~2 kHz */
    reg_write(REG_T_RELOAD_H, 0);
    reg_write(REG_T_RELOAD_L, 30);      /* 30 x 0.5 ms = ~15 ms timeout */
    reg_write(REG_TX_ASK, 0x40);        /* 100% ASK */
    reg_write(REG_MODE, 0x3D);          /* CRC preset 0x6363 */
    reg_write(REG_RF_CFG, 0x70);        /* Max RX gain 48 dB */
    reg_write(REG_TX_CONTROL, 0x80);    /* Antenna off: enabled only while scanning */
}

/* Power saving: the 13.56 MHz antenna dominates RC522 current. It is enabled for
 * ~10 ms per 100 ms scan cycle, cutting average antenna current roughly 10x. */
#define ANT_ON_MS   6
static void antenna(bool on) { reg_write(REG_TX_CONTROL, on ? 0x83 : 0x80); }

/* ============================ Scan task =============================== */
static volatile bool     s_pause_req = false;
static SemaphoreHandle_t s_paused    = NULL;
static int               s_rst_pin   = -1;

static void rc522_task(void *arg)
{
    uint8_t last_uid[4] = {0};
    bool    present = false;
    int     misses  = 0;
    uint32_t n_reinit = 0;
    TickType_t t_diag = xTaskGetTickCount();

    for (;;) {
        if (s_pause_req) {                 /* power_down: stop, the chip is about to be powered down */
            antenna(false);
            xSemaphoreGive(s_paused);
            vTaskSuspend(NULL);
        }

        /* Chip reset (brown-out / RST noise): registers back to defaults */
        if (reg_read(REG_T_MODE) != 0x8D) {
            rc522_config();
            if (++n_reinit <= 5 || n_reinit % 50 == 0)
                ESP_LOGW(TAG, "RC522 configuration lost (reset?), reconfiguring, count %lu",
                         (unsigned long)n_reinit);
        }

        if (xTaskGetTickCount() - t_diag >= pdMS_TO_TICKS(30000)) {
            t_diag = xTaskGetTickCount();
            ESP_LOGD(TAG, "scans=%lu | answers=%lu | errors=%lu (Err=0x%02X) | anticoll err=%lu | BCC err=%lu",
                     (unsigned long)st_scan, (unsigned long)st_atqa, (unsigned long)st_err, st_last_err,
                     (unsigned long)st_ac_fail, (unsigned long)st_bcc_fail);
            st_scan = st_atqa = st_err = st_ac_fail = st_bcc_fail = 0;
            st_last_err = 0;
        }

        if (!present) {                    /* Keep the antenna on while a card is present */
            antenna(true);
            /* Let the card power up; 100 Hz tick -> minimum 1 tick = 10 ms */
            TickType_t t_on = pdMS_TO_TICKS(ANT_ON_MS);
            vTaskDelay(t_on ? t_on : 1);
        }

        uint8_t uid[4];
        if (read_uid(uid)) {
            misses = 0;
            if (!present || memcmp(uid, last_uid, 4) != 0) {
                present = true;
                memcpy(last_uid, uid, 4);
                ESP_LOGI(TAG, "Card UID: %02X %02X %02X %02X",
                         uid[0], uid[1], uid[2], uid[3]);
                if (s_cb) s_cb(uid, 4);
            }
        } else if (present && ++misses >= REMOVE_MISSES) {
            present = false;
        }

        if (!present) antenna(false);
        vTaskDelay(pdMS_TO_TICKS(SCAN_PERIOD_MS));
    }
}

/* ============================ Public API ============================== */
esp_err_t rc522_init(int miso, int mosi, int clk, int cs, int rst, int spi_host)
{
    /* RST low then high: hard reset */
    s_rst_pin = rst;
    if (rst >= 0) {
        gpio_hold_dis(rst);                /* RST may be latched low from deep sleep (hard power-down) */
        const gpio_config_t io = {
            .pin_bit_mask = 1ULL << rst,
            .mode         = GPIO_MODE_OUTPUT,
        };
        ESP_RETURN_ON_ERROR(gpio_config(&io), TAG, "rst pin");
        gpio_set_level(rst, 0);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(rst, 1);
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    const spi_bus_config_t bus = {
        .miso_io_num     = miso,
        .mosi_io_num     = mosi,
        .sclk_io_num     = clk,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        .max_transfer_sz = 32,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(spi_host, &bus, SPI_DMA_DISABLED), TAG, "spi bus");

    const spi_device_interface_config_t dev = {
        .clock_speed_hz = 5 * 1000 * 1000,   /* RC522 max 10 MHz; 5 MHz for long wires */
        .mode           = 0,
        .spics_io_num   = cs,
        .queue_size     = 2,
    };
    ESP_RETURN_ON_ERROR(spi_bus_add_device(spi_host, &dev, &s_spi), TAG, "spi dev");

    reg_write(REG_COMMAND, CMD_SOFT_RESET);
    vTaskDelay(pdMS_TO_TICKS(50));

    uint8_t ver = reg_read(REG_VERSION);
    if (ver == 0x00 || ver == 0xFF) {
        ESP_LOGE(TAG, "RC522 not found (VersionReg=0x%02X), check SPI wiring", ver);
        return ESP_ERR_NOT_FOUND;
    }

    rc522_config();
    s_paused = xSemaphoreCreateBinary();
    configASSERT(s_paused);

    ESP_LOGI(TAG, "RC522 OK, VersionReg=0x%02X", ver);
    return ESP_OK;
}

/* ------------------------------------------------------------------ */
void rc522_set_tag_callback(rc522_tag_cb_t cb)
{
    s_cb = cb;
}

/* ------------------------------------------------------------------ */
esp_err_t rc522_start_scan(void)
{
    ESP_RETURN_ON_FALSE(s_spi, ESP_ERR_INVALID_STATE, TAG, "not initialized");
    if (s_task) return ESP_OK;
    BaseType_t ok = xTaskCreate(rc522_task, "rc522", 3072, NULL, 4, &s_task);
    return ok == pdPASS ? ESP_OK : ESP_ERR_NO_MEM;
}

/* ------------------------------------------------------------------ */
esp_err_t rc522_power_down(void)
{
    if (s_task) {
        s_pause_req = true;
        if (xSemaphoreTake(s_paused, pdMS_TO_TICKS(500)) != pdTRUE) return ESP_ERR_TIMEOUT;
    }
    if (s_spi) reg_write(REG_COMMAND, 0x10);   /* Soft power-down */
    if (s_rst_pin >= 0) {
        gpio_set_level(s_rst_pin, 0);          /* NRSTPD = 0: hard power-down, uA-level current */
        gpio_hold_en(s_rst_pin);
    }
    ESP_LOGI(TAG, "RC522 -> power-down");
    return ESP_OK;
}
