#include "sx1262.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include <string.h>

static const char *TAG = "SX1262";

/* ------------------------- опкоды SX1262 ------------------------- */
#define OP_SET_STANDBY      0x80
#define OP_SET_RX           0x82
#define OP_SET_TX           0x83
#define OP_SET_PACKET_TYPE  0x8A
#define OP_SET_RF_FREQ      0x86
#define OP_SET_TX_PARAMS    0x8E
#define OP_SET_PA_CONFIG    0x95
#define OP_SET_MOD_PARAMS   0x8B
#define OP_SET_PKT_PARAMS   0x8C
#define OP_SET_BUF_BASE     0x8F
#define OP_GET_IRQ          0x12
#define OP_CLR_IRQ          0x02
#define OP_SET_DIO_IRQ      0x08
#define OP_GET_RX_BUF_STAT  0x13
#define OP_GET_PKT_STAT     0x14
#define OP_WRITE_BUF        0x0E
#define OP_READ_BUF         0x1E
#define OP_WRITE_REG        0x0D
#define OP_SET_DIO2_SW      0x9D
#define OP_SET_DIO3_TCXO    0x97
#define OP_CALIBRATE        0x89
#define OP_CALIB_IMAGE      0x98
#define OP_SET_REG_MODE     0x96

/* ------------------------- биты IRQ ------------------------- */
#define IRQ_TX_DONE         0x0001
#define IRQ_RX_DONE         0x0002
#define IRQ_CRC_ERR         0x0040
#define IRQ_TIMEOUT         0x0200
#define IRQ_MASK_ALL        (IRQ_TX_DONE | IRQ_RX_DONE | IRQ_CRC_ERR | IRQ_TIMEOUT)

static spi_device_handle_t spi;
static SemaphoreHandle_t radio_mutex;   /* рекурсивный: сериализует команды целиком */
static int8_t last_rssi_dbm;

/* ======================= низкий уровень ======================= */

static void radio_lock(void)
{
    xSemaphoreTakeRecursive(radio_mutex, portMAX_DELAY);
}

static void radio_unlock(void)
{
    xSemaphoreGiveRecursive(radio_mutex);
}

/* BUSY=1 — чип занят. Ждём с ограничением ~0.5 с, чтобы не подвесить задачу. */
static esp_err_t wait_busy(void)
{
    for (int i = 0; i < 25000; ++i) {
        if (gpio_get_level(PIN_LORA_BUSY) == 0) {
            return ESP_OK;
        }
        esp_rom_delay_us(20);
    }
    ESP_LOGE(TAG, "BUSY не отпускает — проверьте SPI/BUSY");
    return ESP_ERR_TIMEOUT;
}

static esp_err_t spi_xfer(const uint8_t *tx, uint8_t *rx, size_t len)
{
    spi_transaction_t t = {
        .length = 8 * len,
        .tx_buffer = tx,
        .rx_buffer = rx,
    };
    return spi_device_transmit(spi, &t);
}

/* Команда записи: [opcode][параметры...] */
static esp_err_t write_cmd(uint8_t op, const uint8_t *params, size_t n)
{
    esp_err_t err = wait_busy();
    if (err != ESP_OK) {
        return err;
    }
    uint8_t tx[260] = {0};
    tx[0] = op;
    if (n > 0 && params != NULL) {
        memcpy(&tx[1], params, n);
    }
    return spi_xfer(tx, NULL, n + 1);
}

/* Команда чтения. MISO: [0]=RFU, [1]=status, [2..]=данные команды.
 * Поэтому тактируем n+2 байта и берём данные со смещения 2. */
static esp_err_t read_cmd(uint8_t op, uint8_t *out, size_t n)
{
    esp_err_t err = wait_busy();
    if (err != ESP_OK) {
        return err;
    }
    uint8_t tx[260] = {0};
    uint8_t rx[260] = {0};
    tx[0] = op;
    err = spi_xfer(tx, rx, n + 2);
    if (err == ESP_OK) {
        memcpy(out, &rx[2], n);
    }
    return err;
}

/* ReadBuffer: [0]=RFU, [1]=status, [2]=status, [3..]=данные FIFO */
static esp_err_t read_fifo(uint8_t offset, uint8_t *out, size_t n)
{
    esp_err_t err = wait_busy();
    if (err != ESP_OK) {
        return err;
    }
    uint8_t tx[260] = {0};
    uint8_t rx[260] = {0};
    tx[0] = OP_READ_BUF;
    tx[1] = offset;
    err = spi_xfer(tx, rx, n + 3);
    if (err == ESP_OK) {
        memcpy(out, &rx[3], n);
    }
    return err;
}

/* ======================= RF-фронтенд ======================= */

static void fem_init(void)
{
#if HELTEC_BOARD_V43
    const uint64_t mask = (1ULL << PIN_FEM_PWR) | (1ULL << PIN_FEM_CSD) | (1ULL << PIN_FEM_CTX);
#else
    const uint64_t mask = (1ULL << PIN_FEM_PWR) | (1ULL << PIN_FEM_CSD) | (1ULL << PIN_FEM_CPS);
#endif
    gpio_config_t cfg = {
        .pin_bit_mask = mask,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&cfg));

    gpio_set_level(PIN_FEM_PWR, 1);   /* питание фронтенда */
    gpio_set_level(PIN_FEM_CSD, 1);   /* чип включён */
#if HELTEC_BOARD_V43
    gpio_set_level(PIN_FEM_CTX, 1);   /* безопасно: TX-путь/байпас */
#else
    gpio_set_level(PIN_FEM_CPS, 1);   /* полный PA */
#endif
    vTaskDelay(pdMS_TO_TICKS(10));
}

static void rf_path_tx(void)
{
#if HELTEC_BOARD_V43
    gpio_set_level(PIN_FEM_CTX, 1);   /* CTX=1 при CPS(DIO2)=1 -> TX PA */
#endif
}

static void rf_path_rx(void)
{
#if HELTEC_BOARD_V43
    gpio_set_level(PIN_FEM_CTX, 0);   /* CTX=0 при CPS(DIO2)=0 -> RX LNA */
#endif
}

/* ======================= конфигурация чипа ======================= */

static void set_standby_rc(void)
{
    write_cmd(OP_SET_STANDBY, (uint8_t[]){0x00}, 1);
    vTaskDelay(pdMS_TO_TICKS(2));
}

static void sx1262_configure(void)
{
    set_standby_rc();

    /* TCXO 1.8 В на DIO3, задержка запуска 5 мс (0x000140 * 15.625 мкс) */
    write_cmd(OP_SET_DIO3_TCXO, (uint8_t[]){0x02, 0x00, 0x01, 0x40}, 4);
    vTaskDelay(pdMS_TO_TICKS(10));

    /* DC-DC: на плате есть DCC_SW и 15 мкГн */
    write_cmd(OP_SET_REG_MODE, (uint8_t[]){0x01}, 1);

    /* При использовании TCXO калибровка после POR некорректна —
     * делаем полную калибровку, затем калибровку изображения 863-870 МГц */
    write_cmd(OP_CALIBRATE, (uint8_t[]){0x7F}, 1);
    vTaskDelay(pdMS_TO_TICKS(10));
    write_cmd(OP_CALIB_IMAGE, (uint8_t[]){0xD7, 0xDB}, 2);
    vTaskDelay(pdMS_TO_TICKS(10));

    /* DIO2 -> управление RF-переключателем фронтенда (CPS/CTX) */
    write_cmd(OP_SET_DIO2_SW, (uint8_t[]){0x01}, 1);

    write_cmd(OP_SET_PACKET_TYPE, (uint8_t[]){0x01}, 1);   /* LoRa */

    const uint32_t frf = (uint32_t)(((uint64_t)LORA_FREQ_HZ << 25) / 32000000ULL);
    write_cmd(OP_SET_RF_FREQ,
              (uint8_t[]){ (frf >> 24) & 0xFF, (frf >> 16) & 0xFF,
                           (frf >> 8) & 0xFF, frf & 0xFF }, 4);

    /* +22 дБм: пары paDutyCycle/hpMax из таблицы 13-21 */
    write_cmd(OP_SET_PA_CONFIG, (uint8_t[]){0x04, 0x07, 0x00, 0x01}, 4);
    write_cmd(OP_SET_TX_PARAMS, (uint8_t[]){LORA_TX_DBM, 0x05}, 2);  /* ramp 800 мкс */

    write_cmd(OP_SET_BUF_BASE, (uint8_t[]){0x00, 0x00}, 2);

    /* SF9, BW125 (0x04), CR 4/5 (0x01), LDRO выкл. */
    write_cmd(OP_SET_MOD_PARAMS, (uint8_t[]){0x09, 0x04, 0x01, 0x00}, 4);

    /* Пакет: преамбула 8 (СНАЧАЛА MSB!), explicit header, len, CRC on, IQ std */
    write_cmd(OP_SET_PKT_PARAMS,
              (uint8_t[]){0x00, LORA_PREAMBLE, 0x00, 0xFF, 0x01, 0x00}, 6);

    /* IRQ: TxDone/RxDone/CrcErr/Timeout, маска на все DIO (опрашиваем регистр) */
    write_cmd(OP_SET_DIO_IRQ,
              (uint8_t[]){ (IRQ_MASK_ALL >> 8) & 0xFF, IRQ_MASK_ALL & 0xFF,
                           (IRQ_MASK_ALL >> 8) & 0xFF, IRQ_MASK_ALL & 0xFF,
                           0x00, 0x00, 0x00, 0x00 }, 8);

    /* Приватная сеть LoRa: sync word 0x1424 в регистр 0x0740 */
    write_cmd(OP_WRITE_REG, (uint8_t[]){0x07, 0x40, 0x14, 0x24}, 4);

    write_cmd(OP_CLR_IRQ, (uint8_t[]){0xFF, 0xFF}, 2);
}

/* ======================= публичный API ======================= */

void sx1262_init(void)
{
    radio_mutex = xSemaphoreCreateRecursiveMutex();
    configASSERT(radio_mutex != NULL);

    /* Фронтенд должен быть запитан ДО первой передачи */
    fem_init();

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_LORA_RST) | (1ULL << PIN_LORA_BUSY) | (1ULL << PIN_LORA_DIO1),
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&io));

    spi_bus_config_t bus = {
        .miso_io_num = PIN_LORA_MISO,
        .mosi_io_num = PIN_LORA_MOSI,
        .sclk_io_num = PIN_LORA_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 260,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO));

    spi_device_interface_config_t dev = {
        .clock_speed_hz = 4 * 1000 * 1000,
        .mode = 0,
        .spics_io_num = PIN_LORA_NSS,
        .queue_size = 1,
    };
    ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &dev, &spi));

    /* Аппаратный сброс */
    gpio_set_level(PIN_LORA_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(PIN_LORA_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(20));
    wait_busy();

    sx1262_configure();

    ESP_LOGI(TAG, "SX1262: %u Гц, SF%u, BW%u кГц, %d дБм, фронтенд включён",
             (unsigned)LORA_FREQ_HZ, (unsigned)LORA_SF, (unsigned)LORA_BW_KHZ, LORA_TX_DBM);
}

static void start_receive_locked(void)
{
    rf_path_rx();
    set_standby_rc();
    write_cmd(OP_CLR_IRQ, (uint8_t[]){0xFF, 0xFF}, 2);
    write_cmd(OP_SET_RX, (uint8_t[]){0xFF, 0xFF, 0xFF}, 3);   /* RX continuous */
}

void sx1262_start_receive(void)
{
    radio_lock();
    start_receive_locked();
    radio_unlock();
}

bool sx1262_transmit(const uint8_t *data, size_t len)
{
    if (data == NULL || len == 0 || len > 255) {
        ESP_LOGE(TAG, "TX: неверная длина %u", (unsigned)len);
        return false;
    }

    radio_lock();
    bool ok = false;

    /* 1. TX-путь фронтенда и STDBY (SetTx принимается из STDBY_RC) */
    rf_path_tx();
    set_standby_rc();

    /* 2. Чистый статус прерываний */
    write_cmd(OP_CLR_IRQ, (uint8_t[]){0xFF, 0xFF}, 2);

    /* 3. Параметры пакета под конкретную длину */
    write_cmd(OP_SET_PKT_PARAMS,
              (uint8_t[]){0x00, LORA_PREAMBLE, 0x00, (uint8_t)len, 0x01, 0x00}, 6);

    /* 4. Данные в FIFO */
    uint8_t buf[258];
    buf[0] = OP_WRITE_BUF;
    buf[1] = 0x00;
    memcpy(&buf[2], data, len);
    wait_busy();
    spi_xfer(buf, NULL, len + 2);

    /* 5. Старт передачи (таймаут модема отключён) */
    write_cmd(OP_SET_TX, (uint8_t[]){0x00, 0x00, 0x00}, 3);

    /* 6. Ждём TxDone (до ~1.5 с) */
    for (int i = 0; i < 300; ++i) {
        vTaskDelay(pdMS_TO_TICKS(5));
        uint8_t irq[2] = {0};
        if (read_cmd(OP_GET_IRQ, irq, 2) != ESP_OK) {
            break;
        }
        const uint16_t st = (uint16_t)((irq[0] << 8) | irq[1]);
        if (st & IRQ_TX_DONE) {
            ok = true;
            break;
        }
        if (st & IRQ_TIMEOUT) {
            ESP_LOGW(TAG, "TX: таймаут модема");
            break;
        }
    }

    if (!ok) {
        ESP_LOGW(TAG, "TX: пакет не отправлен (нет TxDone)");
    }
    write_cmd(OP_CLR_IRQ, (uint8_t[]){0xFF, 0xFF}, 2);

    /* 7. Обратно в приём */
    start_receive_locked();
    radio_unlock();

    return ok;
}

size_t sx1262_read_received(uint8_t *buffer, size_t max_len)
{
    if (buffer == NULL || max_len == 0) {
        return 0;
    }

    radio_lock();

    uint8_t irq[2] = {0};
    if (read_cmd(OP_GET_IRQ, irq, 2) != ESP_OK) {
        radio_unlock();
        return 0;
    }
    const uint16_t st = (uint16_t)((irq[0] << 8) | irq[1]);

    /* Пакета нет — приём не перезапускаем, чтобы не оборвать его на лету */
    if ((st & (IRQ_RX_DONE | IRQ_CRC_ERR | IRQ_TIMEOUT)) == 0) {
        radio_unlock();
        return 0;
    }

    size_t result = 0;

    if (st & IRQ_RX_DONE) {
        uint8_t rxstat[2] = {0};   /* [0]=длина, [1]=адрес в FIFO */
        if (read_cmd(OP_GET_RX_BUF_STAT, rxstat, 2) == ESP_OK) {
            size_t len = rxstat[0];
            const uint8_t offset = rxstat[1];

            /* RSSI последнего пакета читаем до очистки IRQ */
            uint8_t pkt[3] = {0};
            if (read_cmd(OP_GET_PKT_STAT, pkt, 3) == ESP_OK) {
                last_rssi_dbm = (int8_t)(-(int)(pkt[0] / 2));
            }

            if (st & IRQ_CRC_ERR) {
                ESP_LOGW(TAG, "RX: ошибка CRC (RSSI %d дБм) — пакет отброшен", last_rssi_dbm);
            } else if (len > 0) {
                if (len > max_len) {
                    len = max_len;
                }
                if (read_fifo(offset, buffer, len) == ESP_OK) {
                    result = len;
                }
            }
        }
    }

    start_receive_locked();
    radio_unlock();

    return result;
}

int8_t sx1262_get_packet_rssi(void)
{
    return last_rssi_dbm;
}
