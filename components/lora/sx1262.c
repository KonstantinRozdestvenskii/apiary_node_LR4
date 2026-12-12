#include "sx1262.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <string.h>

static const char *TAG = "SX1262";
static spi_device_handle_t spi;
static SemaphoreHandle_t spi_mutex;

// Ожидание готовности чипа
static void sx1262_wait_busy(void) {
    while (gpio_get_level(PIN_LORA_BUSY) == 1) {
        esp_rom_delay_us(10);
    }
}

// Запись команды
static void sx1262_write_cmd(uint8_t cmd, const uint8_t *data, size_t len) {
    sx1262_wait_busy();
    uint8_t tx_buf[256];
    tx_buf[0] = cmd;
    if (len > 0 && data != NULL) {
        memcpy(&tx_buf[1], data, len);
    }
    
    spi_transaction_t t = {
        .length = 8 * (len + 1),
        .tx_buffer = tx_buf,
    };
    
    xSemaphoreTake(spi_mutex, portMAX_DELAY);
    spi_device_transmit(spi, &t);
    xSemaphoreGive(spi_mutex);
}

// Чтение команды
static void sx1262_read_cmd(uint8_t cmd, uint8_t *data, size_t len) {
    sx1262_wait_busy();
    uint8_t tx_buf[256] = {0};
    uint8_t rx_buf[256] = {0};
    tx_buf[0] = cmd;
    
    spi_transaction_t t = {
        .length = 8 * (len + 1),
        .tx_buffer = tx_buf,
        .rx_buffer = rx_buf,
    };
    
    xSemaphoreTake(spi_mutex, portMAX_DELAY);
    spi_device_transmit(spi, &t);
    xSemaphoreGive(spi_mutex);
    
    if (len > 0 && data != NULL) {
        memcpy(data, &rx_buf[1], len);
    }
}

// Настройка радиочастоты, модуляции и пакета
static void sx1262_configure(void) {
    uint8_t buf[8];

    // 1. SetStandby (RC)
    sx1262_write_cmd(0x80, (uint8_t[]){0x00}, 1);
    vTaskDelay(pdMS_TO_TICKS(10));

    // 2. ВКЛЮЧАЕМ TCXO (Питание на DIO3) - КРИТИЧЕСКИ ВАЖНО ДЛЯ HELTEC V4!
    // 1.8V (0x02), timeout 5ms (0x000140)
    sx1262_write_cmd(0x97, (uint8_t[]){0x02, 0x00, 0x01, 0x40}, 4);
    vTaskDelay(pdMS_TO_TICKS(10)); // Ждем запуска TCXO

    // 2. КАЛИБРОВКА (Обязательно для 868 МГц!)
    // Диапазон 863-870 МГц калибруется значениями 0xD7, 0xDB
    sx1262_write_cmd(0x98, (uint8_t[]){0xD7, 0xDB}, 2);
    vTaskDelay(pdMS_TO_TICKS(100)); // Ждем завершения калибровки

    // 3. SetPacketType (LoRa)
    sx1262_write_cmd(0x8A, (uint8_t[]){0x01}, 1);

    // 4. SetRfFrequency (868 МГц)
    uint32_t frf = (uint32_t)(((uint64_t)LORA_FREQ_HZ << 25) / 32000000);
    buf[0] = (frf >> 24) & 0xFF;
    buf[1] = (frf >> 16) & 0xFF;
    buf[2] = (frf >> 8) & 0xFF;
    buf[3] = frf & 0xFF;
    sx1262_write_cmd(0x86, buf, 4);

    // 5. SetPaConfig (Мощность)
    sx1262_write_cmd(0x95, (uint8_t[]){0x04, 0x07, 0x00, 0x01}, 4);

    // 6. SetTxParams (14 dBm, Ramp time 200us)
    sx1262_write_cmd(0x8E, (uint8_t[]){LORA_TX_DBM, 0x04}, 2);

    // 7. SetModulationParams (SF9, BW125, CR4/5)
    sx1262_write_cmd(0x8B, (uint8_t[]){0x09, 0x04, 0x01, 0x00}, 4);

    // 8. SetBufferBaseAddress (TX=0, RX=0)
    sx1262_write_cmd(0x8F, (uint8_t[]){0x00, 0x00}, 2);

    // 9. SetDioIrqParams (Включаем TxDone, RxDone, CrcErr, Timeout)
    buf[0] = 0x03; buf[1] = 0x00; // Global IRQ Mask: 0x0003 (TxDone | RxDone)
    buf[2] = 0x03; buf[3] = 0x00; // DIO1 Mask: 0x0003
    buf[4] = 0x00; buf[5] = 0x00; // DIO2
    buf[6] = 0x00; buf[7] = 0x00; // DIO3
    sx1262_write_cmd(0x08, buf, 8);

    // 10. Принудительно ставим Private Network Sync Word (0x1424)
    sx1262_write_cmd(0x0D, (uint8_t[]){0x07, 0x40, 0x14, 0x24}, 4);

    // 11. SetPacketParams (Preamble 8, Explicit Header, Payload 24, CRC ON)
    uint8_t pkt_params[6] = {LORA_PREAMBLE, 0x00, 24, 0x01, 0x00, 0x00};
    sx1262_write_cmd(0x8C, pkt_params, 6);

    ESP_LOGI(TAG, "SX1262 configured and calibrated for 868 MHz");
}

void sx1262_init(void) {
    // 1. Настройка GPIO
    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << PIN_LORA_RST) | (1ULL << PIN_LORA_BUSY) | (1ULL << PIN_LORA_DIO1),
        .mode = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);

    // 2. Инициализация SPI шины
    spi_bus_config_t buscfg = {
        .miso_io_num = PIN_LORA_MISO,
        .mosi_io_num = PIN_LORA_MOSI,
        .sclk_io_num = PIN_LORA_SCK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 256,
    };
    spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);

    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 4 * 1000 * 1000, // 4 MHz (снижено для стабильности)
        .mode = 0,
        .spics_io_num = PIN_LORA_NSS,
        .queue_size = 1,
    };
    spi_bus_add_device(SPI2_HOST, &devcfg, &spi);
    
    // Создаем мьютекс для SPI
    spi_mutex = xSemaphoreCreateMutex();

    // 3. Аппаратный сброс чипа
    gpio_set_level(PIN_LORA_RST, 0);
    vTaskDelay(pdMS_TO_TICKS(10));
    gpio_set_level(PIN_LORA_RST, 1);
    vTaskDelay(pdMS_TO_TICKS(20));

    // 4. Конфигурация
    sx1262_configure();
}

bool sx1262_transmit(const uint8_t *data, size_t len) {
    sx1262_wait_busy();
    
    // 1. Очищаем IRQ
    sx1262_write_cmd(0x02, (uint8_t[]){0xFF, 0xFF}, 2);
    
    // 2. Устанавливаем размер пакета
    uint8_t pkt_params[6] = {LORA_PREAMBLE, 0x00, len, 0x01, 0x00, 0x00};
    sx1262_write_cmd(0x8C, pkt_params, 6);

    // 3. Записываем данные в буфер
    uint8_t tx_buf[256];
    tx_buf[0] = 0x0E; // WriteBuffer opcode
    tx_buf[1] = 0x00; // Offset
    memcpy(&tx_buf[2], data, len);
    spi_transaction_t t = { .length = 8 * (len + 2), .tx_buffer = tx_buf };
    
    xSemaphoreTake(spi_mutex, portMAX_DELAY);
    spi_device_transmit(spi, &t);
    xSemaphoreGive(spi_mutex);

    // 4. Запуск передачи
    sx1262_write_cmd(0x83, (uint8_t[]){0x00, 0x00, 0x00}, 3);

    // 5. Ждем окончания отправки
    bool tx_done = false;
    for (int i = 0; i < 100; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
        uint8_t irq_status[2];
        sx1262_read_cmd(0x12, irq_status, 2);
        if ((irq_status[1] & 0x01) || (irq_status[0] & 0x02)) {
            tx_done = (irq_status[1] & 0x01);
            break;
        }
    }
    if (!tx_done) {
        ESP_LOGW(TAG, "TX FAILED / TIMEOUT!");
    }
    
    // Возвращаемся в режим ПРИЕМА
    sx1262_start_receive();
    return true;
}

void sx1262_start_receive(void) {
    sx1262_wait_busy();
    sx1262_write_cmd(0x02, (uint8_t[]){0xFF, 0xFF}, 2);
    sx1262_write_cmd(0x82, (uint8_t[]){0x00, 0x00, 0x00}, 3); // 0x00 - слушаем вечно
}

size_t sx1262_read_received(uint8_t *buffer, size_t max_len) {
    uint8_t irq_status[2] = {0};
    sx1262_read_cmd(0x12, irq_status, 2);
    
    uint16_t irq = (irq_status[0] << 8) | irq_status[1];

    // Отладочный вывод (можно потом убрать)
    if (irq != 0) ESP_LOGI(TAG, "IRQ Status: 0x%04X", irq);

    if ((irq & 0x0002) == 0) {
        return 0; // Пакета нет
    }

    if (irq & 0x0040) { // Ошибка CRC
        sx1262_write_cmd(0x02, (uint8_t[]){0xFF, 0xFF}, 2); 
        sx1262_start_receive();
        return 0;
    }

    uint8_t buf_status[2] = {0};
    sx1262_read_cmd(0x13, buf_status, 2);
    uint8_t len = buf_status[0];
    uint8_t start_ptr = buf_status[1];

    if (len > max_len) len = max_len;
    if (len == 0) { 
        sx1262_write_cmd(0x02, (uint8_t[]){0xFF, 0xFF}, 2);
        sx1262_start_receive();
        return 0;
    }

    uint8_t tx_buf[256] = {0};
    uint8_t rx_buf[256] = {0};
    tx_buf[0] = 0x1E;
    tx_buf[1] = start_ptr;
    
    spi_transaction_t t = { .length = 8 * (len + 2), .tx_buffer = tx_buf, .rx_buffer = rx_buf };
    
    xSemaphoreTake(spi_mutex, portMAX_DELAY);
    spi_device_transmit(spi, &t);
    xSemaphoreGive(spi_mutex);

    memcpy(buffer, &rx_buf[2], len);

    // Очищаем прерывания и снова включаем прием
    sx1262_write_cmd(0x02, (uint8_t[]){0xFF, 0xFF}, 2);
    sx1262_start_receive();
    
    return len;
}

int8_t sx1262_get_packet_rssi(void) {
    uint8_t buf[2] = {0};
    sx1262_read_cmd(0x14, buf, 2);
    return -(buf[0] / 2); 
}