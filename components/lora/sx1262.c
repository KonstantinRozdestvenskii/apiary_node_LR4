#include "sx1262.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "SX1262";
static spi_device_handle_t spi;

// Ожидание готовности чипа (пин BUSY должен опуститься в 0)
static void sx1262_wait_busy(void) {
    while (gpio_get_level(PIN_LORA_BUSY) == 1) {
        esp_rom_delay_us(10);
    }
}

// Запись команды (опционально с данными)
static void sx1262_write_cmd(uint8_t cmd, const uint8_t *data, size_t len) {
    sx1262_wait_busy();
    uint8_t tx_buf[256];
    tx_buf[0] = cmd;
    if (len > 0 && data != NULL) {
        memcpy(&tx_buf[1], data, len);
    }
    
    spi_transaction_t t = {
        .length = 8 * (len + 1), // длина в битах
        .tx_buffer = tx_buf,
    };
    spi_device_transmit(spi, &t);
}

// Чтение команды (для статусов)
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
    spi_device_transmit(spi, &t);
    
    if (len > 0 && data != NULL) {
        memcpy(data, &rx_buf[1], len);
    }
}

// Настройка радиочастоты, модуляции и пакета
static void sx1262_configure(void) {
    uint8_t buf[8];

    // 1. SetStandby (RC)
    sx1262_write_cmd(0x80, (uint8_t[]){0x00}, 1);

    // 2. SetPacketType (LoRa)
    sx1262_write_cmd(0x8A, (uint8_t[]){0x01}, 1);

    // 3. SetRfFrequency (868 МГц)
    // Формула: (Freq * 2^25) / 32MHz
    uint32_t frf = (uint32_t)(((uint64_t)LORA_FREQ_HZ << 25) / 32000000);
    buf[0] = (frf >> 24) & 0xFF;
    buf[1] = (frf >> 16) & 0xFF;
    buf[2] = (frf >> 8) & 0xFF;
    buf[3] = frf & 0xFF;
    sx1262_write_cmd(0x86, buf, 4);

    // 4. SetPaConfig (Мощность)
    sx1262_write_cmd(0x95, (uint8_t[]){0x04, 0x07, 0x00, 0x01}, 4);

    // 5. SetTxParams (14 dBm, Ramp time 200us)
    sx1262_write_cmd(0x8E, (uint8_t[]){LORA_TX_DBM, 0x04}, 2);

    // 6. SetModulationParams (SF9, BW125, CR4/5)
    // SF: 9 -> 0x09, BW: 125 -> 0x04, CR: 4/5 -> 0x01, LDRO: 0
    sx1262_write_cmd(0x8B, (uint8_t[]){0x09, 0x04, 0x01, 0x00}, 4);

    // 7. SetBufferBaseAddress (TX=0, RX=0)
    sx1262_write_cmd(0x8F, (uint8_t[]){0x00, 0x00}, 2);

    // 8. SetDioIrqParams (Включаем прерывания на TxDone, RxDone, CrcErr, Timeout)
    buf[0] = 0x02; buf[1] = 0x00; // IRQ Mask (TxDone | RxDone) -> 0x0003 на самом деле
    buf[2] = 0x03; buf[3] = 0x00; // DIO1 Mask (только TxDone | RxDone)
    buf[4] = 0x00; buf[5] = 0x00; // DIO2
    buf[6] = 0x00; buf[7] = 0x00; // DIO3
    // Правильная настройка маски: TxDone (0x01), RxDone (0x02), CrcErr (0x40)
    buf[0] = 0x03; buf[1] = 0x00; // Global IRQ Mask: 0x0003
    buf[2] = 0x03; buf[3] = 0x00; // DIO1 Mask: 0x0003
    sx1262_write_cmd(0x08, buf, 8);

    ESP_LOGI(TAG, "SX1262 configured for 868 MHz");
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
        .clock_speed_hz = 8 * 1000 * 1000, // 8 MHz
        .mode = 0,
        .spics_io_num = PIN_LORA_NSS,
        .queue_size = 1,
    };
    spi_bus_add_device(SPI2_HOST, &devcfg, &spi);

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
    uint8_t pkt_params[6] = {LORA_PREAMBLE, 0x00, len, 0x01, 0x00, 0x00}; // Preamble, Explicit, len, CRC ON
    sx1262_write_cmd(0x8C, pkt_params, 6);

    // 3. Записываем данные в буфер
    uint8_t tx_buf[256];
    tx_buf[0] = 0x0E; // WriteBuffer opcode
    tx_buf[1] = 0x00; // Offset
    memcpy(&tx_buf[2], data, len);
    spi_transaction_t t = { .length = 8 * (len + 2), .tx_buffer = tx_buf };
    spi_device_transmit(spi, &t);

    // 4. Запуск передачи (0x83 SetTx, 0x000000 - без таймаута)
    sx1262_write_cmd(0x83, (uint8_t[]){0x00, 0x00, 0x00}, 3);

    // 5. Ждем окончания отправки (опрос DIO1 или статуса)
    // В простейшем случае подождем 1 секунду (в реальности лучше по прерыванию DIO1)
    for (int i = 0; i < 100; i++) {
        vTaskDelay(pdMS_TO_TICKS(10));
        uint8_t irq_status[2];
        sx1262_read_cmd(0x12, irq_status, 2);
        if ((irq_status[0] & 0x01) || (irq_status[0] & 0x02)) { // TxDone или Timeout
            break;
        }
    }
    
    // Возвращаемся в режим ожидания
    sx1262_write_cmd(0x80, (uint8_t[]){0x00}, 1);
    return true;
}

void sx1262_start_receive(void) {
    sx1262_wait_busy();
    sx1262_write_cmd(0x02, (uint8_t[]){0xFF, 0xFF}, 2); // Очистка IRQ
    // SetRx (0x82) - таймаут 0 (без таймаута), т.е. слушаем вечно
    sx1262_write_cmd(0x82, (uint8_t[]){0xFF, 0xFF, 0xFF}, 3);
}

size_t sx1262_read_received(uint8_t *buffer, size_t max_len) {
    uint8_t irq_status[2];
    sx1262_read_cmd(0x12, irq_status, 2);

    if ((irq_status[0] & 0x02) == 0) { // Нет флага RxDone
        return 0;
    }

    // Получаем статус буфера (0x13)
    uint8_t buf_status[2];
    sx1262_read_cmd(0x13, buf_status, 2);
    uint8_t len = buf_status[0];
    uint8_t start_ptr = buf_status[1];

    if (len > max_len) len = max_len;

    // Читаем буфер (0x1E)
    uint8_t tx_buf[256] = {0};
    uint8_t rx_buf[256] = {0};
    tx_buf[0] = 0x1E;
    tx_buf[1] = start_ptr;
    
    spi_transaction_t t = { .length = 8 * (len + 2), .tx_buffer = tx_buf, .rx_buffer = rx_buf };
    spi_device_transmit(spi, &t);

    memcpy(buffer, &rx_buf[2], len);

    // Перезапускаем прием
    sx1262_start_receive();
    return len;
}

int8_t sx1262_get_packet_rssi(void) {
    uint8_t buf[2] = {0};
    // Команда GetPacketStatus (0x14)
    sx1262_read_cmd(0x14, buf, 2);
    // RSSI в SX1262: значение в buf[0] умножается на -1 и делится на 2
    return -(buf[0] / 2); 
}