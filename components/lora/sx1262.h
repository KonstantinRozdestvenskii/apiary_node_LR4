#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

// Пины для Heltec WiFi LoRa 32 V4 (ESP32-S3 + SX1262)
#define PIN_LORA_NSS    8
#define PIN_LORA_SCK    9
#define PIN_LORA_MOSI   10
#define PIN_LORA_MISO   11
#define PIN_LORA_RST    12
#define PIN_LORA_BUSY   13
#define PIN_LORA_DIO1   14

// Настройки радиоканала (из методички)
#define LORA_FREQ_HZ    868000000
#define LORA_SF         9
#define LORA_BW_KHZ     125
#define LORA_CR         5  // 4/5
#define LORA_PREAMBLE   8
#define LORA_TX_DBM     14 // 14 dBm

// Инициализация SPI и чипа
void sx1262_init(void);

// Отправка данных (блокирующая функция, ждет окончания передачи)
bool sx1262_transmit(const uint8_t *data, size_t len);

// Включение режима приема (чип переходит в RX)
void sx1262_start_receive(void);

// Чтение принятых данных. Возвращает длину данных или 0, если ничего нет.
size_t sx1262_read_received(uint8_t *buffer, size_t max_len);

// Получение RSSI
int8_t sx1262_get_packet_rssi(void);