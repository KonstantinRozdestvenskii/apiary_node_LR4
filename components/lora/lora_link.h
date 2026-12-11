#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <stdint.h>

// Роли узла
typedef enum {
    ROLE_LEAF = 0,
    ROLE_GATEWAY = 1
} lora_role_t;

// Тип функции, которую мы будем вызывать при получении данных на шлюзе
typedef void (*lora_rx_callback_t)(uint8_t src_addr, int32_t weight_g, float rms, uint8_t battery_pct);

// Запуск LoRa подсистемы
void lora_link_start(lora_role_t role, QueueHandle_t measurements_queue, lora_rx_callback_t rx_cb);