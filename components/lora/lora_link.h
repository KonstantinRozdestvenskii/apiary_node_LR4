#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

// Роли узла
typedef enum {
    ROLE_LEAF = 0,
    ROLE_GATEWAY = 1
} lora_role_t;

// Запуск LoRa подсистемы
void lora_link_start(lora_role_t role, QueueHandle_t measurements_queue);