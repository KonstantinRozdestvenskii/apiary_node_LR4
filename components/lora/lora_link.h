#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <stdint.h>

/* Роли узла */
typedef enum {
    ROLE_LEAF = 0,
    ROLE_GATEWAY = 1
} lora_role_t;

/* Колбэк шлюза: принят кадр DATA от листа */
typedef void (*lora_rx_callback_t)(uint8_t src_addr, int32_t weight_g, float rms, uint8_t battery_pct);

/* Инициализирует радио и запускает задачи под указанную роль.
 * Вызывается один раз при старте (повторный вызов radio не переинициализирует). */
void lora_link_start(lora_role_t role, QueueHandle_t measurements_queue, lora_rx_callback_t rx_cb);

/* Переключение роли на ходу: останавливает задачи, меняет роль, запускает заново.
 * Если задачи не удалось остановить, роль не меняется. */
void lora_link_set_role(lora_role_t role);
