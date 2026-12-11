#pragma once

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include <stdint.h>

void network_start(QueueHandle_t measurements);
const char *network_setup_ssid(void);
const char *network_setup_password(void);

// Новая функция для отправки LoRa-данных в MQTT
void network_publish_lora(uint8_t src_addr, int32_t weight_g, float rms, uint8_t battery_pct);