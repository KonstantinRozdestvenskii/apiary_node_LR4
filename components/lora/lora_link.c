#include "lora_link.h"
#include "sx1262.h"
#include "proto_frame.h"
#include "node_config.h"
#include "screen.h" // Для структуры measurement_t
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <math.h>
#include <string.h>

static const char *TAG = "LORA_LINK";

static lora_role_t my_role;
static QueueHandle_t sensor_queue;
static uint8_t seq_num = 0;

// Задача приема (работает на обоих платах)
static void lora_rx_task(void *pvParameters)
{
    uint8_t buf[256];
    proto_header_t hdr;
    proto_payload_t payload;

    sx1262_start_receive();
    ESP_LOGI(TAG, "RX task started");

    while (1) {
        size_t len = sx1262_read_received(buf, sizeof(buf));
        if (len > 0) {
            if (proto_frame_unpack(buf, len, &hdr, &payload)) {
                // Кадр валидный, смотрим, кому он
                if (hdr.dst == NODE_ADDRESS || hdr.dst == PROTO_ADDR_BROADCAST) {
                    
                    // ЕСЛИ МЫ ШЛЮЗ (GATEWAY) И ЭТО ДАННЫЕ
                    if (my_role == ROLE_GATEWAY && hdr.type == PROTO_TYPE_DATA) {
                        ESP_LOGI(TAG, "RX DATA from 0x%02X: weight=%ld, rms=%.2f, batt=%d%%", 
                                 hdr.src, payload.weight_g, payload.rms, payload.battery_pct);
                        
                        // TODO: Позже здесь мы будем вызывать публикацию в MQTT!
                        // network_publish_lora(hdr.src, payload...);

                        // Отправляем ACK обратно
                        proto_header_t ack = {
                            .magic = PROTO_MAGIC, .version = PROTO_VERSION,
                            .type = PROTO_TYPE_ACK, .src = NODE_ADDRESS,
                            .dst = hdr.src, .seq = hdr.seq
                        };
                        uint8_t ack_buf[32];
                        int ack_len = proto_frame_pack(&ack, NULL, ack_buf, sizeof(ack_buf));
                        if (ack_len > 0) {
                            sx1262_transmit(ack_buf, ack_len);
                            ESP_LOGI(TAG, "ACK sent to 0x%02X for seq %d", hdr.src, hdr.seq);
                        }
                    }
                    
                    // ЕСЛИ МЫ ЛИСТ (LEAF) И ЭТО ACK
                    else if (my_role == ROLE_LEAF && hdr.type == PROTO_TYPE_ACK) {
                        ESP_LOGI(TAG, "RX ACK from 0x%02X for seq %d", hdr.src, hdr.seq);
                        // В будущем здесь можно останавливать таймер повторной отправки
                    }
                }
            } else {
                ESP_LOGW(TAG, "Received invalid/corrupted frame");
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20)); // Не грузим процессор зря
    }
}

// Задача передачи (работает ТОЛЬКО на листе)
static void lora_tx_task(void *pvParameters)
{
    measurement_t data;
    ESP_LOGI(TAG, "TX task started (Leaf mode)");

    while (1) {
        // Ждем, пока sensor_task положит новые данные в очередь (раз в 5 сек)
        if (xQueueReceive(sensor_queue, &data, portMAX_DELAY) == pdTRUE) {
            
            proto_header_t hdr = {
                .magic = PROTO_MAGIC, .version = PROTO_VERSION,
                .type = PROTO_TYPE_DATA, .src = NODE_ADDRESS,
                .dst = PROTO_ADDR_GATEWAY, .seq = seq_num++
            };

            proto_payload_t payload = {
                .weight_g = isfinite(data.grams) ? (int32_t)data.grams : INT32_MIN,
                .rms = isfinite(data.dbfs) ? powf(10.0f, data.dbfs / 20.0f) : -1.0f,
                .band_ratio = 0.0f, // Пока заглушка
                .swarm_flag = 0,
                .battery_pct = (uint8_t)data.charge,
                .status = 0
            };

            uint8_t buf[64];
            int len = proto_frame_pack(&hdr, &payload, buf, sizeof(buf));
            
            if (len > 0) {
                ESP_LOGI(TAG, "TX DATA seq %d -> GW", hdr.seq);
                sx1262_transmit(buf, len);
            }
        }
    }
}

void lora_link_start(lora_role_t role, QueueHandle_t measurements_queue)
{
    my_role = role;
    sensor_queue = measurements_queue;
    
    // Инициализируем железо
    sx1262_init();

    // Запускаем задачу приема для всех
    xTaskCreate(lora_rx_task, "lora_rx", 4096, NULL, 5, NULL);

    // Запускаем задачу передачи только если мы лист
    if (my_role == ROLE_LEAF) {
        xTaskCreate(lora_tx_task, "lora_tx", 4096, NULL, 5, NULL);
    } else {
        ESP_LOGI(TAG, "Gateway mode: TX task not started, only listening.");
    }
}