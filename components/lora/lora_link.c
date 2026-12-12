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
#include <stdint.h>

static const char *TAG = "LORA_LINK";

static lora_role_t my_role;
static QueueHandle_t sensor_queue;
static lora_rx_callback_t data_callback;
static uint8_t seq_num = 0;
static uint8_t my_addr;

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
                if (hdr.dst == my_addr || hdr.dst == PROTO_ADDR_BROADCAST) {
                    
                    // ЕСЛИ МЫ ШЛЮЗ (GATEWAY) И ЭТО ДАННЫЕ
                    if (my_role == ROLE_GATEWAY && hdr.type == PROTO_TYPE_DATA) {
                        int8_t rssi = sx1262_get_packet_rssi();
                        ESP_LOGI(TAG, "RX DATA from 0x%02X: weight=%ld, rms=%.2f, batt=%d%%, RSSI=%d dBm", 
                                hdr.src, (long)payload.weight_g, payload.rms, payload.battery_pct, rssi);
                        
                        // Вызываем функцию из main.c для отправки в MQTT
                        if (data_callback) {
                            data_callback(hdr.src, payload.weight_g, payload.rms, payload.battery_pct);
                        }

                        // Отправляем ACK обратно
                        proto_header_t ack = {
                            .magic = PROTO_MAGIC, .version = PROTO_VERSION,
                            .type = PROTO_TYPE_ACK, .src = my_addr, // <-- ИСПРАВЛЕНО (было NODE_ADDRESS)
                            .dst = hdr.src, .seq = hdr.seq
                        };
                        uint8_t ack_buf[32];
                        int ack_len = proto_frame_pack(&ack, NULL, ack_buf, sizeof(ack_buf));
                        if (ack_len > 0) {
                            sx1262_transmit(ack_buf, ack_len);
                            ESP_LOGI(TAG, "ACK sent to 0x%02X for seq %d", hdr.src, hdr.seq);
                        }
                    }
                    else if (my_role == ROLE_LEAF && hdr.type == PROTO_TYPE_ACK) {
                        ESP_LOGI(TAG, "RX ACK from 0x%02X for seq %d", hdr.src, hdr.seq);
                    }
                }
            } else {
                ESP_LOGD(TAG, "Received invalid/corrupted frame");
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static void lora_tx_task(void *pvParameters)
{
    measurement_t data;
    ESP_LOGI(TAG, "TX task started (Leaf mode)");

    while (1) {
        if (xQueueReceive(sensor_queue, &data, portMAX_DELAY) == pdTRUE) {
            proto_header_t hdr = {
                .magic = PROTO_MAGIC, .version = PROTO_VERSION,
                .type = PROTO_TYPE_DATA, .src = NODE_ADDRESS,
                .dst = PROTO_ADDR_GATEWAY, .seq = seq_num++
            };

            proto_payload_t payload = {
                .weight_g = isfinite(data.grams) ? (int32_t)data.grams : INT32_MIN,
                .rms = isfinite(data.dbfs) ? powf(10.0f, data.dbfs / 20.0f) : -1.0f,
                .band_ratio = 0.0f,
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

void lora_link_start(lora_role_t role, QueueHandle_t measurements_queue, lora_rx_callback_t rx_cb)
{
    my_role = role;

    my_addr = (role == ROLE_GATEWAY) ? PROTO_ADDR_GATEWAY : NODE_ADDRESS; 

    ESP_LOGI(TAG, "LoRa link started. Role: %s, my_addr: 0x%02X", 
         my_role == ROLE_GATEWAY ? "GATEWAY" : "LEAF", my_addr);
    
    sensor_queue = measurements_queue;
    data_callback = rx_cb;
    
    sx1262_init();
    xTaskCreate(lora_rx_task, "lora_rx", 4096, NULL, 5, NULL);

    if (my_role == ROLE_LEAF) {
        xTaskCreate(lora_tx_task, "lora_tx", 4096, NULL, 5, NULL);
    } else {
        ESP_LOGI(TAG, "Gateway mode: only listening.");
    }
}

