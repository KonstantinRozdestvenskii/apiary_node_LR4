#include "lora_link.h"
#include "sx1262.h"
#include "proto_frame.h"
#include "node_config.h"
#include "screen.h"          /* measurement_t */
#include "esp_log.h"
#include "esp_task_wdt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

static const char *TAG = "LORA_LINK";

static lora_role_t my_role = ROLE_GATEWAY;
static QueueHandle_t sensor_queue;
static lora_rx_callback_t data_callback;
static uint8_t seq_num = 0;
static uint8_t my_addr = PROTO_ADDR_GATEWAY;

static TaskHandle_t rx_task_handle = NULL;
static TaskHandle_t tx_task_handle = NULL;
static volatile bool stop_request = false;

/* ======================= приём ======================= */

static void lora_rx_task(void *arg)
{
    uint8_t buf[256];

    ESP_LOGI(TAG, "RX-задача запущена (роль %s)", my_role == ROLE_GATEWAY ? "GATEWAY" : "LEAF");
    sx1262_start_receive();

    while (!stop_request) {
        size_t len = sx1262_read_received(buf, sizeof(buf));

        if (len > 0) {
            proto_header_t hdr;
            proto_payload_t payload;

            if (proto_frame_unpack(buf, len, &hdr, &payload)) {
                if (hdr.dst == my_addr || hdr.dst == PROTO_ADDR_BROADCAST) {

                    if (my_role == ROLE_GATEWAY && hdr.type == PROTO_TYPE_DATA) {
                        const int8_t rssi = sx1262_get_packet_rssi();
                        ESP_LOGI(TAG, "RX DATA от 0x%02X: вес=%ld г, rms=%.4f, батарея=%d%%, RSSI=%d дБм",
                                 hdr.src, (long)payload.weight_g, (double)payload.rms,
                                 payload.battery_pct, rssi);

                        if (data_callback) {
                            data_callback(hdr.src, payload.weight_g, payload.rms, payload.battery_pct);
                        }

                        proto_header_t ack = {
                            .magic = PROTO_MAGIC, .version = PROTO_VERSION,
                            .type = PROTO_TYPE_ACK, .src = my_addr,
                            .dst = hdr.src, .seq = hdr.seq,
                        };
                        uint8_t ack_buf[32];
                        const int ack_len = proto_frame_pack(&ack, NULL, ack_buf, sizeof(ack_buf));
                        if (ack_len > 0) {
                            if (sx1262_transmit(ack_buf, (size_t)ack_len)) {
                                ESP_LOGI(TAG, "ACK отправлен 0x%02X (seq %d)", hdr.src, hdr.seq);
                            } else {
                                ESP_LOGW(TAG, "ACK для 0x%02X не ушёл", hdr.src);
                            }
                        }
                    } else if (my_role == ROLE_LEAF && hdr.type == PROTO_TYPE_ACK) {
                        ESP_LOGI(TAG, "RX ACK от 0x%02X (seq %d)", hdr.src, hdr.seq);
                    }
                }
            } else {
                ESP_LOGD(TAG, "Принят битый кадр (%u байт)", (unsigned)len);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }

    rx_task_handle = NULL;
    vTaskDelete(NULL);
}

/* ======================= передача ======================= */

static void lora_tx_task(void *arg)
{
    measurement_t data;

    ESP_LOGI(TAG, "TX-задача запущена (LEAF)");

    while (!stop_request) {
        if (xQueueReceive(sensor_queue, &data, pdMS_TO_TICKS(200)) != pdTRUE) {
            continue;
        }

        proto_header_t hdr = {
            .magic = PROTO_MAGIC, .version = PROTO_VERSION,
            .type = PROTO_TYPE_DATA, .src = NODE_ADDRESS,
            .dst = PROTO_ADDR_GATEWAY, .seq = seq_num++,
        };
        proto_payload_t payload = {
            .weight_g = isfinite(data.grams) ? (int32_t)data.grams : INT32_MIN,
            .rms = isfinite(data.dbfs) ? powf(10.0f, data.dbfs / 20.0f) : -1.0f,
            .band_ratio = 0.0f,
            .swarm_flag = 0,
            .battery_pct = data.battery_ok ? (uint8_t)data.charge : 0,
            .status = 0,
        };

        uint8_t buf[64];
        const int len = proto_frame_pack(&hdr, &payload, buf, sizeof(buf));
        if (len > 0) {
            ESP_LOGI(TAG, "TX DATA seq %u -> GW", (unsigned)hdr.seq);
            if (!sx1262_transmit(buf, (size_t)len)) {
                ESP_LOGW(TAG, "Пакет seq %u не отправлен", (unsigned)hdr.seq);
            }
        }
    }

    tx_task_handle = NULL;
    vTaskDelete(NULL);
}

/* ======================= управление ======================= */

static void start_tasks(void)
{
    xTaskCreate(lora_rx_task, "lora_rx", 4096, NULL, 5, &rx_task_handle);
    if (my_role == ROLE_LEAF) {
        xTaskCreate(lora_tx_task, "lora_tx", 4096, NULL, 5, &tx_task_handle);
    }
}

static bool stop_tasks(void)
{
    if (rx_task_handle == NULL && tx_task_handle == NULL) {
        return true;
    }

    stop_request = true;
    for (int i = 0; i < 400; ++i) {           /* до 4 с */
        esp_task_wdt_reset();                 /* переключение может идти из задачи под WDT */
        if (rx_task_handle == NULL && tx_task_handle == NULL) {
            stop_request = false;
            return true;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    stop_request = false;
    ESP_LOGE(TAG, "Не удалось остановить задачи LoRa — роль не меняю");
    return false;
}

void lora_link_start(lora_role_t role, QueueHandle_t measurements_queue, lora_rx_callback_t rx_cb)
{
    sensor_queue = measurements_queue;
    data_callback = rx_cb;

    sx1262_init();          /* радио инициализируется один раз */

    my_role = role;
    my_addr = (role == ROLE_GATEWAY) ? PROTO_ADDR_GATEWAY : NODE_ADDRESS;

    ESP_LOGI(TAG, "Роль: %s, адрес 0x%02X",
             my_role == ROLE_GATEWAY ? "GATEWAY" : "LEAF", my_addr);

    start_tasks();
}

void lora_link_set_role(lora_role_t role)
{
    if (role == my_role) {
        return;
    }
    if (!stop_tasks()) {
        return;
    }

    my_role = role;
    my_addr = (role == ROLE_GATEWAY) ? PROTO_ADDR_GATEWAY : NODE_ADDRESS;

    ESP_LOGI(TAG, "Новая роль: %s, адрес 0x%02X",
             my_role == ROLE_GATEWAY ? "GATEWAY" : "LEAF", my_addr);

    start_tasks();
}
