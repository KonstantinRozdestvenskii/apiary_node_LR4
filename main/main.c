#include <inttypes.h>
#include <math.h>
#include "board.h"
#include "network.h"
#include "node_config.h"
#include "screen.h"
#include "sensors.h"
#include "lora_link.h" // <-- ДОБАВЛЕНО
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

// --- ВЫБЕРИ РОЛЬ ДЛЯ ЭТОЙ ПЛАТЫ ПЕРЕД ПРОШИВКОЙ ---
// 1 = GATEWAY (Шлюз), 0 = LEAF (Лист)
#define CONFIG_IS_GATEWAY 0  

static QueueHandle_t measurements;
static QueueHandle_t buttons;
static const char *tag = "lab2_app";

// Глобальная роль, которую видят все задачи
static bool sys_is_gateway = CONFIG_IS_GATEWAY; 

static void sensor_task(void *arg)
{
    // ... (код sensor_task остается без изменений, я его пропускаю для краткости)
    // Скопируй его из своего файла.
}

static void button_task(void *arg)
{
    // ... (код button_task остается без изменений)
}

static void ui_task(void *arg)
{
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));
    TickType_t last = xTaskGetTickCount();
    measurement_t data = {.grams = NAN, .dbfs = NAN};
    bool menu = false;
    bool cursor = false;

    for (;;) {
        ESP_ERROR_CHECK(esp_task_wdt_reset());
        xQueuePeek(measurements, &data, 0);
        bool long_press;
        while (xQueueReceive(buttons, &long_press, 0) == pdTRUE) {
            if (!menu && long_press) {
                menu = true;
                cursor = sys_is_gateway;
                if (WATCHDOG_DEMO) {
                    vTaskDelay(pdMS_TO_TICKS(5000));
                }
            } else if (menu && long_press) {
                sys_is_gateway = cursor; // Меняем глобальную переменную
                menu = false;
                ESP_LOGI(tag, "role confirmed: %s", sys_is_gateway ? "GATEWAY" : "LEAF");
            } else if (menu) {
                cursor = !cursor;
            }
        }
        esp_err_t display = network_setup_ssid()[0]
            ? screen_draw_setup(network_setup_ssid(), network_setup_password())
            : screen_draw(&data, sys_is_gateway, menu, cursor);
        if (display != ESP_OK) {
            ESP_LOGW(tag, "OLED transfer failed");
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(100));
    }
}

void app_main(void)
{
    esp_reset_reason_t reason = esp_reset_reason();
    const char *reset_name = "other";
    if (reason == ESP_RST_TASK_WDT) {
        reset_name = "TASK_WDT";
    } else if (reason == ESP_RST_PANIC) {
        reset_name = "PANIC";
    } else if (reason == ESP_RST_POWERON) {
        reset_name = "POWERON";
    }
    ESP_LOGI(tag, "reset=%s (%d)", reset_name, (int)reason);

    const esp_task_wdt_config_t watchdog = {
        .timeout_ms = 3000,
        .idle_core_mask = (1U << portNUM_PROCESSORS) - 1,
        .trigger_panic = true,
    };
    
    esp_err_t result = esp_task_wdt_init(&watchdog); // <-- Вот она, переменная result!
    if (result == ESP_ERR_INVALID_STATE) {
        result = esp_task_wdt_reconfigure(&watchdog);
    }
    ESP_ERROR_CHECK(result);

    board_init();
    
    result = screen_init();
    if (result != ESP_OK) {
        ESP_LOGW(tag, "OLED init failed: %s", esp_err_to_name(result));
    }
    
    sensors_init();
    measurements = xQueueCreate(1, sizeof(measurement_t));
    buttons = xQueueCreate(8, sizeof(bool));
    ESP_ERROR_CHECK(measurements && buttons ? ESP_OK : ESP_ERR_NO_MEM);
    
    network_start(measurements);
    
    ESP_ERROR_CHECK(xTaskCreate(sensor_task, "sensor", 6144, NULL, 5, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(ui_task, "ui", 4096, NULL, 4, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(button_task, "button", 2048, NULL, 6, NULL) == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);

    // --- ЗАПУСК LORA ---
    lora_role_t role = sys_is_gateway ? ROLE_GATEWAY : ROLE_LEAF;
    lora_link_start(role, measurements, network_publish_lora);
}