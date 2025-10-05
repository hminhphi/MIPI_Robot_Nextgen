#include "monitor_task.h"
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static const char *TAG = "Monitor";
static TaskHandle_t monitor_task_handle = NULL;

static void monitor_task(void *param) {
    app_context_t *ctx = (app_context_t *)param;
    app_message_t msg;

    ESP_LOGI(TAG, "Monitor task started - waiting for IMU ready");

    // Wait for IMU to be ready
    xEventGroupWaitBits(ctx->event_group, APP_EVENT_BIT_ROBOT_READY, pdFALSE, pdTRUE, portMAX_DELAY);
    ESP_LOGI(TAG, "IMU ready, starting monitor display");

    while (1) {
        // Read current IMU angles from shared context (thread-safe)
        float angles[3] = {0};
        float rates[3] = {0};

        if (xSemaphoreTake(ctx->state_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
            angles[0] = ctx->imu_angles[0]; // Roll
            angles[1] = ctx->imu_angles[1]; // Pitch
            angles[2] = ctx->imu_angles[2]; // Yaw
            rates[0] = ctx->imu_rates[0];   // Angular rate X
            rates[1] = ctx->imu_rates[1];   // Angular rate Y
            rates[2] = ctx->imu_rates[2];   // Angular rate Z
            xSemaphoreGive(ctx->state_lock);

            // Display IMU data
            ESP_LOGI(TAG, "IMU Angles - Roll: %6.2f°, Pitch: %6.2f°, Yaw: %6.2f°",
                     angles[0], angles[1], angles[2]);
            // ESP_LOGI(TAG, "IMU Rates  - X: %6.3f rad/s, Y: %6.3f rad/s, Z: %6.3f rad/s",
                    //  rates[0], rates[1], rates[2]);
        } else {
            ESP_LOGW(TAG, "Failed to acquire state lock");
        }

        // Log memory usage
        size_t free_heap = esp_get_free_heap_size();
        size_t min_free_heap = esp_get_minimum_free_heap_size();
        size_t total_heap = heap_caps_get_total_size(MALLOC_CAP_DEFAULT);
        size_t used_heap = total_heap - free_heap;
        
        // ESP_LOGI(TAG, "Memory - Free: %u bytes (%.1f%%), Used: %u bytes (%.1f%%), Min Free Ever: %u bytes",
        //          free_heap, (free_heap * 100.0f) / total_heap,
        //          used_heap, (used_heap * 100.0f) / total_heap,
        //          min_free_heap);

        // Additional detailed memory information (every 10 cycles = ~5 seconds)
        static int mem_detail_counter = 0;
        if (++mem_detail_counter >= 10) {
            mem_detail_counter = 0;
            
            // Memory by capability
            size_t free_internal = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
            size_t free_spiram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
            size_t free_dma = heap_caps_get_free_size(MALLOC_CAP_DMA);
            
            // ESP_LOGI(TAG, "Detailed Memory - Internal: %u, SPIRAM: %u, DMA: %u bytes", 
            //          free_internal, free_spiram, free_dma);
            
            // Task stack high water marks (stack space left)
            UBaseType_t stack_left = uxTaskGetStackHighWaterMark(NULL);
            // ESP_LOGI(TAG, "Monitor Task Stack Left: %u words (%u bytes)", 
            //          stack_left, stack_left * sizeof(StackType_t));
        }

        // Also listen for robot state messages
        while (xQueueReceive(ctx->monitor_queue, &msg, 0) == pdTRUE) {
            if (msg.type == APP_MSG_ROBOT_STATE) {
                // ESP_LOGI(TAG, "Robot State Update: %lu, Angles from msg: R=%6.2f P=%6.2f Y=%6.2f",
                //          (unsigned long)msg.code, msg.fargs[0], msg.fargs[1], msg.fargs[2]);
            } else if (msg.type == APP_MSG_VOICE_EVENT) {
                // ESP_LOGI(TAG, "Voice Event: %lu", (unsigned long)msg.code);
            }
        }

        // Update display every 200ms
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void monitor_task_start(app_context_t *ctx) {
    if (!monitor_task_handle) {
        xTaskCreate(monitor_task, "monitor_task", 3072, ctx, 4, &monitor_task_handle);
        ESP_LOGI(TAG, "Monitor task created");
    }
}

void monitor_task_stop(void) {
    if (monitor_task_handle) {
        vTaskDelete(monitor_task_handle);
        monitor_task_handle = NULL;
        ESP_LOGI(TAG, "Monitor task stopped");
    }
}
