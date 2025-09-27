#include "monitor_task.h"
#include "esp_log.h"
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
        robot_state_t state = ROBOT_STATE_INIT;
        
        if (xSemaphoreTake(ctx->state_lock, pdMS_TO_TICKS(10)) == pdTRUE) {
            angles[0] = ctx->imu_angles[0]; // Roll
            angles[1] = ctx->imu_angles[1]; // Pitch  
            angles[2] = ctx->imu_angles[2]; // Yaw
            rates[0] = ctx->imu_rates[0];   // Angular rate X
            rates[1] = ctx->imu_rates[1];   // Angular rate Y
            rates[2] = ctx->imu_rates[2];   // Angular rate Z
            state = ctx->robot_state;
            xSemaphoreGive(ctx->state_lock);
            
            // Display IMU data
            ESP_LOGI(TAG, "IMU Angles - Roll: %6.2f°, Pitch: %6.2f°, Yaw: %6.2f° | State: %d", 
                     angles[0], angles[1], angles[2], state);
            // ESP_LOGI(TAG, "IMU Rates  - X: %6.3f rad/s, Y: %6.3f rad/s, Z: %6.3f rad/s", 
                    //  rates[0], rates[1], rates[2]);
        } else {
            ESP_LOGW(TAG, "Failed to acquire state lock");
        }
        
        // Also listen for robot state messages
        while (xQueueReceive(ctx->main_queue, &msg, 0) == pdTRUE) {
            if (msg.type == APP_MSG_ROBOT_STATE) {
                // ESP_LOGI(TAG, "Robot State Update: %lu, Angles from msg: R=%6.2f P=%6.2f Y=%6.2f", 
                //          (unsigned long)msg.code, msg.fargs[0], msg.fargs[1], msg.fargs[2]);
            } else if (msg.type == APP_MSG_VOICE_EVENT) {
                // ESP_LOGI(TAG, "Voice Event: %lu", (unsigned long)msg.code);
            }
        }
        
        // Update display every 200ms
        vTaskDelay(pdMS_TO_TICKS(50));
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
