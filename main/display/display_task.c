#include "display_task.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include "ssd1306.h"
#include "tca9548a.h"
#include "esp_log.h"

static const char *TAG = "DISPLAY";
static TaskHandle_t display_task_handle = NULL;
static ssd1306_handle_t oled_handle = NULL;

static void display_task(void *param) {
    app_context_t *ctx = (app_context_t *)param;
    robot_state_t last_displayed_state = ROBOT_STATE_INIT;
    
    // Initialize OLED display on multiplexer channel 0 (with higher priority during startup)
    if (ctx->i2c_bus && ctx->i2c_mux) {
        // Use longer timeout during initialization to ensure display gets initialized first
        if (app_context_i2c_mux_select_channel(TCA9548A_CHANNEL_0, pdMS_TO_TICKS(5000)) == ESP_OK) {
            ESP_LOGI(TAG, "Initializing OLED display on channel 0");
            oled_handle = ssd1306_create_with_shared_bus(
                ctx->i2c_bus, 
                SSD1306_I2C_ADDRESS
            );
            
            if (oled_handle) {
                ESP_LOGI(TAG, "OLED display initialized successfully");
                
                // Clear screen and display "Hello World"
                ssd1306_clear_screen(oled_handle, 0x00);
                ssd1306_draw_string(oled_handle, 10, 20, (const uint8_t*)"Nice robot", 16, 1);
                ssd1306_refresh_gram(oled_handle);
                
                // Signal that display is ready
                xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_DISPLAY_READY);
            } else {
                ESP_LOGE(TAG, "Failed to initialize OLED display");
            }
            ESP_LOGI(TAG, "OLED initialization complete, releasing I2C multiplexer");
            // Release the I2C multiplexer after initialization
            app_context_i2c_mux_release();
        } else {
            ESP_LOGE(TAG, "Failed to acquire I2C multiplexer for OLED init");
        }
    } else {
        ESP_LOGE(TAG, "I2C bus or multiplexer not available");
    }
    

    while (1) {
        // Check if robot state has changed
        robot_state_t current_state = ctx->robot_state;
        if (oled_handle && current_state != last_displayed_state) {
            // Only update display when state changes
            ESP_LOGI(TAG, "Robot state changed to %d, updating display", current_state);
            
            // Acquire I2C multiplexer for display update with longer timeout since it's infrequent
            if (app_context_i2c_mux_select_channel(TCA9548A_CHANNEL_0, pdMS_TO_TICKS(500)) == ESP_OK) {
                ESP_LOGI(TAG, "Updating OLED display for state %d", current_state);
                // Clear screen
                ssd1306_clear_screen(oled_handle, 0x00);
                
                // Display "Hello World"
                ssd1306_draw_string(oled_handle, 10, 10, (const uint8_t*)"MIPI Robot", 16, 1);
                
                // Display robot state
                const char* state_str = "UNKNOWN";
                switch (current_state) {
                    case ROBOT_STATE_INIT: state_str = "INIT"; break;
                    case ROBOT_STATE_READY: state_str = "READY"; break;
                    case ROBOT_STATE_STANDBY: state_str = "STANDBY"; break;
                    case ROBOT_STATE_BALANCING: state_str = "BALANCING"; break;
                    case ROBOT_STATE_WALKING: state_str = "WALKING"; break;
                    case ROBOT_STATE_JUMPING: state_str = "JUMPING"; break;
                    case ROBOT_STATE_ERROR: state_str = "ERROR"; break;
                }
                ssd1306_draw_string(oled_handle, 10, 30, (const uint8_t*)state_str, 16, 0);
                
                // Refresh display
                ssd1306_refresh_gram(oled_handle);
                
                // Release the I2C multiplexer after display update
                app_context_i2c_mux_release();
                
                // Update last displayed state
                last_displayed_state = current_state;
            } else {
                ESP_LOGW(TAG, "Failed to acquire I2C multiplexer for display update");
            }
        }
        
        // Check for display update messages or sleep
        app_message_t msg;
        if (xQueueReceive(ctx->main_queue, &msg, pdMS_TO_TICKS(100)) == pdTRUE) {
            if (msg.type == APP_MSG_DISPLAY_UPDATE) {
                // Force display update even if state hasn't changed
                last_displayed_state = ROBOT_STATE_ERROR; // Force update on next loop
                ESP_LOGI(TAG, "Received display update request");
            }
        }
    }
}

void display_task_start(app_context_t *ctx) {
    xTaskCreate(display_task, "display_task", 4096, ctx, 1, &display_task_handle);
}

void display_task_stop(void) {
    if (display_task_handle) {
        vTaskDelete(display_task_handle);
        display_task_handle = NULL;
    }
    
    // Clean up OLED handle
    if (oled_handle) {
        ssd1306_delete(oled_handle);
        oled_handle = NULL;
    }
}
