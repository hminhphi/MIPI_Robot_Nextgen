#include "display_task.h"
#include "app_context.h"
#include "esp_log.h"
#include "ssd1306.h"
#include "tca9548a.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static const char *TAG = "DISPLAY";
static TaskHandle_t display_task_handle = NULL;
static ssd1306_handle_t oled_handle = NULL;

static char *state_str = "INIT";
static char foc_error_msg[32];
static char *mode_str = "M";
static char *voice_msg_str = "Zzzz";

static void display_task(void *param) {
  app_context_t *ctx = (app_context_t *)param;

  if (app_context_i2c_mux_select_channel(TCA9548A_CHANNEL_0,
                                         pdMS_TO_TICKS(5000)) == ESP_OK) {
    oled_handle =
        ssd1306_create_with_shared_bus(ctx->i2c_bus, SSD1306_I2C_ADDRESS);

    if (oled_handle) {
      ESP_LOGI(TAG, "OLED display initialized successfully");

      ssd1306_clear_screen(oled_handle, 0x00);
      ssd1306_draw_string(oled_handle, 20, 30, (const uint8_t *)"MIPI Robot",
                          16, 1);
      ssd1306_refresh_gram(oled_handle);

      // Signal that display is ready
      xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_DISPLAY_READY);
    } else {
      ESP_LOGE(TAG, "Failed to initialize OLED display");
    }
    app_context_i2c_mux_release();
  } else {
    ESP_LOGE(TAG, "Failed to acquire I2C multiplexer for OLED init");
    vTaskDelete(NULL);
    return;
  }

  if (app_context_i2c_mux_select_channel(TCA9548A_CHANNEL_0,
                                         pdMS_TO_TICKS(500)) == ESP_OK) {
    // Clear screen
    ssd1306_clear_screen(oled_handle, 0x00);

    ssd1306_draw_string(oled_handle, 10, 10, (const uint8_t *)state_str, 16, 0);
    ssd1306_draw_string(oled_handle, 10, 30, (const uint8_t *)voice_msg_str, 12,
                        1);
    ssd1306_draw_string(oled_handle, 100, 10, (const uint8_t *)mode_str, 12, 1);

    // Refresh display
    ssd1306_refresh_gram(oled_handle);

    // Release the I2C multiplexer after display update
    app_context_i2c_mux_release();

  } else {
    ESP_LOGW(TAG, "Failed to acquire I2C multiplexer for display update");
  }

  while (1) {
    app_message_t msg;
    if (xQueueReceive(ctx->display_queue, &msg, pdMS_TO_TICKS(100)) == pdTRUE) {
      if (msg.type == APP_MSG_DISPLAY_UPDATE) {
        if (app_context_i2c_mux_select_channel(TCA9548A_CHANNEL_0,
                                               pdMS_TO_TICKS(500)) == ESP_OK) {
          // Clear screen
          ssd1306_clear_screen(oled_handle, 0x00);

          if (msg.code < DISPLAY_NA) {
            switch ((display_msg_t)msg.code) {
            case DISPLAY_STATE_INIT: // state
              state_str = "INIT";
              break;
            case DISPLAY_STATE_READY: // state
              state_str = "READY";
              break;
            case DISPLAY_STATE_ERROR: // state
              state_str = "ERROR";
              break;
            case DISPLAY_STATE_FOC_ERROR: // state
              snprintf(foc_error_msg, sizeof(foc_error_msg), "ERROR %d",
                       (int8_t)msg.fargs[0]); 
              state_str = foc_error_msg;
              break;
            case DISPLAY_MODE_AUTO: // state
              mode_str = "A";
              break;
            case DISPLAY_MODE_MANUAL: // state
              mode_str = "M";
              break;
            case DISPLAY_MODE_TUNE: // state
              mode_str = "T";
              break;
            case DISPLAY_VOICE_LISTEN: // state
              voice_msg_str = "Listening...";
              break;
            case DISPLAY_VOICE_SLEEP: // state
              voice_msg_str = "Zzzz...";
              break;
            case DISPLAY_NA:
              break;
            }
          }
          ssd1306_draw_string(oled_handle, 10, 10, (const uint8_t *)state_str,
                              16, 0);
          ssd1306_draw_string(oled_handle, 10, 30,
                              (const uint8_t *)voice_msg_str, 12, 1);
          ssd1306_draw_string(oled_handle, 100, 10, (const uint8_t *)mode_str,
                              12, 1);

          // Refresh display
          ssd1306_refresh_gram(oled_handle);

          // Release the I2C multiplexer after display update
          app_context_i2c_mux_release();

        } else {
          ESP_LOGW(TAG, "Failed to acquire I2C multiplexer for display update");
        }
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
