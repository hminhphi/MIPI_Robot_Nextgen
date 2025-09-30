#include "servo_task.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static TaskHandle_t servo_task_handle = NULL;
static const char *TAG = "ServoTask";

static void servo_task(void *param) {
  app_context_t *ctx = (app_context_t *)param;

  servo_config_t servo_cfg = {
      .max_angle = 180,
      .min_width_us = 500,
      .max_width_us = 2500,
      .freq = 50,
      .timer_number = SERVO_TIMER,
      .channels =
          {
              .servo_pin =
                  {
                      11, // Servo 0 on GPIO 11
                      4,  // Servo 1 on GPIO 4
                  },
              .ch =
                  {
                      LEDC_CHANNEL_0,
                      LEDC_CHANNEL_1,
                  },
          },
      .channel_number = 2,
  };

  // Initialize the servo
  esp_err_t ret = iot_servo_init(SERVO_LED_SPEED_MODE, &servo_cfg);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to initialize servo: %s", esp_err_to_name(ret));
    return;
  }
  ESP_LOGI(TAG, "Set servo to default");
  ret = iot_servo_write_angle(SERVO_LED_SPEED_MODE, 0, 103);
  ret = iot_servo_write_angle(SERVO_LED_SPEED_MODE, 1, 85);

  while (1) {
    // ... điều khiển servo của robot
    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}

void servo_task_start(app_context_t *ctx) {
  xTaskCreate(servo_task, "servo_task", 4096, ctx, 5, &servo_task_handle);
}

void servo_task_stop(void) {
  if (servo_task_handle) {
    vTaskDelete(servo_task_handle);
    servo_task_handle = NULL;
  }
}
