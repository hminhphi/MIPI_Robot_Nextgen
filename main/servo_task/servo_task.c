#include "servo_task.h"
#include "app_config.h"
#include "app_context.h"
#include "freertos/portmacro.h"
#include "freertos/projdefs.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>

static TaskHandle_t servo_task_handle = NULL;
static const char *TAG = "ServoTask";
static bool servo_initialized = false;
static float s_target_angle[2] = {0, 0};
static float s_current_angle[2] = {0, 0};
static portMUX_TYPE s_servo_mux = portMUX_INITIALIZER_UNLOCKED;
static const float TARGET_EPS_DEG =
    0.1f; // epsilon to detect meaningful target changes

static float robot_height = 50.f;
static float robot_angle = 0.f;
static portMUX_TYPE s_servo_mux_out = portMUX_INITIALIZER_UNLOCKED;


static float kP = 0.f;
static float kI = 0.f;
static float kD = 0.f;

static float P = 0.f;
static float I = 0.f;
static float D = 0.f;

static float error = 0.f;
static float prev_error = 0.f;

#define MAX_RANGE_SERVO_DEG 25
#define MAX_DURATION_SERVO_MS 80

static inline float clamp_deg(float a) {
  if (a < 0.0f)
    return 0.0f;
  if (a > 180.0f)
    return 180.0f;
  return a;
}

esp_err_t servo_set_angle_idx(int idx, float angle) {
  if (!servo_initialized) {
    ESP_LOGE(TAG, "Servo not initialized");
    return ESP_ERR_INVALID_STATE;
  }
  if (idx < 0 || idx > 1) {
    return ESP_ERR_INVALID_ARG;
  }
  if (angle > 180.0f) {
    ESP_LOGW(TAG, "Angle %.1f > 180, clamping to 180", angle);
    angle = 180.0f;
  } else if (angle < 0.0f) {
    ESP_LOGW(TAG, "Angle %.1f < 0, clamping to 0", angle);
    angle = 0.0f;
  }

  esp_err_t ret = iot_servo_write_angle(SERVO_LED_SPEED_MODE, idx, angle);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to set servo angle: %s", esp_err_to_name(ret));
  } else {
    ESP_LOGD(TAG, "Servo %d angle set to %.1f degrees", idx, angle);
  }
  if (ret == ESP_OK) {
    portENTER_CRITICAL(&s_servo_mux);
    s_current_angle[idx] = angle;
    portEXIT_CRITICAL(&s_servo_mux);
  }

  return ret;
}

esp_err_t servo_set_target_idx(int idx, float angle) {
  if (!servo_initialized)
    return ESP_ERR_INVALID_STATE;
  if (idx < 0 || idx > 1)
    return ESP_ERR_INVALID_ARG;
  portENTER_CRITICAL(&s_servo_mux);
  s_target_angle[idx] = clamp_deg(angle);
  portEXIT_CRITICAL(&s_servo_mux);
  return ESP_OK;
}
static float get_angle_by_height_idx(int index, float height) {
  if (index == 0) {
    return MIN_SERVO_0 + (MAX_SERVO_0 - MIN_SERVO_0) * height / 100;
  } else if (index == 1) {
    return MIN_SERVO_1 + (MAX_SERVO_1 - MIN_SERVO_1) * height / 100;
  }
  return 0;
}
static esp_err_t servo_set_height(float height) {
  if (!servo_initialized)
    return ESP_ERR_INVALID_STATE;
  portENTER_CRITICAL(&s_servo_mux);
  s_target_angle[0] = get_angle_by_height_idx(0, height);
  s_target_angle[1] = get_angle_by_height_idx(1, height);
  portEXIT_CRITICAL(&s_servo_mux);
  return ESP_OK;
}

float servo_get_current_idx(int idx) {
  if (idx < 0 || idx > 1)
    return 0.0f;
  portENTER_CRITICAL(&s_servo_mux);
  float v = s_current_angle[idx];
  portEXIT_CRITICAL(&s_servo_mux);
  return v;
}

float servo_get_target_idx(int idx) {
  if (idx < 0 || idx > 1)
    return 0.0f;
  portENTER_CRITICAL(&s_servo_mux);
  float v = s_target_angle[idx];
  portEXIT_CRITICAL(&s_servo_mux);
  return v;
}

static void update_servo_target(app_command_type_t command, float *fargs) {
  switch (command) {
  case COMMAND_SET_SERVO:
    if (!isnan(fargs[0])) {
      ESP_LOGI(TAG, "Setting servo 0 target to %.1f degrees", fargs[0]);
      servo_set_target_idx(0, fargs[0]);
    } else if (!isnan(fargs[1])) {
      ESP_LOGI(TAG, "Setting servo 1 target to %.1f degrees", fargs[1]);
      servo_set_target_idx(1, fargs[1]);
    } else if (!isnan(fargs[2])) {
      ESP_LOGI(TAG, "Setting servo height target to %.1f degrees", fargs[2]);
      servo_set_height(fargs[2]);
    }
  break;
  case COMMAND_SET_SERVO_PID:
    if (!isnan(fargs[0])) {
      ESP_LOGI(TAG, "Setting servo P to %.1f degrees", fargs[0]);
        kP = fargs[0];
    } else if (!isnan(fargs[1])) {
      ESP_LOGI(TAG, "Setting servo I to %.1f degrees", fargs[1]);
        kI = fargs[1];
    } else if (!isnan(fargs[2])) {
      ESP_LOGI(TAG, "Setting servo D target to %.1f degrees", fargs[2]);
        kD = fargs[2];
    }
    P = 0;
    I = 0;
    D = 0;
    break;

  default:
    break;
  }
}

static inline float ease_in_out_sine(float t) {
  // 0.5 * (1 - cos(pi * t))
  const float PI = 3.14159265358979f;
  if (t <= 0.f)
    return 0.f;
  if (t >= 1.f)
    return 1.f;
  return 0.5f * (1.f - cosf(PI * t));
}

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
  servo_initialized = true;
  ESP_LOGI(TAG, "Set servo to default");
  ret = servo_set_angle_idx(0, 103);
  ret = servo_set_angle_idx(1, 85);
  ret = servo_set_target_idx(0, 103);
  ret = servo_set_target_idx(1, 85);

  app_message_t msg = {.type = APP_MSG_DISPLAY_UPDATE,
                       .code = DISPLAY_STATE_INIT};
  TickType_t start_tick = xTaskGetTickCount();
  float t0_ms[2] = {0, 0};           // tween start time in ms (relative)
  float duration_ms[2] = {800, 800}; // tween start time in ms (relative)
  float start_angle[2] = {103, 85};  // angle at tween start
  float last_target[2] = {103, 85};
  float t0_ms_pid = 0;

  while (1) {
    TickType_t now_tick = xTaskGetTickCount();
    float now_ms = (float)((now_tick - start_tick) * portTICK_PERIOD_MS);

    // static int counter = 0;
    // float error = 0.f;
    // if (++counter > 3) {
    //     counter = 0;
    //   if (xSemaphoreTake(ctx->state_lock, pdMS_TO_TICKS(1)) == pdTRUE) {
    //     error = ctx->imu_angles[0];
    //     xSemaphoreGive(ctx->state_lock);
    //     P = error * kP;
    //     I += error * kI;
    //     D = (error - prev_error)*kD;
    //     prev_error = error;
    //     float output = P + I + D;
    //
    //     float output_0 = servo_get_current_idx(0) + output;
    //     float output_1 = servo_get_current_idx(1) + output;
    //     if (output_0 > MAX_SERVO_0){
    //       output_0 = MAX_SERVO_0;
    //     } else if (output_0 < MIN_SERVO_0){
    //       output_0 = MIN_SERVO_0;
    //     }
    //
    //     if (output_1 < MAX_SERVO_1){
    //       output_1 = MAX_SERVO_1;
    //     } else if (output_0 > MIN_SERVO_1){
    //       output_1 = MIN_SERVO_1;
    //     }
    //
    //     ESP_LOGI(TAG, "Output 0: %.3f, Output 1: %.3f", output_0, output_1);
    //     servo_set_angle_idx(0, output_0);
    //     servo_set_angle_idx(1, output_1);
    //   }
    // }

    for (int i = 0; i < 2; i++) {
      float target = servo_get_target_idx(i);
      float current = servo_get_current_idx(i);

      if (fabsf(target - last_target[i]) > TARGET_EPS_DEG) {
        last_target[i] = target;
        start_angle[i] = current;
        t0_ms[i] = now_ms;
        duration_ms[i] = fabsf(target - current) / MAX_RANGE_SERVO_DEG *
                             MAX_DURATION_SERVO_MS + 300;
      }

      float dt = now_ms - t0_ms[i];
      if (dt < 0.f)
        dt = 0.f;
      float progress = (dt <= 0.f || duration_ms[i] == 0)
                           ? 0.f
                           : fminf(dt / duration_ms[i], 1.f);
      if (progress < 1.f) {
        float eased = ease_in_out_sine(progress);
        float new_angle = start_angle[i] + (target - start_angle[i]) * progress;
        // ESP_LOGW(TAG,
        //          "Servo %d: start_angle=%.2f, target=%.2f, dt=%.3f, "
        //          "progress=%.3f, eased=%.3f",
        //          i, start_angle[i], target, dt, progress, eased);
        servo_set_angle_idx(i, new_angle);
      } else {
        if (fabsf(current - target) > TARGET_EPS_DEG) {
          // ESP_LOGE(TAG, "OUTT %d", i);
          servo_set_angle_idx(i, target);
        }
      }
    }
    //
    static int msg_counter = 0;
    if (++msg_counter >= 5) { // Check messages every 10ms (5 * 2ms)
      msg_counter = 0;
      while (xQueueReceive(ctx->servo_queue, &msg, 0) == pdTRUE) {
        switch (msg.type) {
        case APP_MSG_COMMAND:
          ESP_LOGI(TAG, "Received command code %lu", (unsigned long)msg.code);
          // Handle PID parameter updates
          if (msg.code == COMMAND_SET_SERVO) {
            update_servo_target((app_command_type_t)msg.code, msg.fargs);
          }
          break;
        default:
          break;
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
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
