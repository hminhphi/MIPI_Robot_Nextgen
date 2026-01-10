#include "servo_task.h"
#include "app_config.h"
#include "app_context.h"
#include "esp_log.h"
#include "freertos/portmacro.h"
#include "freertos/projdefs.h"
#include <freertos/event_groups.h>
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

static float robot_height = 70.f;
static float robot_angle = 0.f;
static portMUX_TYPE s_servo_mux_out = portMUX_INITIALIZER_UNLOCKED;
static app_context_t *s_servo_ctx = NULL;


// PID gains for X-axis balancing (configurable via COMMAND_SET_SERVO_PID)
static float kP = 1.4f;
static float kI = 0.01f;
static float kD = 0.4f;

static float P = 0.f;
static float I = 0.f;
static float D = 0.f;

// PID state
static float error = 0.f;
static float prev_error = 0.f;
static float integral = 0.f;

// Balancing control
static bool balance_x_enabled = false;
static bool balance_enable_requested = true;
static float base_target[2] = {103.f, 85.f};
static float s_last_pid_ms = 0.f;

#define MAX_RANGE_SERVO_DEG 25
#define MAX_SPEED_SERVO 0.2f // degrees per ms
#define MAX_DURATION_SERVO_MS 400
#define SERVO_DANCE_SWEEPS 8
#define SERVO_DANCE_HOLD_MS 1200

typedef struct {
  bool active;
  float start_ms;
  bool prev_balance_state;
  float restore_target[2];
} servo_dance_state_t;

static servo_dance_state_t s_dance_state = {0};
#define SERVO_DANCE_DURATION_MS (SERVO_DANCE_SWEEPS * SERVO_DANCE_HOLD_MS)

typedef struct {
  bool active;
  bool prev_balance_state;
} servo_height_pause_t;

static servo_height_pause_t s_height_pause = {0};

// Tween state for smooth servo movement
// static float s_last_target[2] = {103, 85};
// static float s_t0_ms[2] = {0, 0};
// static float s_duration_ms[2] = {800, 800};
// static float s_start_angle[2] = {103, 85};

static void servo_dance_apply_sine(float now_ms);
static void servo_dance_start(TickType_t now_tick, float now_ms);
static void servo_dance_update(TickType_t now_tick, float now_ms);
static void servo_dance_finish(float now_ms);
static void servo_height_pause_begin(void);
static void servo_height_pause_monitor(float now_ms);
static bool servo_robot_is_running(void);
static void servo_disable_balance(const char *reason);
static void servo_try_enable_balance(float now_ms);
static void servo_update_balance_gate(float now_ms);

static inline float clamp_deg(float a) {
  if (a < 0.0f)
    return 0.0f;
  if (a > 180.0f)
    return 180.0f;
  return a;
}

static inline float clamp_between(float v, float a, float b) {
  float lo = fminf(a, b);
  float hi = fmaxf(a, b);
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

static bool servo_robot_is_running(void) {
  if (!s_servo_ctx || !s_servo_ctx->event_group) {
    return false;
  }
  EventBits_t bits = xEventGroupGetBits(s_servo_ctx->event_group);
  return (bits & APP_EVENT_BIT_ROBOT_RUNNING) != 0;
}

static void servo_disable_balance(const char *reason) {
  if (!balance_x_enabled) {
    return;
  }
  balance_x_enabled = false;
  if (reason) {
    ESP_LOGI(TAG, "Servo X balancing: DISABLED%s", reason);
  } else {
    ESP_LOGI(TAG, "Servo X balancing: DISABLED");
  }
  error = 0.f;
  prev_error = 0.f;
  integral = 0.f;
}

static void servo_try_enable_balance(float now_ms) {
  if (!balance_enable_requested) {
    return;
  }
  if (balance_x_enabled) {
    return;
  }
  if (!servo_robot_is_running()) {
    return;
  }
  if (s_height_pause.active || s_dance_state.active) {
    return;
  }
  balance_x_enabled = true;
  base_target[0] = servo_get_target_idx(0);
  base_target[1] = servo_get_target_idx(1);
  error = 0.f;
  prev_error = 0.f;
  integral = 0.f;
  s_last_pid_ms = now_ms;
  ESP_LOGI(TAG, "Servo X balancing: ENABLED (base0=%.1f, base1=%.1f)", base_target[0], base_target[1]);
}

static void servo_update_balance_gate(float now_ms) {
  if (!servo_robot_is_running()) {
    if (balance_x_enabled) {
      servo_disable_balance(" (robot not running)");
    }
    return;
  }
  if (!balance_x_enabled) {
    servo_try_enable_balance(now_ms);
  }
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
  servo_height_pause_begin();
  portENTER_CRITICAL(&s_servo_mux);
  s_target_angle[0] = get_angle_by_height_idx(0, height);
  s_target_angle[1] = get_angle_by_height_idx(1, height);
  portEXIT_CRITICAL(&s_servo_mux);
  return ESP_OK;
}

static void servo_height_pause_begin(void) {
  if (!s_height_pause.active) {
    s_height_pause.prev_balance_state = balance_x_enabled;
  }
  s_height_pause.active = true;
  servo_disable_balance(" (height adjustment)");
}

static void servo_height_pause_monitor(float now_ms) {
  if (!s_height_pause.active)
    return;
  if (s_dance_state.active)
    return;

  float target0 = servo_get_target_idx(0);
  float target1 = servo_get_target_idx(1);
  float current0 = servo_get_current_idx(0);
  float current1 = servo_get_current_idx(1);

  bool reached0 = fabsf(current0 - target0) <= TARGET_EPS_DEG;
  bool reached1 = fabsf(current1 - target1) <= TARGET_EPS_DEG;
  if (!reached0 || !reached1)
    return;

  base_target[0] = target0;
  base_target[1] = target1;
  s_height_pause.active = false;

  if (s_height_pause.prev_balance_state && balance_enable_requested) {
    servo_try_enable_balance(now_ms);
  }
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

static void servo_dance_apply_sine(float now_ms) {
  float elapsed = now_ms - s_dance_state.start_ms;
  float phase = (elapsed / SERVO_DANCE_HOLD_MS) * 2.0f * 3.14159265f;
  float sine_val = sinf(phase); // -1 to 1
  // ESP_LOGI(TAG, "Dance sine phase=%.2f rad, val=%.2f", phase, sine_val);
  // Map sine to 30-70% height range, opposite for left/right
  float height_left = 70.0f + sine_val * 30.0f;  // 30% to 70%
  float height_right = 70.0f - sine_val * 30.0f; // 70% to 30% (opposite)
  servo_set_target_idx(0, get_angle_by_height_idx(0, height_left));
  servo_set_target_idx(1, get_angle_by_height_idx(1, height_right));
  ESP_LOGI(TAG, "sine_val=%.2f", sine_val);
}

static void servo_dance_finish(float now_ms) {
  if (!s_dance_state.active) {
    return;
  }
  servo_set_target_idx(0, s_dance_state.restore_target[0]);
  servo_set_target_idx(1, s_dance_state.restore_target[1]);
  base_target[0] = s_dance_state.restore_target[0];
  base_target[1] = s_dance_state.restore_target[1];
  s_dance_state.active = false;
  // Reset tween state so tweening restarts cleanly
  ESP_LOGI(TAG, "Servo dance complete");
  if (s_dance_state.prev_balance_state && balance_enable_requested) {
    servo_try_enable_balance(now_ms);
  }
}

static void servo_dance_start(TickType_t now_tick, float now_ms) {
  s_dance_state.active = true;
  s_dance_state.start_ms = now_ms;
  s_dance_state.prev_balance_state = balance_x_enabled;
  s_dance_state.restore_target[0] = servo_get_target_idx(0);
  s_dance_state.restore_target[1] = servo_get_target_idx(1);
  servo_disable_balance(" (dance)");
}

static void servo_dance_update(TickType_t now_tick, float now_ms) {
  if (!s_dance_state.active)
    return;

  float elapsed = now_ms - s_dance_state.start_ms;
  if (elapsed >= SERVO_DANCE_DURATION_MS) {
    servo_dance_finish(now_ms);
    return;
  }

  servo_dance_apply_sine(now_ms);
}

static void update_servo_target(app_command_type_t command, float *fargs) {
  switch (command) {
  case COMMAND_SET_SERVO:
    if (!isnan(fargs[0]) && !isnan(fargs[1])) {
      ESP_LOGI(TAG, "Setting servos target to a0=%.1f, a1=%.1f", fargs[0], fargs[1]);
      servo_set_target_idx(0, fargs[0]);
      servo_set_target_idx(1, fargs[1]);
    } else if (!isnan(fargs[0])) {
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
  s_servo_ctx = ctx;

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
  ret = servo_set_angle_idx(0, get_angle_by_height_idx(0, robot_height));
  ret = servo_set_angle_idx(1, get_angle_by_height_idx(1, robot_height));
  ret = servo_set_target_idx(0, get_angle_by_height_idx(0, robot_height));
  ret = servo_set_target_idx(1, get_angle_by_height_idx(1, robot_height));
  base_target[0] = 103.f;
  base_target[1] = 85.f;

  app_message_t msg = {.type = APP_MSG_DISPLAY_UPDATE,
                       .code = DISPLAY_STATE_INIT};
  TickType_t start_tick = xTaskGetTickCount();

  while (1) {
    TickType_t now_tick = xTaskGetTickCount();
    float now_ms = (float)((now_tick - start_tick) * portTICK_PERIOD_MS);

    servo_dance_update(now_tick, now_ms);
    servo_height_pause_monitor(now_ms);
    servo_update_balance_gate(now_ms);


    // Balancing PID (X-axis) -> adjusts servo targets smoothly
    if (balance_x_enabled) {
      float imu_x = 0.f;
      if (xSemaphoreTake(ctx->state_lock, pdMS_TO_TICKS(1)) == pdTRUE) {
        imu_x = ctx->imu_angles[0];
        if (fabsf(imu_x) < 5.0f) {
          // Within deadzone, reset PID state
          imu_x = 0.f;
        }
        xSemaphoreGive(ctx->state_lock);
      }

      float dt_ms = now_ms - s_last_pid_ms;
      if (dt_ms < 0.f) dt_ms = 0.f;
      float dt_s = dt_ms * 0.001f;
      if (dt_s > 0.0005f) { // run PID when we have a valid dt
        error = imu_x; // setpoint=0 (flat). Positive error tilts one way
        integral += error * dt_s;
        // Anti-windup: limit integral within a reasonable band of degrees
        const float I_LIMIT = 20.0f; // degrees-equivalent
        if (integral > I_LIMIT) integral = I_LIMIT;
        if (integral < -I_LIMIT) integral = -I_LIMIT;
        float derivative = (error - prev_error) / dt_s;
        prev_error = error;
        float output = kP * error + kI * integral + kD * derivative;

        // Apply opposite adjustments: when X < 0, decrease servo 1, increase servo 0
        float desired0 = base_target[0] + output;
        float desired1 = base_target[1] + output;
        // Clamp to configured ranges
        desired0 = clamp_between(desired0, MIN_SERVO_0, MAX_SERVO_0);
        desired1 = clamp_between(desired1, MIN_SERVO_1, MAX_SERVO_1);
        // Update targets (tween will handle smoothing)
        servo_set_target_idx(0, desired0);
        servo_set_target_idx(1, desired1);
        s_last_pid_ms = now_ms;
      }
    }

    for (int i = 0; i < 2; i++) {
      float target = servo_get_target_idx(i);
      float current = servo_get_current_idx(i);
      // if (s_dance_state.active) {
      //   // During dance, skip tweening
      //   servo_set_angle_idx(i, target);
      //   continue;
      // }
      // if (fabsf(target - s_last_target[i]) > TARGET_EPS_DEG) {
      //   s_last_target[i] = target;
      //   s_start_angle[i] = current;
      //   s_t0_ms[i] = now_ms;
      //   s_duration_ms[i] = fabsf(target - current) * 15.f; // 20 ms per degree
      // }
      //
      // float dt = now_ms - s_t0_ms[i];
      // if (dt < 0.f)
      //   dt = 0.f;
      // float progress = (dt <= 0.f || s_duration_ms[i] == 0)
      //                      ? 0.f
      //                      : fminf(dt / s_duration_ms[i], 1.f);
      // if (progress < 1.f) {
      //   float new_angle = s_start_angle[i] + (target - s_start_angle[i]) * progress;
      //   // if (target > current) {
      //   //   new_angle += fminf(target-current, MAX_SPEED_SERVO * dt);
      //   // } else {
      //   //   new_angle -= fminf(current-target, MAX_SPEED_SERVO * dt);
      //   // }
      //   servo_set_angle_idx(i, new_angle);
      // } else {
      //   if (fabsf(current - target) > TARGET_EPS_DEG) {
      //     servo_set_angle_idx(i, target);
      //   }
      // }
      // Simple linear tweening
      float new_angle = current + fminf(target - current, MAX_SPEED_SERVO);
      if (target < current) {
        new_angle = current - fminf(current - target, MAX_SPEED_SERVO);
      }
      servo_set_angle_idx(i, new_angle);
    }
    //
    static int msg_counter = 0;
    if (++msg_counter >= 5) { // Check messages every 10ms (5 * 2ms)
      msg_counter = 0;
      while (xQueueReceive(ctx->servo_queue, &msg, 0) == pdTRUE) {
        switch (msg.type) {
        case APP_MSG_COMMAND:
          ESP_LOGI(TAG, "Received command code %lu", (unsigned long)msg.code);
          // Handle servo direct set and PID tuning
          if (msg.code == COMMAND_SET_SERVO || msg.code == COMMAND_SET_SERVO_PID) {
            update_servo_target((app_command_type_t)msg.code, msg.fargs);
          }
          // Enable/disable X balancing
          if (msg.code == COMMAND_SERVO_BALANCE_X_ENABLE) {
            balance_enable_requested = true;
            if (!servo_robot_is_running()) {
              ESP_LOGW(TAG, "Servo X balancing enable requested but robot task is not running yet");
            }
            servo_try_enable_balance(now_ms);
          } else if (msg.code == COMMAND_SERVO_BALANCE_X_DISABLE) {
            balance_enable_requested = false;
            servo_disable_balance(" (commanded)");
          } else if (msg.code == COMMAND_SERVO_DANCE) {
            servo_dance_start(now_tick, now_ms);
          } else if (msg.code == COMMAND_SERVO_DANCE_STOP) {
            servo_dance_finish(now_ms);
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
  s_servo_ctx = ctx;
  xTaskCreate(servo_task, "servo_task", 4096, ctx, 5, &servo_task_handle);
}

void servo_task_stop(void) {
  if (servo_task_handle) {
    vTaskDelete(servo_task_handle);
    servo_task_handle = NULL;
  }
  s_servo_ctx = NULL;
}
