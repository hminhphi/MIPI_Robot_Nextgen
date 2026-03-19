#include "robot_task.h"

#include "Sensor.h"
#include "app_config.h"
#include "app_context.h"
#include "cas5600.h"
#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_simplefoc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/projdefs.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "hal/ledc_types.h"
#include "mpu9250.h"
#include "sensors/Encoder.h"
#include <math.h>
#include <utility>

static float OFF_SET = 0.f;
static float TARGET_OFF_SET = 0.f;

static const char *TAG = "RobotTask";
static TaskHandle_t robot_task_handle = nullptr;
static TaskHandle_t boot_button_task_handle = nullptr;
static bool robot_running = false;

CAS5600 as5600_left = CAS5600();
CAS5600 as5600_right = CAS5600();

BLDCMotor motorLeft = BLDCMotor(7, 10, 150);
BLDCDriver3PWM driverLeft = BLDCDriver3PWM(
    LEFT_MOTOR_CHANNEL_A, LEFT_MOTOR_CHANNEL_B, LEFT_MOTOR_CHANNEL_C);

BLDCMotor motorRight = BLDCMotor(7, 10, 150);
BLDCDriver3PWM driverRight = BLDCDriver3PWM(
    RIGHT_MOTOR_CHANNEL_A, RIGHT_MOTOR_CHANNEL_B, RIGHT_MOTOR_CHANNEL_C);

PIDController pid_stab_L{DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, 100000,
                         100}; // High ramp = no rate limiting
PIDController pid_stab_R{DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, 100000, 100};
PIDController pid_pos{DEFAULT_KP2, DEFAULT_KI2, DEFAULT_KD2, 10000,
                      30}; // Lower ramp for smoother velocity changes
PIDController pid_dir{DEFAULT_KP3, DEFAULT_KI3, DEFAULT_KD3, 1000,
                      1}; // Even lower ramp for direction control

// Optional filters (tune time constants as needed)
LowPassFilter lpf_error_pos{0.15f}; // Filter for position error used by pid_pos
LowPassFilter lpf_error_dir{
    0.05f}; // Filter for direction error used by pid_dir

static float commanded_velocity = 0;
static float commanded_yaw_rate = 0;

static float target_left = 0;
static float target_right = 0;
static float target_move_left = 0;
static float target_move_right = 0;

typedef struct {
  bool active;
  uint8_t phase;
  float origin_left;
  float origin_right;
  float delta;
} robot_dance_state_t;

static robot_dance_state_t s_robot_dance_state = {};

static int64_t move_time = 0;
static float error_arr[50] = {0};
static int64_t prev_time_us = esp_timer_get_time();

static void robot_set_running(bool enable, app_context_t *ctx) {
  if (robot_running == enable) {
    return;
  }

  robot_running = enable;

  if (ctx && ctx->event_group) {
    if (robot_running) {
      xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_ROBOT_RUNNING);
    } else {
      xEventGroupClearBits(ctx->event_group, APP_EVENT_BIT_ROBOT_RUNNING);
    }
  }

  if (robot_running) {
    target_left = as5600_left.getAngle();
    target_right = as5600_right.getAngle();
    target_move_left = target_left;
    target_move_right = target_right;
    ESP_LOGI(TAG, "Robot started - target_left: %.4f, target_right: %.4f",
             target_left, target_right);
  } else {
    motorLeft.move(0);
    motorRight.move(0);
    target_move_left = target_left;
    target_move_right = target_right;
    ESP_LOGI(TAG, "Robot stopped");
  }
}

static void robot_post_servo_dance_command(app_context_t *ctx, uint32_t code) {
  if (!ctx || !ctx->servo_queue) {
    return;
  }
  app_message_t msg = {};
  msg.type = APP_MSG_COMMAND;
  msg.code = code;
  if (xQueueSend(ctx->servo_queue, &msg, 0) != pdTRUE) {
    ESP_LOGW(TAG, "Failed to post servo dance command %lu",
             (unsigned long)code);
  }
}

static void robot_dance_begin(app_context_t *ctx) {
  if (!ctx) {
    return;
  }
  if (s_robot_dance_state.active) {
    ESP_LOGW(TAG, "Robot dance already active");
    return;
  }
  if (!robot_running) {
    robot_set_running(true, ctx);
  }

  s_robot_dance_state.active = true;
  s_robot_dance_state.phase = 1;
  s_robot_dance_state.origin_left = target_move_left;
  s_robot_dance_state.origin_right = target_move_right;
  s_robot_dance_state.delta =
      WHEEL_DISTANCE_M / WHEEL_RADIUS_M * 2.0f * 3.14159265f;
  commanded_velocity = 0;
  commanded_yaw_rate = 0;

  robot_post_servo_dance_command(ctx, COMMAND_SERVO_DANCE);

  target_move_left = s_robot_dance_state.origin_left - s_robot_dance_state.delta;
  target_move_right =
      s_robot_dance_state.origin_right - s_robot_dance_state.delta;

  ESP_LOGI(TAG, "Robot dance: phase 1 start (delta=%.3f)",
           s_robot_dance_state.delta);
}

static void robot_dance_step(app_context_t *ctx) {
  if (!s_robot_dance_state.active) {
    return;
  }
  const float DANCE_TARGET_EPS = 0.02f;
  bool near_goal = fabsf(target_left - target_move_left) < DANCE_TARGET_EPS &&
                   fabsf(target_right - target_move_right) < DANCE_TARGET_EPS;
  if (!near_goal) {
    return;
  }

  if (s_robot_dance_state.phase == 1) {
    target_move_left = s_robot_dance_state.origin_left;
    target_move_right = s_robot_dance_state.origin_right;
    s_robot_dance_state.phase = 2;
    ESP_LOGI(TAG, "Robot dance: phase 2 start (return)");
  } else if (s_robot_dance_state.phase == 2) {
    robot_post_servo_dance_command(ctx, COMMAND_SERVO_DANCE_STOP);
    s_robot_dance_state.active = false;
    s_robot_dance_state.phase = 0;
    ESP_LOGI(TAG, "Robot dance: complete");
  }
}


// Function to update PID parameters based on command
static void update_pid_parameters(app_command_type_t command, float *fargs) {
  switch (command) {
  case COMMAND_UPDATE_PID1: // pid_stab (both left and right)
    if (!isnan(fargs[0])) {
      pid_stab_L.P = fargs[0];
      pid_stab_R.P = fargs[0];
      ESP_LOGI(TAG, "Updated pid_stab P: %.6f", fargs[0]);
    }
    if (!isnan(fargs[1])) {
      pid_stab_L.I = fargs[1];
      pid_stab_R.I = fargs[1];
      ESP_LOGI(TAG, "Updated pid_stab I: %.6f", fargs[1]);
    }
    if (!isnan(fargs[2])) {
      pid_stab_L.D = fargs[2];
      pid_stab_R.D = fargs[2];
      ESP_LOGI(TAG, "Updated pid_stab D: %.6f", fargs[2]);
    }
    break;

  case COMMAND_UPDATE_PID2: // pid_pos
    if (!isnan(fargs[0])) {
      pid_pos.P = fargs[0];
      ESP_LOGI(TAG, "Updated pid_pos P: %.6f", fargs[0]);
    }
    if (!isnan(fargs[1])) {
      pid_pos.I = fargs[1];
      ESP_LOGI(TAG, "Updated pid_pos I: %.6f", fargs[1]);
    }
    if (!isnan(fargs[2])) {
      pid_pos.D = fargs[2];
      ESP_LOGI(TAG, "Updated pid_pos D: %.6f", fargs[2]);
    }
    break;

  case COMMAND_UPDATE_PID4: // pid_vel (velocity)
    if (!isnan(fargs[0])) {
      pid_dir.P = fargs[0];
      ESP_LOGI(TAG, "Updated pid_dir P: %.6f", fargs[0]);
    }
    if (!isnan(fargs[1])) {
      pid_dir.I = fargs[1];
      ESP_LOGI(TAG, "Updated pid_dir I: %.6f", fargs[1]);
    }
    if (!isnan(fargs[2])) {
      pid_dir.D = fargs[2];
      ESP_LOGI(TAG, "Updated pid_dir D: %.6f", fargs[2]);
    }
    break;

  default:
    ESP_LOGW(TAG, "Unknown PID update command: %d", command);
    break;
  }
}

static esp_err_t init_imu(MPU9250 &imu, app_context_t *ctx) {
  // Select I2C multiplexer channel 1 for MPU9250 initialization
  if (app_context_i2c_mux_select_channel(TCA9548A_CHANNEL_1,
                                         pdMS_TO_TICKS(2000)) == ESP_OK) {
    if (imu.begin() == ESP_OK) {
      ESP_LOGI(TAG, "IMU initialized successfully");

      // Calibrate IMU - critical for accurate readings
      ESP_LOGI(
          TAG,
          "Starting Accel/Gyro calibration - keep device still for 10 seconds");
      vTaskDelay(pdMS_TO_TICKS(100)); // Wait 2 seconds before calibration

      if (imu.calibrateGyro() == ESP_OK) {
        ESP_LOGI(TAG, "Accel/Gyro calibration completed");
      } else {
        ESP_LOGW(TAG, "Accel/Gyro calibration failed");
      }

      imu.resetAngles();
      ESP_LOGI(TAG, "IMU startup angles seeded from accelerometer");

      ESP_LOGI(TAG, "IMU calibration finished - starting control loop");
      xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_IMU_READY);
    } else {
      ESP_LOGE(TAG, "IMU init failed");
      return ESP_FAIL;
    }

    // Release the I2C multiplexer after initialization/calibration
    app_context_i2c_mux_release();
    return ESP_OK;
  } else {
    ESP_LOGE(TAG, "Failed to acquire I2C multiplexer for IMU initialization");
    return ESP_FAIL;
  }
}

static esp_err_t init_foc(int channel, CAS5600 &sensor, BLDCMotor &motor,
                          BLDCDriver3PWM &driver, const char *name) {
  if (app_context_i2c_mux_select_channel(channel, pdMS_TO_TICKS(5000)) ==
      ESP_OK) {
    ESP_LOGI(TAG, "Initializing %s on channel %d", name, channel);
    sensor.init();
    motor.linkSensor(&sensor);
    driver.voltage_power_supply = 12;
    driver.init();
    motor.linkDriver(&driver);
    motor.controller = MotionControlType::torque;
    motor.voltage_limit = 16; // Reduced from 12V to prevent MCPWM errors
    motor.init();
    // if (channel == 0) {
    //   motor.initFOC(2.3056, Direction::CCW);
    // } else if (channel == 1) {
    //   motor.initFOC(1.8377, Direction::CW);
    // }
    motor.initFOC();

    ESP_LOGI(TAG, "%s sensor and motor initialized on channel %d", name,
             channel);
    app_context_i2c_mux_release();
    return ESP_OK;
  }
  return ESP_FAIL;
}

static void caculate_pid(app_context_t *ctx) {
  if (!robot_running) {
    motorLeft.move(0);
    motorRight.move(0);
    return; // Don't run PID calculations when robot is stopped
  }
  // ESP_LOGI(TAG, ".");

  float error_balance = 0;
  if (xSemaphoreTake(ctx->state_lock, pdMS_TO_TICKS(1)) == pdTRUE) {
    error_balance = ctx->imu_angles[1] - OFF_SET;
    for (int i = 49; i > 0; i--) {
      error_arr[i] = error_arr[i - 1];
    }
    error_arr[0] = ctx->imu_angles[1];
    float total_d = 0;
    for (int i = 1; i < 50; i++) {
      total_d += fabsf(error_arr[i - 1] - error_arr[i]);
    }
    // ESP_LOGE(TAG, ". %.3f", total_d);
    if (total_d < 0.03) {
      TARGET_OFF_SET = error_arr[0];
      // ESP_LOGE(TAG, "ROBOT BALANCED %.3f", OFF_SET);
    }
    OFF_SET += (TARGET_OFF_SET - OFF_SET) * 0.001;

    xSemaphoreGive(ctx->state_lock);
  }

  int64_t now = esp_timer_get_time();
  float dt = (now - prev_time_us) * 1e-6f;
  prev_time_us = now;
  if (dt <= 0) dt = 1e-3f;
  
  // Update target positions based on commanded velocities
  target_move_left -= commanded_velocity * dt;
  target_move_right += commanded_velocity * dt;

  target_move_left -=
      (commanded_yaw_rate * WHEEL_DISTANCE_M / (2 * WHEEL_RADIUS_M)) * dt;
  target_move_right -=
      (commanded_yaw_rate * WHEEL_DISTANCE_M / (2 * WHEEL_RADIUS_M)) * dt;

  if (fabsf(target_left - target_move_left) > 0.01f) {
    // compute the desired step (small smoothing factor)
    float step = (target_move_left - target_left) * 0.02f;
    // maximum allowed angle change this loop (rad) = max_velocity (rad/s) * dt (s)
    float max_step = MAX_VELOCITY * dt;
    // limit step magnitude to ensure angle rate does not exceed MAX_VELOCITY
    if (fabsf(step) > max_step) {
      step = copysignf(max_step, step);
    }
    target_left += step;
  }
  if (fabsf(target_right - target_move_right) > 0.01f) {
    float step = (target_move_right - target_right) * 0.02f;
    float max_step = MAX_VELOCITY * dt;
    if (fabsf(step) > max_step) {
      step = copysignf(max_step, step);
    }
    target_right += step;
  }

  float error_pos_left = as5600_left.getAngle() - target_left;
  float error_pos_right = -(as5600_right.getAngle() - target_right);

  float output_pos =
      pid_pos(lpf_error_pos((error_pos_left + error_pos_right) / 2));
  float output_dir = pid_dir(lpf_error_dir(error_pos_left - error_pos_right));

  float output_l = pid_stab_L(-error_balance + output_pos) - output_dir;
  float output_r = pid_stab_R(-error_balance + output_pos) + output_dir;

  // Store errors in app_context for monitor task logging (avoid slowing robot task)
  if (xSemaphoreTake(ctx->state_lock, 0) == pdTRUE) {
    ctx->error_left = error_pos_left;
    ctx->error_right = error_pos_right;
    ctx->error_balance = error_balance;
    ctx->output_left = output_l;
    ctx->output_right = output_r;
    xSemaphoreGive(ctx->state_lock);
  }

  motorLeft.move(output_l);
  motorRight.move(output_r);
}

static void boot_button_task(void *param) {
  app_context_t *ctx = (app_context_t *)param;

  // Configure GPIO_NUM_0 as input with pull-up
  gpio_config_t io_conf = {};
  io_conf.intr_type = GPIO_INTR_DISABLE;
  io_conf.mode = GPIO_MODE_INPUT;
  io_conf.pin_bit_mask = (1ULL << GPIO_NUM_0);
  io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
  io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
  gpio_config(&io_conf);

  bool last_button_state = gpio_get_level(GPIO_NUM_0);

  ESP_LOGI(TAG, "Boot button task started, monitoring GPIO_NUM_0");

  while (1) {
    bool current_button_state = gpio_get_level(GPIO_NUM_0);

    // Detect button press (falling edge - button goes from high to low)
    if (last_button_state == 1 && current_button_state == 0) {
      robot_set_running(!robot_running, ctx);
      // Debounce delay
      vTaskDelay(pdMS_TO_TICKS(200));
    }

    last_button_state = current_button_state;
    vTaskDelay(pdMS_TO_TICKS(50)); // Check button every 50ms
  }
}

static void robot_task(void *param) {
  app_context_t *ctx = (app_context_t *)param;

  if (ctx && ctx->event_group) {
    xEventGroupClearBits(ctx->event_group, APP_EVENT_BIT_ROBOT_RUNNING);
  }

  ESP_LOGI(TAG, "Waiting for display initialization to complete...");
  EventBits_t bits = xEventGroupWaitBits(
      ctx->event_group, APP_EVENT_BIT_DISPLAY_READY, pdFALSE, pdFALSE,
      pdMS_TO_TICKS(10000) // 10 second timeout
  );

  if (!(bits & APP_EVENT_BIT_DISPLAY_READY)) {
    ESP_LOGW(
        TAG,
        "Display not ready within timeout, proceeding with IMU init anyway");
  } else {
    ESP_LOGI(TAG, "Display ready, starting IMU initialization");
  }

  app_message_t msg = {.type = APP_MSG_DISPLAY_UPDATE,
                       .code = DISPLAY_STATE_INIT};
  xQueueSend(ctx->display_queue, &msg, 0);

  MPU9250 imu(ctx->i2c_bus);

  bool imu_initialized = init_imu(imu, ctx) == ESP_OK;
  if (!imu_initialized) {
    ESP_LOGE(TAG, "IMU Init failed");
    msg = {.type = APP_MSG_DISPLAY_UPDATE, .code = DISPLAY_STATE_ERROR};
    xQueueSend(ctx->display_queue, &msg, 0);
    vTaskDelete(NULL);
    return;
  }

  as5600_left.setBus(ctx->i2c_bus);
  as5600_right.setBus(ctx->i2c_bus);

  ESP_LOGI(TAG, "Init BLDC Motor");

  if (init_foc(RIGHT_CHANNEL, as5600_right, motorRight, driverRight,
               "AS5600 right") != ESP_OK) {
    ESP_LOGE(TAG, "Failed to initialize right motor");
    msg = {.type = APP_MSG_DISPLAY_UPDATE, .code = DISPLAY_STATE_ERROR};
    xQueueSend(ctx->display_queue, &msg, 0);
    vTaskDelete(NULL);
    return;
  }

  if (motorRight.motor_status != FOCMotorStatus::motor_ready) {
    ESP_LOGE(TAG, "Failed to init right motor %d", motorRight.motor_status);
    msg = {.type = APP_MSG_DISPLAY_UPDATE, .code = DISPLAY_STATE_FOC_ERROR};
    msg.fargs[0] = motorRight.motor_status;
    xQueueSend(ctx->display_queue, &msg, 0);
    vTaskDelete(NULL);
    return;
  }
  // Initialize left motor and sensor pair
  if (init_foc(LEFT_CHANNEL, as5600_left, motorLeft, driverLeft,
               "AS5600 left") != ESP_OK) {
    ESP_LOGE(TAG, "Failed to initialize left motor");
    msg = {.type = APP_MSG_DISPLAY_UPDATE, .code = DISPLAY_STATE_ERROR};
    xQueueSend(ctx->display_queue, &msg, 0);
    vTaskDelete(NULL);
    return;
  }

  if (motorLeft.motor_status != FOCMotorStatus::motor_ready) {
    ESP_LOGE(TAG, "Failed to init right motor %d", motorRight.motor_status);
    msg = {.type = APP_MSG_DISPLAY_UPDATE, .code = DISPLAY_STATE_FOC_ERROR};
    msg.fargs[0] = motorLeft.motor_status;
    xQueueSend(ctx->display_queue, &msg, 0);
    vTaskDelete(NULL);
    return;
  }

  xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_BLDC_READY);
  ESP_LOGI(TAG, "BLDC FOC initialization complete");

  msg = {.type = APP_MSG_DISPLAY_UPDATE, .code = DISPLAY_STATE_READY};
  xQueueSend(ctx->display_queue, &msg, 0);

  xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_ROBOT_READY);

  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t loop_period = pdMS_TO_TICKS(3);

  // Simple timing variables
  // static uint32_t loop_count = 0;
  // static int64_t last_time = esp_timer_get_time();
  // static int64_t max_loop_time = 0;
  // static int64_t total_loop_time = 0;

  while (1) {
    vTaskDelayUntil(&last_wake, loop_period);
    last_wake = xTaskGetTickCount();
    bool res = true;

    if (app_context_i2c_mux_select_channel(TCA9548A_CHANNEL_1,
                                           pdMS_TO_TICKS(0)) == ESP_OK) {
      if (imu.readSensor() == ESP_OK) {
        // Thread-safe update of shared IMU data
        if (xSemaphoreTake(ctx->state_lock, pdMS_TO_TICKS(1)) == pdTRUE) {
          ctx->imu_angles[0] = imu.getAngleX();    // Roll
          ctx->imu_angles[1] = imu.getAngleY();    // Pitch
          ctx->imu_angles[2] = imu.getAngleZ();    // Yaw
          ctx->imu_rates[0] = imu.getGyroX_rads(); // Angular rate X
          ctx->imu_rates[1] = imu.getGyroY_rads(); // Angular rate Y
          ctx->imu_rates[2] = imu.getGyroZ_rads(); // Angular rate Z
          xSemaphoreGive(ctx->state_lock);
        }
      } else {
        ESP_LOGW(TAG, "IMU read failed");
      }

      motorLeft.loopFOC();
      // motorLeft.move(1);
      // Release I2C multiplexer immediately after sensor read
      app_context_i2c_mux_release();
    } else {
      res = false;
    }

    // FOC operations - use fast channel switching
    if (app_context_i2c_mux_select_channel(RIGHT_CHANNEL, pdMS_TO_TICKS(0)) ==
        ESP_OK) { // Non-blocking
      motorRight.loopFOC();
      // motorRight.move(1);
      app_context_i2c_mux_release();
    } else {
      res = false;
    }

    if (res) {
      caculate_pid(ctx);
    } else {
      ESP_LOGE(TAG, ".");
    }

    // Calculate loop timing and add delay to maintain target frequency
    // int64_t loop_end = esp_timer_get_time();
    // int64_t loop_duration = loop_end - loop_start;
    // total_loop_time += loop_duration;
    // if (loop_duration > max_loop_time)
    //   max_loop_time = loop_duration;

    // loop_count++;
    // if (loop_count >= 1000) { // Log every 1000 loops (~1 second)
    //   int64_t avg_time = total_loop_time / loop_count;
    //   ESP_LOGI(TAG, "Loop Stats: Avg=%lld us, Max=%lld us, Target=1000us",
    //            avg_time, max_loop_time);
    //   // Reset counters
    //   loop_count = 0;
    //   max_loop_time = 0;
    //   total_loop_time = 0;
    // }

    // 2. Process incoming messages (non-blocking, every few cycles)
    static int msg_counter = 0;
    if (++msg_counter >= 5) { // Check messages every 10ms (5 * 2ms)
      msg_counter = 0;
    while (xQueueReceive(ctx->robot_queue, &msg, 0) == pdTRUE) {
        switch (msg.type) {
        case APP_MSG_COMMAND:
          ESP_LOGI(TAG, "Received command code %lu", (unsigned long)msg.code);
          // Handle PID parameter updates
          if (msg.code == COMMAND_UPDATE_PID1 ||
              msg.code == COMMAND_UPDATE_PID2 ||
              msg.code == COMMAND_UPDATE_PID3 ||
              msg.code == COMMAND_UPDATE_PID4 ) {
            update_pid_parameters((app_command_type_t)msg.code, msg.fargs);
          } else {
            // Handle other movement commands
            switch (msg.code) {
            case COMMAND_FORWARD: // set speed to max_velocity/2 for 1 second
              ESP_LOGI(TAG, "Moving forward");
              target_move_left = target_left - 3.14;
              target_move_right = target_right + 3.14;
              break;
            case COMMAND_BACKWARD: // set speed to -max_velocity/2 for 1 second
              ESP_LOGI(TAG, "Moving backward");
              target_move_left = target_left + 3.14;
              target_move_right = target_right - 3.14;
              break;
            case COMMAND_LEFT: 
              ESP_LOGI(TAG, "Moving left");
              target_move_left = target_left +  WHEEL_DISTANCE_M / WHEEL_RADIUS_M / 2 * 3.14;
              target_move_right = target_right +  WHEEL_DISTANCE_M / WHEEL_RADIUS_M / 2 * 3.14;
              break;
            case COMMAND_RIGHT:
              ESP_LOGI(TAG, "Moving right");
              target_move_left = target_left -  WHEEL_DISTANCE_M / WHEEL_RADIUS_M / 2 * 3.14;
              target_move_right = target_right -  WHEEL_DISTANCE_M / WHEEL_RADIUS_M / 2 * 3.14;
              break;
            case COMMAND_AROUND:
              ESP_LOGI(TAG, "Moving right");
              target_move_left = target_left -  WHEEL_DISTANCE_M / WHEEL_RADIUS_M * 2 * 3.14;
              target_move_right = target_right -  WHEEL_DISTANCE_M / WHEEL_RADIUS_M * 2 * 3.14;
              break;
            case COMMAND_ROBOT_DANCE:
              robot_dance_begin(ctx);
              break;
            case COMMAND_ROBOT_START:
              robot_set_running(true, ctx);
              break;
            case COMMAND_ROBOT_STOP:
              robot_set_running(false, ctx);
              break;
            case COMMAND_SET_VELOCITY: // from -1.0 to 1.0, scale to max_velocity, map to speed
              if (!isnan(msg.fargs[0])) {
                commanded_velocity = msg.fargs[0] * MAX_VELOCITY;
              }
              break;
            case COMMAND_SET_YAW_SPEED: // from -1.0 to 1.0, scale to MAX_VELOCITY, map to speed
              if (!isnan(msg.fargs[0])) {
                commanded_yaw_rate = msg.fargs[0] * MAX_VELOCITY;
              }
              break;
            default:
              ESP_LOGW(TAG, "Unknown command code: %lu",
                       (unsigned long)msg.code);
              break;
            }
          }
          break;
        case APP_MSG_SERVO_SET:
          // Adjust control parameters interacting with servo
          break;
        default:
          break;
        }
      }
    }

    robot_dance_step(ctx);

    // // 3. Publish state periodically (every 100ms)
    // static int pub_counter = 0;
    // if (++pub_counter >= 50) { // 50 * 2ms = 100ms
    //   pub_counter = 0;
    //   app_message_t pub = {};
    //   pub.type = APP_MSG_ROBOT_STATE;
    //   // Copy current angles to message for other tasks
    //   pub.fargs[0] = ctx->imu_angles[0]; // Roll
    //   pub.fargs[1] = ctx->imu_angles[1]; // Pitch
    //   pub.fargs[2] = ctx->imu_angles[2]; // Yaw
    //   app_context_post(&pub, 0);
    // }
  }
}

void robot_task_start(app_context_t *ctx) {
  if (!robot_task_handle) {
    // High priority task for real-time control, pinned to core 1
    xTaskCreatePinnedToCore(robot_task, "robot_task", 4096, ctx, 10,
                            &robot_task_handle, 1);
    ESP_LOGI(TAG, "Robot task started on core 1");
  }

  if (!boot_button_task_handle) {
    // Lower priority task for button monitoring, pinned to core 0
    xTaskCreatePinnedToCore(boot_button_task, "boot_button_task", 4096, ctx, 5,
                            &boot_button_task_handle, 0);
    ESP_LOGI(TAG, "Boot button task started on core 0");
  }
}

void robot_task_stop(void) {
  if (robot_task_handle) {
    vTaskDelete(robot_task_handle);
    robot_task_handle = nullptr;
  }

  if (boot_button_task_handle) {
    vTaskDelete(boot_button_task_handle);
    boot_button_task_handle = nullptr;
  }

  // Reset robot state
  robot_running = false;
}
