#include "robot_task.h"
#include "Sensor.h"
#include "app_config.h"
#include "app_context.h"
#include "cas5600.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_simplefoc.h"
#include "freertos/portmacro.h"
#include "freertos/projdefs.h"
#include "mpu9250.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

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

#define OFF_SET 11

PIDController pid_stab_L{DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, 100000,
                         100}; // High ramp = no rate limiting
PIDController pid_stab_R{DEFAULT_KP, DEFAULT_KI, DEFAULT_KD, 100000, 100};
PIDController pid_pos{DEFAULT_KP2, DEFAULT_KI2, DEFAULT_KD2, 10000,
                      30}; // Lower ramp for smoother velocity changes
PIDController pid_dir{DEFAULT_KP3, DEFAULT_KI3, DEFAULT_KD3, 1000,
                      1}; // Even lower ramp for direction control

// Optional filters (tune time constants as needed)
LowPassFilter lpf_error_pos{0.1f}; // Filter for position error used by pid_pos
LowPassFilter lpf_error_dir{
    0.05f}; // Filter for direction error used by pid_dir

static float target_left = 0;
static float target_right = 0;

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
      vTaskDelay(pdMS_TO_TICKS(2000)); // Wait 2 seconds before calibration

      if (imu.calibrateAccelGyro() == ESP_OK) {
        ESP_LOGI(TAG, "Accel/Gyro calibration completed");
      } else {
        ESP_LOGW(TAG, "Accel/Gyro calibration failed");
      }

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
    if (channel == 0) {
      motor.initFOC(2.3056, Direction::CCW);
    } else if (channel == 1) {
      motor.initFOC(1.8377, Direction::CW);
    }
    // motor.initFOC();

    // Log FOC initialization details
    // ESP_LOGI(TAG, "Sensor zero offset is: %.4f", motor.zero_electric_angle);
    // ESP_LOGI(TAG, "Sensor natural direction is: %s",
    //          (motor.sensor_direction == Direction::CW) ? "Direction::CW" :
    //          "Direction::CCW");

    ESP_LOGI(TAG, "%s sensor and motor initialized on channel %d", name,
             channel);
    app_context_i2c_mux_release();
    return ESP_OK;
  }
  return ESP_FAIL;
}

static void caculate_pid(app_context_t *ctx) {
  if (!robot_running) {
    return; // Don't run PID calculations when robot is stopped
  }

  float error_balance = 0;
  if (xSemaphoreTake(ctx->state_lock, pdMS_TO_TICKS(1)) == pdTRUE) {
    error_balance = ctx->imu_angles[1] - OFFSET_ANGLE;
    xSemaphoreGive(ctx->state_lock);
  }

  float error_pos_left = as5600_left.getAngle() - target_left;
  float error_pos_right = -(as5600_right.getAngle() - target_right);
  float error_pos = lpf_error_pos((error_pos_left + error_pos_right) / 2);
  float output_pos = pid_pos(error_pos);

  float error_dir = lpf_error_dir(error_pos_left - error_pos_right);
  float output_dir = pid_dir(error_dir);

  float error_left = -error_balance + output_pos;
  float error_right = -error_balance + output_pos;

  float output_l = pid_stab_L(error_left) - output_dir;
  float output_r = pid_stab_R(error_right) + output_dir;

  // ESP_LOGI(TAG, "error_pos_left: %.4f, error_pos_right: %.4f, output_l: %.4f, output_r: %.4f", error_pos_left, error_pos_right, output_l, output_r);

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
      // Toggle robot running state
      robot_running = !robot_running;

      if (robot_running) {
        // When starting, set targets to current angles
        target_left = as5600_left.getAngle();
        target_right = as5600_right.getAngle();
        ESP_LOGI(TAG, "Robot started - target_left: %.4f, target_right: %.4f", target_left, target_right);
      } else {
        ESP_LOGI(TAG, "Robot stopped");
        // Stop motors when robot is stopped
        motorLeft.move(0);
        motorRight.move(0);
      }

      // Debounce delay
      vTaskDelay(pdMS_TO_TICKS(200));
    }

    last_button_state = current_button_state;
    vTaskDelay(pdMS_TO_TICKS(50)); // Check button every 50ms
  }
}

static void robot_task(void *param) {
  app_context_t *ctx = (app_context_t *)param;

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

  msg = {.type = APP_MSG_DISPLAY_UPDATE, .code = DISPLAY_STATE_READY};
  xQueueSend(ctx->display_queue, &msg, 0);

  xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_ROBOT_READY);

  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t loop_period = pdMS_TO_TICKS(1);

  while (1) {
    vTaskDelayUntil(&last_wake, loop_period);

    if (app_context_i2c_mux_select_channel(TCA9548A_CHANNEL_1,
                                           pdMS_TO_TICKS(1)) == ESP_OK) {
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

      // Release I2C multiplexer immediately after sensor read
      app_context_i2c_mux_release();
    }

    if (app_context_i2c_mux_select_channel(RIGHT_CHANNEL, pdMS_TO_TICKS(1)) ==
        ESP_OK) {
      motorRight.loopFOC();
      app_context_i2c_mux_release();
    }

    if (app_context_i2c_mux_select_channel(LEFT_CHANNEL, pdMS_TO_TICKS(1)) ==
        ESP_OK) {
      motorLeft.loopFOC();
      app_context_i2c_mux_release();
    }

    caculate_pid(ctx);
    // // 2. Process incoming messages (non-blocking, every few cycles)
    // static int msg_counter = 0;
    // if (++msg_counter >= 5) { // Check messages every 10ms (5 * 2ms)
    //   msg_counter = 0;
    //   while (xQueueReceive(ctx->command_queue, &msg, 0) == pdTRUE) {
    //     switch (msg.type) {
    //     case APP_MSG_COMMAND:
    //       ESP_LOGI(TAG, "Received command code %lu", (unsigned long)msg.code);
    //       // Interpret command codes for movement, jump, rotate
    //       break;
    //     case APP_MSG_SERVO_SET:
    //       // Adjust control parameters interacting with servo
    //       break;
    //     default:
    //       break;
    //     }
    //   }
    // }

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
