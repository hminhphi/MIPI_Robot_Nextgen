#include "robot_task.h"
#include "BLDCMotor.h"
#include "app_context.h"
#include "cas5600.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_simplefoc.h"
#include "mpu9250.h"

static const char *TAG = "RobotTask";
static TaskHandle_t robot_task_handle = nullptr;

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
      ctx->robot_state = ROBOT_STATE_STANDBY;
      xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_IMU_READY);
    } else {
      ESP_LOGE(TAG, "IMU init failed");
      ctx->robot_state = ROBOT_STATE_ERROR;
      return ESP_FAIL;
    }

    // Release the I2C multiplexer after initialization/calibration
    app_context_i2c_mux_release();
    return ESP_OK;
  } else {
    ESP_LOGE(TAG, "Failed to acquire I2C multiplexer for IMU initialization");
    ctx->robot_state = ROBOT_STATE_ERROR;
    return ESP_FAIL;
  }
}

static esp_err_t init_foc(int channel, CAS5600 &sensor, BLDCMotor &motor,
                          BLDCDriver3PWM &driver, const char *name) {
  if (app_context_i2c_mux_select_channel(channel,
                                         pdMS_TO_TICKS(5000)) == ESP_OK) {
    ESP_LOGI(TAG, "Initializing %s on channel %d", name, channel);
    sensor.init();
    motor.linkSensor(&sensor);
    driver.voltage_power_supply = 12;
    driver.init();
    motor.linkDriver(&driver);
    motor.controller = MotionControlType::torque;
    motor.voltage_limit = 16; // Reduced from 12V to prevent MCPWM errors
    motor.init();
    motor.initFOC();

    ESP_LOGI(TAG, "%s sensor and motor initialized on channel %d", name,
             channel);
    app_context_i2c_mux_release();
    return ESP_OK;
  }
  return ESP_FAIL;
}

static void robot_task(void *param) {
  app_context_t *ctx = (app_context_t *)param;

  // Wait for display to be ready before starting IMU initialization
  ESP_LOGI(TAG, "Waiting for display initialization to complete...");
  EventBits_t bits =
      xEventGroupWaitBits(ctx->event_group, APP_EVENT_BIT_DISPLAY_READY,
                          pdFALSE, // Don't clear the bit
                          pdFALSE, // Wait for any bit (only one bit specified)
                          pdMS_TO_TICKS(10000) // 10 second timeout
      );

  if (!(bits & APP_EVENT_BIT_DISPLAY_READY)) {
    ESP_LOGW(
        TAG,
        "Display not ready within timeout, proceeding with IMU init anyway");
  } else {
    ESP_LOGI(TAG, "Display ready, starting IMU initialization");
  }

  // Initialize MPU9250 with coordinated I2C multiplexer access
  MPU9250 imu(ctx->i2c_bus);
  bool imu_initialized = init_imu(imu, ctx) == ESP_OK;

  as5600_left.setBus(ctx->i2c_bus);
  as5600_right.setBus(ctx->i2c_bus);

  ctx->robot_state = ROBOT_STATE_INIT;

  ESP_LOGI(TAG, "Init BLDC Motor");


  if (init_foc(RIGHT_CHANNEL, as5600_right, motorRight,
                             driverRight, "AS5600 right") != ESP_OK) {
    ctx->robot_state = ROBOT_STATE_ERROR;
    ESP_LOGE(TAG, "Failed to initialize right motor");
    vTaskDelete(NULL);
    return;
  }

  // Initialize left motor and sensor pair
  if (init_foc(LEFT_CHANNEL, as5600_left, motorLeft, driverLeft,
                             "AS5600 left") != ESP_OK) {
    ctx->robot_state = ROBOT_STATE_ERROR;
    ESP_LOGE(TAG, "Failed to initialize left motor");
    vTaskDelete(NULL);
    return;
  }
  ESP_LOGI(TAG, "BLDC motors initialized successfully");
  xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_BLDC_READY);
  ctx->robot_state = ROBOT_STATE_READY;

  app_message_t msg;
  TickType_t last_wake = xTaskGetTickCount();
  // Note: ESP32 default tick rate is 100Hz (10ms), so minimum delay is 1 tick =
  // 10ms For higher frequencies, need to increase CONFIG_FREERTOS_HZ in
  // menuconfig
  const TickType_t loop_period =
      pdMS_TO_TICKS(2); // 500Hz loop (0.002s) - minimum viable on ESP32
  xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_ROBOT_READY);
  while (1) {
    // High frequency control loop timing
    vTaskDelayUntil(&last_wake, loop_period);

    // 1. Read IMU at high frequency (only if initialized)
    if (imu_initialized) {
      // Try to acquire I2C multiplexer with short timeout for real-time control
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

          // TODO: compute balancing control, call SimpleFOC run functions
          // Balance control logic would go here
        } else {
          ESP_LOGW(TAG, "IMU read failed");
        }

        // Release I2C multiplexer immediately after sensor read
        app_context_i2c_mux_release();
      }
    }

    // 2. Process incoming messages (non-blocking, every few cycles)
    static int msg_counter = 0;
    if (++msg_counter >= 5) { // Check messages every 10ms (5 * 2ms)
      msg_counter = 0;
      while (xQueueReceive(ctx->command_queue, &msg, 0) == pdTRUE) {
        switch (msg.type) {
        case APP_MSG_COMMAND:
          ESP_LOGI(TAG, "Received command code %lu", (unsigned long)msg.code);
          // Interpret command codes for movement, jump, rotate
          break;
        case APP_MSG_SERVO_SET:
          // Adjust control parameters interacting with servo
          break;
        default:
          break;
        }
      }
    }

    // 3. Publish state periodically (every 100ms)
    static int pub_counter = 0;
    if (++pub_counter >= 50) { // 50 * 2ms = 100ms
      pub_counter = 0;
      app_message_t pub = {};
      pub.type = APP_MSG_ROBOT_STATE;
      pub.code = ctx->robot_state;
      // Copy current angles to message for other tasks
      pub.fargs[0] = ctx->imu_angles[0]; // Roll
      pub.fargs[1] = ctx->imu_angles[1]; // Pitch
      pub.fargs[2] = ctx->imu_angles[2]; // Yaw
      app_context_post(&pub, 0);
    }
  }
}

void robot_task_start(app_context_t *ctx) {
  if (!robot_task_handle) {
    // High priority task for real-time control, pinned to core 1
    xTaskCreatePinnedToCore(robot_task, "robot_task", 4096, ctx, 10,
                            &robot_task_handle, 1);
    ESP_LOGI(TAG, "Robot task started on core 1");
  }
}

void robot_task_stop(void) {
  if (robot_task_handle) {
    vTaskDelete(robot_task_handle);
    robot_task_handle = nullptr;
  }
}
