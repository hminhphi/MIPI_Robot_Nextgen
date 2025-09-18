#include "robot_task.h"
#include "mpu9250.h"
#include "tca9548a.h"
#include "esp_log.h"
#include "simplefoc_driver_stub.h" // Placeholder header you will implement/integrate

static const char *TAG = "RobotTask";
static TaskHandle_t robot_task_handle = nullptr;

// Placeholder motor/FOC objects (to be replaced with actual SimpleFOC usage)
struct MotorFOCContext {
    // Add SimpleFOC motor, driver, sensor objects here
    int dummy;
};

[[maybe_unused]] static MotorFOCContext foc_ctx;

static void robot_task(void *param) {
    app_context_t *ctx = (app_context_t *)param;
    
    // Select I2C multiplexer channel 1 for MPU9250
    if (ctx->i2c_mux) {
        if (tca9548_select_channel(ctx->i2c_mux, TCA9548A_CHANNEL_1) != ESP_OK) {
            ESP_LOGE(TAG, "Failed to select I2C mux channel 1");
        }
    }
    
    // Initialize MPU9250
    MPU9250 imu(ctx->i2c_bus);
    if (imu.begin() != ESP_OK) {
        ESP_LOGE(TAG, "IMU init failed");
        ctx->robot_state = ROBOT_STATE_ERROR;
    } else {
        ESP_LOGI(TAG, "IMU initialized successfully");
        ctx->robot_state = ROBOT_STATE_STANDBY;
        xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_IMU_READY);
    }

    app_message_t msg;
    TickType_t last_wake = xTaskGetTickCount();
    // Note: ESP32 default tick rate is 100Hz (10ms), so minimum delay is 1 tick = 10ms
    // For higher frequencies, need to increase CONFIG_FREERTOS_HZ in menuconfig
    const TickType_t loop_period = pdMS_TO_TICKS(2); // 500Hz loop (0.002s) - minimum viable on ESP32

    while (1) {
        // High frequency control loop timing
        vTaskDelayUntil(&last_wake, loop_period);

        // 1. Read IMU at 1000Hz
        if (imu.readSensor() == ESP_OK) {
            // Thread-safe update of shared IMU data
            if (xSemaphoreTake(ctx->state_lock, pdMS_TO_TICKS(1)) == pdTRUE) {
                ctx->imu_angles[0] = imu.getAngleX(); // Roll
                ctx->imu_angles[1] = imu.getAngleY(); // Pitch  
                ctx->imu_angles[2] = imu.getAngleZ(); // Yaw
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
        xTaskCreatePinnedToCore(robot_task, "robot_task", 4096, ctx, 10, &robot_task_handle, 1);
        ESP_LOGI(TAG, "Robot task started on core 1");
    }
}

void robot_task_stop(void) {
    if (robot_task_handle) {
        vTaskDelete(robot_task_handle);
        robot_task_handle = nullptr;
    }
}
