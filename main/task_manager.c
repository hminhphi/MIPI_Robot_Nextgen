#include "task_manager.h"
#include "app_config.h"
#include "robot_task/robot_task.h"
#include "servo_task/servo_task.h"
#include "led_task/led_task.h"
#include "display/display_task.h"
#include "monitor/monitor_task.h"
#include "command/commander_task.h"
#include "voice/voice_command_task.h"
#include "esp_log.h"
#include "tca9548a.h"
#include <string.h>

#define MAX_CALLBACKS 8
static task_event_callback_t callbacks[MAX_CALLBACKS];
static int callback_count = 0;

static const char *TAG = "TaskManager";

static esp_err_t init_i2c(app_context_t *ctx) {
	i2c_config_t conf = (i2c_config_t){
		.mode = I2C_MODE_MASTER,
		.sda_io_num = I2C_MASTER_SDA_IO,
		.scl_io_num = I2C_MASTER_SCL_IO,
		.sda_pullup_en = GPIO_PULLUP_ENABLE,
		.scl_pullup_en = GPIO_PULLUP_ENABLE,
		.master.clk_speed = I2C_MASTER_FREQ_HZ,
		.clk_flags = 0
	};
	ctx->i2c_bus = i2c_bus_create(I2C_NUM_0, &conf);
	if (!ctx->i2c_bus) {
		ESP_LOGE(TAG, "i2c_bus_create failed");
		return ESP_FAIL;
	}
	ctx->i2c_mux = tca9548_init(ctx->i2c_bus, TCA9548A_DEFAULT_ADDR);
	if (!ctx->i2c_mux) ESP_LOGW(TAG, "I2C mux init failed (optional)");
	return ESP_OK;
}

void task_manager_init(app_context_t *ctx) {
    if (init_i2c(ctx) != ESP_OK) {
      ESP_LOGE(TAG, "I2C init failed");
    }

    callback_count = 0;
}

void task_manager_register_callback(task_event_callback_t cb) {
    if (callback_count < MAX_CALLBACKS) {
        callbacks[callback_count++] = cb;
    }
}

void task_manager_notify_event(uint32_t event_id, void *param) {
    for (int i = 0; i < callback_count; ++i) {
        if (callbacks[i]) callbacks[i](event_id, param);
    }
}

void task_manager_start_tasks(app_context_t *ctx) {
    // Start display task first to ensure it initializes before robot task
    display_task_start(ctx);
    
    // Start other tasks
    servo_task_start(ctx);
    led_task_start(ctx);
    monitor_task_start(ctx);
    commander_task_start(ctx);
    voice_command_task_start(ctx);
    
    // Start robot task last so it can wait for display to be ready
    robot_task_start(ctx);
}

void task_manager_stop_tasks(void) {
    // Stop robot task first (reverse order of start)
    robot_task_stop();
    
    // Stop other tasks
    voice_command_task_stop();
    commander_task_stop();
    monitor_task_stop();
    led_task_stop();
    servo_task_stop();
    
    // Stop display task last
    display_task_stop();
}
