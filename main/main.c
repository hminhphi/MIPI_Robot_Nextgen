#include "esp_log.h"
#include "esp_check.h"
#include "driver/i2c.h"
#include "app_context.h"
#include "task_manager.h"
#include "i2c_bus.h"
#include "tca9548a.h"

static const char *TAG = "Main";

static esp_err_t init_i2c(app_context_t *ctx) {
	i2c_config_t conf = (i2c_config_t){
		.mode = I2C_MODE_MASTER,
		.sda_io_num = 8, // TODO: adjust pins
		.scl_io_num = 9,
		.sda_pullup_en = GPIO_PULLUP_ENABLE,
		.scl_pullup_en = GPIO_PULLUP_ENABLE,
		.master.clk_speed = 400000,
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

void app_main(void) {
	ESP_LOGI(TAG, "System startup");
	if (app_context_init() != ESP_OK) {
		ESP_LOGE(TAG, "Context init failed");
		return;
	}
	app_context_t *ctx = app_context_get();
	if (init_i2c(ctx) != ESP_OK) {
		ESP_LOGE(TAG, "I2C init failed");
	}
	task_manager_init(ctx);
	task_manager_start_tasks(ctx);
	xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_SYSTEM_READY);
}
