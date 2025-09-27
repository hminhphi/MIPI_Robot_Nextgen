#include "esp_log.h"
#include "esp_check.h"
#include "driver/i2c.h"
#include "app_context.h"
#include "app_config.h"
#include "task_manager.h"

static const char *TAG = "Main";


void app_main(void) {
	ESP_LOGI(TAG, "System startup");
	if (app_context_init() != ESP_OK) {
		ESP_LOGE(TAG, "Context init failed");
		return;
	}
	app_context_t *ctx = app_context_get();
	task_manager_init(ctx);
	task_manager_start_tasks(ctx);
	xEventGroupSetBits(ctx->event_group, APP_EVENT_BIT_SYSTEM_READY);
}
