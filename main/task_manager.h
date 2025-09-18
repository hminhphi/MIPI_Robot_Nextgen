#pragma once
#include "app_context.h"
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

typedef void (*task_event_callback_t)(uint32_t event_id, void *param);

void task_manager_init(app_context_t *ctx);
void task_manager_register_callback(task_event_callback_t cb);
void task_manager_start_tasks(app_context_t *ctx);
void task_manager_stop_tasks(void);
