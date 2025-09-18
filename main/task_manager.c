#include "task_manager.h"
#include "robot_task/robot_task.h"
#include "servo_task/servo_task.h"
#include "led_task/led_task.h"
#include "display/display_task.h"
#include "monitor/monitor_task.h"
#include "command/commander_task.h"
#include "voice/voice_command_task.h"
#include <string.h>

#define MAX_CALLBACKS 8
static task_event_callback_t callbacks[MAX_CALLBACKS];
static int callback_count = 0;

void task_manager_init(app_context_t *ctx) {
    // ... khởi tạo các task nếu cần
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
    robot_task_start(ctx);
    servo_task_start(ctx);
    led_task_start(ctx);
    display_task_start(ctx);
    monitor_task_start(ctx);
    commander_task_start(ctx);
    voice_command_task_start(ctx);
}

void task_manager_stop_tasks(void) {
    robot_task_stop();
    servo_task_stop();
    led_task_stop();
    display_task_stop();
    monitor_task_stop();
    commander_task_stop();
    voice_command_task_stop();
}
