#pragma once
#include "app_context.h"
#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

void robot_task_start(app_context_t *ctx);
void robot_task_stop(void);

#ifdef __cplusplus
}
#endif
