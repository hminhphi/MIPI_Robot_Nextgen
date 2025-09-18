#pragma once
#include "app_context.h"

#ifdef __cplusplus
extern "C" {
#endif

void monitor_task_start(app_context_t *ctx);
void monitor_task_stop(void);

#ifdef __cplusplus
}
#endif
