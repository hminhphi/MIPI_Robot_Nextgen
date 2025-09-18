#pragma once
#include "app_context.h"

#ifdef __cplusplus
extern "C" {
#endif

void servo_task_start(app_context_t *ctx);
void servo_task_stop(void);

#ifdef __cplusplus
}
#endif
