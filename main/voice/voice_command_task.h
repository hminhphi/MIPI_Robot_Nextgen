#pragma once
#include "app_context.h"

#ifdef __cplusplus
extern "C" {
#endif

void voice_command_task_start(app_context_t *ctx);
void voice_command_task_stop(void);

#ifdef __cplusplus
}
#endif