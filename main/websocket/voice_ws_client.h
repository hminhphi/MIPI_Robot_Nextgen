#pragma once

#include "app_context.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t voice_ws_client_init(app_context_t *ctx);
esp_err_t voice_ws_client_request_start(float confidence, int command_id);
void voice_ws_client_request_stop(voice_event_code_t reason);

#ifdef __cplusplus
}
#endif
