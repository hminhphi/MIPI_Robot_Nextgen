#pragma once
#include "app_context.h"
#include <freertos/ringbuf.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Starts the wake-word + multinet pipeline.
 */
void voice_command_task_start(app_context_t *ctx);

/**
 * @brief Stops the voice pipeline and releases resources.
 */
void voice_command_task_stop(void);

/**
 * @brief Enable/disable raw audio streaming taps in addition to the local multinet flow.
 */
esp_err_t voice_command_stream_enable(bool enable);

/**
 * @brief Return whether streaming capture is currently active.
 */
bool voice_command_stream_is_active(void);

/**
 * @brief Provides access to the ring-buffer that carries PCM frames toward the LLM client.
 */
RingbufHandle_t voice_command_stream_buffer_handle(void);

/**
 * @brief Number of bytes per PCM frame pushed into the stream buffer.
 */
size_t voice_command_stream_frame_bytes(void);

#ifdef __cplusplus
}
#endif