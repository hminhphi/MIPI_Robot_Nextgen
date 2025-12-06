// Core voice pipeline built around ESP-ADF AFE, wake-word and multinet.
#include "voice_command_task.h"
#include "app_context.h"
#include "websocket/voice_ws_client.h"
#include "esp_log.h"

#include "esp_afe_config.h"
#include "esp_afe_sr_iface.h"
#include "esp_afe_sr_models.h"
#include "esp_board_init.h"
#include "esp_mn_iface.h"
#include "esp_mn_models.h"
#include "esp_process_sdkconfig.h"
#include "esp_wn_iface.h"
#include "esp_wn_models.h"
#include "esp_timer.h"
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/ringbuf.h>
#include <freertos/task.h>
#include <math.h>
#include <stdbool.h>
#include <string.h>
// #include "model_path.h"
// #include "speech_commands_action.h"
// #include <cstdlib>

static const char *TAG = "Voice";

static TaskHandle_t s_feed_task = NULL;
static TaskHandle_t s_detect_task = NULL;

static volatile int wakeup_flag = 0;
static esp_afe_sr_iface_t *afe_handle = NULL;
static esp_afe_sr_data_t *s_afe_data = NULL;
static volatile int task_flag = 0;
static srmodel_list_t *models = NULL;
static app_context_t *s_voice_ctx = NULL;

static RingbufHandle_t s_stream_rb = NULL;
static size_t s_stream_frame_bytes = 0;
static volatile bool s_stream_enabled = false;
static volatile bool s_stream_active = false;
static portMUX_TYPE s_stream_lock = portMUX_INITIALIZER_UNLOCKED;

static bool s_llm_session_active = false;
static int64_t s_llm_session_deadline_us = 0;

#define VOICE_STREAM_RINGBUF_BYTES (32 * 1024)
#define VOICE_LOCAL_CONFIDENCE_THRESHOLD 0.60f
#define VOICE_LLM_SESSION_TIMEOUT_MS 8000

static bool voice_is_local_command(int command_id) {
  switch (command_id) {
  case VOICE_COMMAND_GO_AHEAD:
  case VOICE_COMMAND_GO_BACKWARD:
  case VOICE_COMMAND_TURN_LEFT:
  case VOICE_COMMAND_TURN_RIGHT:
  case VOICE_COMMAND_TURN_AROUND:
  case VOICE_COMMAND_DANCE:
  case VOICE_COMMAND_STAND:
  case VOICE_COMMAND_SIT:
    return true;
  default:
    return false;
  }
}

static void voice_post_event(app_context_t *ctx, voice_event_code_t code,
                             float detail, uint32_t extra) {
  if (!ctx || !ctx->monitor_queue) {
    return;
  }
  app_message_t evt = {.type = APP_MSG_VOICE_EVENT,
                       .code = code,
                       .fargs = {detail, NAN, NAN, NAN},
                       .uargs = {extra, 0},
                       .ptr = NULL};
  xQueueSend(ctx->monitor_queue, &evt, 0);
}

static bool voice_should_route_to_llm(const esp_mn_results_t *result) {
  if (!result || result->num == 0) {
    return false;
  }
  const int command_id = result->command_id[0];
  if (!voice_is_local_command(command_id)) {
    return true;
  }
  if (result->prob[0] < VOICE_LOCAL_CONFIDENCE_THRESHOLD) {
    return true;
  }
  return false;
}

static void voice_llm_session_start(app_context_t *ctx,
                                    esp_afe_sr_data_t *afe_data,
                                    const esp_mn_results_t *result) {
  if (s_llm_session_active) {
    return;
  }
  ESP_LOGI(TAG, "Starting LLM session (prob=%.2f)",
           result ? result->prob[0] : 0.0f);
  voice_command_stream_enable(true);
  s_llm_session_active = true;
  s_llm_session_deadline_us =
      esp_timer_get_time() + (int64_t)VOICE_LLM_SESSION_TIMEOUT_MS * 1000;
  wakeup_flag = 0;
  if (afe_handle && afe_data) {
    afe_handle->disable_wakenet(afe_data);
  }
  voice_ws_client_request_start(result ? result->prob[0] : 0.0f,
                                result ? result->command_id[0] : -1);
  voice_post_event(ctx, VOICE_EVENT_LLM_START,
                   result ? result->prob[0] : 0.0f,
                   result ? result->command_id[0] : 0);
}

static void voice_llm_session_stop(app_context_t *ctx,
                                   esp_afe_sr_data_t *afe_data,
                                   voice_event_code_t reason) {
  if (!s_llm_session_active) {
    return;
  }
  ESP_LOGI(TAG, "Stopping LLM session (%d)", reason);
  voice_command_stream_enable(false);
  s_llm_session_active = false;
  s_llm_session_deadline_us = 0;
  if (afe_handle && afe_data) {
    afe_handle->enable_wakenet(afe_data);
  }
  wakeup_flag = 0;
  voice_ws_client_request_stop(reason);
  voice_post_event(ctx, reason, 0.0f, 0);
}

static void voice_llm_session_guard(app_context_t *ctx,
                                    esp_afe_sr_data_t *afe_data) {
  if (!s_llm_session_active) {
    return;
  }
  if (s_llm_session_deadline_us == 0) {
    return;
  }
  if (esp_timer_get_time() > s_llm_session_deadline_us) {
    voice_llm_session_stop(ctx, afe_data, VOICE_EVENT_LLM_TIMEOUT);
  }
}

static void voice_stream_drain(void) {
  if (!s_stream_rb) {
    return;
  }
  size_t item_size = 0;
  void *item = NULL;
  do {
    item = xRingbufferReceiveUpTo(s_stream_rb, &item_size, 0,
                                  s_stream_frame_bytes);
    if (item) {
      vRingbufferReturnItem(s_stream_rb, item);
    }
  } while (item);
}

typedef struct {
  app_context_t *ctx;
  esp_afe_sr_data_t *afe_data;
} voice_task_args_t;

app_message_t command_action(int voice_command_id) {
  app_message_t msg = {.fargs = {NAN, NAN, NAN, NAN}};

  switch (voice_command_id) {
  case VOICE_COMMAND_GO_AHEAD:
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_FORWARD;
    break;
  case VOICE_COMMAND_GO_BACKWARD:
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_BACKWARD;
    break;
  case VOICE_COMMAND_TURN_LEFT:
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_LEFT;
    break;
  case VOICE_COMMAND_TURN_RIGHT:
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_RIGHT;
    break;
  case VOICE_COMMAND_TURN_AROUND:
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_AROUND;
    break;
  case VOICE_COMMAND_DANCE:
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SERVO_DANCE;
    break;
  case VOICE_COMMAND_STAND:
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SET_SERVO;
    msg.fargs[2] = 80;
    break;
  case VOICE_COMMAND_SIT:
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SET_SERVO;
    msg.fargs[2] = 20;
    break;
  default:
    break;
  }
  return msg;
}

void feed_Task(void *arg) {
  esp_afe_sr_data_t *afe_data = arg;
  int audio_chunksize = afe_handle->get_feed_chunksize(afe_data);
  int nch = afe_handle->get_channel_num(afe_data);
  int feed_channel = esp_get_feed_channel();
  assert(nch <= feed_channel);
  int16_t *i2s_buff = malloc(audio_chunksize * sizeof(int16_t) * feed_channel);
  assert(i2s_buff);

  while (task_flag) {
    esp_get_feed_data(false, i2s_buff,
                      audio_chunksize * sizeof(int16_t) * feed_channel);

    afe_handle->feed(afe_data, i2s_buff);
  }
  if (i2s_buff) {
    free(i2s_buff);
    i2s_buff = NULL;
  }
  vTaskDelete(NULL);
}

void detect_Task(void *arg) {
  voice_task_args_t *args = (voice_task_args_t *)arg;
  app_context_t *ctx = args->ctx;
  esp_afe_sr_data_t *afe_data = args->afe_data;
  int afe_chunksize = afe_handle->get_fetch_chunksize(afe_data);
  s_stream_frame_bytes = afe_chunksize * sizeof(int16_t);
  char *mn_name = esp_srmodel_filter(models, ESP_MN_PREFIX, ESP_MN_ENGLISH);
  printf("multinet:%s\n", mn_name);
  esp_mn_iface_t *multinet = esp_mn_handle_from_name(mn_name);
  model_iface_data_t *model_data = multinet->create(mn_name, 6000);
  int mu_chunksize = multinet->get_samp_chunksize(model_data);
  esp_mn_commands_update_from_sdkconfig(
      multinet, model_data); // Add speech commands from sdkconfig
  assert(mu_chunksize == afe_chunksize);
  // print active speech commands
  multinet->print_active_speech_commands(model_data);

  printf("------------detect start------------\n");
  while (task_flag) {
    afe_fetch_result_t *res = afe_handle->fetch(afe_data);
    if (!res || res->ret_value == ESP_FAIL) {
      ESP_LOGE(TAG, "fetch error!\n");
      break;
    }

    if (res->wakeup_state == WAKENET_DETECTED) {
      printf("WAKEWORD DETECTED\n");
      multinet->clean(model_data);
      voice_post_event(ctx, VOICE_EVENT_WAKE, 0.0f, 0);
    }

    if (res->raw_data_channels == 1 && res->wakeup_state == WAKENET_DETECTED) {
      wakeup_flag = 1;
      multinet->clean(model_data);
      // Send DISPLAY_VOICE_LISTEN to display_queue
      app_message_t msg_listen = {.type = APP_MSG_DISPLAY_UPDATE,
                                  .code = DISPLAY_VOICE_LISTEN};
      xQueueSend(ctx->display_queue, &msg_listen, 0);
      // Also send to led_queue
      app_message_t led_msg_listen = {.type = APP_MSG_LED_SET,
                                      .code = DISPLAY_VOICE_LISTEN};
      xQueueSend(ctx->led_queue, &led_msg_listen, 0);
    } else if (res->wakeup_state == WAKENET_CHANNEL_VERIFIED) {
      wakeup_flag = 1;

      ESP_LOGI(TAG, "AFE_FETCH_CHANNEL_VERIFIED, channel index: %d\n",
               res->trigger_channel_id);
      // afe_handle->disable_wakenet(afe_data);
      // afe_handle->disable_aec(afe_data);
    }

    if (s_stream_enabled && s_stream_rb && res->data && s_stream_frame_bytes) {
      if (xRingbufferSend(s_stream_rb, res->data, s_stream_frame_bytes, 0) ==
          pdTRUE) {
        s_stream_active = true;
      } else {
        ESP_LOGW(TAG, "stream rb full, dropping frame");
      }
    }

    // if (s_llm_session_active) {
    //   voice_llm_session_guard(ctx, afe_data);
    //   if (s_llm_session_active) {
    //     continue;
    //   }
    // }

    if (wakeup_flag == 1) {
      esp_mn_state_t mn_state = multinet->detect(model_data, res->data);

      if (mn_state == ESP_MN_STATE_DETECTING) {
        continue;
      }

      if (mn_state == ESP_MN_STATE_DETECTED) {
        esp_mn_results_t *mn_result = multinet->get_results(model_data);

        for (int i = 0; i < mn_result->num; i++) {
          printf(
              "TOP %d, command_id: %d, phrase_id: %d, string: %s, prob: %f\n",
              i + 1, mn_result->command_id[i], mn_result->phrase_id[i],
              mn_result->string, mn_result->prob[i]);
        }
        // if (mn_result->num > 0 && voice_should_route_to_llm(mn_result)) {
        //   voice_llm_session_start(ctx, afe_data, mn_result);
        //   continue;
        // }

        if (mn_result->num > 0) {
          app_message_t msg = command_action(mn_result->command_id[0]);
          switch (msg.code) {
          case COMMAND_UPDATE_PID1:
          case COMMAND_UPDATE_PID2:
          case COMMAND_UPDATE_PID3:
          case COMMAND_LEFT:
          case COMMAND_RIGHT:
          case COMMAND_FORWARD:
          case COMMAND_BACKWARD:
          case COMMAND_AROUND:
            xQueueSend(ctx->robot_queue, &msg, 0);
            break;
          case COMMAND_SET_SERVO:
          case COMMAND_SET_SERVO_PID:
          case COMMAND_SERVO_BALANCE_X_ENABLE:
          case COMMAND_SERVO_BALANCE_X_DISABLE:
          case COMMAND_SERVO_DANCE:
            xQueueSend(ctx->servo_queue, &msg, 0);
            break;
          default:
            break;
          }
          voice_post_event(ctx, VOICE_EVENT_LOCAL_CMD, mn_result->prob[0],
                           mn_result->command_id[0]);
        }
        printf("-----------listening-----------\n");
      }

      if (mn_state == ESP_MN_STATE_TIMEOUT) {
        esp_mn_results_t *mn_result = multinet->get_results(model_data);
        printf("timeout, string:%s\n", mn_result->string);
        afe_handle->enable_wakenet(afe_data);
        wakeup_flag = 0;
        printf("\n-----------awaits to be waken up-----------\n");
        app_message_t msg_sleep = {.type = APP_MSG_DISPLAY_UPDATE,
                                   .code = DISPLAY_VOICE_SLEEP};
        xQueueSend(ctx->display_queue, &msg_sleep, 0);
        // Also send to led_queue
        app_message_t led_msg_sleep = {.type = APP_MSG_LED_SET,
                                       .code = DISPLAY_VOICE_SLEEP};
        xQueueSend(ctx->led_queue, &led_msg_sleep, 0);
        voice_post_event(ctx, VOICE_EVENT_SLEEP, 0.0f, 0);

        continue;
      }
    }
  }
  if (model_data) {
    multinet->destroy(model_data);
    model_data = NULL;
  }
  printf("detect exit\n");
  vTaskDelete(NULL);
}

void voice_command_task_start(app_context_t *ctx) {
  s_voice_ctx = ctx;
  models = esp_srmodel_init("model");
  ESP_ERROR_CHECK(esp_board_init(16000, 2, 16));

  afe_config_t *afe_config = afe_config_init(esp_get_input_format(), models,
                                             AFE_TYPE_SR, AFE_MODE_LOW_COST);
  afe_handle = esp_afe_handle_from_config(afe_config);
  esp_afe_sr_data_t *afe_data = afe_handle->create_from_config(afe_config);
  s_afe_data = afe_data;
  afe_config_free(afe_config);
  if (!s_stream_rb) {
    s_stream_rb = xRingbufferCreate(VOICE_STREAM_RINGBUF_BYTES,
                                    RINGBUF_TYPE_BYTEBUF);
    if (!s_stream_rb) {
      ESP_LOGE(TAG, "failed to allocate voice stream ringbuffer");
    }
  }

  voice_task_args_t *args = malloc(sizeof(voice_task_args_t));
  args->ctx = ctx;
  args->afe_data = afe_data;
  task_flag = 1;
  xTaskCreatePinnedToCore(&detect_Task, "detect", 8 * 1024, (void *)args, 5,
                          &s_detect_task, 1);
  xTaskCreatePinnedToCore(&feed_Task, "feed", 8 * 1024, (void *)afe_data, 5,
                          &s_feed_task, 0);
}

void voice_command_task_stop(void) {
  voice_llm_session_stop(s_voice_ctx, s_afe_data, VOICE_EVENT_LLM_STOP);
  task_flag = 0;
  s_stream_enabled = false;
  s_stream_active = false;
  if (s_feed_task) {
    vTaskDelete(s_feed_task);
    s_feed_task = NULL;
  }
  if (s_detect_task) {
    vTaskDelete(s_detect_task);
    s_detect_task = NULL;
  }
  if (afe_handle && s_afe_data) {
    afe_handle->destroy(s_afe_data);
    s_afe_data = NULL;
  }
  if (s_stream_rb) {
    vRingbufferDelete(s_stream_rb);
    s_stream_rb = NULL;
  }
  s_voice_ctx = NULL;
}

esp_err_t voice_command_stream_enable(bool enable) {
  portENTER_CRITICAL(&s_stream_lock);
  s_stream_enabled = enable;
  if (!enable && s_stream_rb) {
    voice_stream_drain();
  }
  if (!enable) {
    s_stream_active = false;
  }
  portEXIT_CRITICAL(&s_stream_lock);
  return ESP_OK;
}

bool voice_command_stream_is_active(void) { return s_stream_active; }

RingbufHandle_t voice_command_stream_buffer_handle(void) {
  return s_stream_rb;
}

size_t voice_command_stream_frame_bytes(void) { return s_stream_frame_bytes; }
