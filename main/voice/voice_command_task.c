#include "app_context.h"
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
#include <math.h>
// #include "model_path.h"
// #include "speech_commands_action.h"
// #include <cstdlib>

static const char *TAG = "Voice";
static TaskHandle_t voice_task_handle = NULL;

int wakeup_flag = 0;
static esp_afe_sr_iface_t *afe_handle = NULL;
static volatile int task_flag = 0;
srmodel_list_t *models = NULL;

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
    break;
  case VOICE_COMMAND_STAND:
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SET_SERVO;
    msg.fargs[2] = 80;
    break;
  case VOICE_COMMAND_SIT:
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SET_SERVO;
    msg.fargs[2] = 10;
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
            xQueueSend(ctx->robot_queue, &msg, 0);
            break;
          case COMMAND_SET_SERVO:
          case COMMAND_SET_SERVO_PID:
          case COMMAND_SERVO_BALANCE_X_ENABLE:
          case COMMAND_SERVO_BALANCE_X_DISABLE:
            xQueueSend(ctx->servo_queue, &msg, 0);
            break;
          default:
            break;
          }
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
  models = esp_srmodel_init("model");
  ESP_ERROR_CHECK(esp_board_init(16000, 2, 16));

  afe_config_t *afe_config = afe_config_init(esp_get_input_format(), models,
                                             AFE_TYPE_SR, AFE_MODE_LOW_COST);
  afe_handle = esp_afe_handle_from_config(afe_config);
  esp_afe_sr_data_t *afe_data = afe_handle->create_from_config(afe_config);
  afe_config_free(afe_config);
  voice_task_args_t *args = malloc(sizeof(voice_task_args_t));
  args->ctx = ctx;
  args->afe_data = afe_data;
  task_flag = 1;
  xTaskCreatePinnedToCore(&detect_Task, "detect", 8 * 1024, (void *)args, 5,
                          NULL, 1);
  xTaskCreatePinnedToCore(&feed_Task, "feed", 8 * 1024, (void *)afe_data, 5,
                          NULL, 0);
}

void voice_command_task_stop(void) {
  if (voice_task_handle) {
    vTaskDelete(voice_task_handle);
    voice_task_handle = NULL;
  }
}
