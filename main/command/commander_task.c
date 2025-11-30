#include "app_context.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "Commander";
static TaskHandle_t commander_task_handle = NULL;

#define RX_BUF_SIZE 256

static void handle_line(const char *line, app_context_t *ctx) {
  if (!line || !*line)
    return;
  char cmd = line[0];
  float val = 0.0f;
  if (strlen(line) > 1) {
    val = strtof(line + 1, NULL);
  }

  app_message_t msg = {.fargs = {NAN, NAN, NAN, NAN}};

  bool ok = true;
  switch (cmd) {
  case 'P':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_UPDATE_PID1;
    msg.fargs[0] = val;
    break;
  case 'I':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_UPDATE_PID1;
    msg.fargs[1] = val;
    break;
  case 'D':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_UPDATE_PID1;
    msg.fargs[2] = val;
    break;

  case 'Q':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_UPDATE_PID2;
    msg.fargs[0] = val;
    break;
  case 'W':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_UPDATE_PID2;
    msg.fargs[1] = val;
    break;
  case 'R':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_UPDATE_PID2;
    msg.fargs[2] = val;
    break;

  case 'T':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_UPDATE_PID4;
    msg.fargs[0] = val;
    break;
  case 'U':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_UPDATE_PID4;
    msg.fargs[1] = val;
    break;
  case 'O':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_UPDATE_PID4;
    msg.fargs[2] = val;
    break;

  case 'M':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SET_MAX_VELOCITY;
    msg.fargs[0] = val;
    break;

  case 'A':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_UPDATE_PID3;
    msg.fargs[0] = val;
    break;
  case 'B':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_UPDATE_PID3;
    msg.fargs[1] = val;
    break;
  case 'C':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_UPDATE_PID3;
    msg.fargs[2] = val;
    break;

  case 'f':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_FORWARD;
    msg.fargs[0] = val;
    break;
  case 'b':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_BACKWARD;
    msg.fargs[0] = val;
    break;
  case 'l':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_LEFT;
    msg.fargs[0] = val;
    break;
  case 'r':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_RIGHT;
    msg.fargs[0] = val;
    break;

  // case 'F': robot_move_forward(); break;
  // case 'b': robot_move_backward(); break; // use lowercase to avoid collision
  // with PID3 'B' case 'M': robot_motor_start(); break;        // Start/enable
  // BLDC output case 'N': robot_motor_stop(); break;         // Stop/disable
  // BLDC output
  // // New: servo target angle control (smoothly applied by servo task)
  case 'X':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SET_SERVO;
    msg.fargs[0] = val;
    break;
  case 'Y':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SET_SERVO;
    msg.fargs[1] = val;
    break;
  case 'Z': {
    // Expect two floats: Z<a0> <a1>
    float a0 = NAN, a1 = NAN;
    if (strlen(line) > 1) {
      // skip command char and parse two floats if present
      if (sscanf(line + 1, "%f %f", &a0, &a1) < 1) {
        a0 = NAN;
        a1 = NAN;
      }
    }
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SET_SERVO;
    msg.fargs[0] = a0;
    msg.fargs[1] = a1;
    break;
  }
  case 'E':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SERVO_BALANCE_X_ENABLE;
    break;
  case 'e':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SERVO_BALANCE_X_DISABLE;
    break;
  case 'V':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SET_SERVO;
    msg.fargs[2] = val;
    break;

  default:
    ESP_LOGW(TAG, "Unknown cmd: %c", cmd);
    ok = false;
    break;
  }

  switch (msg.code) {
  case COMMAND_UPDATE_PID1:
  case COMMAND_UPDATE_PID2:
  case COMMAND_UPDATE_PID3:
  case COMMAND_UPDATE_PID4:
  case COMMAND_SET_MAX_VELOCITY:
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
  case COMMAND_SERVO_DANCE:
    xQueueSend(ctx->servo_queue, &msg, 0);
    break;
  default:
    break;
  }
  ESP_LOGI(TAG, "cmd %c -> %s (%.6f)", cmd, ok ? "OK" : "ERR", val);
}

static void commander_task(void *param) {
  app_context_t *ctx = (app_context_t *)param;
  // Install USB Serial JTAG driver once before using it
  usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
  esp_err_t err = usb_serial_jtag_driver_install(&cfg);
  if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
    ESP_LOGE(TAG, "USB Serial JTAG driver install failed: %s",
             esp_err_to_name(err));
    vTaskDelete(NULL);
    return;
  }

  char buf[RX_BUF_SIZE];
  size_t idx = 0;
  ESP_LOGI(TAG,
           "PID console started on USB Serial JTAG (monitor /dev/ttyACM0)");
  while (1) {
    uint8_t byte;
    int len = usb_serial_jtag_read_bytes(&byte, 1, pdMS_TO_TICKS(20));
    if (len == 1) {
      if (byte == '\n' || byte == '\r') {
        buf[idx] = '\0';
        if (idx > 0)
          handle_line(buf, ctx);
        idx = 0;
      } else if (idx < RX_BUF_SIZE - 1) {
        buf[idx++] = (char)byte;
      } else {
        idx = 0; // overflow, reset
      }
    }
  }
}

void commander_task_start(app_context_t *ctx) {
  if (!commander_task_handle) {
    xTaskCreate(commander_task, "commander", 3072, ctx, 6,
                &commander_task_handle);
  }
}

void commander_task_stop(void) {
  if (commander_task_handle) {
    vTaskDelete(commander_task_handle);
    commander_task_handle = NULL;
  }
}
