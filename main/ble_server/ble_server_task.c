#include "ble_server_task.h"
#include "app_context.h"
#include "esp_log.h"
#include <string.h>
#include <math.h>

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

static const char *TAG = "BLE_Server";

// UUID definitions matching Android app constants
#define BLE_SERVICE_UUID          0xDEF0  // Base: 12345678-1234-5678-1234-56789abcdef0
#define BLE_CHAR_COMMAND_UUID     0xDEF1  // Command characteristic (write)
#define BLE_CHAR_STATUS_UUID      0xDEF2  // Status characteristic (read/notify)

// UUIDs in 128-bit format
static const ble_uuid128_t gatt_svr_svc_uuid =
    BLE_UUID128_INIT(0xf0, 0xde, 0xca, 0xab, 0x89, 0x67, 0x34, 0x12,
                     0x78, 0x56, 0x34, 0x12, 0xf0, 0xde, 0, 0);

static const ble_uuid128_t gatt_svr_chr_command_uuid =
    BLE_UUID128_INIT(0xf1, 0xde, 0xca, 0xab, 0x89, 0x67, 0x34, 0x12,
                     0x78, 0x56, 0x34, 0x12, 0xf1, 0xde, 0, 0);

static const ble_uuid128_t gatt_svr_chr_status_uuid =
    BLE_UUID128_INIT(0xf2, 0xde, 0xca, 0xab, 0x89, 0x67, 0x34, 0x12,
                     0x78, 0x56, 0x34, 0x12, 0xf2, 0xde, 0, 0);

static app_context_t *s_app_ctx = NULL;
static uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint8_t s_addr_type;

// Forward declarations
static int gatt_svr_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg);
static void handle_ble_command(const char *line, app_context_t *ctx);

// GATT service definition
static const struct ble_gatt_svc_def gatt_svr_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &gatt_svr_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]){
            {
                // Command characteristic - write only
                .uuid = &gatt_svr_chr_command_uuid.u,
                .access_cb = gatt_svr_chr_access,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            {
                // Status characteristic - read/notify
                .uuid = &gatt_svr_chr_status_uuid.u,
                .access_cb = gatt_svr_chr_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
            },
            {
                0, // No more characteristics
            }},
    },
    {
        0, // No more services
    },
};

/**
 * @brief Parse and handle incoming BLE command
 * 
 * Reuses command parsing logic from commander_task to route commands
 * to robot_queue and servo_queue based on command type.
 */
static void handle_ble_command(const char *line, app_context_t *ctx) {
  if (!line || !*line || !ctx)
    return;

  char cmd = line[0];
  float val = 0.0f;
  if (strlen(line) > 1) {
    val = strtof(line + 1, NULL);
  }

  app_message_t msg = {.fargs = {NAN, NAN, NAN, NAN}};
  bool ok = true;

  switch (cmd) {
  // PID1 - BLDC Motor Control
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

  // PID2 - Position Control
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

  // PID3 - Servo PID
  case 'A':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SET_SERVO_PID;
    msg.fargs[0] = val;
    break;
  case 'B':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SET_SERVO_PID;
    msg.fargs[1] = val;
    break;
  case 'C':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SET_SERVO_PID;
    msg.fargs[2] = val;
    break;

  // Movement commands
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
  case 'S':
    // Stop command - send zero velocity
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_FORWARD;
    msg.fargs[0] = 0.0f;
    break;

  // Servo commands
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
    float a0 = NAN, a1 = NAN;
    if (strlen(line) > 1) {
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
  case 'V':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SET_SERVO;
    msg.fargs[2] = val;
    break;
  case 'E':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SERVO_BALANCE_X_ENABLE;
    break;
  case 'e':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SERVO_BALANCE_X_DISABLE;
    break;
  case 'd':
    msg.type = APP_MSG_COMMAND;
    msg.code = COMMAND_SERVO_DANCE;
    break;

  default:
    ESP_LOGW(TAG, "Unknown BLE cmd: %c", cmd);
    ok = false;
    break;
  }

  if (ok) {
    // Route to appropriate queue
    switch (msg.code) {
    case COMMAND_UPDATE_PID1:
    case COMMAND_UPDATE_PID2:
    case COMMAND_UPDATE_PID3:
    case COMMAND_LEFT:
    case COMMAND_RIGHT:
    case COMMAND_FORWARD:
    case COMMAND_BACKWARD:
      if (ctx->robot_queue) {
        xQueueSend(ctx->robot_queue, &msg, 0);
      }
      break;
    case COMMAND_SET_SERVO:
    case COMMAND_SET_SERVO_PID:
    case COMMAND_SERVO_BALANCE_X_ENABLE:
    case COMMAND_SERVO_BALANCE_X_DISABLE:
    case COMMAND_SERVO_DANCE:
      if (ctx->servo_queue) {
        xQueueSend(ctx->servo_queue, &msg, 0);
      }
      break;
    default:
      break;
    }
    ESP_LOGI(TAG, "BLE cmd %c -> OK (%.3f)", cmd, val);
  }
}

/**
 * @brief GATT characteristic access callback
 */
static int gatt_svr_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg) {
  const ble_uuid_t *uuid = ctxt->chr->uuid;
  int rc;

  // Command characteristic - write
  if (ble_uuid_cmp(uuid, &gatt_svr_chr_command_uuid.u) == 0) {
    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
      // Extract command string from write buffer
      uint16_t om_len = OS_MBUF_PKTLEN(ctxt->om);
      char cmd_buf[256];
      if (om_len >= sizeof(cmd_buf)) {
        om_len = sizeof(cmd_buf) - 1;
      }
      rc = ble_hs_mbuf_to_flat(ctxt->om, cmd_buf, om_len, NULL);
      if (rc == 0) {
        cmd_buf[om_len] = '\0';
        ESP_LOGI(TAG, "Received BLE command: %s", cmd_buf);
        
        // Parse newline-separated commands
        char *line = strtok(cmd_buf, "\n");
        while (line != NULL) {
          handle_ble_command(line, s_app_ctx);
          line = strtok(NULL, "\n");
        }
      }
      return 0;
    }
    return BLE_ATT_ERR_UNLIKELY;
  }

  // Status characteristic - read
  if (ble_uuid_cmp(uuid, &gatt_svr_chr_status_uuid.u) == 0) {
    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
      const char *status = s_conn_handle != BLE_HS_CONN_HANDLE_NONE ? "connected" : "disconnected";
      rc = os_mbuf_append(ctxt->om, status, strlen(status));
      return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    return BLE_ATT_ERR_UNLIKELY;
  }

  return BLE_ATT_ERR_UNLIKELY;
}

/**
 * @brief GAP event callback
 */
static int ble_gap_event(struct ble_gap_event *event, void *arg) {
  switch (event->type) {
  case BLE_GAP_EVENT_CONNECT:
    ESP_LOGI(TAG, "BLE connection %s; status=%d",
             event->connect.status == 0 ? "established" : "failed",
             event->connect.status);
    if (event->connect.status == 0) {
      s_conn_handle = event->connect.conn_handle;
    }
    break;

  case BLE_GAP_EVENT_DISCONNECT:
    ESP_LOGI(TAG, "BLE disconnect; reason=%d", event->disconnect.reason);
    s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    // Restart advertising
    ble_gap_adv_start(s_addr_type, NULL, BLE_HS_FOREVER,
                      &(struct ble_gap_adv_params){0}, ble_gap_event, NULL);
    break;

  case BLE_GAP_EVENT_ADV_COMPLETE:
    ESP_LOGI(TAG, "BLE advertise complete");
    break;

  case BLE_GAP_EVENT_MTU:
    ESP_LOGI(TAG, "BLE MTU update: conn_handle=%d mtu=%d",
             event->mtu.conn_handle, event->mtu.value);
    break;

  default:
    break;
  }
  return 0;
}

/**
 * @brief Start BLE advertising
 */
static void ble_app_advertise(void) {
  struct ble_hs_adv_fields fields = {0};
  
  // Flags
  fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
  
  // Device name
  const char *device_name = "MIPIRobot";
  fields.name = (uint8_t *)device_name;
  fields.name_len = strlen(device_name);
  fields.name_is_complete = 1;

  // Set advertising data
  int rc = ble_gap_adv_set_fields(&fields);
  if (rc != 0) {
    ESP_LOGE(TAG, "Failed to set adv fields; rc=%d", rc);
    return;
  }

  // Start advertising
  struct ble_gap_adv_params adv_params = {0};
  adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
  adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;

  rc = ble_gap_adv_start(s_addr_type, NULL, BLE_HS_FOREVER, &adv_params,
                         ble_gap_event, NULL);
  if (rc != 0) {
    ESP_LOGE(TAG, "Failed to start advertising; rc=%d", rc);
    return;
  }

  ESP_LOGI(TAG, "BLE advertising started as 'MIPIRobot'");
}

/**
 * @brief NimBLE host configuration callback
 */
static void ble_app_on_sync(void) {
  int rc = ble_hs_id_infer_auto(0, &s_addr_type);
  if (rc != 0) {
    ESP_LOGE(TAG, "Failed to determine address type; rc=%d", rc);
    return;
  }

  ble_app_advertise();
}

/**
 * @brief NimBLE host reset callback
 */
static void ble_app_on_reset(int reason) {
  ESP_LOGW(TAG, "BLE host reset; reason=%d", reason);
}

/**
 * @brief NimBLE host task
 */
static void ble_host_task(void *param) {
  ESP_LOGI(TAG, "BLE host task started");
  nimble_port_run();
  nimble_port_freertos_deinit();
}

void ble_server_task_start(app_context_t *ctx) {
  s_app_ctx = ctx;

  ESP_LOGI(TAG, "Initializing NimBLE stack");

  // Initialize NimBLE
  esp_err_t ret = nimble_port_init();
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to init nimble; err=%d", ret);
    return;
  }

  // Initialize host configuration
  ble_hs_cfg.sync_cb = ble_app_on_sync;
  ble_hs_cfg.reset_cb = ble_app_on_reset;

  // Initialize GATT services
  int rc = ble_gatts_count_cfg(gatt_svr_svcs);
  if (rc != 0) {
    ESP_LOGE(TAG, "Failed to count GATT cfg; rc=%d", rc);
    return;
  }

  rc = ble_gatts_add_svcs(gatt_svr_svcs);
  if (rc != 0) {
    ESP_LOGE(TAG, "Failed to add GATT svcs; rc=%d", rc);
    return;
  }

  // Set device name
  rc = ble_svc_gap_device_name_set("MIPIRobot");
  if (rc != 0) {
    ESP_LOGE(TAG, "Failed to set device name; rc=%d", rc);
  }

  // Start NimBLE host task
  nimble_port_freertos_init(ble_host_task);

  ESP_LOGI(TAG, "BLE server initialized successfully");
}

void ble_server_task_stop(void) {
  if (s_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
    ble_gap_terminate(s_conn_handle, BLE_ERR_REM_USER_CONN_TERM);
  }
  
  ble_gap_adv_stop();
  nimble_port_deinit();
  
  s_app_ctx = NULL;
  s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
  
  ESP_LOGI(TAG, "BLE server stopped");
}
