#include "ble_server_task.h"
#include "app_context.h"
#include "app_config.h"
#include "esp_log.h"
#include <string.h>
#include <math.h>

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

// NimBLE store config - required for pairing/bonding
void ble_store_config_init(void);

static const char *TAG = "BLE_Server";

// --- UUID Definitions (16-bit for simplicity) ---
#define ROBOT_SVC_UUID              0x00FF

#define CHR_PID1_UUID               0xFF01 // R/W: float[3] {kp, ki, kd}
#define CHR_PID2_UUID               0xFF02 // R/W: float[3]
#define CHR_PID3_UUID               0xFF03 // R/W: float[3]
#define CHR_PID4_UUID               0xFF04 // R/W: float[3]

#define CHR_VELOCITY_UUID           0xFF05 // R/W: float
#define CHR_YAW_ANGLE_UUID          0xFF06 // R/W: float
#define CHR_PITCH_AXIS_UUID         0xFF07 // R: float
#define CHR_PITCH_OFFSET_UUID       0xFF08 // R/W: float

#define CHR_ROBOT_HEIGHT_UUID       0xFF09 // R/W: float
#define CHR_LEFT_LEG_UUID           0xFF0A // R/W: float
#define CHR_RIGHT_LEG_UUID          0xFF0B // R/W: float

#define CHR_FALLEN_UUID             0xFF0C // Notify: uint8_t
#define CHR_ACTION_UUID             0xFF0D // Write: uint8_t (0:Stop, 1:Start, 2:Dance)

// --- Data Structures ---
typedef struct {
    float kp;
    float ki;
    float kd;
} pid_param_t;

static pid_param_t s_pid[4];
static float s_velocity = 0.0f;
static float s_yaw_angle = 0.0f;
static float s_pitch_axis = 0.0f;
static float s_pitch_offset = 0.0f;
static float s_robot_height = 0.0f;
static float s_left_leg = 0.0f;
static float s_right_leg = 0.0f;
static uint8_t s_fallen_status = 0;

static uint16_t s_fallen_val_handle; // Handle for notifying fallen status

static app_context_t *s_app_ctx = NULL;
static uint16_t s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
static uint8_t s_addr_type;

static void ble_app_advertise(void);
static void load_default_pid_values(void);
static bool ble_send_robot_command(app_command_type_t code, float f0, float f1, float f2);
static bool ble_send_servo_command(app_command_type_t code, float f0, float f1, float f2);
static void ble_publish_pid_update(int idx);
static void ble_handle_leg_height(int leg_idx, float normalized_value);

// --- Helper Functions ---
static int float_arr_to_om(struct os_mbuf *om, const float *arr, int count) {
    return os_mbuf_append(om, arr, count * sizeof(float));
}

static int float_to_om(struct os_mbuf *om, float val) {
    return os_mbuf_append(om, &val, sizeof(float));
}

static int u8_to_om(struct os_mbuf *om, uint8_t val) {
    return os_mbuf_append(om, &val, sizeof(uint8_t));
}

static bool ble_queue_command(QueueHandle_t queue, app_command_type_t code,
                float f0, float f1, float f2) {
  if (!queue) {
    ESP_LOGW(TAG, "BLE queue unavailable for command %d", code);
    return false;
  }

  app_message_t msg = {
    .type = APP_MSG_COMMAND,
    .code = code,
    .fargs = {f0, f1, f2, NAN},
  };

  if (xQueueSend(queue, &msg, 0) != pdTRUE) {
    ESP_LOGW(TAG, "BLE command %d enqueue failed", code);
    return false;
  }
  return true;
}

static bool ble_send_robot_command(app_command_type_t code, float f0, float f1, float f2) {
  if (!s_app_ctx) {
    ESP_LOGW(TAG, "BLE robot command ignored; app context not ready");
    return false;
  }
  return ble_queue_command(s_app_ctx->robot_queue, code, f0, f1, f2);
}

static bool ble_send_servo_command(app_command_type_t code, float f0, float f1, float f2) {
  if (!s_app_ctx) {
    ESP_LOGW(TAG, "BLE servo command ignored; app context not ready");
    return false;
  }
  return ble_queue_command(s_app_ctx->servo_queue, code, f0, f1, f2);
}

static float clampf_range(float value, float min_v, float max_v) {
  if (value < min_v) return min_v;
  if (value > max_v) return max_v;
  return value;
}

static float map_leg_to_percent(float normalized) {
  return clampf_range(normalized, 0.0f, 1.0f) * 100.0f;
}

static float map_percent_to_servo_angle(int leg_idx, float percent) {
  float min_val = (leg_idx == 0) ? MIN_SERVO_0 : MIN_SERVO_1;
  float max_val = (leg_idx == 0) ? MAX_SERVO_0 : MAX_SERVO_1;
  return min_val + (max_val - min_val) * (percent / 100.0f);
}

static void ble_handle_leg_height(int leg_idx, float normalized_value) {
  float clamped_norm = clampf_range(normalized_value, 0.0f, 1.0f);
  float percent = map_leg_to_percent(clamped_norm);
  float angle = map_percent_to_servo_angle(leg_idx, percent);

  float left_angle = NAN;
  float right_angle = NAN;
  if (leg_idx == 0) {
    s_left_leg = clamped_norm;
    left_angle = angle;
  } else {
    s_right_leg = clamped_norm;
    right_angle = angle;
  }

  ESP_LOGI(TAG, "BLE leg %s height %.2f%% -> angle %.2f deg",
       leg_idx == 0 ? "left" : "right", percent, angle);

  // if (!ble_send_servo_command(COMMAND_SET_SERVO, left_angle, right_angle, NAN)) {
  //   ESP_LOGW(TAG, "Failed to send leg %d height command", leg_idx);
  // }
}

static void ble_publish_pid_update(int idx) {
  static const app_command_type_t k_pid_cmds[4] = {
    COMMAND_UPDATE_PID1,
    COMMAND_UPDATE_PID2,
    COMMAND_UPDATE_PID3,
    COMMAND_UPDATE_PID4,
  };

  if (idx < 0 || idx >= 4) {
    return;
  }

  const pid_param_t *pid = &s_pid[idx];
  if (!ble_send_robot_command(k_pid_cmds[idx], pid->kp, pid->ki, pid->kd)) {
    ESP_LOGW(TAG, "Failed to push PID%d update", idx + 1);
  }
}

// --- GATT Access Callback ---
static int gatt_svr_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg) {
    uint16_t uuid = ble_uuid_u16(ctxt->chr->uuid);
    ESP_LOGI(TAG, "GATT access: uuid=0x%04x op=%d", uuid, ctxt->op);

    // --- PID Characteristics ---
    if (uuid >= CHR_PID1_UUID && uuid <= CHR_PID4_UUID) {
        int idx = uuid - CHR_PID1_UUID;
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
            return float_arr_to_om(ctxt->om, (float*)&s_pid[idx], 3);
        } else if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            if (ctxt->om->om_len == sizeof(pid_param_t)) {
                os_mbuf_copydata(ctxt->om, 0, sizeof(pid_param_t), &s_pid[idx]);
                ESP_LOGI(TAG, "Write PID%d: P=%.2f I=%.2f D=%.2f", idx + 1, s_pid[idx].kp, s_pid[idx].ki, s_pid[idx].kd);
            ble_publish_pid_update(idx);
                return 0;
            }
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
    }

    // --- Velocity ---
    if (uuid == CHR_VELOCITY_UUID) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) return float_to_om(ctxt->om, s_velocity);
        if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            if (ctxt->om->om_len == sizeof(float)) {
          float new_velocity;
          os_mbuf_copydata(ctxt->om, 0, sizeof(float), &new_velocity);
          float normalized = clampf_range(new_velocity, -1.0f, 1.0f);
          s_velocity = normalized;
          ESP_LOGI(TAG, "Write Velocity: req=%.2f clamped=%.2f", new_velocity, normalized);
          ble_send_robot_command(COMMAND_SET_VELOCITY, normalized, NAN, NAN);
                return 0;
            }
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
    }

    // --- Yaw Angle ---
    if (uuid == CHR_YAW_ANGLE_UUID) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) return float_to_om(ctxt->om, s_yaw_angle);
        if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            if (ctxt->om->om_len == sizeof(float)) {
          float new_yaw;
          os_mbuf_copydata(ctxt->om, 0, sizeof(float), &new_yaw);
          float normalized = clampf_range(new_yaw, -1.0f, 1.0f);
          s_yaw_angle = normalized;
          ESP_LOGI(TAG, "Write Yaw Rate: req=%.2f clamped=%.2f", new_yaw, normalized);
          ble_send_robot_command(COMMAND_SET_YAW_SPEED, normalized, NAN, NAN);
                return 0;
            }
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
    }

    // --- Pitch Axis (Read Only) ---
    if (uuid == CHR_PITCH_AXIS_UUID) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
            // TODO: Read actual pitch from sensor/context
            return float_to_om(ctxt->om, s_pitch_axis);
        }
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }

    // --- Pitch Offset ---
    if (uuid == CHR_PITCH_OFFSET_UUID) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) return float_to_om(ctxt->om, s_pitch_offset);
        if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            if (ctxt->om->om_len == sizeof(float)) {
                os_mbuf_copydata(ctxt->om, 0, sizeof(float), &s_pitch_offset);
                ESP_LOGI(TAG, "Write Pitch Offset: %.2f", s_pitch_offset);
                // TODO: Update pitch offset
                return 0;
            }
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
    }

    // --- Robot Height ---
    if (uuid == CHR_ROBOT_HEIGHT_UUID) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) return float_to_om(ctxt->om, s_robot_height);
        if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            if (ctxt->om->om_len == sizeof(float)) {
                os_mbuf_copydata(ctxt->om, 0, sizeof(float), &s_robot_height);
                ESP_LOGI(TAG, "Write Robot Height: %.2f", s_robot_height);
                // TODO: Update robot height
                return 0;
            }
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
    }

    // --- Left Leg Height ---
    if (uuid == CHR_LEFT_LEG_UUID) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) return float_to_om(ctxt->om, s_left_leg);
        if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            if (ctxt->om->om_len == sizeof(float)) {
          float new_height;
          os_mbuf_copydata(ctxt->om, 0, sizeof(float), &new_height);
          ble_handle_leg_height(0, new_height);
                return 0;
            }
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
    }

    // --- Right Leg Height ---
    if (uuid == CHR_RIGHT_LEG_UUID) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) return float_to_om(ctxt->om, s_right_leg);
        if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            if (ctxt->om->om_len == sizeof(float)) {
          float new_height;
          os_mbuf_copydata(ctxt->om, 0, sizeof(float), &new_height);
          ble_handle_leg_height(1, new_height);
                return 0;
            }
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
    }

    // --- Fallen Status (Notify/Read) ---
    if (uuid == CHR_FALLEN_UUID) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) return u8_to_om(ctxt->om, s_fallen_status);
        return BLE_ATT_ERR_WRITE_NOT_PERMITTED;
    }

    // --- Action (Write Only) ---
    if (uuid == CHR_ACTION_UUID) {
        if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            if (ctxt->om->om_len == sizeof(uint8_t)) {
                uint8_t action;
                os_mbuf_copydata(ctxt->om, 0, sizeof(uint8_t), &action);
                ESP_LOGI(TAG, "Write Action: %d", action);
                switch (action) {
                  case 0:
                    ble_send_robot_command(COMMAND_ROBOT_STOP, NAN, NAN, NAN);
                    break;
                  case 1:
                    ble_send_robot_command(COMMAND_ROBOT_START, NAN, NAN, NAN);
                    break;
                  case 2:
                    ble_send_servo_command(COMMAND_SERVO_DANCE, NAN, NAN, NAN);
                    break;
                  default:
                    ESP_LOGW(TAG, "Unknown action code: %u", action);
                    break;
                }
                return 0;
            }
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        return BLE_ATT_ERR_READ_NOT_PERMITTED;
    }

    return BLE_ATT_ERR_UNLIKELY;
}

// --- GATT Service Definition ---
static const struct ble_gatt_svc_def gatt_svr_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = BLE_UUID16_DECLARE(ROBOT_SVC_UUID),
        .characteristics = (struct ble_gatt_chr_def[]){
            // PID 1-4
            { .uuid = BLE_UUID16_DECLARE(CHR_PID1_UUID), .access_cb = gatt_svr_chr_access, .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE },
            { .uuid = BLE_UUID16_DECLARE(CHR_PID2_UUID), .access_cb = gatt_svr_chr_access, .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE },
            { .uuid = BLE_UUID16_DECLARE(CHR_PID3_UUID), .access_cb = gatt_svr_chr_access, .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE },
            { .uuid = BLE_UUID16_DECLARE(CHR_PID4_UUID), .access_cb = gatt_svr_chr_access, .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE },
            
            // Movement & State
            { .uuid = BLE_UUID16_DECLARE(CHR_VELOCITY_UUID), .access_cb = gatt_svr_chr_access, .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE },
            { .uuid = BLE_UUID16_DECLARE(CHR_YAW_ANGLE_UUID), .access_cb = gatt_svr_chr_access, .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE },
            { .uuid = BLE_UUID16_DECLARE(CHR_PITCH_AXIS_UUID), .access_cb = gatt_svr_chr_access, .flags = BLE_GATT_CHR_F_READ },
            { .uuid = BLE_UUID16_DECLARE(CHR_PITCH_OFFSET_UUID), .access_cb = gatt_svr_chr_access, .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE },
            
            // Height Control
            { .uuid = BLE_UUID16_DECLARE(CHR_ROBOT_HEIGHT_UUID), .access_cb = gatt_svr_chr_access, .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE },
            { .uuid = BLE_UUID16_DECLARE(CHR_LEFT_LEG_UUID), .access_cb = gatt_svr_chr_access, .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE },
            { .uuid = BLE_UUID16_DECLARE(CHR_RIGHT_LEG_UUID), .access_cb = gatt_svr_chr_access, .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE },
            
            // Notifications & Actions
            { 
                .uuid = BLE_UUID16_DECLARE(CHR_FALLEN_UUID), 
                .access_cb = gatt_svr_chr_access, 
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_fallen_val_handle 
            },
            { .uuid = BLE_UUID16_DECLARE(CHR_ACTION_UUID), .access_cb = gatt_svr_chr_access, .flags = BLE_GATT_CHR_F_WRITE },
            
            { 0 }
        },
    },
    { 0 },
};

/**
 * @brief GAP event callback
 */
static int ble_gap_event(struct ble_gap_event *event, void *arg) {
  struct ble_gap_conn_desc desc;
  
  switch (event->type) {
  case BLE_GAP_EVENT_CONNECT:
    ESP_LOGI(TAG, "BLE connection %s; status=%d conn_handle=%d",
             event->connect.status == 0 ? "established" : "failed",
             event->connect.status, event->connect.conn_handle);
    if (event->connect.status == 0) {
      s_conn_handle = event->connect.conn_handle;
      
      // Log connection parameters
      struct ble_gap_conn_desc desc;
      if (ble_gap_conn_find(event->connect.conn_handle, &desc) == 0) {
        ESP_LOGI(TAG, "Connection params: itvl=%d latency=%d timeout=%d",
                 desc.conn_itvl, desc.conn_latency, desc.supervision_timeout);
        ESP_LOGI(TAG, "Peer addr: %02x:%02x:%02x:%02x:%02x:%02x type=%d",
                 desc.peer_ota_addr.val[5], desc.peer_ota_addr.val[4],
                 desc.peer_ota_addr.val[3], desc.peer_ota_addr.val[2],
                 desc.peer_ota_addr.val[1], desc.peer_ota_addr.val[0],
                 desc.peer_ota_addr.type);
      }
    } else {
      // Advertising stops when the connection attempt fails; restart it
      if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        ble_app_advertise();
      }
    }
    break;

  case BLE_GAP_EVENT_DISCONNECT:
    ESP_LOGI(TAG, "BLE disconnect; reason=0x%04x (%d)", 
             event->disconnect.reason, event->disconnect.reason);
    // Decode common disconnect reasons
    switch (event->disconnect.reason) {
      case 0x0213: // 531
        ESP_LOGW(TAG, "Disconnect reason: Remote User Terminated Connection");
        break;
      case 0x0216: // 534
        ESP_LOGW(TAG, "Disconnect reason: Connection Terminated by Local Host");
        break;
      case 0x0208: // 520
        ESP_LOGW(TAG, "Disconnect reason: Connection Timeout");
        break;
      case 0x023a: // 570
        ESP_LOGW(TAG, "Disconnect reason: Pairing Not Supported");
        break;
      default:
        ESP_LOGW(TAG, "Disconnect reason: Unknown (0x%04x)", event->disconnect.reason);
        break;
    }
    s_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    // Restart advertising with the correct connectable parameters
    ble_app_advertise();
    break;

  case BLE_GAP_EVENT_ADV_COMPLETE:
    ESP_LOGI(TAG, "BLE advertise complete; reason=%d", event->adv_complete.reason);
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
      ble_app_advertise();
    }
    break;

  case BLE_GAP_EVENT_MTU:
    ESP_LOGI(TAG, "BLE MTU update: conn_handle=%d mtu=%d",
             event->mtu.conn_handle, event->mtu.value);
    break;

  case BLE_GAP_EVENT_CONN_UPDATE:
    ESP_LOGI(TAG, "BLE connection update: status=%d conn_handle=%d",
             event->conn_update.status, event->conn_update.conn_handle);
    break;

  case BLE_GAP_EVENT_CONN_UPDATE_REQ:
    ESP_LOGI(TAG, "BLE connection update req: conn_handle=%d",
             event->conn_update_req.conn_handle);
    break;

  case BLE_GAP_EVENT_ENC_CHANGE:
    // Encryption change event - security negotiation completed
    ESP_LOGI(TAG, "BLE encryption change: status=%d conn_handle=%d",
             event->enc_change.status, event->enc_change.conn_handle);
    if (event->enc_change.status == 0) {
      ESP_LOGI(TAG, "Encryption enabled successfully");
    } else {
      ESP_LOGW(TAG, "Encryption failed with status=%d", event->enc_change.status);
    }
    break;

  case BLE_GAP_EVENT_PASSKEY_ACTION:
    // Handle passkey action for "Just Works" pairing
    ESP_LOGI(TAG, "BLE passkey action: action=%d numcmp=%lu",
             event->passkey.params.action, event->passkey.params.numcmp);
    
    if (event->passkey.params.action == BLE_SM_IOACT_NONE) {
      // Just Works - no action needed
      ESP_LOGI(TAG, "Just Works pairing - no user action needed");
    } else if (event->passkey.params.action == BLE_SM_IOACT_NUMCMP) {
      // Numeric comparison - auto-accept
      ESP_LOGI(TAG, "Numeric comparison: %lu - auto accepting", event->passkey.params.numcmp);
      struct ble_sm_io pkey = {0};
      pkey.action = BLE_SM_IOACT_NUMCMP;
      pkey.numcmp_accept = 1;  // Auto-accept
      ble_sm_inject_io(event->passkey.conn_handle, &pkey);
    } else if (event->passkey.params.action == BLE_SM_IOACT_DISP) {
      // Display passkey - generate and display (use fixed 000000 for simplicity)
      ESP_LOGI(TAG, "Display passkey mode");
      struct ble_sm_io pkey = {0};
      pkey.action = BLE_SM_IOACT_DISP;
      pkey.passkey = 0;  // Use 000000
      ble_sm_inject_io(event->passkey.conn_handle, &pkey);
    } else if (event->passkey.params.action == BLE_SM_IOACT_INPUT) {
      // Input passkey - use 000000
      ESP_LOGI(TAG, "Input passkey mode - using 000000");
      struct ble_sm_io pkey = {0};
      pkey.action = BLE_SM_IOACT_INPUT;
      pkey.passkey = 0;
      ble_sm_inject_io(event->passkey.conn_handle, &pkey);
    }
    break;

  case BLE_GAP_EVENT_REPEAT_PAIRING:
    // Repeat pairing - delete old bond and allow new pairing
    ESP_LOGI(TAG, "BLE repeat pairing requested");
    // Delete old bond
    ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc);
    ble_store_util_delete_peer(&desc.peer_id_addr);
    // Return 0 to allow repeat pairing
    return BLE_GAP_REPEAT_PAIRING_RETRY;

  case BLE_GAP_EVENT_SUBSCRIBE:
    ESP_LOGI(TAG, "BLE subscribe: conn_handle=%d attr_handle=%d reason=%d",
             event->subscribe.conn_handle, event->subscribe.attr_handle,
             event->subscribe.reason);
    ESP_LOGI(TAG, "  prev_notify=%d cur_notify=%d prev_indicate=%d cur_indicate=%d",
             event->subscribe.prev_notify, event->subscribe.cur_notify,
             event->subscribe.prev_indicate, event->subscribe.cur_indicate);
    break;

  case BLE_GAP_EVENT_NOTIFY_TX:
    ESP_LOGD(TAG, "BLE notify tx: status=%d", event->notify_tx.status);
    break;

  default:
    ESP_LOGI(TAG, "BLE GAP event: type=%d", event->type);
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

  // Service UUIDs
  fields.uuids16 = (ble_uuid16_t[]) {
      BLE_UUID16_INIT(ROBOT_SVC_UUID)
  };
  fields.num_uuids16 = 1;
  fields.uuids16_is_complete = 1;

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

static void gatt_svr_register_cb(struct ble_gatt_register_ctxt *ctxt, void *arg) {
    char buf[BLE_UUID_STR_LEN];

    switch (ctxt->op) {
    case BLE_GATT_REGISTER_OP_SVC:
        ESP_LOGI(TAG, "registered service %s with handle=%d",
                    ble_uuid_to_str(ctxt->svc.svc_def->uuid, buf),
                    ctxt->svc.handle);
        break;

    case BLE_GATT_REGISTER_OP_CHR:
        ESP_LOGI(TAG, "registered characteristic %s with def_handle=%d val_handle=%d",
                    ble_uuid_to_str(ctxt->chr.chr_def->uuid, buf),
                    ctxt->chr.def_handle,
                    ctxt->chr.val_handle);
        break;

    case BLE_GATT_REGISTER_OP_DSC:
        ESP_LOGI(TAG, "registered descriptor %s with handle=%d",
                    ble_uuid_to_str(ctxt->dsc.dsc_def->uuid, buf),
                    ctxt->dsc.handle);
        break;

    default:
        break;
    }
}

void ble_server_task_start(app_context_t *ctx) {
  s_app_ctx = ctx;

  ESP_LOGI(TAG, "Initializing NimBLE stack");

  load_default_pid_values();

  // Initialize NimBLE
  esp_err_t ret = nimble_port_init();
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to init nimble; err=%d", ret);
    return;
  }

  // Initialize host configuration
  ble_hs_cfg.sync_cb = ble_app_on_sync;
  ble_hs_cfg.reset_cb = ble_app_on_reset;
  ble_hs_cfg.gatts_register_cb = gatt_svr_register_cb;
  ble_hs_cfg.store_status_cb = ble_store_util_status_rr;
  
  // Security Manager configuration - "Just Works" pairing (no PIN required)
  ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;  // No input/output capability = Just Works
  ble_hs_cfg.sm_bonding = 0;                    // Disable bonding (no persistent pairing)
  ble_hs_cfg.sm_mitm = 0;                       // No MITM protection required
  ble_hs_cfg.sm_sc = 1;                         // Enable Secure Connections
  ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ENC;
  ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ENC;

  // Initialize standard GAP and GATT services
  ble_svc_gap_init();
  ble_svc_gatt_init();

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

  // Note: ble_gatts_start() is called automatically by the NimBLE host
  // during ble_hs_start() - do NOT call it manually here

  // Set device name
  rc = ble_svc_gap_device_name_set("MIPIRobot");
  if (rc != 0) {
    ESP_LOGE(TAG, "Failed to set device name; rc=%d", rc);
  }

  // Initialize NimBLE store config for bonding/pairing
  ble_store_config_init();

  // Start NimBLE host task
  nimble_port_freertos_init(ble_host_task);

  ESP_LOGI(TAG, "BLE server initialized successfully");
}

static void load_default_pid_values(void) {
  s_pid[0].kp = DEFAULT_KP;
  s_pid[0].ki = DEFAULT_KI;
  s_pid[0].kd = DEFAULT_KD;

  s_pid[1].kp = DEFAULT_KP2;
  s_pid[1].ki = DEFAULT_KI2;
  s_pid[1].kd = DEFAULT_KD2;

  s_pid[2].kp = DEFAULT_KP3;
  s_pid[2].ki = DEFAULT_KI3;
  s_pid[2].kd = DEFAULT_KD3;

  s_pid[3].kp = DEFAULT_KP4;
  s_pid[3].ki = DEFAULT_KI4;
  s_pid[3].kd = DEFAULT_KD4;

  ESP_LOGI(TAG, "Loaded default PID gains: PID1(%.3f, %.3f, %.4f) PID2(%.3f, %.4f, %.2f) PID3(%.3f, %.3f, %.2f) PID4(%.3f, %.3f, %.2f)",
           s_pid[0].kp, s_pid[0].ki, s_pid[0].kd,
           s_pid[1].kp, s_pid[1].ki, s_pid[1].kd,
           s_pid[2].kp, s_pid[2].ki, s_pid[2].kd,
           s_pid[3].kp, s_pid[3].ki, s_pid[3].kd);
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
