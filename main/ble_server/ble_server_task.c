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

// --- GATT Access Callback ---
static int gatt_svr_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                               struct ble_gatt_access_ctxt *ctxt, void *arg) {
    uint16_t uuid = ble_uuid_u16(ctxt->chr->uuid);
    int rc = 0;

    // --- PID Characteristics ---
    if (uuid >= CHR_PID1_UUID && uuid <= CHR_PID4_UUID) {
        int idx = uuid - CHR_PID1_UUID;
        if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
            return float_arr_to_om(ctxt->om, (float*)&s_pid[idx], 3);
        } else if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
            if (ctxt->om->om_len == sizeof(pid_param_t)) {
                os_mbuf_copydata(ctxt->om, 0, sizeof(pid_param_t), &s_pid[idx]);
                ESP_LOGI(TAG, "Write PID%d: P=%.2f I=%.2f D=%.2f", idx + 1, s_pid[idx].kp, s_pid[idx].ki, s_pid[idx].kd);
                // TODO: Send updated PID to robot task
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
                os_mbuf_copydata(ctxt->om, 0, sizeof(float), &s_velocity);
                ESP_LOGI(TAG, "Write Velocity: %.2f", s_velocity);
                // TODO: Send velocity command to robot task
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
                os_mbuf_copydata(ctxt->om, 0, sizeof(float), &s_yaw_angle);
                ESP_LOGI(TAG, "Write Yaw: %.2f", s_yaw_angle);
                // TODO: Send yaw command to robot task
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
                os_mbuf_copydata(ctxt->om, 0, sizeof(float), &s_left_leg);
                ESP_LOGI(TAG, "Write Left Leg: %.2f", s_left_leg);
                // TODO: Update left leg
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
                os_mbuf_copydata(ctxt->om, 0, sizeof(float), &s_right_leg);
                ESP_LOGI(TAG, "Write Right Leg: %.2f", s_right_leg);
                // TODO: Update right leg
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
                // TODO: Handle action (0:Stop, 1:Start, 2:Dance)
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
