#include "websocket/voice_ws_client.h"

#include "sdkconfig.h"
#include "voice/voice_command_task.h"

#include "esp_check.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "esp_websocket_client.h"
#include "nvs_flash.h"

#include <cJSON.h>
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <stdlib.h>
#include <string.h>

#define TAG "VoiceWS"

#define WIFI_CONNECTED_BIT BIT0
#define WIFI_FAIL_BIT BIT1
#define WS_SESSION_STOP_BIT BIT0
#define WS_CONNECTED_BIT BIT1

#define WS_TASK_STACK_SIZE 4096
#define WS_TASK_PRIO 5

typedef struct {
    float confidence;
    int command_id;
} voice_ws_session_args_t;

static EventGroupHandle_t s_wifi_event_group = NULL;
static EventGroupHandle_t s_session_event_group = NULL;
static esp_netif_t *s_netif = NULL;
static bool s_wifi_stack_ready = false;
static bool s_wifi_started = false;
static TaskHandle_t s_ws_session_task = NULL;
static esp_websocket_client_handle_t s_ws_client = NULL;
static app_context_t *s_ctx = NULL;
static char s_device_id[20] = {0};

static esp_err_t voice_ws_wifi_stack_init(void);
static esp_err_t voice_ws_connect_wifi(void);
static esp_err_t voice_ws_open_client(void);
static void voice_ws_close_client(void);
static esp_err_t voice_ws_send_hello(float confidence, int command_id);
static bool voice_ws_stop_requested(void);
static esp_err_t voice_ws_stream_audio(void);

static void voice_ws_build_device_id(void) {
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(s_device_id, sizeof(s_device_id), "%02X%02X%02X%02X%02X%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void voice_ws_wifi_event_handler(void *arg, esp_event_base_t event_base,
                                        int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        esp_wifi_connect();
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        if (s_ctx) {
            xEventGroupSetBits(s_ctx->event_group, APP_EVENT_BIT_WIFI_CONNECTED);
        }
    }
}

static void voice_ws_event_handler(void *handler_args, esp_event_base_t base,
                                   int32_t event_id, void *event_data) {
    (void)handler_args;
    (void)base;
    (void)event_data;
    if (!s_session_event_group) {
        return;
    }
    switch (event_id) {
    case WEBSOCKET_EVENT_CONNECTED:
        ESP_LOGI(TAG, "Websocket connected");
        xEventGroupSetBits(s_session_event_group, WS_CONNECTED_BIT);
        break;
    case WEBSOCKET_EVENT_DISCONNECTED:
        ESP_LOGI(TAG, "Websocket disconnected");
        xEventGroupClearBits(s_session_event_group, WS_CONNECTED_BIT);
        break;
    case WEBSOCKET_EVENT_ERROR:
        ESP_LOGE(TAG, "Websocket error event");
        break;
    default:
        break;
    }
}

static esp_err_t voice_ws_wifi_stack_init(void) {
    if (s_wifi_stack_ready) {
        return ESP_OK;
    }

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ESP_ERROR_CHECK(esp_netif_init());
    esp_err_t loop_ret = esp_event_loop_create_default();
    if (loop_ret != ESP_OK && loop_ret != ESP_ERR_INVALID_STATE) {
        return loop_ret;
    }

    s_wifi_event_group = xEventGroupCreate();
    if (!s_wifi_event_group) {
        ESP_LOGE(TAG, "Failed to create Wi-Fi event group");
        return ESP_FAIL;
    }

    s_session_event_group = xEventGroupCreate();
    if (!s_session_event_group) {
        ESP_LOGE(TAG, "Failed to create session event group");
        return ESP_FAIL;
    }

    s_netif = esp_netif_create_default_wifi_sta();
    if (!s_netif) {
        ESP_LOGE(TAG, "Failed to create default Wi-Fi STA");
        return ESP_FAIL;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &voice_ws_wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &voice_ws_wifi_event_handler, NULL, NULL));

    s_wifi_stack_ready = true;
    return ESP_OK;
}

static esp_err_t voice_ws_connect_wifi(void) {
    ESP_RETURN_ON_ERROR(voice_ws_wifi_stack_init(), TAG, "Wi-Fi stack init failed");

    if (!s_wifi_started) {
        wifi_config_t wifi_config = { 0 };
        strncpy((char *)wifi_config.sta.ssid, CONFIG_VOICE_WIFI_SSID,
                sizeof(wifi_config.sta.ssid));
        strncpy((char *)wifi_config.sta.password, CONFIG_VOICE_WIFI_PASSWORD,
                sizeof(wifi_config.sta.password));
        wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;
        wifi_config.sta.pmf_cfg = (wifi_pmf_config_t){
            .capable = true,
            .required = false,
        };

        ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
        ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
        ESP_ERROR_CHECK(esp_wifi_start());
        s_wifi_started = true;
    }

    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group, WIFI_CONNECTED_BIT,
                                           pdFALSE, pdFALSE, pdMS_TO_TICKS(10000));
    if ((bits & WIFI_CONNECTED_BIT) == 0) {
        ESP_LOGE(TAG, "Wi-Fi connection timeout");
        return ESP_FAIL;
    }
    return ESP_OK;
}

static esp_err_t voice_ws_open_client(void) {
    if (s_ws_client) {
        return ESP_OK;
    }

    esp_websocket_client_config_t ws_cfg = {
        .uri = CONFIG_VOICE_WS_URL,
        .disable_auto_reconnect = true,
        .buffer_size = 2048,
        .network_timeout_ms = 10000,
    };

    s_ws_client = esp_websocket_client_init(&ws_cfg);
    if (!s_ws_client) {
        ESP_LOGE(TAG, "Failed to allocate websocket client");
        return ESP_FAIL;
    }

    esp_err_t reg = esp_websocket_register_events(
        s_ws_client, WEBSOCKET_EVENT_ANY, voice_ws_event_handler, NULL);
    if (reg != ESP_OK) {
        ESP_LOGE(TAG, "Failed to register websocket events");
        esp_websocket_client_destroy(s_ws_client);
        s_ws_client = NULL;
        return reg;
    }

    if (strlen(CONFIG_VOICE_WS_AUTH_TOKEN) > 0) {
        esp_websocket_client_append_header(s_ws_client, "Authorization",
                                           CONFIG_VOICE_WS_AUTH_TOKEN);
    }
    esp_websocket_client_append_header(s_ws_client, "Device-Id", s_device_id);

    esp_err_t err = esp_websocket_client_start(s_ws_client);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Websocket start failed: %s", esp_err_to_name(err));
        esp_websocket_unregister_events(s_ws_client, WEBSOCKET_EVENT_ANY,
                                        voice_ws_event_handler);
        esp_websocket_client_destroy(s_ws_client);
        s_ws_client = NULL;
        return err;
    }

    if (s_session_event_group) {
        xEventGroupClearBits(s_session_event_group, WS_CONNECTED_BIT);
        EventBits_t bits = xEventGroupWaitBits(
            s_session_event_group, WS_CONNECTED_BIT, pdFALSE, pdFALSE,
            pdMS_TO_TICKS(3000));
        if ((bits & WS_CONNECTED_BIT) == 0) {
            ESP_LOGE(TAG, "Websocket connect timeout");
            voice_ws_close_client();
            return ESP_FAIL;
        }
    }

    return ESP_OK;
}

static void voice_ws_close_client(void) {
    if (!s_ws_client) {
        return;
    }
    esp_websocket_client_stop(s_ws_client);
    esp_websocket_unregister_events(s_ws_client, WEBSOCKET_EVENT_ANY,
                                    voice_ws_event_handler);
    esp_websocket_client_destroy(s_ws_client);
    s_ws_client = NULL;
    if (s_session_event_group) {
        xEventGroupClearBits(s_session_event_group, WS_CONNECTED_BIT);
    }
}

static esp_err_t voice_ws_send_hello(float confidence, int command_id) {
    if (!s_ws_client) {
        return ESP_FAIL;
    }

    cJSON *root = cJSON_CreateObject();
    if (!root) {
        return ESP_ERR_NO_MEM;
    }
    cJSON_AddStringToObject(root, "type", "hello");
    cJSON_AddStringToObject(root, "device_id", s_device_id);
    cJSON_AddNumberToObject(root, "sample_rate", 16000);
    cJSON_AddNumberToObject(root, "channels", 1);
    cJSON_AddNumberToObject(root, "frame_bytes", voice_command_stream_frame_bytes());
    cJSON_AddNumberToObject(root, "confidence", confidence);
    cJSON_AddNumberToObject(root, "command_id", command_id);

    char *payload = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!payload) {
        return ESP_ERR_NO_MEM;
    }

    int ret = esp_websocket_client_send_text(s_ws_client, payload, strlen(payload),
                                             pdMS_TO_TICKS(1000));
    cJSON_free(payload);
    if (ret < 0) {
        ESP_LOGE(TAG, "Failed to send hello frame");
        return ESP_FAIL;
    }
    return ESP_OK;
}

static bool voice_ws_stop_requested(void) {
    EventBits_t bits = xEventGroupGetBits(s_session_event_group);
    return (bits & WS_SESSION_STOP_BIT) != 0;
}

static esp_err_t voice_ws_stream_audio(void) {
    RingbufHandle_t rb = voice_command_stream_buffer_handle();
    size_t frame_bytes = voice_command_stream_frame_bytes();
    if (!rb || frame_bytes == 0) {
        ESP_LOGE(TAG, "Stream buffer not ready");
        return ESP_FAIL;
    }

    while (!voice_ws_stop_requested()) {
        size_t item_size = 0;
        uint8_t *item = (uint8_t *)xRingbufferReceiveUpTo(
            rb, &item_size, pdMS_TO_TICKS(200), frame_bytes);
        if (!item) {
            continue;
        }
        int sent = esp_websocket_client_send_bin(
            s_ws_client, (const char *)item, item_size, pdMS_TO_TICKS(1000));
        vRingbufferReturnItem(rb, item);
        if (sent < 0) {
            ESP_LOGE(TAG, "Websocket send failed");
            return ESP_FAIL;
        }
    }

    return ESP_OK;
}

static void voice_ws_session_task(void *param) {
    voice_ws_session_args_t *args = (voice_ws_session_args_t *)param;
    ESP_LOGI(TAG, "Session task started (cmd=%d, conf=%.2f)", args->command_id,
             args->confidence);
    xEventGroupClearBits(s_session_event_group, WS_SESSION_STOP_BIT);

    esp_err_t err = voice_ws_connect_wifi();
    if (err == ESP_OK) {
        err = voice_ws_open_client();
    }
    if (err == ESP_OK) {
        err = voice_ws_send_hello(args->confidence, args->command_id);
    }
    if (err == ESP_OK) {
        err = voice_ws_stream_audio();
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Voice WS session failed: %s", esp_err_to_name(err));
    } else {
        ESP_LOGI(TAG, "Voice WS session completed");
    }

    voice_ws_close_client();
    free(args);
    s_ws_session_task = NULL;
    xEventGroupClearBits(s_session_event_group, WS_SESSION_STOP_BIT);
    vTaskDelete(NULL);
}

esp_err_t voice_ws_client_init(app_context_t *ctx) {
    if (s_ctx) {
        return ESP_OK;
    }
    s_ctx = ctx;
    voice_ws_build_device_id();
    return voice_ws_wifi_stack_init();
}

esp_err_t voice_ws_client_request_start(float confidence, int command_id) {
    if (s_ws_session_task) {
        ESP_LOGW(TAG, "Voice WS session already running");
        return ESP_ERR_INVALID_STATE;
    }

    voice_ws_session_args_t *args = calloc(1, sizeof(voice_ws_session_args_t));
    if (!args) {
        return ESP_ERR_NO_MEM;
    }
    args->confidence = confidence;
    args->command_id = command_id;

    if (xTaskCreate(voice_ws_session_task, "voice_ws", WS_TASK_STACK_SIZE, args,
                    WS_TASK_PRIO, &s_ws_session_task) != pdPASS) {
        free(args);
        ESP_LOGE(TAG, "Failed to create voice WS task");
        return ESP_FAIL;
    }

    return ESP_OK;
}

void voice_ws_client_request_stop(voice_event_code_t reason) {
    (void)reason;
    if (!s_ws_session_task || !s_session_event_group) {
        return;
    }
    xEventGroupSetBits(s_session_event_group, WS_SESSION_STOP_BIT);
}
