#pragma once
#include <freertos/FreeRTOS.h>
#include <freertos/event_groups.h>
#include <freertos/queue.h>
#include "esp_err.h"
#include "i2c_bus.h"
#include "tca9548a.h"
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// Event bits
typedef enum {
    APP_EVENT_BIT_SYSTEM_READY = (1 << 0),
    APP_EVENT_BIT_WIFI_CONNECTED = (1 << 1),
    APP_EVENT_BIT_DISPLAY_READY = (1 << 2),
    APP_EVENT_BIT_IMU_READY    = (1 << 3),
    APP_EVENT_BIT_BLDC_READY    = (1 << 4),
    APP_EVENT_BIT_ROBOT_READY   = (1 << 6),
    APP_EVENT_BIT_MOTOR_FAULT  = (1 << 7),
    APP_EVENT_BIT_VOICE_WAKE   = (1 << 8),
    APP_EVENT_BIT_COMMAND_RX   = (1 << 9),
    APP_EVENT_BIT_ROBOT_RUNNING = (1 << 10),
} app_event_bits_t;

// Message types exchanged across tasks
typedef enum {
    APP_MSG_NONE = 0,
    APP_MSG_COMMAND,         // commander/voice -> robot/servo
    APP_MSG_SERVO_SET,       // servo control to robot
    APP_MSG_ROBOT_STATE,     // robot -> display/monitor/led
    APP_MSG_LED_SET,         // set LED effect/state
    APP_MSG_DISPLAY_UPDATE,  // request display refresh
    APP_MSG_VOICE_EVENT      // voice wake / recognized
} app_message_type_t;

typedef enum {
    COMMAND_UPDATE_PID1 = 0,
    COMMAND_UPDATE_PID2,
    COMMAND_UPDATE_PID3,
    COMMAND_UPDATE_PID4,
    COMMAND_SET_MAX_VELOCITY,
    COMMAND_SET_VELOCITY,
    COMMAND_SET_YAW_SPEED,
    COMMAND_FORWARD,
    COMMAND_BACKWARD,
    COMMAND_LEFT,
    COMMAND_RIGHT,
    COMMAND_AROUND,
    COMMAND_ROBOT_START,
    COMMAND_ROBOT_STOP,
    COMMAND_ROBOT_DANCE,
    COMMAND_SET_SERVO,
    COMMAND_SET_SERVO_PID,
    COMMAND_SERVO_BALANCE_X_ENABLE,
    COMMAND_SERVO_BALANCE_X_DISABLE,
    COMMAND_SERVO_DANCE,
    COMMAND_SERVO_DANCE_STOP,
    NA,
} app_command_type_t;

typedef enum {
  DISPLAY_STATE_INIT = 0,
  DISPLAY_STATE_READY,
  DISPLAY_STATE_ERROR,
  DISPLAY_STATE_FOC_ERROR,
  DISPLAY_MODE_AUTO,
  DISPLAY_MODE_MANUAL,
  DISPLAY_MODE_TUNE,
  DISPLAY_VOICE_LISTEN,
  DISPLAY_VOICE_SLEEP,
  DISPLAY_NA,
} display_msg_t;

// CONFIG_EN_SPEECH_COMMAND_ID0="Gb chfD"
// CONFIG_EN_SPEECH_COMMAND_ID1="Gb BaKWkD"
// CONFIG_EN_SPEECH_COMMAND_ID2="TkN LfFT"
// CONFIG_EN_SPEECH_COMMAND_ID3="TkN RiT"
// CONFIG_EN_SPEECH_COMMAND_ID4="TkN ktND"
// CONFIG_EN_SPEECH_COMMAND_ID5="DaNS"
// CONFIG_EN_SPEECH_COMMAND_ID6="STaND"
// CONFIG_EN_SPEECH_COMMAND_ID7="SgT"

typedef enum {
  VOICE_COMMAND_GO_AHEAD = 0,     // Go ahead
  VOICE_COMMAND_GO_BACKWARD,      // Go backward
  VOICE_COMMAND_TURN_LEFT,        // Turn left
  VOICE_COMMAND_TURN_RIGHT,       // Turn right
  VOICE_COMMAND_TURN_AROUND,      // Turn around
  VOICE_COMMAND_DANCE,            // Dance
  VOICE_COMMAND_STAND,            // Stand
  VOICE_COMMAND_SIT               // Sit
} voice_mn_command_t;

typedef enum {
    VOICE_EVENT_WAKE = 0,
    VOICE_EVENT_SLEEP,
    VOICE_EVENT_LOCAL_CMD,
    VOICE_EVENT_LLM_START,
    VOICE_EVENT_LLM_STOP,
    VOICE_EVENT_LLM_TIMEOUT
} voice_event_code_t;

typedef struct {
    app_message_type_t type;
    uint32_t code;          // command or status code
    float fargs[4];         // numeric arguments
    uint32_t uargs[2];
    void *ptr;              // optional data pointer
} app_message_t;

typedef struct {
    EventGroupHandle_t event_group;
    QueueHandle_t monitor_queue;       // central message bus
    QueueHandle_t robot_queue;    // queue from commander to robot task
    QueueHandle_t servo_queue;    // queue from commander to servo task
    QueueHandle_t display_queue;    // raw commands from commander/voice
    QueueHandle_t led_queue;         // queue for LED control
    // Shared I2C resources
    i2c_bus_handle_t i2c_bus;
    tca9548a_handle_t *i2c_mux;
    // State snapshots
    uint32_t led_state;
    uint32_t servo_state;
    // IMU data cache (simplified)
    float imu_angles[3];
    float imu_rates[3];
    // PID error values for monitoring
    float error_left;
    float error_right;
    float error_balance;
    float output_left;
    float output_right;
    // Mutex for shared sensor/motor param update (optional future)
    SemaphoreHandle_t state_lock;
    // Mutex for I2C multiplexer channel coordination
    SemaphoreHandle_t i2c_mux_lock;
} app_context_t;

app_context_t *app_context_get(void);
esp_err_t app_context_init(void);
esp_err_t app_context_post(app_message_t *msg, TickType_t to_ticks);
BaseType_t app_context_receive(app_message_t *out, TickType_t to_ticks);

// I2C Multiplexer coordination functions
esp_err_t app_context_i2c_mux_select_channel(uint8_t channel, TickType_t timeout_ticks);
void app_context_i2c_mux_release(void);

#ifdef __cplusplus
}
#endif
