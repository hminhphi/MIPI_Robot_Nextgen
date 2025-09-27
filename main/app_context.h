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
    APP_EVENT_BIT_MULTIPLEXER_READY = (1 << 1),
    APP_EVENT_BIT_WIFI_CONNECTED = (1 << 2),
    APP_EVENT_BIT_DISPLAY_READY = (1 << 3),
    APP_EVENT_BIT_IMU_READY    = (1 << 4),
    APP_EVENT_BIT_BLDC_READY    = (1 << 5),
    APP_EVENT_BIT_ROBOT_READY   = (1 << 7),
    APP_EVENT_BIT_MOTOR_FAULT  = (1 << 8),
    APP_EVENT_BIT_VOICE_WAKE   = (1 << 9),
    APP_EVENT_BIT_COMMAND_RX   = (1 << 10),
} app_event_bits_t;

// High-level robot states
typedef enum {
    ROBOT_STATE_INIT = 0,
    ROBOT_STATE_INIT_I2C,
    ROBOT_STATE_INIT_FOC,
    ROBOT_STATE_READY,
    ROBOT_STATE_BALANCING,
    ROBOT_STATE_ERROR
} robot_state_t;

// Message types exchanged across tasks
typedef enum {
    APP_MSG_NONE = 0,
    APP_MSG_COMMAND,         // commander/voice -> robot/servo
    APP_MSG_SERVO_SET,       // servo control
    APP_MSG_ROBOT_STATE,     // robot -> display/monitor/led
    APP_MSG_LED_SET,         // set LED effect/state
    APP_MSG_DISPLAY_UPDATE,  // request display refresh
    APP_MSG_VOICE_EVENT      // voice wake / recognized
} app_message_type_t;

typedef enum {
  DISPLAY_MSG_ROBOT_INIT = 0,
  DISPLAY_MSG_ROBOT_INIT_IMU,
  DISPLAY_MSG_ROBOT_INIT_FOC,
  DISPLAY_MSG_ROBOT_READY,
  DISPLAY_MSG_ROBOT_BALANCING,
  DISPLAY_MSG_ROBOT_STOP,
  DISPLAY_MSG_ROBOT_IMU_FAULT,
  DISPLAY_MSG_ROBOT_FOC_FAULT,
  DISPLAY_MSG_ROBOT_NA,
} display_msg_t;

typedef struct {
    app_message_type_t type;
    uint32_t code;          // command or status code
    float fargs[4];         // numeric arguments
    uint32_t uargs[2];
    void *ptr;              // optional data pointer
} app_message_t;

typedef struct {
    EventGroupHandle_t event_group;
    QueueHandle_t main_queue;       // central message bus
    QueueHandle_t command_queue;    // raw commands from commander/voice
    // Shared I2C resources
    i2c_bus_handle_t i2c_bus;
    tca9548a_handle_t *i2c_mux;
    // State snapshots
    uint32_t led_state;
    uint32_t servo_state;
    // IMU data cache (simplified)
    float imu_angles[3];
    float imu_rates[3];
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
