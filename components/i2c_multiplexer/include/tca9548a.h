#ifndef TCA9548A_H
#define TCA9548A_H

#include "i2c_bus.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

// TCA9548A I2C address (can be 0x70-0x77 depending on A0,A1,A2 pins)
#define TCA9548A_DEFAULT_ADDR   0x70

// TCA9548A channels (0-7)
#define TCA9548A_CHANNEL_0      0
#define TCA9548A_CHANNEL_1      1
#define TCA9548A_CHANNEL_2      2
#define TCA9548A_CHANNEL_3      3
#define TCA9548A_CHANNEL_4      4
#define TCA9548A_CHANNEL_5      5
#define TCA9548A_CHANNEL_6      6
#define TCA9548A_CHANNEL_7      7

// Special channels
#define TCA9548A_CHANNEL_NONE   0xFF  // Disable all channels
//
typedef struct {
    i2c_bus_device_handle_t device_handle;
    uint8_t current_channel;
    bool initialized;
} tca9548a_handle_t;

tca9548a_handle_t* tca9548_init(i2c_bus_handle_t bus_handle, uint8_t addr);
esp_err_t tca9548_select_channel(tca9548a_handle_t* handle, uint8_t channel);
esp_err_t tca9548_deinit(tca9548a_handle_t* handle);

#ifdef __cplusplus
}
#endif

#endif // TCA9548A_H
