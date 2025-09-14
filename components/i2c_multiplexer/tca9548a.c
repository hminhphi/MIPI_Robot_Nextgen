#include "tca9548a.h"
#include "esp_err.h"
#include "esp_log.h"
#include "i2c_bus.h"
#include <stdlib.h>
#include <string.h>

static const char *TAG = "TCA9548A";

tca9548a_handle_t *tca9548_init(i2c_bus_handle_t bus_handle, uint8_t addr) {
  if (!bus_handle) {
    ESP_LOGE(TAG, "Invalid I2C bus handle");
    return NULL;
  }

  tca9548a_handle_t *handle =
      (tca9548a_handle_t *)malloc(sizeof(tca9548a_handle_t));
  if (!handle) {
    ESP_LOGE(TAG, "Failed to allocate memory for handle");
    return NULL;
  }

  memset(handle, 0, sizeof(tca9548a_handle_t));
  handle->current_channel = TCA9548A_CHANNEL_NONE;
  handle->device_handle = i2c_bus_device_create(bus_handle, addr, 0);
  if (!handle->device_handle) {
    ESP_LOGE(TAG, "Failed to create device handle");
    return NULL;
  }

  // Test communication by writing to disable all channels (send 0x00)
  uint8_t test_byte = 0x00;
  esp_err_t ret = i2c_bus_write_bytes(handle->device_handle, NULL_I2C_MEM_ADDR,
                                      1, &test_byte);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to communicate with TCA9548A at address 0x%02X: %s",
             addr, esp_err_to_name(ret));
    i2c_bus_device_delete(&handle->device_handle);
    free(handle);
    return NULL;
  }

  handle->initialized = true;

  return handle;
}

esp_err_t tca9548_select_channel(tca9548a_handle_t *handle, uint8_t channel) {
  if (!handle || !handle->device_handle || !handle->initialized) {
    ESP_LOGE(TAG, "Device not initialized");
    return ESP_FAIL;
  }

  uint8_t channel_byte;

  if (channel == TCA9548A_CHANNEL_NONE) {
    channel_byte = 0x00;
  } else if (channel <= 7) {
    channel_byte = 1 << channel;
  } else {
    ESP_LOGE(TAG, "Invalid channel: %d (must be 0-7 or TCA9548A_CHANNEL_NONE)",
             channel);
    return ESP_ERR_INVALID_ARG;
  }

  esp_err_t ret = i2c_bus_write_bytes(handle->device_handle, NULL_I2C_MEM_ADDR,
                                      1, &channel_byte);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to select channel %d: %s", channel,
             esp_err_to_name(ret));
    return ret;
  }

  handle->current_channel = channel;

  return ESP_OK;
}

esp_err_t tca9548_deinit(tca9548a_handle_t* handle) { 

  if (!handle || !handle->device_handle || !handle->initialized) {
    ESP_LOGE(TAG, "Device not initialized");
    return ESP_FAIL;
  }

  i2c_bus_device_delete(handle->device_handle);
  handle->initialized = false;

  return ESP_OK; 
}
