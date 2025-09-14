#include "mpu9250.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "i2c_bus.h"
#include <esp_log.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>

static const char *TAG = "MPU9250";

const float ACCEL_SCALE = 2.0f / 32768.0f * 9.80665f;
const float GYRO_SCALE = 250.0f / 32768.0f * M_PI / 180.0f;
const float MAG_SCALE = 4912.0f / 32760.0f;

mpu9250_handle_t *mpu9250_init(i2c_bus_device_handle_t bus_handle,
                               uint8_t addr) {
  if (!bus_handle) {
    ESP_LOGE(TAG, "Invalid I2C bus handle");
    return NULL;
  }

  mpu9250_handle_t *handle =
      (mpu9250_handle_t *)malloc(sizeof(mpu9250_handle_t));
  if (!handle) {
    ESP_LOGE(TAG, "Failed to allocate mpu9250");
    return NULL;
  }

  handle->device_handle = i2c_bus_device_create(bus_handle, addr, 0);
  if (!handle->device_handle) {
    ESP_LOGE(TAG, "Failed to create i2c device");
    return NULL;
  }

  handle->angles = (mpu9250_3d_t){0.0f, 0.0f, 0.0f};
  handle->gyroAngles = (mpu9250_3d_t){0.0f, 0.0f, 0.0f};
  handle->accel = (mpu9250_3d_t){0.0f, 0.0f, 0.0f};
  handle->gyro = (mpu9250_3d_t){0.0f, 0.0f, 0.0f};
  handle->mag = (mpu9250_3d_t){0.0f, 0.0f, 0.0f};
  handle->gyro_bias = (mpu9250_3d_t){0.0f, 0.0f, 0.0f};
  handle->initialized = true;

  return handle;
}

esp_err_t mpu9250_begin(mpu9250_handle_t *handle, bool calibrate) {
  ESP_LOGI(TAG, "Initializing MPU9250...");
  if (!handle || !handle->initialized || !handle->device_handle) {
    ESP_LOGE(TAG, "MPU9250 not initialized");
    return ESP_FAIL;
  }

  esp_err_t ret;

  // Reset mpu
  ret = i2c_bus_write_bytes(handle->device_handle, MPU9250_PWR_MGMT_1, 1,
                            (uint8_t[]){0x80});
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to reset MPU9250");
    return ret;
  }

  vTaskDelay(100 / portTICK_PERIOD_MS);

  // Wakeup mpu
  ret = i2c_bus_write_bytes(handle->device_handle, MPU9250_PWR_MGMT_1, 1,
                            (uint8_t[]){0x01});
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to wakeup MPU9250");
    return ret;
  }

  // CONFIG ACCEL

  // Set accelerometer full scale range to ±2g
  ret = i2c_bus_write_bytes(handle->device_handle, MPU9250_ACCEL_CONFIG, 1,
                            (uint8_t[]){0x00});
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to configure accelerometer");
    return ret;
  }
  // Set accelerometer bandwidth to 41 Hz
  ret = i2c_bus_write_bytes(handle->device_handle, MPU9250_ACCEL_CONFIG2, 1,
                            (uint8_t[]){0x03});
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to configure accelerometer bandwidth");
    return ret;
  }

  // CONFIG GYRO

  // Set accelerometer full scale range to ±2g
  ret = i2c_bus_write_bytes(handle->device_handle, MPU9250_GYRO_CONFIG, 1,
                            (uint8_t[]){0x00});
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to configure gyro");
    return ret;
  }
  // Set accelerometer bandwidth to 41 Hz
  ret = i2c_bus_write_bytes(handle->device_handle, MPU9250_CONFIG, 1,
                            (uint8_t[]){0x03});
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to configure gyro bandwidth");
    return ret;
  }

  ESP_LOGI(TAG, "MPU9250 initialization complete");

  if (calibrate) {
    float sumX = 0, sumY = 0, sumZ = 0;
    int samples = 1000;
    int validSamples = 0;
    for (int i = 0; i < samples; i++) {
      uint8_t buffer[6];
      esp_err_t ret = i2c_bus_read_bytes(handle->device_handle,
                                         MPU9250_ACCEL_XOUT_H, 6, buffer);
      if (ret == ESP_OK) {
        int16_t gx = (int16_t)((buffer[0] << 8) | buffer[1]);
        int16_t gy = (int16_t)((buffer[2] << 8) | buffer[3]);
        int16_t gz = (int16_t)((buffer[4] << 8) | buffer[5]);

        float gxf = (float)gx * GYRO_SCALE;
        float gyf = (float)gy * GYRO_SCALE;
        float gzf = (float)gz * GYRO_SCALE;

        // Only use stable samples
        if (fabsf(gxf) < 2.1f && fabsf(gyf) < 2.1f && fabsf(gzf) < 2.1f) {
          sumX += gxf;
          sumY += gyf;
          sumZ += gzf;
          validSamples++;
        }
      }
      vTaskDelay(2 / portTICK_PERIOD_MS);
    }
    if (validSamples > 0) {
      handle->gyro_bias.x = sumX / validSamples;
      handle->gyro_bias.y = sumY / validSamples;
      handle->gyro_bias.z = sumZ / validSamples;

      ESP_LOGI(TAG,
               "Gyroscope calibration complete: X=%.6f, Y=%.6f, Z=%.6f rad/s",
               handle->gyro_bias.x, handle->gyro_bias.y, handle->gyro_bias.z);
      return ESP_OK;
    } else {
      ESP_LOGE(TAG, "Gyroscope calibration failed - no stable samples");
      return ESP_ERR_INVALID_STATE;
    }
  }
  handle->_preInterval = esp_timer_get_time() / 1000;
  return ESP_OK;
}
esp_err_t mpu9250_update(mpu9250_handle_t *handle) {
  uint8_t buffer[14];
  esp_err_t ret = i2c_bus_read_bytes(handle->device_handle,
                                     MPU9250_ACCEL_XOUT_H, 14, buffer);

  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to read accelerometer/gyroscope data");
    return ret;
  }

  // Parse accelerometer data
  handle->accel.x =
      (float)((int16_t)((buffer[0] << 8) | buffer[1])) * ACCEL_SCALE;
  handle->accel.y =
      (float)((int16_t)((buffer[2] << 8) | buffer[3])) * ACCEL_SCALE;
  handle->accel.z =
      (float)((int16_t)((buffer[4] << 8) | buffer[5])) * ACCEL_SCALE;
  // Parse temperature data
  float _rawTemp = (int16_t)((buffer[6] << 8) | buffer[7]);
  // Parse gyroscope data
  handle->gyro.x =
      (float)((int16_t)((buffer[8] << 8) | buffer[9])) * GYRO_SCALE -
      handle->gyro_bias.x;
  handle->gyro.y =
      (float)((int16_t)((buffer[10] << 8) | buffer[11])) * GYRO_SCALE -
      handle->gyro_bias.y;
  handle->gyro.z =
      (float)((int16_t)((buffer[12] << 8) | buffer[13])) * GYRO_SCALE -
      handle->gyro_bias.z;

  // Process angles

  int64_t now = esp_timer_get_time() / 1000;
  handle->_interval = (now - handle->_preInterval) * 0.001f;

  if (handle->_interval > 0.1f)
    handle->_interval = 0.1f;
  if (handle->_interval < 0.0001f)
    handle->_interval = 0.0001f;

  mpu9250_3d_t angleAcc = (mpu9250_3d_t){0.0f, 0.0f, 0.0f};

  angleAcc.x =
      atan2f(handle->accel.y, sqrtf(handle->accel.x * handle->accel.x +
                                    handle->accel.z * handle->accel.z)) *
      180.0f / M_PI;
  angleAcc.y =
      atan2f(-handle->accel.x, sqrtf(handle->accel.y * handle->accel.y +
                                     handle->accel.z * handle->accel.z)) *
      180.0f / M_PI;

  float gyroXDeg = (handle->gyro.x * 180.0f / M_PI);
  float gyroYDeg = (handle->gyro.y * 180.0f / M_PI);
  float gyroZDeg = (handle->gyro.z * 180.0f / M_PI);

  handle->gyroAngles.x += gyroXDeg * handle->_interval;
  handle->gyroAngles.y += gyroYDeg * handle->_interval;
  handle->gyroAngles.z += gyroZDeg * handle->_interval;

  handle->angles.x =
      ADAP_GYRO_COEF * (handle->angles.x + gyroXDeg * handle->_interval) +
      ADAP_ACC_COEF * angleAcc.x;
  handle->angles.y =
      ADAP_GYRO_COEF * (handle->angles.y + gyroYDeg * handle->_interval) +
      ADAP_ACC_COEF * angleAcc.y;

  handle->angles.z = handle->gyroAngles.z;
  handle->_preInterval = now;

  return ESP_OK;
}
esp_err_t mpu9250_deinit(mpu9250_handle_t *handle) {
  if (handle->device_handle) {
    i2c_bus_device_delete(handle->device_handle);
  }
  return ESP_OK;
}
