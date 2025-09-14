#ifndef MPU9250_H
#define MPU9250_H

#include <i2c_bus.h>
#include <stdbool.h>
#include <stdint.h>

#define ADAP_ACC_COEF   0.002f
#define ADAP_GYRO_COEF  0.998f

#define MPU9250_PWR_MGMT_1           0x6B

#define MPU9250_CONFIG               0x1A
#define MPU9250_GYRO_CONFIG          0x1B
#define MPU9250_ACCEL_CONFIG         0x1C
#define MPU9250_ACCEL_CONFIG2        0x1D

#define MPU9250_ACCEL_XOUT_H         0x3B

typedef struct {
    float x;
    float y;
    float z;
} mpu9250_3d_t;

typedef struct {
  i2c_bus_device_handle_t device_handle;

  mpu9250_3d_t angles;
  mpu9250_3d_t gyroAngles;
  mpu9250_3d_t gyro;
  mpu9250_3d_t accel;
  mpu9250_3d_t mag;

  mpu9250_3d_t gyro_bias;

  float _interval;
  int64_t _preInterval;

  bool initialized;

} mpu9250_handle_t;

mpu9250_handle_t* mpu9250_init(i2c_bus_device_handle_t bus_handle, uint8_t addr);
esp_err_t mpu9250_begin(mpu9250_handle_t* handle, bool calibrate);
esp_err_t mpu9250_update(mpu9250_handle_t* handle);
esp_err_t mpu9250_deinit(mpu9250_handle_t* handle);

#endif //MPU9250_H
