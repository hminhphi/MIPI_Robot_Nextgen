#pragma once

#include <stdint.h>

#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "i2c_bus.h"

#define BNO08X_DEFAULT_ADDRESS 0x4A
#define BNO08X_I2C_BUFFER_LENGTH 32
#define BNO08X_MAX_PACKET_SIZE 128

// Communication channels
constexpr uint8_t BNO08X_CHANNEL_COMMAND = 0;
constexpr uint8_t BNO08X_CHANNEL_EXECUTABLE = 1;
constexpr uint8_t BNO08X_CHANNEL_CONTROL = 2;
constexpr uint8_t BNO08X_CHANNEL_REPORTS = 3;
constexpr uint8_t BNO08X_CHANNEL_GYRO = 5;

// SHTP reports
constexpr uint8_t BNO08X_SHTP_REPORT_COMMAND_RESPONSE = 0xF1;
constexpr uint8_t BNO08X_SHTP_REPORT_COMMAND_REQUEST = 0xF2;
constexpr uint8_t BNO08X_SHTP_REPORT_FRS_READ_RESPONSE = 0xF3;
constexpr uint8_t BNO08X_SHTP_REPORT_PRODUCT_ID_RESPONSE = 0xF8;
constexpr uint8_t BNO08X_SHTP_REPORT_PRODUCT_ID_REQUEST = 0xF9;
constexpr uint8_t BNO08X_SHTP_REPORT_BASE_TIMESTAMP = 0xFB;
constexpr uint8_t BNO08X_SHTP_REPORT_SET_FEATURE_COMMAND = 0xFD;

// Sensor report IDs
constexpr uint8_t BNO08X_SENSOR_REPORTID_ACCELEROMETER = 0x01;
constexpr uint8_t BNO08X_SENSOR_REPORTID_GYROSCOPE = 0x02;
constexpr uint8_t BNO08X_SENSOR_REPORTID_MAGNETIC_FIELD = 0x03;
constexpr uint8_t BNO08X_SENSOR_REPORTID_LINEAR_ACCELERATION = 0x04;
constexpr uint8_t BNO08X_SENSOR_REPORTID_ROTATION_VECTOR = 0x05;
constexpr uint8_t BNO08X_SENSOR_REPORTID_GAME_ROTATION_VECTOR = 0x08;
constexpr uint8_t BNO08X_SENSOR_REPORTID_GYRO_INTEGRATED_RV = 0x2A;

// Reset notification
constexpr uint8_t BNO08X_EXECUTABLE_RESET_COMPLETE = 0x01;

class BNO08x {
public:
    explicit BNO08x(i2c_bus_handle_t bus);
    ~BNO08x();

    esp_err_t begin(uint8_t address = BNO08X_DEFAULT_ADDRESS, gpio_num_t reset_pin = GPIO_NUM_NC);
    esp_err_t enableDefaultReports(uint16_t interval_ms = 5);

    /**
     * @brief Pump the SHTP channel and update cached readings.
     *
     * @return true if at least one sensor report updated the cached values.
     */
    bool poll();

    void getEuler(float &roll, float &pitch, float &yaw) const;
    void getQuaternion(float &i, float &j, float &k, float &real) const;
    void getGyro(float &x, float &y, float &z) const;
    void getAccel(float &x, float &y, float &z) const;

    bool wasReset();

private:
    esp_err_t softReset();
    bool receivePacket();
    uint16_t getReadings();
    uint16_t parseInputReport();
    void handleControlPacket();
    esp_err_t setFeatureCommand(uint8_t report_id, uint32_t interval_us);
    bool sendPacket(uint8_t channel_number, uint8_t data_length);
    bool getData(uint16_t bytes_remaining);
    float qToFloat(int16_t fixed_point_value, uint8_t q_point) const;
    void updateEuler();

private:
    i2c_bus_handle_t _bus;
    i2c_bus_device_handle_t _device;
    uint8_t _device_address;
    gpio_num_t _reset_pin;

    uint8_t _shtp_header[4];
    uint8_t _shtp_data[BNO08X_MAX_PACKET_SIZE];
    uint8_t _sequence_number[6];
    uint8_t _command_seq_number;

    bool _has_reset;

    // Raw sensor values
    uint16_t _raw_quat_i;
    uint16_t _raw_quat_j;
    uint16_t _raw_quat_k;
    uint16_t _raw_quat_real;
    uint16_t _raw_quat_accuracy;
    uint16_t _raw_gyro_x;
    uint16_t _raw_gyro_y;
    uint16_t _raw_gyro_z;
    uint16_t _raw_accel_x;
    uint16_t _raw_accel_y;
    uint16_t _raw_accel_z;

    // Cached floats
    float _roll;
    float _pitch;
    float _yaw;

    // Q factors
    int16_t _rotation_vector_q1;
    int16_t _rotation_vector_accuracy_q1;
    int16_t _accelerometer_q1;
    int16_t _gyro_q1;
};
