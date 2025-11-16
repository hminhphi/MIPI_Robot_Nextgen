#include "bno08x.h"

#include "esp_check.h"
#include "esp_log.h"

#include <math.h>
#include <string.h>

static const char *TAG = "BNO08x";

BNO08x::BNO08x(i2c_bus_handle_t bus)
    : _bus(bus), _device(nullptr), _device_address(BNO08X_DEFAULT_ADDRESS),
      _reset_pin(GPIO_NUM_NC), _sequence_number{0}, _command_seq_number(0),
      _has_reset(false), _raw_quat_i(0), _raw_quat_j(0), _raw_quat_k(0),
      _raw_quat_real(0), _raw_quat_accuracy(0), _raw_gyro_x(0),
      _raw_gyro_y(0), _raw_gyro_z(0), _raw_accel_x(0), _raw_accel_y(0),
      _raw_accel_z(0), _roll(0.0f), _pitch(0.0f), _yaw(0.0f),
      _rotation_vector_q1(14), _rotation_vector_accuracy_q1(12),
      _accelerometer_q1(8), _gyro_q1(9) {
    memset(_shtp_header, 0, sizeof(_shtp_header));
    memset(_shtp_data, 0, sizeof(_shtp_data));
}

BNO08x::~BNO08x() {
    if (_device) {
        i2c_bus_device_delete(&_device);
    }
}

esp_err_t BNO08x::begin(uint8_t address, gpio_num_t reset_pin) {
    _device_address = address;
    _reset_pin = reset_pin;

    if (_device) {
        i2c_bus_device_delete(&_device);
    }

    _device = i2c_bus_device_create(_bus, _device_address, 400000);
    if (_device == nullptr) {
        ESP_LOGE(TAG, "Failed to create i2c device handle");
        return ESP_ERR_NO_MEM;
    }

    if (_reset_pin != GPIO_NUM_NC) {
        gpio_config_t io_conf = {
            .pin_bit_mask = BIT64(_reset_pin),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        ESP_RETURN_ON_ERROR(gpio_config(&io_conf), TAG, "gpio config failed");
        gpio_set_level(_reset_pin, 1);
    }

    ESP_RETURN_ON_ERROR(softReset(), TAG, "soft reset failed");

    // Request product ID to validate communication
    _shtp_data[0] = BNO08X_SHTP_REPORT_PRODUCT_ID_REQUEST;
    _shtp_data[1] = 0;
    if (!sendPacket(BNO08X_CHANNEL_CONTROL, 2)) {
        ESP_LOGE(TAG, "Failed to request product id");
        return ESP_FAIL;
    }

    // Wait for response packet
    const TickType_t start = xTaskGetTickCount();
    while ((xTaskGetTickCount() - start) < pdMS_TO_TICKS(200)) {
        if (receivePacket() &&
            _shtp_header[2] == BNO08X_CHANNEL_CONTROL &&
            _shtp_data[0] == BNO08X_SHTP_REPORT_PRODUCT_ID_RESPONSE) {
            ESP_LOGI(TAG, "BNO08x product ID ok");
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }

    ESP_LOGE(TAG, "Timed out waiting for product id response");
    return ESP_ERR_TIMEOUT;
}

esp_err_t BNO08x::enableDefaultReports(uint16_t interval_ms) {
    uint32_t interval_us = interval_ms * 1000U;
    esp_err_t err = setFeatureCommand(BNO08X_SENSOR_REPORTID_ROTATION_VECTOR, interval_us);
    if (err != ESP_OK) {
        return err;
    }
    err = setFeatureCommand(BNO08X_SENSOR_REPORTID_GYROSCOPE, interval_us);
    if (err != ESP_OK) {
        return err;
    }
    err = setFeatureCommand(BNO08X_SENSOR_REPORTID_ACCELEROMETER, interval_us);
    return err;
}

bool BNO08x::poll() {
    bool updated = false;

    for (int attempt = 0; attempt < 4; ++attempt) {
        if (!receivePacket()) {
            break;
        }

        switch (_shtp_header[2]) {
        case BNO08X_CHANNEL_REPORTS:
            if (_shtp_data[0] == BNO08X_SHTP_REPORT_BASE_TIMESTAMP) {
                updated |= (getReadings() != 0);
            }
            break;
        case BNO08X_CHANNEL_GYRO:
            updated |= (parseInputReport() != 0);
            break;
        case BNO08X_CHANNEL_CONTROL:
        case BNO08X_CHANNEL_COMMAND:
            handleControlPacket();
            break;
        default:
            break;
        }
    }

    if (updated) {
        updateEuler();
    }
    return updated;
}

void BNO08x::getEuler(float &roll, float &pitch, float &yaw) const {
    roll = _roll;
    pitch = _pitch;
    yaw = _yaw;
}

void BNO08x::getQuaternion(float &i, float &j, float &k, float &real) const {
    i = qToFloat(static_cast<int16_t>(_raw_quat_i), _rotation_vector_q1);
    j = qToFloat(static_cast<int16_t>(_raw_quat_j), _rotation_vector_q1);
    k = qToFloat(static_cast<int16_t>(_raw_quat_k), _rotation_vector_q1);
    real = qToFloat(static_cast<int16_t>(_raw_quat_real), _rotation_vector_q1);
}

void BNO08x::getGyro(float &x, float &y, float &z) const {
    x = qToFloat(static_cast<int16_t>(_raw_gyro_x), _gyro_q1);
    y = qToFloat(static_cast<int16_t>(_raw_gyro_y), _gyro_q1);
    z = qToFloat(static_cast<int16_t>(_raw_gyro_z), _gyro_q1);
}

void BNO08x::getAccel(float &x, float &y, float &z) const {
    x = qToFloat(static_cast<int16_t>(_raw_accel_x), _accelerometer_q1);
    y = qToFloat(static_cast<int16_t>(_raw_accel_y), _accelerometer_q1);
    z = qToFloat(static_cast<int16_t>(_raw_accel_z), _accelerometer_q1);
}

bool BNO08x::wasReset() {
    bool reset = _has_reset;
    _has_reset = false;
    return reset;
}

esp_err_t BNO08x::softReset() {
    if (_reset_pin != GPIO_NUM_NC) {
        gpio_set_level(_reset_pin, 0);
        vTaskDelay(pdMS_TO_TICKS(2));
        gpio_set_level(_reset_pin, 1);
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    _shtp_data[0] = 1; // reset command
    if (!sendPacket(BNO08X_CHANNEL_EXECUTABLE, 1)) {
        ESP_LOGE(TAG, "Failed to send software reset");
        return ESP_FAIL;
    }

    vTaskDelay(pdMS_TO_TICKS(50));

    // Flush any pending packets
    for (int i = 0; i < 5; ++i) {
        if (!receivePacket()) {
            break;
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }

    return ESP_OK;
}

uint16_t BNO08x::getReadings() {
    if (_shtp_header[2] == BNO08X_CHANNEL_REPORTS &&
        _shtp_data[0] == 0xFB) {
        return parseInputReport();
    }
    return 0;
}

uint16_t BNO08x::parseInputReport() {
    if (_shtp_header[2] == BNO08X_CHANNEL_GYRO) {
        _raw_quat_i = static_cast<uint16_t>(_shtp_data[1] << 8) | _shtp_data[0];
        _raw_quat_j = static_cast<uint16_t>(_shtp_data[3] << 8) | _shtp_data[2];
        _raw_quat_k = static_cast<uint16_t>(_shtp_data[5] << 8) | _shtp_data[4];
        _raw_quat_real = static_cast<uint16_t>(_shtp_data[7] << 8) | _shtp_data[6];
        _raw_gyro_x = static_cast<uint16_t>(_shtp_data[9] << 8) | _shtp_data[8];
        _raw_gyro_y = static_cast<uint16_t>(_shtp_data[11] << 8) | _shtp_data[10];
        _raw_gyro_z = static_cast<uint16_t>(_shtp_data[13] << 8) | _shtp_data[12];
        return BNO08X_SENSOR_REPORTID_GYRO_INTEGRATED_RV;
    }

    uint16_t data_length = (static_cast<uint16_t>(_shtp_header[1]) << 8) | _shtp_header[0];
    data_length &= ~(1 << 15);
    if (data_length < 4) {
        return 0;
    }
    data_length -= 4;

    uint8_t report_id = _shtp_data[5];
    uint16_t data1 = static_cast<uint16_t>(_shtp_data[9] << 8) | _shtp_data[8];
    uint16_t data2 = static_cast<uint16_t>(_shtp_data[11] << 8) | _shtp_data[10];
    uint16_t data3 = static_cast<uint16_t>(_shtp_data[13] << 8) | _shtp_data[12];
    uint16_t data4 = 0;

    if (data_length - 5 > 9) {
        data4 = static_cast<uint16_t>(_shtp_data[15] << 8) | _shtp_data[14];
    }

    switch (report_id) {
    case BNO08X_SENSOR_REPORTID_ROTATION_VECTOR:
        _raw_quat_i = data1;
        _raw_quat_j = data2;
        _raw_quat_k = data3;
        _raw_quat_real = data4;
        break;
    case BNO08X_SENSOR_REPORTID_GYROSCOPE:
        _raw_gyro_x = data1;
        _raw_gyro_y = data2;
        _raw_gyro_z = data3;
        break;
    case BNO08X_SENSOR_REPORTID_ACCELEROMETER:
    case BNO08X_SENSOR_REPORTID_LINEAR_ACCELERATION:
        _raw_accel_x = data1;
        _raw_accel_y = data2;
        _raw_accel_z = data3;
        break;
    case BNO08X_SENSOR_REPORTID_GYRO_INTEGRATED_RV:
        _raw_quat_i = static_cast<uint16_t>(_shtp_data[1] << 8) | _shtp_data[0];
        _raw_quat_j = static_cast<uint16_t>(_shtp_data[3] << 8) | _shtp_data[2];
        _raw_quat_k = static_cast<uint16_t>(_shtp_data[5] << 8) | _shtp_data[4];
        _raw_quat_real = static_cast<uint16_t>(_shtp_data[7] << 8) | _shtp_data[6];
        break;
    default:
        break;
    }

    return report_id;
}

void BNO08x::handleControlPacket() {
    switch (_shtp_data[0]) {
    case BNO08X_SHTP_REPORT_COMMAND_RESPONSE: {
        uint8_t command = _shtp_data[2];
        ESP_LOGD(TAG, "Command response: 0x%02X", command);
        break;
    }
    case BNO08X_SHTP_REPORT_FRS_READ_RESPONSE:
    case BNO08X_SHTP_REPORT_PRODUCT_ID_RESPONSE:
        // No action needed beyond logging for now
        ESP_LOGD(TAG, "Control packet 0x%02X", _shtp_data[0]);
        break;
    default:
        break;
    }
}

esp_err_t BNO08x::setFeatureCommand(uint8_t report_id, uint32_t interval_us) {
    memset(_shtp_data, 0, 17);
    _shtp_data[0] = BNO08X_SHTP_REPORT_SET_FEATURE_COMMAND;
    _shtp_data[1] = report_id;
    _shtp_data[5] = static_cast<uint8_t>(interval_us & 0xFF);
    _shtp_data[6] = static_cast<uint8_t>((interval_us >> 8) & 0xFF);
    _shtp_data[7] = static_cast<uint8_t>((interval_us >> 16) & 0xFF);
    _shtp_data[8] = static_cast<uint8_t>((interval_us >> 24) & 0xFF);
    return sendPacket(BNO08X_CHANNEL_CONTROL, 17) ? ESP_OK : ESP_FAIL;
}

bool BNO08x::sendPacket(uint8_t channel_number, uint8_t data_length) {
    if (data_length > BNO08X_MAX_PACKET_SIZE) {
        ESP_LOGE(TAG, "Packet too large: %u", data_length);
        return false;
    }

    uint16_t packet_len = static_cast<uint16_t>(data_length) + 4;
    uint8_t buffer[BNO08X_MAX_PACKET_SIZE + 4];
    buffer[0] = static_cast<uint8_t>(packet_len & 0xFF);
    buffer[1] = static_cast<uint8_t>(packet_len >> 8);
    buffer[2] = channel_number;
    buffer[3] = _sequence_number[channel_number]++;

    memcpy(buffer + 4, _shtp_data, data_length);

    esp_err_t err = i2c_bus_write_bytes(_device, NULL_I2C_MEM_ADDR, packet_len, buffer);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Failed to send packet: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

bool BNO08x::receivePacket() {
    if (_device == nullptr) {
        return false;
    }

    uint8_t header[4] = {0};
    esp_err_t err = i2c_bus_read_bytes(_device, NULL_I2C_MEM_ADDR, sizeof(header), header);
    if (err != ESP_OK) {
        return false;
    }

    if (header[0] == 0 && header[1] == 0 && header[2] == 0 && header[3] == 0) {
        return false;
    }

    memcpy(_shtp_header, header, sizeof(header));

    uint16_t data_length = (static_cast<uint16_t>(_shtp_header[1]) << 8) | _shtp_header[0];
    data_length &= ~(1 << 15);

    if (data_length < 4) {
        return false;
    }
    data_length -= 4;

    if (!getData(data_length)) {
        return false;
    }

    if (_shtp_header[2] == BNO08X_CHANNEL_EXECUTABLE &&
        _shtp_data[0] == BNO08X_EXECUTABLE_RESET_COMPLETE) {
        _has_reset = true;
    }

    return true;
}

bool BNO08x::getData(uint16_t bytes_remaining) {
    uint16_t data_spot = 0;
    while (bytes_remaining > 0) {
        uint16_t chunk = bytes_remaining;
        if (chunk > (BNO08X_I2C_BUFFER_LENGTH - 4)) {
            chunk = BNO08X_I2C_BUFFER_LENGTH - 4;
        }

        uint8_t buffer[BNO08X_I2C_BUFFER_LENGTH] = {0};
        uint16_t request = chunk + 4;
        esp_err_t err = i2c_bus_read_bytes(_device, NULL_I2C_MEM_ADDR, request, buffer);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to read chunk: %s", esp_err_to_name(err));
            return false;
        }

        for (uint16_t i = 0; i < chunk; ++i) {
            if (data_spot < BNO08X_MAX_PACKET_SIZE) {
                _shtp_data[data_spot++] = buffer[i + 4];
            }
        }

        bytes_remaining -= chunk;
    }
    return true;
}

float BNO08x::qToFloat(int16_t fixed_point_value, uint8_t q_point) const {
    return ldexpf(static_cast<float>(fixed_point_value), -q_point);
}

void BNO08x::updateEuler() {
    float i, j, k, real;
    getQuaternion(i, j, k, real);

    float norm = sqrtf(real * real + i * i + j * j + k * k);
    if (norm == 0.0f) {
        return;
    }
    real /= norm;
    i /= norm;
    j /= norm;
    k /= norm;

    float ysqr = j * j;

    float t0 = +2.0f * (real * i + j * k);
    float t1 = +1.0f - 2.0f * (i * i + ysqr);
    _roll = atan2f(t0, t1);

    float t2 = +2.0f * (real * j - k * i);
    t2 = fmaxf(fminf(t2, 1.0f), -1.0f);
    _pitch = asinf(t2);

    float t3 = +2.0f * (real * k + i * j);
    float t4 = +1.0f - 2.0f * (ysqr + k * k);
    _yaw = atan2f(t3, t4);
}
