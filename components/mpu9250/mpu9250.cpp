#include "mpu9250.h"
#include "esp_log.h"
#include "i2c_bus.h"
#include <math.h>
#include <cstring>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"

static const char *TAG = "MPU9250";

// MPU9250 register addresses
#define MPU9250_SELF_TEST_X_GYRO     0x00
#define MPU9250_SELF_TEST_Y_GYRO     0x01
#define MPU9250_SELF_TEST_Z_GYRO     0x02
#define MPU9250_SELF_TEST_X_ACCEL    0x0D
#define MPU9250_SELF_TEST_Y_ACCEL    0x0E
#define MPU9250_SELF_TEST_Z_ACCEL    0x0F
#define MPU9250_XG_OFFSET_H          0x13
#define MPU9250_XG_OFFSET_L          0x14
#define MPU9250_YG_OFFSET_H          0x15
#define MPU9250_YG_OFFSET_L          0x16
#define MPU9250_ZG_OFFSET_H          0x17
#define MPU9250_ZG_OFFSET_L          0x18
#define MPU9250_SMPLRT_DIV           0x19
#define MPU9250_CONFIG               0x1A
#define MPU9250_GYRO_CONFIG          0x1B
#define MPU9250_ACCEL_CONFIG         0x1C
#define MPU9250_ACCEL_CONFIG2        0x1D
#define MPU9250_LP_ACCEL_ODR         0x1E
#define MPU9250_WOM_THR              0x1F
#define MPU9250_FIFO_EN              0x23
#define MPU9250_I2C_MST_CTRL         0x24
#define MPU9250_I2C_SLV0_ADDR        0x25
#define MPU9250_I2C_SLV0_REG         0x26
#define MPU9250_I2C_SLV0_CTRL        0x27
#define MPU9250_I2C_SLV1_ADDR        0x28
#define MPU9250_I2C_SLV1_REG         0x29
#define MPU9250_I2C_SLV1_CTRL        0x2A
#define MPU9250_I2C_SLV2_ADDR        0x2B
#define MPU9250_I2C_SLV2_REG         0x2C
#define MPU9250_I2C_SLV2_CTRL        0x2D
#define MPU9250_I2C_SLV3_ADDR        0x2E
#define MPU9250_I2C_SLV3_REG         0x2F
#define MPU9250_I2C_SLV3_CTRL        0x30
#define MPU9250_I2C_SLV4_ADDR        0x31
#define MPU9250_I2C_SLV4_REG         0x32
#define MPU9250_I2C_SLV4_DO          0x33
#define MPU9250_I2C_SLV4_CTRL        0x34
#define MPU9250_I2C_SLV4_DI          0x35
#define MPU9250_I2C_MST_STATUS       0x36
#define MPU9250_INT_PIN_CFG          0x37
#define MPU9250_INT_ENABLE           0x38
#define MPU9250_INT_STATUS           0x3A
#define MPU9250_ACCEL_XOUT_H         0x3B
#define MPU9250_ACCEL_XOUT_L         0x3C
#define MPU9250_ACCEL_YOUT_H         0x3D
#define MPU9250_ACCEL_YOUT_L         0x3E
#define MPU9250_ACCEL_ZOUT_H         0x3F
#define MPU9250_ACCEL_ZOUT_L         0x40
#define MPU9250_TEMP_OUT_H           0x41
#define MPU9250_TEMP_OUT_L           0x42
#define MPU9250_GYRO_XOUT_H          0x43
#define MPU9250_GYRO_XOUT_L          0x44
#define MPU9250_GYRO_YOUT_H          0x45
#define MPU9250_GYRO_YOUT_L          0x46
#define MPU9250_GYRO_ZOUT_H          0x47
#define MPU9250_GYRO_ZOUT_L          0x48
#define MPU9250_EXT_SENS_DATA_00     0x49
#define MPU9250_EXT_SENS_DATA_01     0x4A
#define MPU9250_EXT_SENS_DATA_02     0x4B
#define MPU9250_EXT_SENS_DATA_03     0x4C
#define MPU9250_EXT_SENS_DATA_04     0x4D
#define MPU9250_EXT_SENS_DATA_05     0x4E
#define MPU9250_EXT_SENS_DATA_06     0x4F
#define MPU9250_EXT_SENS_DATA_07     0x50
#define MPU9250_EXT_SENS_DATA_08     0x51
#define MPU9250_EXT_SENS_DATA_09     0x52
#define MPU9250_EXT_SENS_DATA_10     0x53
#define MPU9250_EXT_SENS_DATA_11     0x54
#define MPU9250_EXT_SENS_DATA_12     0x55
#define MPU9250_EXT_SENS_DATA_13     0x56
#define MPU9250_EXT_SENS_DATA_14     0x57
#define MPU9250_EXT_SENS_DATA_15     0x58
#define MPU9250_EXT_SENS_DATA_16     0x59
#define MPU9250_EXT_SENS_DATA_17     0x5A
#define MPU9250_EXT_SENS_DATA_18     0x5B
#define MPU9250_EXT_SENS_DATA_19     0x5C
#define MPU9250_EXT_SENS_DATA_20     0x5D
#define MPU9250_EXT_SENS_DATA_21     0x5E
#define MPU9250_EXT_SENS_DATA_22     0x5F
#define MPU9250_EXT_SENS_DATA_23     0x60
#define MPU9250_I2C_SLV0_DO          0x63
#define MPU9250_I2C_SLV1_DO          0x64
#define MPU9250_I2C_SLV2_DO          0x65
#define MPU9250_I2C_SLV3_DO          0x66
#define MPU9250_I2C_MST_DELAY_CTRL   0x67
#define MPU9250_SIGNAL_PATH_RESET    0x68
#define MPU9250_MOT_DETECT_CTRL      0x69
#define MPU9250_USER_CTRL            0x6A
#define MPU9250_PWR_MGMT_1           0x6B
#define MPU9250_PWR_MGMT_2           0x6C
#define MPU9250_FIFO_COUNTH          0x72
#define MPU9250_FIFO_COUNTL          0x73
#define MPU9250_FIFO_R_W             0x74
#define MPU9250_WHO_AM_I             0x75

// AK8963 (Magnetometer) registers
#define AK8963_ADDR                  0x0C
#define AK8963_WHO_AM_I              0x00
#define AK8963_INFO                  0x01
#define AK8963_ST1                   0x02
#define AK8963_XOUT_L                0x03
#define AK8963_XOUT_H                0x04
#define AK8963_YOUT_L                0x05
#define AK8963_YOUT_H                0x06
#define AK8963_ZOUT_L                0x07
#define AK8963_ZOUT_H                0x08
#define AK8963_ST2                   0x09
#define AK8963_CNTL1                 0x0A
#define AK8963_CNTL2                 0x0B
#define AK8963_ASTC                  0x0C
#define AK8963_I2CDIS                0x0F
#define AK8963_ASAX                  0x10
#define AK8963_ASAY                  0x11
#define AK8963_ASAZ                  0x12

// Accelerometer offset registers
#define MPU9250_XA_OFFSET_H          0x77
#define MPU9250_XA_OFFSET_L          0x78
#define MPU9250_YA_OFFSET_H          0x7A
#define MPU9250_YA_OFFSET_L          0x7B
#define MPU9250_ZA_OFFSET_H          0x7D
#define MPU9250_ZA_OFFSET_L          0x7E

// Calibration constants (from hideakitai/MPU9250)
#define CALIB_ACCEL_SENSITIVITY      16384  // LSB/g for ±2g range
#define CALIB_GYRO_SENSITIVITY       131    // LSB/deg/s for ±250dps range

MPU9250::MPU9250(i2c_bus_handle_t bus_handle)
{
    _bus_handle=bus_handle;
    _device_handle = i2c_bus_device_create(_bus_handle, 0x68, 0);
    _mag_device_handle = NULL;
    
    // Initialize variables
    _accCoef = 0.02f;
    _gyroCoef = 0.98f;
    
    // Set default scale factors
    _accelScale = 2.0f / 32768.0f * 9.80665f; // ±2g range in m/s²
    _gyroScale = 250.0f / 32768.0f * M_PI / 180.0f; // ±250 dps range in rad/s
    _magScale = 4912.0f / 32760.0f; // ±4912 µT range
    
    // Initialize calibration values
    _gyroBiasX = _gyroBiasY = _gyroBiasZ = 0.0f;
    _accelBiasX = _accelBiasY = _accelBiasZ = 0.0f;
    _magBiasX = _magBiasY = _magBiasZ = 0.0f;
    _magScaleFactorX = _magScaleFactorY = _magScaleFactorZ = 1.0f;
    _magSensitivityX = _magSensitivityY = _magSensitivityZ = 1.0f;
    
    // Initialize runtime calibration variables
    _runtimeGyroBiasZ = 0.0f;
    _stationaryCount = 0;
    
    // Initialize angles
    _angleX = _angleY = _angleZ = 0.0f;
    _angleAccX = _angleAccY = 0.0f;
    _angleGyroX = _angleGyroY = _angleGyroZ = 0.0f;
    
    // Initialize sensor data
    _rawAccelX = _rawAccelY = _rawAccelZ = 0;
    _rawGyroX = _rawGyroY = _rawGyroZ = 0;
    _rawMagX = _rawMagY = _rawMagZ = 0;
    _rawTemp = 0;
    
    _accelX = _accelY = _accelZ = 0.0f;
    _gyroX = _gyroY = _gyroZ = 0.0f;
    _magX = _magY = _magZ = 0.0f;
    _temperature = 0.0f;
    
    _deviceType = 0x00; // Will be set during begin()
    
    _preInterval = 0;
    _interval = 0.0f;
}

esp_err_t MPU9250::begin() {
    ESP_LOGI(TAG, "Initializing MPU9250...");
    
    // First, reset device properly (following hideakitai approach)
    esp_err_t ret = writeByte(MPU9250_PWR_MGMT_1, 0x80); // Reset device
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to reset MPU9250");
        return ret;
    }
    vTaskDelay(100 / portTICK_PERIOD_MS); // Wait for reset
    
    // Wake up device and select best clock source (PLL with gyro reference)
    ret = writeByte(MPU9250_PWR_MGMT_1, 0x01); // Clock source = PLL with X-axis gyroscope reference
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set clock source");
        return ret;
    }
    vTaskDelay(200 / portTICK_PERIOD_MS); // Wait for clock to stabilize
    
    // Disable power management 2 (enable all sensors)
    ret = writeByte(MPU9250_PWR_MGMT_2, 0x00);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure power management 2");
        return ret;
    }
    vTaskDelay(100 / portTICK_PERIOD_MS);
    
    // Check WHO_AM_I register
    uint8_t whoAmI = readByte(MPU9250_WHO_AM_I);
    if (whoAmI != 0x71 && whoAmI != 0x70 && whoAmI != 0x68) {
        ESP_LOGE(TAG, "MPU9250/MPU6050 WHO_AM_I check failed: 0x%02X", whoAmI);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "IMU WHO_AM_I: 0x%02X %s", whoAmI, 
             (whoAmI == 0x71) ? "(MPU9250)" : 
             (whoAmI == 0x70) ? "(MPU9250/MPU6500)" : "(MPU6050)");
    
    // Store device type for later use
    _deviceType = whoAmI;
    
    // Configure sample rate and low-pass filter (following hideakitai)
    ret = configureSampleRateAndFilter();
    if (ret != ESP_OK) return ret;
    
    // Configure accelerometer, gyroscope, and magnetometer
    ret = configureAccel();
    if (ret != ESP_OK) return ret;
    
    ret = configureGyro();
    if (ret != ESP_OK) return ret;
    
    // Configure interrupts and bypass for magnetometer access
    ret = configureInterrupts();
    if (ret != ESP_OK) return ret;
    
    // Only configure magnetometer for MPU9250 (not MPU6050/6500)
    if (_deviceType == 0x71) {
        ret = configureMag();
        if (ret != ESP_OK) {
            ESP_LOGW(TAG, "Magnetometer initialization failed, continuing without mag data");
        }
    } else {
        ESP_LOGI(TAG, "MPU6050/6500 detected - magnetometer not available");
        // Set magnetometer values to zero for MPU6050
        _magX = _magY = _magZ = 0.0f;
    }
    
    // Initialize timing
    _preInterval = esp_timer_get_time() / 1000;
    
    ESP_LOGI(TAG, "MPU9250 initialization complete");
    return ESP_OK;
}

esp_err_t MPU9250::configureSampleRateAndFilter() {
    // Configure gyroscope and thermometer low-pass filter
    // GYRO_DLPF_CFG = 3 (41 Hz bandwidth, 5.9 ms delay) - from hideakitai default
    esp_err_t ret = writeByte(MPU9250_CONFIG, 0x03);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure gyro DLPF");
        return ret;
    }
    
    // Set sample rate = gyroscope output rate/(1 + SMPLRT_DIV)
    // For 1kHz internal sampling with DLPF enabled: 1000Hz / (1 + 4) = 200Hz
    ret = writeByte(MPU9250_SMPLRT_DIV, 0x04); // 200Hz sample rate
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set sample rate");
        return ret;
    }
    
    return ESP_OK;
}

esp_err_t MPU9250::configureAccel() {
    // Set accelerometer full scale range to ±2g for maximum sensitivity (hideakitai default)
    esp_err_t ret = writeByte(MPU9250_ACCEL_CONFIG, 0x00); // ±2g range, no self-test
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure accelerometer");
        return ret;
    }
    
    // Set accelerometer bandwidth to 45 Hz (ACCEL_DLPF_CFG = 3) - from hideakitai
    // fchoice_b = 0 (enable DLPF), A_DLPFCFG = 3 (45 Hz)
    ret = writeByte(MPU9250_ACCEL_CONFIG2, 0x03);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure accelerometer DLPF");
        return ret;
    }
    
    return ESP_OK;
}

esp_err_t MPU9250::configureGyro() {
    // Set gyroscope full scale range to ±250 dps for maximum sensitivity (hideakitai default)
    // Fchoice = 11b (enable DLPF), FS_SEL = 00b (±250 dps)
    esp_err_t ret = writeByte(MPU9250_GYRO_CONFIG, 0x00);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure gyroscope");
        return ret;
    }
    
    return ESP_OK;
}

esp_err_t MPU9250::configureInterrupts() {
    // Configure interrupt pin as active high, push-pull, latched until read
    // Enable I2C bypass for direct magnetometer access (following hideakitai)
    esp_err_t ret = writeByte(MPU9250_INT_PIN_CFG, 0x22); // Active high, latch until read, bypass enabled
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to configure interrupt pin");
        return ret;
    }
    
    // Enable data ready interrupt
    ret = writeByte(MPU9250_INT_ENABLE, 0x01); // Data ready interrupt enable
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable data ready interrupt");
        return ret;
    }
    
    return ESP_OK;
}

esp_err_t MPU9250::configureMag() {
    // Create magnetometer device handle
    _mag_device_handle = i2c_bus_device_create(_bus_handle, AK8963_ADDR, 0);
    if (!_mag_device_handle) {
        ESP_LOGE(TAG, "Failed to create AK8963 device handle");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Check magnetometer WHO_AM_I
    uint8_t magWhoAmI = readMagByte(AK8963_WHO_AM_I);
    if (magWhoAmI != 0x48) {
        ESP_LOGE(TAG, "AK8963 WHO_AM_I check failed: 0x%02X", magWhoAmI);
        return ESP_ERR_NOT_FOUND;
    }
    ESP_LOGI(TAG, "AK8963 WHO_AM_I: 0x%02X", magWhoAmI);
    
    // Power down magnetometer first (following hideakitai sequence)
    esp_err_t ret = writeMagByte(AK8963_CNTL1, 0x00);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to power down magnetometer");
        return ret;
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);
    
    // Enter fuse ROM access mode to read sensitivity adjustment values
    ret = writeMagByte(AK8963_CNTL1, 0x0F); // Fuse ROM access mode
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enter fuse ROM mode");
        return ret;
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);
    
    // Read sensitivity adjustment values from fuse ROM (ASAX, ASAY, ASAZ)
    uint8_t fuseROM[3];
    ret = readMagBytes(AK8963_ASAX, fuseROM, 3);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read magnetometer fuse ROM");
        return ret;
    }
    
    // Calculate sensitivity adjustment values (following hideakitai formula)
    _magSensitivityX = ((float)(fuseROM[0] - 128) / 256.0f) + 1.0f;
    _magSensitivityY = ((float)(fuseROM[1] - 128) / 256.0f) + 1.0f;
    _magSensitivityZ = ((float)(fuseROM[2] - 128) / 256.0f) + 1.0f;
    
    ESP_LOGI(TAG, "Mag sensitivity adjustments: X=%.4f, Y=%.4f, Z=%.4f", 
             _magSensitivityX, _magSensitivityY, _magSensitivityZ);
    
    // Power down magnetometer again
    ret = writeMagByte(AK8963_CNTL1, 0x00);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to power down magnetometer after fuse ROM read");
        return ret;
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);
    
    // Set magnetometer to continuous measurement mode 2 (100Hz) with 16-bit output
    // CNTL1[4:0] = 0x06: Continuous measurement mode 2 (100Hz)
    // CNTL1[4:0] = 0x16: 16-bit output + Continuous measurement mode 2 (following hideakitai)
    ret = writeMagByte(AK8963_CNTL1, 0x16);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to set magnetometer to continuous mode");
        return ret;
    }
    vTaskDelay(10 / portTICK_PERIOD_MS);
    
    // Update magnetometer resolution for 16-bit mode
    _magScale = 4912.0f / 32760.0f; // μT/LSB for ±4912 μT range
    
    return ESP_OK;
}

esp_err_t MPU9250::readSensor() {
    // Read accelerometer and gyroscope data (14 bytes)
    uint8_t buffer[14];
    esp_err_t ret = readBytes(MPU9250_ACCEL_XOUT_H, buffer, 14);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read accelerometer/gyroscope data");
        return ret;
    }
    
    // Parse accelerometer data
    _rawAccelX = (int16_t)((buffer[0] << 8) | buffer[1]);
    _rawAccelY = (int16_t)((buffer[2] << 8) | buffer[3]);
    _rawAccelZ = (int16_t)((buffer[4] << 8) | buffer[5]);
    
    // Parse temperature data
    _rawTemp = (int16_t)((buffer[6] << 8) | buffer[7]);
    
    // Parse gyroscope data
    _rawGyroX = (int16_t)((buffer[8] << 8) | buffer[9]);
    _rawGyroY = (int16_t)((buffer[10] << 8) | buffer[11]);
    _rawGyroZ = (int16_t)((buffer[12] << 8) | buffer[13]);
    
    // Read magnetometer data (only for MPU9250)
    if (_deviceType == 0x71) {
        uint8_t magBuffer[7];
        ret = readMagBytes(AK8963_XOUT_L, magBuffer, 7);
        if (ret == ESP_OK) {
            // Check if magnetometer data is ready (bit 0 of ST2 should be 0)
            if (!(magBuffer[6] & 0x08)) {
                // Parse magnetometer data (little endian)
                _rawMagX = (int16_t)((magBuffer[1] << 8) | magBuffer[0]);
                _rawMagY = (int16_t)((magBuffer[3] << 8) | magBuffer[2]);
                _rawMagZ = (int16_t)((magBuffer[5] << 8) | magBuffer[4]);
            }
        } else {
            // Set magnetometer to zero if read fails
            _rawMagX = _rawMagY = _rawMagZ = 0;
        }
    } else {
        // No magnetometer for MPU6050/6500
        _rawMagX = _rawMagY = _rawMagZ = 0;
    }
    
    // Process all sensor data
    processAccelData();
    processGyroData();
    processMagData();
    calculateAngles();
    
    return ESP_OK;
}

void MPU9250::processAccelData() {
    // Apply scale factor and bias compensation (following hideakitai approach)
    _accelX = (float)_rawAccelX * _accelScale - _accelBiasX;
    _accelY = (float)_rawAccelY * _accelScale - _accelBiasY;
    _accelZ = (float)_rawAccelZ * _accelScale - _accelBiasZ;
    
    _temperature = ((float)_rawTemp - 21.0f) / 333.87f + 21.0f;
}

void MPU9250::processGyroData() {
    _gyroX = (float)_rawGyroX * _gyroScale - _gyroBiasX;
    _gyroY = (float)_rawGyroY * _gyroScale - _gyroBiasY;
    _gyroZ = (float)_rawGyroZ * _gyroScale - _gyroBiasZ - _runtimeGyroBiasZ;
    
    // Runtime bias compensation for Z-axis to prevent yaw drift
    float absGyroZ = fabsf(_gyroZ * 180.0f / M_PI); // Convert to deg/s for threshold
    float absGyroX = fabsf(_gyroX * 180.0f / M_PI);
    float absGyroY = fabsf(_gyroY * 180.0f / M_PI);
    
    // Detect if device is stationary (low motion on all axes)
    if (absGyroX < 1.0f && absGyroY < 1.0f && absGyroZ < 2.0f) {
        _stationaryCount++;
        
        // If stationary for enough samples, adjust Z-axis bias
        if (_stationaryCount > 100) { // About 0.2 seconds at 500Hz
            float biasAdjustment = _gyroZ * 0.001f; // Small adjustment
            _runtimeGyroBiasZ += biasAdjustment;
            _stationaryCount = 50; // Reset but keep some count to maintain adjustment
        }
    } else {
        _stationaryCount = 0; // Reset counter when motion detected
    }
}

void MPU9250::processMagData() {
    // Apply sensitivity adjustment, scale, bias, and scale factors (following hideakitai)
    _magX = ((float)_rawMagX * _magScale * _magSensitivityX - _magBiasX) * _magScaleFactorX;
    _magY = ((float)_rawMagY * _magScale * _magSensitivityY - _magBiasY) * _magScaleFactorY;
    _magZ = ((float)_rawMagZ * _magScale * _magSensitivityZ - _magBiasZ) * _magScaleFactorZ;
}

void MPU9250::calculateAngles() {
    // Calculate time interval
    int64_t now = esp_timer_get_time() / 1000;
    _interval = (now - _preInterval) * 0.001f;
    
    // Limit interval to prevent large jumps
    if (_interval > 0.1f) _interval = 0.1f;
    if (_interval < 0.0001f) _interval = 0.0001f; // Smaller minimum for high-frequency updates
    
    // Calculate accelerometer angles (in degrees)
    float accMagnitude = sqrtf(_accelX*_accelX + _accelY*_accelY + _accelZ*_accelZ);
    bool accValid = (accMagnitude > 7.0f && accMagnitude < 15.0f); // Expanded valid gravity range
    
    if (accValid) {
        _angleAccX = atan2f(_accelY, sqrtf(_accelZ*_accelZ + _accelX*_accelX)) * 180.0f / M_PI;
        _angleAccY = atan2f(-_accelX, sqrtf(_accelZ*_accelZ + _accelY*_accelY)) * 180.0f / M_PI;
    }
    
    // Calculate gyroscope angular velocities in degrees/s
    float gyroXDeg = _gyroX * 180.0f / M_PI;
    float gyroYDeg = _gyroY * 180.0f / M_PI;
    float gyroZDeg = _gyroZ * 180.0f / M_PI;
    
    // Integrate gyroscope data
    _angleGyroX += gyroXDeg * _interval;
    _angleGyroY += gyroYDeg * _interval;
    _angleGyroZ += gyroZDeg * _interval;
    
    // Adjust filter coefficients based on motion
    float adaptiveAccCoef = 0.002f;
    float adaptiveGyroCoef = 0.998f;
    
    
    // Apply adaptive complementary filter
        if (accValid) {
        _angleX = adaptiveGyroCoef * (_angleX + gyroXDeg * _interval) + adaptiveAccCoef * _angleAccX;
        _angleY = adaptiveGyroCoef * (_angleY + gyroYDeg * _interval) + adaptiveAccCoef * _angleAccY;
    } else {
        // If accelerometer is invalid, use pure gyroscope integration
        _angleX = _angleX + gyroXDeg * _interval;
        _angleY = _angleY + gyroYDeg * _interval;
    }
    
    // Z-axis angle (yaw) from gyroscope only
    _angleZ = _angleGyroZ;
    
    // Apply angle wrapping to prevent overflow
    while (_angleX > 180.0f) _angleX -= 360.0f;
    while (_angleX < -180.0f) _angleX += 360.0f;
    while (_angleY > 180.0f) _angleY -= 360.0f;
    while (_angleY < -180.0f) _angleY += 360.0f;
    while (_angleZ > 180.0f) _angleZ -= 360.0f;
    while (_angleZ < -180.0f) _angleZ += 360.0f;
    
    _preInterval = now;
}

esp_err_t MPU9250::calibrateAccelGyro() {
    ESP_LOGI(TAG, "Starting accelerometer and gyroscope calibration (hideakitai method)...");
    
    // Step 1: Reset device and prepare for calibration (following hideakitai sequence)
    esp_err_t ret = writeByte(MPU9250_PWR_MGMT_1, 0x80); // Reset device
    if (ret != ESP_OK) return ret;
    vTaskDelay(100 / portTICK_PERIOD_MS);
    
    // Get stable time source
    ret = writeByte(MPU9250_PWR_MGMT_1, 0x01); // PLL with X-gyro reference
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_PWR_MGMT_2, 0x00); // Enable all sensors
    if (ret != ESP_OK) return ret;
    vTaskDelay(200 / portTICK_PERIOD_MS);
    
    // Configure device for bias calculation
    ret = writeByte(MPU9250_INT_ENABLE, 0x00);   // Disable all interrupts
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_FIFO_EN, 0x00);      // Disable FIFO
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_PWR_MGMT_1, 0x00);   // Turn on internal clock source
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_I2C_MST_CTRL, 0x00); // Disable I2C master
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_USER_CTRL, 0x00);    // Disable FIFO and I2C master modes
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_USER_CTRL, 0x0C);    // Reset FIFO and DMP
    if (ret != ESP_OK) return ret;
    vTaskDelay(15 / portTICK_PERIOD_MS);
    
    // Configure for calibration (following hideakitai settings)
    ret = writeByte(MPU9250_CONFIG, 0x01);       // Set low-pass filter to 188 Hz
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_SMPLRT_DIV, 0x00);   // Set sample rate to 1 kHz
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_GYRO_CONFIG, 0x00);  // Set gyro full-scale to 250 degrees per second, maximum sensitivity
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_ACCEL_CONFIG, 0x00); // Set accelerometer full-scale to 2 g, maximum sensitivity
    if (ret != ESP_OK) return ret;
    
    // Configure FIFO to capture accelerometer and gyro data for bias calculation
    ret = writeByte(MPU9250_USER_CTRL, 0x40);    // Enable FIFO
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_FIFO_EN, 0x78);      // Enable gyro and accelerometer sensors for FIFO (max size 512 bytes)
    if (ret != ESP_OK) return ret;
    vTaskDelay(40 / portTICK_PERIOD_MS); // Accumulate 40 samples in 40 milliseconds = 480 bytes
    
    // Step 2: Collect FIFO data for bias calculation
    ret = writeByte(MPU9250_FIFO_EN, 0x00); // Disable gyro and accelerometer sensors for FIFO
    if (ret != ESP_OK) return ret;
    
    // Read FIFO sample count
    uint8_t data[12];
    ret = readBytes(MPU9250_FIFO_COUNTH, data, 2);
    if (ret != ESP_OK) return ret;
    
    uint16_t fifo_count = ((uint16_t)data[0] << 8) | data[1];
    uint16_t packet_count = fifo_count / 12; // How many sets of full gyro and accelerometer data for averaging
    
    ESP_LOGI(TAG, "FIFO count: %d, packet count: %d", fifo_count, packet_count);
    
    if (packet_count < 10) {
        ESP_LOGE(TAG, "Not enough FIFO data for calibration");
        return ESP_ERR_INVALID_STATE;
    }
    
    // Accumulate bias data
    int32_t accel_bias[3] = {0, 0, 0};
    int32_t gyro_bias[3] = {0, 0, 0};
    
    for (uint16_t ii = 0; ii < packet_count; ii++) {
        ret = readBytes(MPU9250_FIFO_R_W, data, 12);
        if (ret != ESP_OK) continue;
        
        int16_t accel_temp[3], gyro_temp[3];
        accel_temp[0] = (int16_t)(((int16_t)data[0] << 8) | data[1]);
        accel_temp[1] = (int16_t)(((int16_t)data[2] << 8) | data[3]);
        accel_temp[2] = (int16_t)(((int16_t)data[4] << 8) | data[5]);
        gyro_temp[0] = (int16_t)(((int16_t)data[6] << 8) | data[7]);
        gyro_temp[1] = (int16_t)(((int16_t)data[8] << 8) | data[9]);
        gyro_temp[2] = (int16_t)(((int16_t)data[10] << 8) | data[11]);
        
        accel_bias[0] += (int32_t)accel_temp[0];
        accel_bias[1] += (int32_t)accel_temp[1];
        accel_bias[2] += (int32_t)accel_temp[2];
        gyro_bias[0] += (int32_t)gyro_temp[0];
        gyro_bias[1] += (int32_t)gyro_temp[1];
        gyro_bias[2] += (int32_t)gyro_temp[2];
    }
    
    // Normalize sums to get average count biases
    accel_bias[0] /= (int32_t)packet_count;
    accel_bias[1] /= (int32_t)packet_count;
    accel_bias[2] /= (int32_t)packet_count;
    gyro_bias[0] /= (int32_t)packet_count;
    gyro_bias[1] /= (int32_t)packet_count;
    gyro_bias[2] /= (int32_t)packet_count;
    
    // Remove gravity from the z-axis accelerometer bias calculation
    if (accel_bias[2] > 0L) {
        accel_bias[2] -= (int32_t)CALIB_ACCEL_SENSITIVITY;
    } else {
        accel_bias[2] += (int32_t)CALIB_ACCEL_SENSITIVITY;
    }
    
    // // Step 3: Write accelerometer bias to offset registers (following hideakitai method)
    // ret = writeAccelBias(accel_bias);
    // if (ret != ESP_OK) return ret;
    
    // // Step 4: Write gyroscope bias to offset registers
    // ret = writeGyroBias(gyro_bias);
    // if (ret != ESP_OK) return ret;
    
    // Convert to calibration units for internal use
    _accelBiasX = (float)accel_bias[0] * _accelScale;
    _accelBiasY = (float)accel_bias[1] * _accelScale;
    _accelBiasZ = (float)accel_bias[2] * _accelScale;
    _gyroBiasX = (float)gyro_bias[0] * _gyroScale;
    _gyroBiasY = (float)gyro_bias[1] * _gyroScale;
    _gyroBiasZ = (float)gyro_bias[2] * _gyroScale;
    
    ESP_LOGI(TAG, "Accel/Gyro calibration complete:");
    ESP_LOGI(TAG, "  Accel bias (m/s²): X=%.6f, Y=%.6f, Z=%.6f", _accelBiasX, _accelBiasY, _accelBiasZ);
    ESP_LOGI(TAG, "  Gyro bias (rad/s): X=%.6f, Y=%.6f, Z=%.6f", _gyroBiasX, _gyroBiasY, _gyroBiasZ);
    
    // Step 5: Reinitialize device with normal settings
    vTaskDelay(100 / portTICK_PERIOD_MS);
    ret = begin(); // Reinitialize with normal configuration
    vTaskDelay(1000 / portTICK_PERIOD_MS);
    
    return ret;
}

esp_err_t MPU9250::writeAccelBias(int32_t* accel_bias) {
    // Read factory accelerometer trim values (following hideakitai method)
    uint8_t read_data[2] = {0};
    int16_t acc_bias_reg[3] = {0, 0, 0}; // A place to hold the factory accelerometer trim biases
    
    esp_err_t ret = readBytes(MPU9250_XA_OFFSET_H, read_data, 2); // Read factory X accelerometer trim values
    if (ret != ESP_OK) return ret;
    acc_bias_reg[0] = ((int16_t)read_data[0] << 8) | read_data[1];
    
    ret = readBytes(MPU9250_YA_OFFSET_H, read_data, 2); // Read factory Y accelerometer trim values
    if (ret != ESP_OK) return ret;
    acc_bias_reg[1] = ((int16_t)read_data[0] << 8) | read_data[1];
    
    ret = readBytes(MPU9250_ZA_OFFSET_H, read_data, 2); // Read factory Z accelerometer trim values
    if (ret != ESP_OK) return ret;
    acc_bias_reg[2] = ((int16_t)read_data[0] << 8) | read_data[1];
    
    int16_t mask_bit[3] = {1, 1, 1}; // Define array to hold mask bit for each accelerometer bias axis
    for (int i = 0; i < 3; i++) {
        if (acc_bias_reg[i] % 2) {
            mask_bit[i] = 0;
        }
        acc_bias_reg[i] -= (int16_t)accel_bias[i] >> 3; // Subtract calculated averaged accelerometer bias scaled to 2048 LSB/g
        if (mask_bit[i]) {
            acc_bias_reg[i] = acc_bias_reg[i] & ~mask_bit[i]; // Preserve temperature compensation bit
        } else {
            acc_bias_reg[i] = acc_bias_reg[i] | 0x0001; // Preserve temperature compensation bit
        }
    }
    
    // Push accelerometer biases to hardware registers
    uint8_t write_data[6] = {0};
    write_data[0] = (acc_bias_reg[0] >> 8) & 0xFF;
    write_data[1] = (acc_bias_reg[0]) & 0xFF;
    write_data[2] = (acc_bias_reg[1] >> 8) & 0xFF;
    write_data[3] = (acc_bias_reg[1]) & 0xFF;
    write_data[4] = (acc_bias_reg[2] >> 8) & 0xFF;
    write_data[5] = (acc_bias_reg[2]) & 0xFF;
    
    ret = writeByte(MPU9250_XA_OFFSET_H, write_data[0]);
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_XA_OFFSET_L, write_data[1]);
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_YA_OFFSET_H, write_data[2]);
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_YA_OFFSET_L, write_data[3]);
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_ZA_OFFSET_H, write_data[4]);
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_ZA_OFFSET_L, write_data[5]);
    if (ret != ESP_OK) return ret;
    
    return ESP_OK;
}

esp_err_t MPU9250::writeGyroBias(int32_t* gyro_bias) {
    // Construct the gyro biases for push to the hardware gyro bias registers, which are reset to zero upon device startup
    // Divide by 4 to get 32.9 LSB per deg/s to conform to expected bias input format
    // Biases are additive, so change sign on calculated average gyro biases
    uint8_t gyro_offset_data[6] = {0};
    gyro_offset_data[0] = (-(int16_t)gyro_bias[0] / 4 >> 8) & 0xFF;
    gyro_offset_data[1] = (-(int16_t)gyro_bias[0] / 4) & 0xFF;
    gyro_offset_data[2] = (-(int16_t)gyro_bias[1] / 4 >> 8) & 0xFF;
    gyro_offset_data[3] = (-(int16_t)gyro_bias[1] / 4) & 0xFF;
    gyro_offset_data[4] = (-(int16_t)gyro_bias[2] / 4 >> 8) & 0xFF;
    gyro_offset_data[5] = (-(int16_t)gyro_bias[2] / 4) & 0xFF;
    
    // Push gyro biases to hardware registers
    esp_err_t ret = writeByte(MPU9250_XG_OFFSET_H, gyro_offset_data[0]);
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_XG_OFFSET_L, gyro_offset_data[1]);
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_YG_OFFSET_H, gyro_offset_data[2]);
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_YG_OFFSET_L, gyro_offset_data[3]);
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_ZG_OFFSET_H, gyro_offset_data[4]);
    if (ret != ESP_OK) return ret;
    ret = writeByte(MPU9250_ZG_OFFSET_L, gyro_offset_data[5]);
    if (ret != ESP_OK) return ret;
    
    return ESP_OK;
}

esp_err_t MPU9250::calibrateMag() {
    ESP_LOGI(TAG, "Starting magnetometer calibration (hideakitai method) - rotate sensor in all directions...");
    
    if (_deviceType != 0x71) {
        ESP_LOGW(TAG, "Magnetometer not available on this device");
        return ESP_OK;
    }
    
    // Set magnetometer to maximum resolution for calibration (following hideakitai)
    esp_err_t ret = writeMagByte(AK8963_CNTL1, 0x00); // Power down
    if (ret != ESP_OK) return ret;
    vTaskDelay(10 / portTICK_PERIOD_MS);
    
    ret = writeMagByte(AK8963_CNTL1, 0x16); // 16-bit output, continuous measurement mode 2 (100Hz)
    if (ret != ESP_OK) return ret;
    vTaskDelay(10 / portTICK_PERIOD_MS);
    
    // Collect magnetometer data for calibration (following hideakitai timing)
    // Shoot for ~15 seconds of mag data at 100 Hz ODR, new mag data available every 10 ms
    uint16_t sample_count = 1500; // 15 seconds * 100 Hz
    
    int16_t mag_max[3] = {-32767, -32767, -32767};
    int16_t mag_min[3] = {32767, 32767, 32767};
    int32_t mag_bias[3] = {0, 0, 0};
    int32_t mag_scale[3] = {0, 0, 0};
    
    ESP_LOGI(TAG, "Mag calibration: Wave device in a figure eight until done!");
    vTaskDelay(4000 / portTICK_PERIOD_MS); // 4 second delay before starting
    
    for (uint16_t ii = 0; ii < sample_count; ii++) {
        int16_t mag_count[3] = {0, 0, 0};
        if (readMagData(mag_count)) {
            for (uint8_t jj = 0; jj < 3; jj++) {
                if (mag_count[jj] > mag_max[jj]) mag_max[jj] = mag_count[jj];
                if (mag_count[jj] < mag_min[jj]) mag_min[jj] = mag_count[jj];
            }
        }
        vTaskDelay(10 / portTICK_PERIOD_MS); // Wait for next sample (100 Hz)
    }
    
    // Get hard iron correction
    mag_bias[0] = (mag_max[0] + mag_min[0]) / 2; // Get average x mag bias in counts
    mag_bias[1] = (mag_max[1] + mag_min[1]) / 2; // Get average y mag bias in counts
    mag_bias[2] = (mag_max[2] + mag_min[2]) / 2; // Get average z mag bias in counts
    
    // Get soft iron correction estimate
    mag_scale[0] = (mag_max[0] - mag_min[0]) / 2; // Get average x axis max chord length in counts
    mag_scale[1] = (mag_max[1] - mag_min[1]) / 2; // Get average y axis max chord length in counts
    mag_scale[2] = (mag_max[2] - mag_min[2]) / 2; // Get average z axis max chord length in counts
    
    float avg_rad = mag_scale[0] + mag_scale[1] + mag_scale[2];
    avg_rad /= 3.0f;
    
    // Convert to calibration units
    _magBiasX = (float)mag_bias[0] * _magScale * _magSensitivityX;
    _magBiasY = (float)mag_bias[1] * _magScale * _magSensitivityY;
    _magBiasZ = (float)mag_bias[2] * _magScale * _magSensitivityZ;
    
    _magScaleFactorX = avg_rad / ((float)mag_scale[0]);
    _magScaleFactorY = avg_rad / ((float)mag_scale[1]);
    _magScaleFactorZ = avg_rad / ((float)mag_scale[2]);
    
    ESP_LOGI(TAG, "Magnetometer calibration complete:");
    ESP_LOGI(TAG, "  Bias (μT): X=%.2f, Y=%.2f, Z=%.2f", _magBiasX, _magBiasY, _magBiasZ);
    ESP_LOGI(TAG, "  Scale: X=%.3f, Y=%.3f, Z=%.3f", _magScaleFactorX, _magScaleFactorY, _magScaleFactorZ);
    
    return ESP_OK;
}

bool MPU9250::readMagData(int16_t* destination) {
    // Check if magnetometer data is ready
    uint8_t st1 = readMagByte(AK8963_ST1);
    if (!(st1 & 0x01)) return false; // Data not ready
    
    // Read magnetometer data
    uint8_t raw_data[7]; // x/y/z gyro register data, ST2 register stored here
    esp_err_t ret = readMagBytes(AK8963_XOUT_L, raw_data, 7);
    if (ret != ESP_OK) return false;
    
    uint8_t st2 = raw_data[6]; // End data read by reading ST2 register
    if (!(st2 & 0x08)) { // Check if magnetic sensor overflow set, if not then report data
        destination[0] = ((int16_t)raw_data[1] << 8) | raw_data[0]; // Turn the MSB and LSB into a signed 16-bit value
        destination[1] = ((int16_t)raw_data[3] << 8) | raw_data[2]; // Data stored as little Endian
        destination[2] = ((int16_t)raw_data[5] << 8) | raw_data[4];
        return true;
    }
    return false;
}

void MPU9250::resetAngles() {
    readSensor();
    _angleX = _angleAccX;
    _angleY = _angleAccY;
    _angleZ = 0.0f;
    _angleGyroX = _angleGyroY = _angleGyroZ = 0.0f;
    _preInterval = esp_timer_get_time() / 1000;
}

esp_err_t MPU9250::writeByte(uint8_t reg, uint8_t data) {
    return i2c_bus_write_bytes(_device_handle, reg, 1, &data);
}

uint8_t MPU9250::readByte(uint8_t reg) {
    uint8_t data;
    esp_err_t ret = i2c_bus_read_bytes(_device_handle, reg, 1, &data);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read byte from reg 0x%02X", reg);
        return 0;
    }
    return data;
}

esp_err_t MPU9250::readBytes(uint8_t reg, uint8_t *buffer, size_t len) {
    return i2c_bus_read_bytes(_device_handle, reg, len, buffer);
}

esp_err_t MPU9250::writeMagByte(uint8_t reg, uint8_t data) {
    if (!_mag_device_handle) {
        ESP_LOGE(TAG, "Magnetometer device not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    return i2c_bus_write_bytes(_mag_device_handle, reg, 1, &data);
}

uint8_t MPU9250::readMagByte(uint8_t reg) {
    if (!_mag_device_handle) {
        ESP_LOGE(TAG, "Magnetometer device not initialized");
        return 0;
    }
    uint8_t data;
    esp_err_t ret = i2c_bus_read_bytes(_mag_device_handle, reg, 1, &data);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to read mag byte from reg 0x%02X", reg);
        return 0;
    }
    return data;
}

esp_err_t MPU9250::readMagBytes(uint8_t reg, uint8_t *buffer, size_t len) {
    if (!_mag_device_handle) {
        ESP_LOGE(TAG, "Magnetometer device not initialized");
        return ESP_ERR_INVALID_STATE;
    }
    return i2c_bus_read_bytes(_mag_device_handle, reg, len, buffer);
}

MPU9250::~MPU9250() {
    // Clean up magnetometer device handle
    if (_mag_device_handle) {
        i2c_bus_device_delete(&_mag_device_handle);
    }
}
