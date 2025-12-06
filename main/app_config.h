#pragma once

#define CONFIG_ROBOT_IMU_BNO08X 0
#define CONFIG_ROBOT_IMU_MPU9250 1

#if (CONFIG_ROBOT_IMU_BNO08X + CONFIG_ROBOT_IMU_MPU9250) != 1
#error "Exactly one IMU configuration flag must be set to 1"
#endif

#define I2C_MASTER_SCL_IO GPIO_NUM_9 // I2C master clock (ESP32-S3)
#define I2C_MASTER_SDA_IO GPIO_NUM_8 // I2C master data (ESP32-S3)
#define I2C_MASTER_FREQ_HZ 400000    // I2C master clock frequency

#define WHEEL_RADIUS_M 0.065f  // Wheel radius in meters (65mm)
#define WHEEL_DISTANCE_M 0.17f // Distance between wheels in meters (170mm)

// Left Sensor Channel
#define LEFT_CHANNEL 1
#define RIGHT_CHANNEL 0

// Left motor pins
#define LEFT_MOTOR_CHANNEL_A 5
#define LEFT_MOTOR_CHANNEL_B 6
#define LEFT_MOTOR_CHANNEL_C 7

// Right motor pins
#define RIGHT_MOTOR_CHANNEL_A 12
#define RIGHT_MOTOR_CHANNEL_B 13
#define RIGHT_MOTOR_CHANNEL_C 14

#define OFFSET_ANGLE 11

// Default PID values for PID1
#define DEFAULT_KP 0.1
#define DEFAULT_KI 0.00
#define DEFAULT_KD 0.0035

// Default PID values for PID2
#define DEFAULT_KP2 4
#define DEFAULT_KI2 0.0000
#define DEFAULT_KD2 0.95 

// Default PID values for PID3 (Direction)
#define DEFAULT_KP3 0.3
#define DEFAULT_KI3 0.00
#define DEFAULT_KD3 0.05

// Default PID values for PID4 (Velocity)
#define DEFAULT_KP4 1.0
#define DEFAULT_KI4 0.0
#define DEFAULT_KD4 0.1

#define MAX_SERVO_0 118
#define MIN_SERVO_0 93

#define MAX_SERVO_1 70
#define MIN_SERVO_1 95

#define MAX_VELOCITY 5.0f // Maximum velocity in rad/s
