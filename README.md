# MIPIRobot Next Generation

A self-balancing two-wheeled robot with ESP32-S3, featuring advanced motion control, BLE connectivity, and Flutter mobile app control.

![License](https://img.shields.io/badge/license-MIT-blue.svg)
![ESP-IDF](https://img.shields.io/badge/ESP--IDF-v5.4-green.svg)
![Flutter](https://img.shields.io/badge/Flutter-3.0+-blue.svg)

## 🤖 Overview

MIPIRobot NextGen is a sophisticated self-balancing robot built on the ESP32-S3 microcontroller. It implements cascaded PID control for balance, position, and direction control, with real-time IMU sensor fusion and SimpleFOC motor control. The robot can be controlled via BLE from a Flutter-based mobile application.

### Key Features

- **Self-Balancing Control**: Cascaded PID loops (balance, position, direction) running at ~500Hz
- **Advanced Sensor Fusion**: MPU6050/MPU9250 IMU with complementary filter and Euler-rate coupling
- **BLDC Motor Control**: SimpleFOC integration for precise differential drive
- **BLE Communication**: Real-time control and PID tuning via Bluetooth Low Energy
- **Mobile App**: Flutter-based gamepad controller for Android
- **Dance Routines**: Pre-programmed choreographed movements
- **Servo Control**: Height adjustment and leg positioning
- **OLED Display**: SSD1306 128x64 display for status information
- **Custom PCB**: KiCad-designed hardware with ESP32-S3, motor drivers, and sensor interfaces

## � Media

### Robot Image

![MIPIRobot](/images/mipi_robot.jpg)

### Balance Demonstration Video

https://github.com/user-attachments/assets/balance.mp4

Watch the robot in action performing self-balancing movements!

## �📋 Table of Contents

- [Hardware Requirements](#hardware-requirements)
- [Software Requirements](#software-requirements)
- [Project Structure](#project-structure)
- [Building and Flashing](#building-and-flashing)
- [Mobile App Setup](#mobile-app-setup)
- [BLE API Documentation](#ble-api-documentation)
- [Configuration](#configuration)
- [Troubleshooting](#troubleshooting)
- [Contributing](#contributing)
- [License](#license)

## 🔧 Hardware Requirements

### Main Components

- **Microcontroller**: ESP32-S3 (dual-core, 240MHz)
- **IMU Sensor**: MPU6050/MPU6500 or MPU9250 (6-axis or 9-axis)
- **Motor Driver**: Compatible with SimpleFOC
- **Motors**: 2x BLDC motors with encoders
- **Servos**: For height/leg control (optional)
- **Display**: SSD1306 OLED 128x64 (I2C)
- **Power**: Battery system (voltage depends on motor specs)

### Optional Sensors

- BNO08x IMU (alternative to MPU9250)
- AS5600 magnetic encoder
- I2C multiplexer for multi-sensor setups

### PCB

Custom PCB design files available in `/pcb` directory:
- KiCad 7.0+ project files
- Gerber files for manufacturing in `/pcb/gerber`

## 💻 Software Requirements

### ESP32 Firmware

- **ESP-IDF**: v5.4.x ([Installation Guide](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32s3/get-started/index.html))
- **Python**: 3.8+ (for ESP-IDF tools)
- **CMake**: 3.16+
- **Ninja**: Build system

### Mobile App

- **Flutter**: 3.0+ ([Installation Guide](https://docs.flutter.dev/get-started/install))
- **Dart**: 2.17+
- **Android Studio**: For Android development (optional)
- **Xcode**: For iOS development (optional, macOS only)

### PCB Design

- **KiCad**: 7.0+ for viewing/editing PCB files

## 📁 Project Structure

```
MIPIRobot_Nextgen/
├── main/                           # Main application code
│   ├── main.c                      # Entry point
│   ├── app_context.c/h             # Application context and shared state
│   ├── task_manager.c/h            # FreeRTOS task management
│   ├── robot_task/                 # Balance control and PID loops
│   ├── servo_task/                 # Servo control
│   ├── led_task/                   # Status LED control
│   ├── display/                    # OLED display driver
│   ├── ble_server/                 # BLE GATT server
│   ├── command/                    # Command processing
│   ├── monitor/                    # System monitoring
│   ├── websocket/                  # WebSocket support (optional)
│   └── voice/                      # Voice control (optional)
├── components/                     # Custom components
│   ├── mpu9250/                    # MPU6050/MPU9250 IMU driver
│   ├── bno08x/                     # BNO08x IMU driver (alternative)
│   ├── ssd1306/                    # OLED display driver
│   ├── hardware_driver/            # Low-level hardware abstraction
│   ├── cas5600/                    # AS5600 encoder driver
│   └── i2c_multiplexer/            # I2C multiplexer support
├── managed_components/             # ESP Component Registry packages
│   ├── espressif__esp_simplefoc/   # SimpleFOC motor control
│   ├── espressif__servo/           # Servo control
│   ├── espressif__led_strip/       # LED strip support
│   └── ...                         # Other dependencies
├── android_controller_app/         # Mobile application
│   └── mipi_gamepad/               # Flutter gamepad app
│       ├── lib/                    # Flutter source code
│       ├── android/                # Android platform code
│       ├── ios/                    # iOS platform code
│       └── BLE_SPEC.md             # BLE API documentation
├── pcb/                            # Hardware design
│   ├── MIPI_Nextgen_v2.kicad_pcb   # PCB layout
│   ├── MIPI_Nextgen_v2.kicad_sch   # Schematic
│   └── gerber/                     # Gerber files for manufacturing
├── CMakeLists.txt                  # Top-level build configuration
├── sdkconfig.defaults              # Default ESP-IDF configuration
└── partitions.csv                  # Flash partition table
```

## 🚀 Building and Flashing

### 1. Install ESP-IDF v5.4

```bash
# Clone ESP-IDF
git clone -b v5.4 --recursive https://github.com/espressif/esp-idf.git
cd esp-idf
./install.sh esp32s3

# Set up environment (run this in every new terminal)
. ./export.sh
```

### 2. Clone the Repository

```bash
git clone https://github.com/babynghe2003/MIPI_Robot_Nextgen.git
cd MIPIRobot_Nextgen
```

### 3. Configure the Project

```bash
# Set the target chip
idf.py set-target esp32s3

# Open menuconfig for custom configuration (optional)
idf.py menuconfig
```

### 4. Build the Firmware

```bash
idf.py build
```

### 5. Flash to ESP32-S3

```bash
# Replace /dev/ttyUSB0 with your serial port
idf.py -p /dev/ttyUSB0 flash

# Flash and monitor in one command
idf.py -p /dev/ttyUSB0 flash monitor
```

### 6. Monitor Serial Output

```bash
idf.py -p /dev/ttyUSB0 monitor
```

Press `Ctrl+]` to exit monitor.

## 📱 Mobile App Setup

### Build and Run the Flutter App

```bash
cd android_controller_app/mipi_gamepad

# Get Flutter dependencies
flutter pub get

# Check for issues
flutter doctor

# Run on connected Android device
flutter run

# Build APK for distribution
flutter build apk --release
```

### BLE Connection

1. Launch the MIPI Gamepad app
2. The robot should appear as **MIPIRobot** in the BLE scan
3. Tap to connect
4. Use the gamepad controls to:
   - **Left Joystick**: Control forward/backward velocity
   - **Right Joystick**: Control yaw rotation
   - **Buttons**: Start/Stop, Dance, calibration
   - **Sliders**: Adjust PID parameters in real-time

## 📡 BLE API Documentation

The robot exposes a BLE GATT service with multiple characteristics for control and telemetry. See [`android_controller_app/mipi_gamepad/BLE_SPEC.md`](android_controller_app/mipi_gamepad/BLE_SPEC.md) for complete API documentation.

### Service UUID
- **Service**: `000000FF-0000-1000-8000-00805F9B34FB` (0x00FF)

### Key Characteristics

| Function | UUID | Type | Description |
|----------|------|------|-------------|
| PID Balance | 0xFF01 | R/W | Balance PID (Kp, Ki, Kd) |
| PID Position | 0xFF02 | R/W | Position PID (Kp, Ki, Kd) |
| PID Direction | 0xFF03 | R/W | Direction PID (Kp, Ki, Kd) |
| Velocity | 0xFF05 | R/W | Target velocity (m/s) |
| Yaw Rate | 0xFF06 | R/W | Target yaw rate (rad/s) |
| Pitch Angle | 0xFF07 | Read | Current pitch (rad) |
| Pitch Offset | 0xFF08 | R/W | Pitch calibration offset |
| Robot Height | 0xFF09 | R/W | Target height |
| Fallen Status | 0xFF0C | R/Notify | Fall detection flag |
| Action Command | 0xFF0D | Write | Start/Stop/Dance |

## ⚙️ Configuration

### PID Tuning

The robot uses three cascaded PID controllers:

1. **Balance PID**: Controls pitch angle to keep robot upright
   - Default: Kp=40.0, Ki=0.0, Kd=0.8
   - Tune via BLE characteristic 0xFF01

2. **Position PID**: Controls forward/backward position
   - Default: Kp=0.08, Ki=0.0, Kd=0.0
   - Tune via BLE characteristic 0xFF02

3. **Direction PID**: Controls yaw angle/rotation
   - Default: Kp=1.5, Ki=0.0, Kd=0.1
   - Tune via BLE characteristic 0xFF03

### IMU Configuration

Located in `components/mpu9250/`:
- **Sample Rate**: ~333Hz (configurable via DLPF settings)
- **Gyro Range**: ±250 dps
- **Accel Range**: ±2g
- **Filter**: Complementary filter with Euler-rate coupling
- **Calibration**: Auto-calibration on startup

### Motor Configuration

SimpleFOC parameters in `main/robot_task/`:
- **Voltage Limit**: Configurable per motor
- **Velocity Limit**: Safety limits
- **Control Mode**: Voltage mode with velocity feedback

### Display Configuration

SSD1306 OLED in `main/display/`:
- **Resolution**: 128x64
- **I2C Address**: 0x3C (default)
- **Update Rate**: ~10Hz for status info

## 🐛 Troubleshooting

### Build Issues

**Error: `idf.py not found`**
- Make sure you ran `. ~/esp/esp-idf/export.sh` to set up environment

**Error: `CMake version too old`**
- Install CMake 3.16 or newer: `sudo apt install cmake`

**Error: `Component not found`**
- Run `idf.py reconfigure` to fetch managed components

### Runtime Issues

**Robot falls immediately**
- Check IMU orientation (Z-axis should point up when robot is balanced)
- Verify PID parameters are loaded correctly
- Check motor direction/polarity

**IMU angle drift**
- Ensure robot is stationary during initial calibration (first 3 seconds)
- Check for magnetic interference if using magnetometer
- Verify I2C connection quality

**BLE connection fails**
- Check BLE is enabled on phone
- Ensure robot is powered and ESP32 is running
- Try resetting Bluetooth on phone
- Check serial monitor for BLE initialization messages

**Motors don't respond**
- Verify motor driver power supply
- Check SimpleFOC configuration (voltage limits, pole pairs)
- Test motors individually via BLE commands

### Flutter App Issues

**Build fails on Android**
- Run `flutter clean && flutter pub get`
- Check Android SDK is installed via `flutter doctor`

**BLE scan shows no devices**
- Enable location permission (required for BLE on Android)
- Check Bluetooth is enabled
- Try restarting the app

## 🔬 Development

### Adding New Features

1. **New BLE Characteristic**: 
   - Add UUID in `main/ble_server/ble_server.c`
   - Implement read/write handlers
   - Update `BLE_SPEC.md`
   - Add UI control in Flutter app

2. **New Sensor**:
   - Create component in `components/`
   - Add initialization in `task_manager.c`
   - Integrate readings in `robot_task.cpp`

3. **Custom Dance Routine**:
   - Edit `robot_dance_begin()` and `robot_dance_step()` in `robot_task.cpp`
   - Define movement sequence with timing

### Code Style

- **C/C++**: Follow ESP-IDF coding style
- **Dart/Flutter**: Follow Flutter style guide
- **Comments**: Use clear, concise comments for complex logic
- **Commits**: Use conventional commits format

## 📄 License

This project is licensed under the MIT License - see the LICENSE file for details.

## 🙏 Acknowledgments

- **ESP-IDF**: Espressif IoT Development Framework
- **SimpleFOC**: Open-source motor control library
- **Flutter**: Google's UI toolkit
- **KiCad**: Open-source PCB design software

## 📧 Contact

- **Project Owner**: [@babynghe2003](https://github.com/babynghe2003)
- **Repository**: [MIPI_Robot_Nextgen](https://github.com/babynghe2003/MIPI_Robot_Nextgen)

---

**Note**: This is an educational/hobbyist robotics project. Handle batteries and motors with care. Always test in a safe environment.
