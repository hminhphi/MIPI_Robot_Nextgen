#include "esp_log.h"
#include "freertos/projdefs.h"
#include "i2c_bus.h"
#include "mpu9250.h"
#include "tca9548a.h"
#include <stdio.h>

static i2c_bus_handle_t shared_i2c_bus = NULL;
static tca9548a_handle_t *tca9548a = NULL;
static mpu9250_handle_t *mpu9250 = NULL;

#define I2C_MASTER_SCL_IO GPIO_NUM_9 // I2C master clock (ESP32-S3)
#define I2C_MASTER_SDA_IO GPIO_NUM_8 // I2C master data (ESP32-S3)
#define I2C_MASTER_FREQ_HZ 400000    // I2C master clock frequency

static const char *TAG = "TCA9548A";

void app_main(void) {
  // Create shared I2C bus for all sensors
  i2c_config_t i2c_conf = {
      .mode = I2C_MODE_MASTER,
      .sda_io_num = I2C_MASTER_SDA_IO,
      .scl_io_num = I2C_MASTER_SCL_IO,
      .sda_pullup_en = GPIO_PULLUP_ENABLE,
      .scl_pullup_en = GPIO_PULLUP_ENABLE,
      .master =
          {
              .clk_speed = I2C_MASTER_FREQ_HZ,
          },
      .clk_flags = 0,
  };

  shared_i2c_bus = i2c_bus_create(I2C_NUM_0, &i2c_conf);
  if (!shared_i2c_bus) {
    ESP_LOGE(TAG, "Failed to create shared I2C bus");
    return;
  }

  tca9548a = tca9548_init(shared_i2c_bus, 0x70);
  tca9548_select_channel(tca9548a, 1);
  mpu9250 = mpu9250_init(shared_i2c_bus, 0x68);
  mpu9250_begin(mpu9250, true);

  while (true) {
    mpu9250_update(mpu9250);

    ESP_LOGI(TAG,
             "MPU9250[X:%6.2f° Y:%6.2f° Z:%6.2f°, GyroY:%6.2f, AccY:%6.2f]",
             mpu9250->angles.x, mpu9250->angles.y, mpu9250->angles.z, mpu9250->gyro.y, mpu9250->accel.y);
    vTaskDelay(pdMS_TO_TICKS(100));
  }
}
