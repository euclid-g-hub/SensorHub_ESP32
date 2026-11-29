// MPU6050 driver on the ESP-IDF I2C master driver (replaces Adafruit_MPU6050).
#pragma once

#include "esp_err.h"
#include "record.h"

// Create the I2C bus and try to find/configure the MPU6050.
// Returns ESP_OK if the sensor answered. If it did not, the bus is still
// created and imu_read() keeps retrying in the background, so a loose IMU
// connector does not stop GPS/SD logging (the Arduino sketch froze forever).
esp_err_t imu_init(void);

// Read one sample. Sets out->ok = false if the sensor is not available.
void imu_read(imu_sample_t *out);
