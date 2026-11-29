#include "imu_mpu6050.h"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

static const char *TAG = "imu";

// Registers
#define REG_SMPLRT_DIV   0x19
#define REG_CONFIG       0x1A
#define REG_GYRO_CONFIG  0x1B
#define REG_ACCEL_CONFIG 0x1C
#define REG_ACCEL_XOUT_H 0x3B
#define REG_PWR_MGMT_1   0x6B
#define REG_WHO_AM_I     0x75

// Same settings as the Arduino sketch:
//   setAccelerometerRange(MPU6050_RANGE_2_G)   -> 16384 LSB/g
//   setGyroRange(MPU6050_RANGE_250_DEG)        -> 131 LSB/(deg/s)
//   setFilterBandwidth(MPU6050_BAND_21_HZ)     -> DLPF_CFG = 4
#define ACCEL_FS_2G      0x00
#define GYRO_FS_250DPS   0x00
#define DLPF_21HZ        0x04
#define ACCEL_LSB_PER_G  16384.0f
#define GYRO_LSB_PER_DPS 131.0f

#define I2C_TIMEOUT_MS   20
#define RETRY_PERIOD_US  (1000 * 1000)   // re-probe a missing IMU once per second
#define FAILS_BEFORE_REINIT 3

static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;
static bool    s_ready;
static int     s_fail_count;
static int64_t s_last_try_us;

static esp_err_t wr(uint8_t reg, uint8_t val)
{
    uint8_t b[2] = { reg, val };
    return i2c_master_transmit(s_dev, b, sizeof(b), I2C_TIMEOUT_MS);
}

static esp_err_t rd(uint8_t reg, uint8_t *buf, size_t n)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, buf, n, I2C_TIMEOUT_MS);
}

static esp_err_t configure(void)
{
    s_last_try_us = esp_timer_get_time();

    esp_err_t err = i2c_master_probe(s_bus, CONFIG_SENSORHUB_MPU6050_ADDR, I2C_TIMEOUT_MS);
    if (err != ESP_OK) return err;

    uint8_t who = 0;
    if ((err = rd(REG_WHO_AM_I, &who, 1)) != ESP_OK) return err;
    // Genuine parts return 0x68. Many GY-521 clones return 0x70, 0x72 or 0x98
    // and work fine, so warn instead of refusing like the Adafruit library.
    if (who != 0x68) {
        ESP_LOGW(TAG, "WHO_AM_I = 0x%02X (expected 0x68) - continuing, probably a clone", who);
    }

    if ((err = wr(REG_PWR_MGMT_1, 0x80)) != ESP_OK) return err;   // device reset
    vTaskDelay(pdMS_TO_TICKS(100));
    if ((err = wr(REG_PWR_MGMT_1, 0x01)) != ESP_OK) return err;   // wake, PLL on gyro X
    vTaskDelay(pdMS_TO_TICKS(10));
    if ((err = wr(REG_SMPLRT_DIV, 0x00)) != ESP_OK) return err;
    if ((err = wr(REG_CONFIG, DLPF_21HZ)) != ESP_OK) return err;
    if ((err = wr(REG_GYRO_CONFIG, GYRO_FS_250DPS)) != ESP_OK) return err;
    if ((err = wr(REG_ACCEL_CONFIG, ACCEL_FS_2G)) != ESP_OK) return err;
    return ESP_OK;
}

esp_err_t imu_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = CONFIG_SENSORHUB_I2C_SDA_GPIO,
        .scl_io_num = CONFIG_SENSORHUB_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,   // GY-521 has 4.7k pull-ups too
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_bus));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = CONFIG_SENSORHUB_MPU6050_ADDR,
        .scl_speed_hz = CONFIG_SENSORHUB_I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev));

    esp_err_t err = configure();
    s_ready = (err == ESP_OK);
    if (s_ready) {
        ESP_LOGI(TAG, "MPU6050 found at 0x%02X (SDA=%d SCL=%d)", CONFIG_SENSORHUB_MPU6050_ADDR,
                 CONFIG_SENSORHUB_I2C_SDA_GPIO, CONFIG_SENSORHUB_I2C_SCL_GPIO);
    } else {
        ESP_LOGE(TAG, "MPU6050 not found at 0x%02X (%s) - check wiring. Logging continues, IMU fields = N/A",
                 CONFIG_SENSORHUB_MPU6050_ADDR, esp_err_to_name(err));
    }
    return err;
}

void imu_read(imu_sample_t *out)
{
    out->ok = false;

    if (!s_ready) {
        if (esp_timer_get_time() - s_last_try_us < RETRY_PERIOD_US) return;
        if (configure() != ESP_OK) return;
        ESP_LOGI(TAG, "MPU6050 recovered");
        s_ready = true;
        s_fail_count = 0;
    }

    uint8_t b[14];
    if (rd(REG_ACCEL_XOUT_H, b, sizeof(b)) != ESP_OK) {
        if (++s_fail_count >= FAILS_BEFORE_REINIT) {
            ESP_LOGW(TAG, "MPU6050 read failing, will re-initialise");
            s_ready = false;
            i2c_master_bus_reset(s_bus);
        }
        return;
    }
    s_fail_count = 0;

    int16_t ax = (int16_t)((b[0] << 8) | b[1]);
    int16_t ay = (int16_t)((b[2] << 8) | b[3]);
    int16_t az = (int16_t)((b[4] << 8) | b[5]);
    int16_t t  = (int16_t)((b[6] << 8) | b[7]);
    int16_t gx = (int16_t)((b[8] << 8) | b[9]);
    int16_t gy = (int16_t)((b[10] << 8) | b[11]);
    int16_t gz = (int16_t)((b[12] << 8) | b[13]);

    out->ax_g   = ax / ACCEL_LSB_PER_G;
    out->ay_g   = ay / ACCEL_LSB_PER_G;
    out->az_g   = az / ACCEL_LSB_PER_G;
    out->gx_dps = gx / GYRO_LSB_PER_DPS;
    out->gy_dps = gy / GYRO_LSB_PER_DPS;
    out->gz_dps = gz / GYRO_LSB_PER_DPS;
    out->temp_c = t / 340.0f + 36.53f;
    out->ok = true;
}
