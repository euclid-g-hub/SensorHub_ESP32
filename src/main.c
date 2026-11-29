// =============================================================================
//  Telemetry System V2 - ESP32 Sensor Hub (ESP-IDF / FreeRTOS)
//
//  Port of Code/ESP32/GPS_TEST/GPS_TEST.ino (MPU6050 + NEO-6M + SD logging)
//  merged with Code/ESP32/MQTT_TEST/MQTT_TEST.ino (Wi-Fi + MQTT to the RPi 5).
//
//  Tasks (core 1 = sensors, core 0 = Wi-Fi/networking):
//    sample   prio 7  core 1  every SAMPLE_INTERVAL_MS: read IMU, take latest GPS
//                             fix, timestamp, hand the record to sdlog + net
//    gps      prio 6  core 1  drains UART continuously and parses NMEA
//    sdlog    prio 4  core 1  prints each record, writes it to SD, flushes 1x/s
//    mqtt_pub prio 3  core 0  publishes the newest record as JSON
//    led      prio 1  core 0  status blink patterns
// =============================================================================

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#include "gps.h"
#include "imu_mpu6050.h"
#include "led.h"
#include "net.h"
#include "record.h"
#include "sdlog.h"

static const char *TAG = "main";

static void fill_clock(clock_sample_t *c)
{
    c->valid = false;
    if (!gps_clock_synced()) return;
    struct timeval tv;
    gettimeofday(&tv, NULL);
    struct tm tm;
    localtime_r(&tv.tv_sec, &tm);   // uses CONFIG_SENSORHUB_TZ
    c->year = (uint16_t)(tm.tm_year + 1900);
    c->month = (uint8_t)(tm.tm_mon + 1);
    c->day = (uint8_t)tm.tm_mday;
    c->hour = (uint8_t)tm.tm_hour;
    c->minute = (uint8_t)tm.tm_min;
    c->second = (uint8_t)tm.tm_sec;
    c->valid = true;
}

static void sample_task(void *arg)
{
    (void)arg;
    const TickType_t period = pdMS_TO_TICKS(CONFIG_SENSORHUB_SAMPLE_INTERVAL_MS);
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t index = 0;
    record_t r;

    // If this loop ever hangs (e.g. a stuck I2C bus), the task watchdog
    // reboots the board instead of silently ending the log.
    ESP_ERROR_CHECK(esp_task_wdt_add(NULL));

    for (;;) {
        // Fixed-rate scheduling: no drift, unlike millis() polling in loop().
        xTaskDelayUntil(&last_wake, period);
        esp_task_wdt_reset();

        memset(&r, 0, sizeof(r));
        r.index = ++index;
        r.uptime_ms = (uint32_t)(esp_timer_get_time() / 1000);
        imu_read(&r.imu);
        gps_get(&r.gps);
        fill_clock(&r.clock);

        sdlog_submit(&r);
        net_submit(&r);
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "ESP32 Sensor Hub (ESP-IDF %s) starting...", esp_get_idf_version());

    // NVS is required by the Wi-Fi driver.
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    setenv("TZ", CONFIG_SENSORHUB_TZ, 1);
    tzset();

    led_start();
    imu_init();                         // non-fatal if the IMU is missing
    ESP_ERROR_CHECK(gps_start());
    ESP_ERROR_CHECK(sdlog_start());
    ESP_ERROR_CHECK(net_start());

    xTaskCreatePinnedToCore(sample_task, "sample", 4096, NULL, 7, NULL, 1);

    // app_main may return; the FreeRTOS tasks above keep running.
    // Print a short health line every 30 s.
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(30000));
        gps_sample_t g;
        gps_get(&g);
        ESP_LOGI(TAG, "health: sd=%s dropped=%lu gps_fix=%d sats=%u wifi=%s mqtt=%s heap=%lu",
                 sdlog_card_ok() ? "ok" : "FAIL", (unsigned long)sdlog_dropped(),
                 g.loc_valid, g.sats, net_wifi_up() ? "up" : "down",
                 net_mqtt_up() ? "up" : "down", (unsigned long)esp_get_free_heap_size());
    }
}
