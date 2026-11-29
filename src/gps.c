#include "gps.h"

#include <string.h>
#include <sys/time.h>
#include <time.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nmea.h"
#include "sdkconfig.h"

static const char *TAG = "gps";

#define GPS_UART       ((uart_port_t)CONFIG_SENSORHUB_GPS_UART_NUM)
#define UART_RX_BUF    2048        // ~2 s of NMEA at 9600 baud
#define READ_CHUNK     128
#define CLOCK_RESYNC_US (60LL * 1000 * 1000)
#define NO_DATA_WARN_US (5LL * 1000 * 1000)

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static gps_sample_t s_latest;
static int64_t s_loc_time_us;       // when position was last valid
static int64_t s_alt_time_us;
static int64_t s_speed_time_us;
static volatile bool s_clock_synced;

// Days since 1970-01-01 for a proleptic Gregorian date (no TZ involved).
static int64_t days_from_civil(int y, unsigned m, unsigned d)
{
    y -= m <= 2;
    const int64_t era = (y >= 0 ? y : y - 399) / 400;
    const unsigned yoe = (unsigned)(y - era * 400);
    const unsigned doy = (153 * (m + (m > 2 ? -3 : 9)) + 2) / 5 + d - 1;
    const unsigned doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    return era * 146097 + (int64_t)doe - 719468;
}

static void maybe_set_clock(const nmea_fix_t *f)
{
    static int64_t last_sync_us = -CLOCK_RESYNC_US;
    if (!f->rmc_active || !f->time_valid || !f->date_valid) return;
    int64_t now_us = esp_timer_get_time();
    if (s_clock_synced && now_us - last_sync_us < CLOCK_RESYNC_US) return;

    int64_t days = days_from_civil(f->year, f->month, f->day);
    struct timeval tv = {
        .tv_sec = (time_t)(days * 86400 + f->hour * 3600 + f->minute * 60 + f->second),
        .tv_usec = 0,
    };
    settimeofday(&tv, NULL);
    last_sync_us = now_us;
    if (!s_clock_synced) {
        ESP_LOGI(TAG, "Clock set from GPS: %04u-%02u-%02u %02u:%02u:%02u UTC",
                 f->year, f->month, f->day, f->hour, f->minute, f->second);
    }
    s_clock_synced = true;
}

static void publish_fix(const nmea_fix_t *f, nmea_type_t t)
{
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_lock);
    if (f->loc_valid) {
        s_latest.lat_deg = f->lat_deg;
        s_latest.lon_deg = f->lon_deg;
        s_loc_time_us = now;
    }
    if (t == NMEA_GGA) {
        s_latest.fix_quality = f->fix_quality;
        s_latest.sats = f->sats;
        s_latest.hdop = f->hdop;
        if (f->alt_valid) {
            s_latest.alt_m = f->alt_m;
            s_alt_time_us = now;
        }
    }
    if (t == NMEA_RMC && f->speed_valid) {
        s_latest.speed_kmh = f->speed_kmh;
        s_latest.course_deg = f->course_deg;
        s_speed_time_us = now;
    }
    taskEXIT_CRITICAL(&s_lock);
}

static void gps_task(void *arg)
{
    (void)arg;
    nmea_parser_t parser;
    nmea_fix_t fix;
    nmea_init(&parser);
    memset(&fix, 0, sizeof(fix));

    uint8_t buf[READ_CHUNK];
    int64_t last_rx_us = esp_timer_get_time();
    bool warned = false;

    for (;;) {
        int n = uart_read_bytes(GPS_UART, buf, sizeof(buf), pdMS_TO_TICKS(100));
        int64_t now = esp_timer_get_time();
        if (n <= 0) {
            if (!warned && now - last_rx_us > NO_DATA_WARN_US) {
                ESP_LOGW(TAG, "No data from GPS on UART%d RX=GPIO%d for 5 s - check wiring/baud",
                         CONFIG_SENSORHUB_GPS_UART_NUM, CONFIG_SENSORHUB_GPS_RX_GPIO);
                warned = true;
            }
            continue;
        }
        last_rx_us = now;
        warned = false;

        for (int i = 0; i < n; i++) {
            nmea_type_t t = nmea_feed(&parser, (char)buf[i], &fix);
            if (t == NMEA_GGA || t == NMEA_RMC) {
                publish_fix(&fix, t);
                if (t == NMEA_RMC) maybe_set_clock(&fix);
            }
        }
    }
}

esp_err_t gps_start(void)
{
    const uart_config_t cfg = {
        .baud_rate = CONFIG_SENSORHUB_GPS_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    esp_err_t err = uart_driver_install(GPS_UART, UART_RX_BUF, 0, 0, NULL, 0);
    if (err != ESP_OK) return err;
    if ((err = uart_param_config(GPS_UART, &cfg)) != ESP_OK) return err;
    err = uart_set_pin(GPS_UART, CONFIG_SENSORHUB_GPS_TX_GPIO, CONFIG_SENSORHUB_GPS_RX_GPIO,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) return err;

    // Core 1 (APP CPU) keeps it away from the Wi-Fi stack on core 0.
    if (xTaskCreatePinnedToCore(gps_task, "gps", 4096, NULL, 6, NULL, 1) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "GPS on UART%d RX=GPIO%d TX=GPIO%d @ %d baud",
             CONFIG_SENSORHUB_GPS_UART_NUM, CONFIG_SENSORHUB_GPS_RX_GPIO,
             CONFIG_SENSORHUB_GPS_TX_GPIO, CONFIG_SENSORHUB_GPS_BAUD);
    return ESP_OK;
}

void gps_get(gps_sample_t *out)
{
    const int64_t stale = (int64_t)CONFIG_SENSORHUB_GPS_STALE_MS * 1000;
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_lock);
    *out = s_latest;
    out->loc_valid   = s_loc_time_us   && (now - s_loc_time_us   < stale);
    out->alt_valid   = s_alt_time_us   && (now - s_alt_time_us   < stale);
    out->speed_valid = s_speed_time_us && (now - s_speed_time_us < stale);
    taskEXIT_CRITICAL(&s_lock);
}

bool gps_clock_synced(void)
{
    return s_clock_synced;
}
