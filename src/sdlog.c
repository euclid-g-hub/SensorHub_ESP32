#include "sdlog.h"

#include <dirent.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "driver/gpio.h"
#include "driver/sdspi_host.h"
#include "driver/spi_common.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "sdmmc_cmd.h"

#if CONFIG_SENSORHUB_SD_ENABLE
static const char *TAG = "sdlog";
#endif

#define MOUNT_POINT    "/sdcard"
#define QUEUE_DEPTH     32           // 16 s of backlog at 2 Hz while the card is slow
#define REMOUNT_PERIOD_MS 3000

static QueueHandle_t s_q;
static volatile bool s_card_ok;
static volatile uint32_t s_dropped;

#if CONFIG_SENSORHUB_SD_ENABLE
static sdmmc_card_t *s_card;
static FILE *s_file;
static bool s_bus_ready;
static unsigned s_file_index;
static char s_path[48];

// Next free N for /sdcard/datalog-N.txt (same naming as the later Arduino logs).
static unsigned next_log_index(void)
{
    unsigned max = 0;
    DIR *d = opendir(MOUNT_POINT);
    if (!d) return 1;
    struct dirent *e;
    while ((e = readdir(d)) != NULL) {
        unsigned n;
        // FATFS may report names in upper case
        if (sscanf(e->d_name, "datalog-%u.txt", &n) == 1 ||
            sscanf(e->d_name, "DATALOG-%u.TXT", &n) == 1) {
            if (n > max) max = n;
        }
    }
    closedir(d);
    return max + 1;
}

static void card_close(void)
{
    if (s_file) {
        fclose(s_file);
        s_file = NULL;
    }
    if (s_card) {
        esp_vfs_fat_sdcard_unmount(MOUNT_POINT, s_card);
        s_card = NULL;
    }
    s_card_ok = false;
}

static bool card_open(void)
{
    if (!s_bus_ready) {
        spi_bus_config_t bus = {
            .mosi_io_num = CONFIG_SENSORHUB_SD_MOSI_GPIO,
            .miso_io_num = CONFIG_SENSORHUB_SD_MISO_GPIO,
            .sclk_io_num = CONFIG_SENSORHUB_SD_SCK_GPIO,
            .quadwp_io_num = -1,
            .quadhd_io_num = -1,
            .max_transfer_sz = 4096,
        };
        esp_err_t err = spi_bus_initialize(SPI3_HOST, &bus, SDSPI_DEFAULT_DMA);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "SPI bus init failed: %s", esp_err_to_name(err));
            return false;
        }
        // Cheap modules sometimes lack a MISO pull-up; SD needs one.
        gpio_set_pull_mode(CONFIG_SENSORHUB_SD_MISO_GPIO, GPIO_PULLUP_ONLY);
        s_bus_ready = true;
    }

    sdmmc_host_t host = SDSPI_HOST_DEFAULT();
    host.slot = SPI3_HOST;
    host.max_freq_khz = CONFIG_SENSORHUB_SD_FREQ_KHZ;

    sdspi_device_config_t slot = SDSPI_DEVICE_CONFIG_DEFAULT();
    slot.gpio_cs = CONFIG_SENSORHUB_SD_CS_GPIO;
    slot.host_id = SPI3_HOST;

    esp_vfs_fat_sdmmc_mount_config_t mcfg = {
        .format_if_mount_failed = false,   // never wipe a card with race data on it
        .max_files = 3,
        .allocation_unit_size = 16 * 1024,
    };

    esp_err_t err = esp_vfs_fat_sdspi_mount(MOUNT_POINT, &host, &slot, &mcfg, &s_card);
    if (err != ESP_OK) {
        s_card = NULL;
        return false;
    }

    s_file_index = next_log_index();
    snprintf(s_path, sizeof(s_path), MOUNT_POINT "/datalog-%u.txt", s_file_index);
    s_file = fopen(s_path, "a");
    if (!s_file) {
        ESP_LOGE(TAG, "Cannot create %s", s_path);
        card_close();
        return false;
    }
    fprintf(s_file, "ESP32 Sensor Hub Log - MPU6050 (ESP-IDF)\n");
    fprintf(s_file, "Log file index: %u\n", s_file_index);
    fflush(s_file);
    fsync(fileno(s_file));

    s_card_ok = true;
    ESP_LOGI(TAG, "SD card %s, %llu MB, logging to %s", s_card->cid.name,
             ((unsigned long long)s_card->csd.capacity * s_card->csd.sector_size) / (1024 * 1024),
             s_path);
    return true;
}
#endif // CONFIG_SENSORHUB_SD_ENABLE

static void sdlog_task(void *arg)
{
    (void)arg;
    record_t r;
    char line[RECORD_LINE_MAX];

#if CONFIG_SENSORHUB_SD_ENABLE
    int64_t last_sync_us = esp_timer_get_time();
    int64_t last_mount_try_us = 0;
    bool dirty = false;
    bool warned = false;

    if (!card_open()) {
        ESP_LOGE(TAG, "SD init failed (CS=GPIO%d) - check card/wiring. Will keep retrying.",
                 CONFIG_SENSORHUB_SD_CS_GPIO);
        warned = true;
    }
    last_mount_try_us = esp_timer_get_time();
#endif

    for (;;) {
        bool got = xQueueReceive(s_q, &r, pdMS_TO_TICKS(250)) == pdTRUE;

        if (got) {
            record_format_line(&r, line, sizeof(line));
            // printf goes to the USB serial monitor, like Serial.println().
            printf("%s\n", line);
        }

#if CONFIG_SENSORHUB_SD_ENABLE
        int64_t now = esp_timer_get_time();

        if (!s_card_ok && now - last_mount_try_us > (int64_t)REMOUNT_PERIOD_MS * 1000) {
            last_mount_try_us = now;
            if (card_open()) {
                warned = false;
            } else if (!warned) {
                ESP_LOGW(TAG, "SD card still not available, retrying every %d s", REMOUNT_PERIOD_MS / 1000);
                warned = true;
            }
        }

        if (got && s_card_ok) {
            if (fputs(line, s_file) < 0 || fputc('\n', s_file) == EOF) {
                ESP_LOGE(TAG, "Write failed - card removed? Remounting.");
                card_close();
                continue;
            }
            dirty = true;
        }

        if (dirty && s_card_ok &&
            now - last_sync_us >= (int64_t)CONFIG_SENSORHUB_SD_SYNC_MS * 1000) {
            last_sync_us = now;
            dirty = false;
            if (fflush(s_file) != 0 || fsync(fileno(s_file)) != 0) {
                ESP_LOGE(TAG, "Flush failed - card removed? Remounting.");
                card_close();
            }
        }
#endif
    }
}

esp_err_t sdlog_start(void)
{
    s_q = xQueueCreate(QUEUE_DEPTH, sizeof(record_t));
    if (!s_q) return ESP_ERR_NO_MEM;
    // SD writes can stall for 100+ ms; a separate low-priority task keeps
    // that from delaying sampling.
    if (xTaskCreatePinnedToCore(sdlog_task, "sdlog", 6144, NULL, 4, NULL, 1) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

bool sdlog_submit(const record_t *r)
{
    if (xQueueSend(s_q, r, 0) != pdTRUE) {
        s_dropped++;
        return false;
    }
    return true;
}

bool sdlog_card_ok(void)
{
    return s_card_ok;
}

uint32_t sdlog_dropped(void)
{
    return s_dropped;
}
