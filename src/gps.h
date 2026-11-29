// NEO-6M GPS: a FreeRTOS task drains the UART continuously and keeps the
// latest fix. Also sets the ESP32 system clock from GPS time.
#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "record.h"

esp_err_t gps_start(void);

// Copy of the latest fix. Fields older than CONFIG_SENSORHUB_GPS_STALE_MS
// are reported invalid.
void gps_get(gps_sample_t *out);

// True once the system clock has been set from a valid GPS time+date.
bool gps_clock_synced(void);
