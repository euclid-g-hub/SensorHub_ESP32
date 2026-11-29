// One telemetry record and its two text encodings (SD log line, MQTT JSON).
// Plain C with no ESP-IDF dependencies so it can be unit-tested on a PC.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef struct {
    bool  ok;               // false if the IMU is missing or the read failed
    float ax_g, ay_g, az_g; // acceleration in g
    float gx_dps, gy_dps, gz_dps; // angular rate in deg/s
    float temp_c;
} imu_sample_t;

typedef struct {
    bool   loc_valid;
    double lat_deg, lon_deg;
    bool   alt_valid;
    float  alt_m;
    bool   speed_valid;
    float  speed_kmh;
    float  course_deg;
    uint8_t sats;
    float  hdop;
    uint8_t fix_quality;    // GGA quality: 0 none, 1 GPS, 2 DGPS ...
} gps_sample_t;

typedef struct {
    bool     valid;         // false until the clock has been set from GPS
    uint16_t year;
    uint8_t  month, day, hour, minute, second;
} clock_sample_t;

typedef struct {
    uint32_t       index;   // 1, 2, 3 ... per boot (same as the Arduino "Index")
    uint32_t       uptime_ms;
    imu_sample_t   imu;
    gps_sample_t   gps;
    clock_sample_t clock;
} record_t;

// SD/console line. Same field names, order and units as the Arduino
// GPS_TEST.ino sketch so existing parsing scripts keep working:
// "Index:1, AccelX:0.113g, ... , Lat:N/A, Lon:N/A, Speed:N/A, Alt:N/A, Date:N/A, Time:N/A"
// Returns the snprintf length (>= size means truncated).
int record_format_line(const record_t *r, char *out, size_t size);

// Flat JSON object for MQTT. Invalid values are null.
int record_format_json(const record_t *r, char *out, size_t size);

#define RECORD_LINE_MAX 320
#define RECORD_JSON_MAX 448
