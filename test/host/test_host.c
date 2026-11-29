// Host unit tests for nmea.c and record.c (gcc on a PC, no ESP-IDF).
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "nmea.h"
#include "record.h"

static int fails;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); fails++; } } while (0)

static void with_cs(const char *body, char *out)
{
    unsigned char cs = 0;
    for (const char *p = body; *p; p++) cs ^= (unsigned char)*p;
    sprintf(out, "$%s*%02X\r\n", body, cs);
}

static nmea_type_t feed_str(nmea_parser_t *p, const char *s, nmea_fix_t *f)
{
    nmea_type_t last = NMEA_NONE;
    for (; *s; s++) {
        nmea_type_t t = nmea_feed(p, *s, f);
        if (t != NMEA_NONE) last = t;
    }
    return last;
}

int main(void)
{
    nmea_parser_t p; nmea_fix_t f; char s[128];

    // 1. Textbook sentences (known-good checksums)
    nmea_init(&p); memset(&f, 0, sizeof f);
    CHECK(feed_str(&p, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n", &f) == NMEA_GGA);
    CHECK(f.loc_valid && fabs(f.lat_deg - 48.1173) < 1e-4 && fabs(f.lon_deg - 11.516667) < 1e-5);
    CHECK(f.alt_valid && fabs(f.alt_m - 545.4f) < 0.01f && f.sats == 8 && f.fix_quality == 1);
    CHECK(f.time_valid && f.hour == 12 && f.minute == 35 && f.second == 19);
    CHECK(feed_str(&p, "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A\r\n", &f) == NMEA_RMC);
    CHECK(f.speed_valid && fabs(f.speed_kmh - 22.4f * 1.852f) < 0.01f);
    CHECK(!f.date_valid);   // 1994 rejected as implausible

    // 2. Batangas Racing Circuit, NEO-6M style with GN talker, southern/western sign check
    memset(&f, 0, sizeof f);
    with_cs("GNRMC,072554.00,A,1349.22136,N,12116.65162,E,0.049,,261125,,,A", s);
    CHECK(feed_str(&p, s, &f) == NMEA_RMC);
    CHECK(f.loc_valid && fabs(f.lat_deg - 13.820356) < 1e-5 && fabs(f.lon_deg - 121.277527) < 1e-5);
    CHECK(f.date_valid && f.year == 2025 && f.month == 11 && f.day == 26);
    CHECK(f.rmc_active && f.speed_valid && fabs(f.speed_kmh - 0.0907f) < 0.001f);
    with_cs("GPGGA,072554.00,3351.000,S,15112.000,W,1,05,1.8,12.0,M,,M,,", s);
    CHECK(feed_str(&p, s, &f) == NMEA_GGA && f.lat_deg < 0 && f.lon_deg < 0);

    // 3. No fix (what a NEO-6M sends indoors) -> everything invalid, not 2000-00-00
    memset(&f, 0, sizeof f);
    with_cs("GPRMC,,V,,,,,,,,,,N", s);
    CHECK(feed_str(&p, s, &f) == NMEA_RMC && !f.loc_valid && !f.time_valid && !f.date_valid && !f.speed_valid);
    with_cs("GPGGA,,,,,,0,00,99.99,,,,,,", s);
    CHECK(feed_str(&p, s, &f) == NMEA_GGA && !f.loc_valid && !f.alt_valid);

    // 4. Corrupted checksum, garbage, overlong, sentence split across reads, other types
    CHECK(feed_str(&p, "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48\r\n", &f) == NMEA_BAD);
    nmea_feed(&p, (char)0xff, &f); nmea_feed(&p, 0, &f);
    with_cs("GPGSV,1,1,00", s);
    char g2[160]; snprintf(g2, sizeof g2, "garbage%s", s);
    CHECK(feed_str(&p, g2, &f) == NMEA_OTHER);
    char longs[200]; memset(longs, 'A', sizeof longs); longs[0] = '$'; longs[199] = 0;
    CHECK(feed_str(&p, longs, &f) == NMEA_BAD);
    memset(&f, 0, sizeof f);
    with_cs("GNRMC,072554.00,A,1349.22136,N,12116.65162,E,0.049,,261125,,,A", s);
    char a[64]; size_t half = strlen(s) / 2; memcpy(a, s, half); a[half] = 0;
    CHECK(feed_str(&p, a, &f) == NMEA_NONE);
    CHECK(feed_str(&p, s + half, &f) == NMEA_RMC && f.loc_valid);

    // 5. Log line identical in shape to the Arduino sketch's output
    record_t r; memset(&r, 0, sizeof r);
    r.index = 1; r.imu.ok = true;
    r.imu.ax_g = 0.113f; r.imu.ay_g = 0.267f; r.imu.az_g = 0.986f;
    r.imu.gx_dps = -1.588f; r.imu.gy_dps = 0.076f; r.imu.gz_dps = 0.038f;
    char line[RECORD_LINE_MAX];
    record_format_line(&r, line, sizeof line);
    const char *want_nofix = "Index:1, AccelX:0.113g, AccelY:0.267g, AccelZ:0.986g, GyroX:-1.588dps, "
                             "GyroY:0.076dps, GyroZ:0.038dps, Lat:N/A, Lon:N/A, Speed:N/A, Alt:N/A, Date:N/A, Time:N/A";
    CHECK(strcmp(line, want_nofix) == 0);
    printf("%s\n", line);

    r.index = 4294967295u;
    r.imu.ax_g = -1.999f; r.imu.ay_g = -1.999f; r.imu.az_g = -1.999f;
    r.imu.gx_dps = -249.999f; r.imu.gy_dps = -249.999f; r.imu.gz_dps = -249.999f;
    r.gps.loc_valid = r.gps.alt_valid = r.gps.speed_valid = true;
    r.gps.lat_deg = -89.999999; r.gps.lon_deg = -179.999999; r.gps.alt_m = -1234.56f; r.gps.speed_kmh = 299.99f;
    r.clock = (clock_sample_t){ true, 2025, 11, 26, 7, 25, 54 };
    int n = record_format_line(&r, line, sizeof line);
    CHECK(n > 0 && n < RECORD_LINE_MAX);   // worst case fits
    printf("%s\n", line);

    char json[RECORD_JSON_MAX];
    r.gps.sats = 12; r.gps.hdop = 99.99f; r.gps.fix_quality = 1; r.gps.course_deg = 359.9f; r.imu.temp_c = -40.0f;
    n = record_format_json(&r, json, sizeof json);
    CHECK(n > 0 && n < RECORD_JSON_MAX);
    printf("%s\n", json);
    r.imu.ok = false; memset(&r.gps, 0, sizeof r.gps); r.clock.valid = false;
    record_format_json(&r, json, sizeof json);
    printf("%s\n", json);
    CHECK(strstr(json, "\"ax\":null") && strstr(json, "\"lat\":null") && strstr(json, "\"time\":null"));

    printf(fails ? "%d FAILED\n" : "ALL PASSED\n", fails);
    return fails != 0;
}
