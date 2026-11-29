// Minimal NMEA 0183 parser for u-blox NEO-6M (replaces TinyGPS++).
// Handles GGA and RMC from any talker (GP, GN, GL...), checks checksums.
// Plain C with no ESP-IDF dependencies so it can be unit-tested on a PC.
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define NMEA_MAX_SENTENCE 96   // spec max is 82 chars incl. $ and CRLF

typedef enum {
    NMEA_NONE = 0,
    NMEA_GGA,
    NMEA_RMC,
    NMEA_OTHER,     // valid checksum, sentence type we ignore (GSV, VTG ...)
    NMEA_BAD,       // checksum error or malformed
} nmea_type_t;

typedef struct {
    // Time (UTC). From RMC or GGA.
    bool     time_valid;
    uint8_t  hour, minute, second;
    // Date (UTC). From RMC only.
    bool     date_valid;
    uint16_t year;
    uint8_t  month, day;
    // Position
    bool     loc_valid;
    double   lat_deg, lon_deg;
    // GGA extras
    bool     alt_valid;
    float    alt_m;
    uint8_t  fix_quality;
    uint8_t  sats;
    float    hdop;
    // RMC extras
    bool     rmc_active;   // RMC status 'A' (fix) vs 'V' (no fix)
    bool     speed_valid;
    float    speed_kmh;
    float    course_deg;
} nmea_fix_t;

typedef struct {
    char   buf[NMEA_MAX_SENTENCE];
    size_t len;
    bool   in_sentence;
    uint32_t n_ok, n_bad;
} nmea_parser_t;

void nmea_init(nmea_parser_t *p);

// Feed one byte. When a complete sentence has been received, it is parsed
// into *fix (only the fields that sentence carries are touched) and its type
// is returned. Otherwise NMEA_NONE.
nmea_type_t nmea_feed(nmea_parser_t *p, char c, nmea_fix_t *fix);

// Parse one complete sentence ("$....*hh", CR/LF optional). Exposed for tests.
nmea_type_t nmea_parse_sentence(const char *s, nmea_fix_t *fix);
