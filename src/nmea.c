#include "nmea.h"

#include <stdlib.h>
#include <string.h>

#define MAX_FIELDS 20

void nmea_init(nmea_parser_t *p)
{
    memset(p, 0, sizeof(*p));
}

static int hexval(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// "4916.45" + 'N' -> 49.274167. Returns false on empty/bad field.
static bool parse_coord(const char *val, const char *hemi, int deg_digits, double *out)
{
    if (!val[0] || !hemi[0]) return false;
    size_t n = strlen(val);
    if (n < (size_t)deg_digits + 2) return false;
    for (int i = 0; i < deg_digits; i++) {
        if (val[i] < '0' || val[i] > '9') return false;
    }
    int deg = 0;
    for (int i = 0; i < deg_digits; i++) deg = deg * 10 + (val[i] - '0');
    char *end = NULL;
    double minutes = strtod(val + deg_digits, &end);
    if (end == val + deg_digits || minutes < 0.0 || minutes >= 60.0) return false;
    double d = deg + minutes / 60.0;
    switch (hemi[0]) {
    case 'N': case 'E': break;
    case 'S': case 'W': d = -d; break;
    default: return false;
    }
    *out = d;
    return true;
}

static bool two_digits(const char *s, uint8_t *out)
{
    if (s[0] < '0' || s[0] > '9' || s[1] < '0' || s[1] > '9') return false;
    *out = (uint8_t)((s[0] - '0') * 10 + (s[1] - '0'));
    return true;
}

// "hhmmss.ss"
static bool parse_time(const char *s, nmea_fix_t *fix)
{
    uint8_t h, m, sec;
    if (strlen(s) < 6) return false;
    if (!two_digits(s, &h) || !two_digits(s + 2, &m) || !two_digits(s + 4, &sec)) return false;
    if (h > 23 || m > 59 || sec > 60) return false;
    fix->hour = h; fix->minute = m; fix->second = sec;
    fix->time_valid = true;
    return true;
}

// "ddmmyy"
static bool parse_date(const char *s, nmea_fix_t *fix)
{
    uint8_t d, mo, y;
    if (strlen(s) != 6) return false;
    if (!two_digits(s, &d) || !two_digits(s + 2, &mo) || !two_digits(s + 4, &y)) return false;
    if (d < 1 || d > 31 || mo < 1 || mo > 12) return false;
    // NEO-6M reports 1980/2080-ish garbage dates before it has almanac;
    // only accept 2020..2079.
    if (y < 20 || y > 79) return false;
    fix->day = d; fix->month = mo; fix->year = (uint16_t)(2000 + y);
    fix->date_valid = true;
    return true;
}

static void handle_gga(char **f, int n, nmea_fix_t *fix)
{
    // $xxGGA,time,lat,N,lon,E,quality,sats,hdop,alt,M,geoid,M,age,station*cs
    if (n < 10) return;
    if (f[1][0]) parse_time(f[1], fix);
    fix->fix_quality = (uint8_t)atoi(f[6]);
    fix->sats = (uint8_t)atoi(f[7]);
    fix->hdop = f[8][0] ? (float)atof(f[8]) : 99.99f;

    double lat, lon;
    if (fix->fix_quality > 0 &&
        parse_coord(f[2], f[3], 2, &lat) && parse_coord(f[4], f[5], 3, &lon)) {
        fix->lat_deg = lat;
        fix->lon_deg = lon;
        fix->loc_valid = true;
    } else {
        fix->loc_valid = false;
    }
    if (fix->fix_quality > 0 && f[9][0]) {
        fix->alt_m = (float)atof(f[9]);
        fix->alt_valid = true;
    } else {
        fix->alt_valid = false;
    }
}

static void handle_rmc(char **f, int n, nmea_fix_t *fix)
{
    // $xxRMC,time,status,lat,N,lon,E,speed_kn,course,date,magvar,E[,mode]*cs
    if (n < 10) return;
    if (f[1][0]) parse_time(f[1], fix);
    if (f[9][0]) parse_date(f[9], fix);
    fix->rmc_active = (f[2][0] == 'A');

    double lat, lon;
    if (fix->rmc_active &&
        parse_coord(f[3], f[4], 2, &lat) && parse_coord(f[5], f[6], 3, &lon)) {
        fix->lat_deg = lat;
        fix->lon_deg = lon;
        fix->loc_valid = true;
    } else {
        fix->loc_valid = false;
    }
    if (fix->rmc_active && f[7][0]) {
        fix->speed_kmh = (float)(atof(f[7]) * 1.852);
        fix->course_deg = f[8][0] ? (float)atof(f[8]) : 0.0f;
        fix->speed_valid = true;
    } else {
        fix->speed_valid = false;
    }
}

nmea_type_t nmea_parse_sentence(const char *s, nmea_fix_t *fix)
{
    char work[NMEA_MAX_SENTENCE];
    size_t len = strlen(s);
    while (len && (s[len - 1] == '\r' || s[len - 1] == '\n')) len--;
    if (len < 9 || len >= sizeof(work) || s[0] != '$') return NMEA_BAD;
    memcpy(work, s, len);
    work[len] = '\0';

    // Checksum: XOR of everything between '$' and '*'
    char *star = strrchr(work, '*');
    if (!star || (size_t)(star - work) + 3 != len) return NMEA_BAD;
    int h1 = hexval(star[1]), h2 = hexval(star[2]);
    if (h1 < 0 || h2 < 0) return NMEA_BAD;
    uint8_t want = (uint8_t)((h1 << 4) | h2), got = 0;
    for (char *c = work + 1; c < star; c++) got ^= (uint8_t)*c;
    if (got != want) return NMEA_BAD;
    *star = '\0';

    // Split on commas, keeping empty fields.
    char *f[MAX_FIELDS];
    int n = 0;
    char *p = work + 1;
    f[n++] = p;
    while (*p && n < MAX_FIELDS) {
        if (*p == ',') { *p = '\0'; f[n++] = p + 1; }
        p++;
    }
    // Pad missing trailing fields with "" so handlers can index safely.
    static char empty[] = "";
    for (int i = n; i < MAX_FIELDS; i++) f[i] = empty;

    if (strlen(f[0]) != 5) return NMEA_OTHER;   // talker(2) + type(3)
    const char *type = f[0] + 2;
    if (strcmp(type, "GGA") == 0) { handle_gga(f, n, fix); return NMEA_GGA; }
    if (strcmp(type, "RMC") == 0) { handle_rmc(f, n, fix); return NMEA_RMC; }
    return NMEA_OTHER;
}

nmea_type_t nmea_feed(nmea_parser_t *p, char c, nmea_fix_t *fix)
{
    if (c == '$') {           // start of sentence (also resyncs after garbage)
        p->len = 0;
        p->in_sentence = true;
    }
    if (!p->in_sentence) return NMEA_NONE;

    if (c == '\n' || c == '\r') {
        p->in_sentence = false;
        if (p->len == 0) return NMEA_NONE;
        p->buf[p->len] = '\0';
        p->len = 0;
        nmea_type_t t = nmea_parse_sentence(p->buf, fix);
        if (t == NMEA_BAD) p->n_bad++; else p->n_ok++;
        return t;
    }
    if (p->len >= sizeof(p->buf) - 1) {   // overlong: drop it
        p->in_sentence = false;
        p->len = 0;
        p->n_bad++;
        return NMEA_BAD;
    }
    p->buf[p->len++] = c;
    return NMEA_NONE;
}
