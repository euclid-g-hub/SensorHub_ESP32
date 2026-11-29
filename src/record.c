#include "record.h"

#include <stdio.h>

int record_format_line(const record_t *r, char *out, size_t size)
{
    char imu[160];
    if (r->imu.ok) {
        snprintf(imu, sizeof(imu),
                 "AccelX:%.3fg, AccelY:%.3fg, AccelZ:%.3fg, "
                 "GyroX:%.3fdps, GyroY:%.3fdps, GyroZ:%.3fdps",
                 r->imu.ax_g, r->imu.ay_g, r->imu.az_g,
                 r->imu.gx_dps, r->imu.gy_dps, r->imu.gz_dps);
    } else {
        snprintf(imu, sizeof(imu),
                 "AccelX:N/A, AccelY:N/A, AccelZ:N/A, "
                 "GyroX:N/A, GyroY:N/A, GyroZ:N/A");
    }

    char lat[16] = "N/A", lon[16] = "N/A", spd[16] = "N/A", alt[16] = "N/A";
    char date[16] = "N/A", tim[16] = "N/A";
    const gps_sample_t *g = &r->gps;
    if (g->loc_valid) {
        snprintf(lat, sizeof(lat), "%.6f", g->lat_deg);
        snprintf(lon, sizeof(lon), "%.6f", g->lon_deg);
    }
    if (g->speed_valid) snprintf(spd, sizeof(spd), "%.2f", g->speed_kmh);
    if (g->alt_valid)   snprintf(alt, sizeof(alt), "%.2f", g->alt_m);
    if (r->clock.valid) {
        snprintf(date, sizeof(date), "%04u-%02u-%02u",
                 r->clock.year, r->clock.month, r->clock.day);
        snprintf(tim, sizeof(tim), "%02u:%02u:%02u",
                 r->clock.hour, r->clock.minute, r->clock.second);
    }

    return snprintf(out, size,
                    "Index:%lu, %s, Lat:%s, Lon:%s, Speed:%s, Alt:%s, Date:%s, Time:%s",
                    (unsigned long)r->index, imu, lat, lon, spd, alt, date, tim);
}

// Append helpers that write either a number or null.
#define JNUM(buf, fmt, ok, v) \
    ((ok) ? snprintf((buf), sizeof(buf), fmt, (v)) : snprintf((buf), sizeof(buf), "null"))

int record_format_json(const record_t *r, char *out, size_t size)
{
    const imu_sample_t *m = &r->imu;
    const gps_sample_t *g = &r->gps;
    char ax[16], ay[16], az[16], gx[16], gy[16], gz[16], tc[16];
    char lat[20], lon[20], alt[16], spd[16], crs[16], hdop[16], ts[32];

    JNUM(ax, "%.3f", m->ok, m->ax_g);
    JNUM(ay, "%.3f", m->ok, m->ay_g);
    JNUM(az, "%.3f", m->ok, m->az_g);
    JNUM(gx, "%.3f", m->ok, m->gx_dps);
    JNUM(gy, "%.3f", m->ok, m->gy_dps);
    JNUM(gz, "%.3f", m->ok, m->gz_dps);
    JNUM(tc, "%.2f", m->ok, m->temp_c);
    JNUM(lat, "%.6f", g->loc_valid, g->lat_deg);
    JNUM(lon, "%.6f", g->loc_valid, g->lon_deg);
    JNUM(alt, "%.2f", g->alt_valid, g->alt_m);
    JNUM(spd, "%.2f", g->speed_valid, g->speed_kmh);
    JNUM(crs, "%.1f", g->speed_valid, g->course_deg);
    JNUM(hdop, "%.2f", g->fix_quality > 0, g->hdop);

    if (r->clock.valid) {
        snprintf(ts, sizeof(ts), "\"%04u-%02u-%02uT%02u:%02u:%02u\"",
                 r->clock.year, r->clock.month, r->clock.day,
                 r->clock.hour, r->clock.minute, r->clock.second);
    } else {
        snprintf(ts, sizeof(ts), "null");
    }

    return snprintf(out, size,
                    "{\"idx\":%lu,\"uptime_ms\":%lu,"
                    "\"ax\":%s,\"ay\":%s,\"az\":%s,"
                    "\"gx\":%s,\"gy\":%s,\"gz\":%s,\"imu_temp\":%s,"
                    "\"lat\":%s,\"lon\":%s,\"alt\":%s,\"speed_kmh\":%s,\"course\":%s,"
                    "\"sats\":%u,\"hdop\":%s,\"fix\":%u,\"time\":%s}",
                    (unsigned long)r->index, (unsigned long)r->uptime_ms,
                    ax, ay, az, gx, gy, gz, tc,
                    lat, lon, alt, spd, crs,
                    (unsigned)g->sats, hdop, (unsigned)g->fix_quality, ts);
}
