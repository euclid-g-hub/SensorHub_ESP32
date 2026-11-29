// Wi-Fi station + MQTT link to the Raspberry Pi 5 broker.
// Ported from MQTT_TEST.ino, but fully non-blocking: if Wi-Fi or the broker
// is down, sampling and SD logging carry on and the link retries by itself.
#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "record.h"

esp_err_t net_start(void);

// Hand the newest record to the MQTT publisher. Never blocks; if the
// publisher is busy the older unsent record is replaced (live telemetry
// wants the latest value, the SD card has the full history).
void net_submit(const record_t *r);

bool net_wifi_up(void);
bool net_mqtt_up(void);
