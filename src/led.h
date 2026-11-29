// Status LED (on-board LED on GPIO2 of the DevKit). Runs in its own task so
// blinking never delays anything else (the Arduino sketch used delay()).
//
// Repeating pattern every 2 s, same meaning as MQTT_TEST.ino:
//   2 blinks  - Wi-Fi not connected
//   3 blinks  - Wi-Fi OK, MQTT broker not connected
//   1 blink   - all links up (heartbeat)
// One 1.25 s blink - "10" received on rpi/broadcast
#pragma once

#include <stdint.h>

typedef enum {
    LED_OK = 1,
    LED_WIFI_DOWN = 2,
    LED_MQTT_DOWN = 3,
} led_status_t;

void led_start(void);
void led_set_status(led_status_t s);
void led_blink_once(uint32_t on_ms);
