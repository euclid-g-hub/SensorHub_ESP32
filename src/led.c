#include "led.h"

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#define LED_GPIO   ((gpio_num_t)CONFIG_SENSORHUB_LED_GPIO)
#define BLINK_ON_MS  200
#define BLINK_OFF_MS 200
#define CYCLE_MS     2000

static TaskHandle_t s_task;
static volatile led_status_t s_status = LED_OK;

static void on(void)  { gpio_set_level(LED_GPIO, 1); }
static void off(void) { gpio_set_level(LED_GPIO, 0); }

// Wait up to ms; returns a one-shot request (on-time in ms) if one arrived.
static uint32_t wait(uint32_t ms)
{
    uint32_t req = 0;
    xTaskNotifyWait(0, UINT32_MAX, &req, pdMS_TO_TICKS(ms));
    return req;
}

static void led_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t req = 0;
        int n = (int)s_status;
        uint32_t used = 0;
        for (int i = 0; i < n && !req; i++) {
            on();
            req = wait(BLINK_ON_MS);
            off();
            if (!req) req = wait(BLINK_OFF_MS);
            used += BLINK_ON_MS + BLINK_OFF_MS;
        }
        if (!req && used < CYCLE_MS) req = wait(CYCLE_MS - used);
        if (req) {               // one-shot long blink requested over MQTT
            off();
            vTaskDelay(pdMS_TO_TICKS(200));
            on();
            vTaskDelay(pdMS_TO_TICKS(req));
            off();
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }
}

void led_start(void)
{
    gpio_reset_pin(LED_GPIO);
    gpio_set_direction(LED_GPIO, GPIO_MODE_OUTPUT);
    off();
    xTaskCreatePinnedToCore(led_task, "led", 2048, NULL, 1, &s_task, 0);
}

void led_set_status(led_status_t s)
{
    s_status = s;
}

void led_blink_once(uint32_t on_ms)
{
    if (s_task && on_ms) xTaskNotify(s_task, on_ms, eSetValueWithOverwrite);
}
