#include "net.h"

#include <string.h>

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "led.h"
#include "mqtt_client.h"
#include "sdkconfig.h"

static const char *TAG = "net";

#if CONFIG_SENSORHUB_NET_ENABLE

static esp_mqtt_client_handle_t s_mqtt;
static QueueHandle_t s_mailbox;          // length 1, overwritten with newest record
static volatile bool s_wifi_up, s_mqtt_up, s_mqtt_started;

static void update_led(void)
{
    if (!s_wifi_up)      led_set_status(LED_WIFI_DOWN);
    else if (!s_mqtt_up) led_set_status(LED_MQTT_DOWN);
    else                 led_set_status(LED_OK);
}

static void wifi_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "Connecting to Wi-Fi \"%s\"", CONFIG_SENSORHUB_WIFI_SSID);
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        const wifi_event_sta_disconnected_t *d = data;
        if (s_wifi_up) ESP_LOGW(TAG, "Wi-Fi lost (reason %d), reconnecting", d->reason);
        s_wifi_up = false;
        s_mqtt_up = false;
        update_led();
        // Retry immediately; a failed scan already takes a couple of seconds.
        // (The Arduino sketch rebooted the ESP32 here, which also stopped logging.)
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = data;
        ESP_LOGI(TAG, "Wi-Fi connected, IP " IPSTR, IP2STR(&e->ip_info.ip));
        s_wifi_up = true;
        update_led();
        if (!s_mqtt_started) {
            esp_mqtt_client_start(s_mqtt);   // reconnects on its own after this
            s_mqtt_started = true;
        }
    }
}

static void mqtt_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    esp_mqtt_event_handle_t ev = data;
    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED:
        ESP_LOGI(TAG, "MQTT connected to %s", CONFIG_SENSORHUB_MQTT_URI);
        s_mqtt_up = true;
        esp_mqtt_client_subscribe(s_mqtt, CONFIG_SENSORHUB_MQTT_SUB_TOPIC, 0);
        update_led();
        break;
    case MQTT_EVENT_DISCONNECTED:
        if (s_mqtt_up) ESP_LOGW(TAG, "MQTT disconnected, retrying");
        s_mqtt_up = false;
        update_led();
        break;
    case MQTT_EVENT_DATA: {
        // Same behaviour as MQTT_TEST.ino: "10" on rpi/broadcast -> one long blink.
        const size_t tlen = strlen(CONFIG_SENSORHUB_MQTT_SUB_TOPIC);
        ESP_LOGI(TAG, "Message on %.*s: %.*s", ev->topic_len, ev->topic, ev->data_len, ev->data);
        if ((size_t)ev->topic_len == tlen &&
            memcmp(ev->topic, CONFIG_SENSORHUB_MQTT_SUB_TOPIC, tlen) == 0 &&
            ev->data_len == 2 && memcmp(ev->data, "10", 2) == 0) {
            ESP_LOGI(TAG, "Action: blink LED");
            led_blink_once(1250);
        }
        break;
    }
    case MQTT_EVENT_ERROR:
        if (ev->error_handle && ev->error_handle->error_type == MQTT_ERROR_TYPE_TCP_TRANSPORT) {
            ESP_LOGW(TAG, "MQTT transport error (broker %s unreachable?)", CONFIG_SENSORHUB_MQTT_URI);
        }
        break;
    default:
        break;
    }
}

static void publisher_task(void *arg)
{
    (void)arg;
    static record_t r;
    static char json[RECORD_JSON_MAX];
    for (;;) {
        if (xQueueReceive(s_mailbox, &r, portMAX_DELAY) != pdTRUE) continue;
        if (!s_mqtt_up) continue;
        int len = record_format_json(&r, json, sizeof(json));
        if (len <= 0 || len >= (int)sizeof(json)) continue;
        esp_mqtt_client_publish(s_mqtt, CONFIG_SENSORHUB_MQTT_PUB_TOPIC, json, len, 0, 0);
    }
}

esp_err_t net_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event, NULL));

    wifi_config_t wc = { 0 };
    strlcpy((char *)wc.sta.ssid, CONFIG_SENSORHUB_WIFI_SSID, sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, CONFIG_SENSORHUB_WIFI_PASSWORD, sizeof(wc.sta.password));
    wc.sta.threshold.authmode = (strlen(CONFIG_SENSORHUB_WIFI_PASSWORD) == 0)
                                    ? WIFI_AUTH_OPEN : WIFI_AUTH_WPA2_PSK;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));

    esp_mqtt_client_config_t mc = {
        .broker.address.uri = CONFIG_SENSORHUB_MQTT_URI,
        .credentials.client_id = CONFIG_SENSORHUB_MQTT_CLIENT_ID,
        .session.keepalive = 15,
        .network.reconnect_timeout_ms = 2000,   // same 2 s retry as the sketch
        .network.timeout_ms = 3000,
    };
    s_mqtt = esp_mqtt_client_init(&mc);
    if (!s_mqtt) return ESP_FAIL;
    esp_mqtt_client_register_event(s_mqtt, ESP_EVENT_ANY_ID, mqtt_event, NULL);

    s_mailbox = xQueueCreate(1, sizeof(record_t));
    if (!s_mailbox) return ESP_ERR_NO_MEM;
    if (xTaskCreatePinnedToCore(publisher_task, "mqtt_pub", 4096, NULL, 3, NULL, 0) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    update_led();
    ESP_ERROR_CHECK(esp_wifi_start());
    // Lowest latency for telemetry; the car's battery does not mind ~100 mA.
    esp_wifi_set_ps(WIFI_PS_NONE);
    return ESP_OK;
}

void net_submit(const record_t *r)
{
    if (s_mailbox) xQueueOverwrite(s_mailbox, r);
}

bool net_wifi_up(void) { return s_wifi_up; }
bool net_mqtt_up(void) { return s_mqtt_up; }

#else  // !CONFIG_SENSORHUB_NET_ENABLE

esp_err_t net_start(void) { ESP_LOGI(TAG, "Wi-Fi/MQTT disabled in menuconfig"); return ESP_OK; }
void net_submit(const record_t *r) { (void)r; }
bool net_wifi_up(void) { return false; }
bool net_mqtt_up(void) { return false; }

#endif
