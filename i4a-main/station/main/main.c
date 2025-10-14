#include <stdio.h>
#include "esp_event.h"
#include "esp_check.h"

#include "config.h"
#include "utils.h"
#include "wifi.h"
#include "link.h"
#include "device.h"
#include "client.h"

static const char *TAG = "==> main";

#define TRANSMISSION_SIZE 16384// 32KB
const uint8_t message[TRANSMISSION_SIZE] = { 0 };

void app_main(void) {

    config_setup();
    config_print();

    Device device;
    DevicePtr device_ptr = &device;

    const char *wifi_ssid_prefix = "AP_nodo_1";
    const char *wifi_password = "test123456";
    const char *device_uuid = "ESP_02";
    uint16_t device_orientation = 0;
    uint8_t ap_channel_to_emit = 6;
    uint8_t ap_max_sta_connections = 4;
    uint8_t device_is_root = 0;
    Device_Mode mode = STATION;

    ESP_ERROR_CHECK(wifi_init());

    ESP_ERROR_CHECK(link_init());

    device_init(device_ptr, device_uuid, device_orientation, wifi_ssid_prefix, wifi_password, ap_channel_to_emit, ap_max_sta_connections, device_is_root, mode);
    
    device_start_station(device_ptr);
    device_connect_station(device_ptr);

    // For speed testing
    // clock_t transferStart, transferEnd;

    // uint16_t len = sizeof(message) / sizeof(message[0]);
    // int msgs = 0;
    // while (1) {

    //     transferStart = clock();
    //     bool success = client_send_message(message, len);
    //     transferEnd = clock();

    //     if (!success) {
    //         ESP_LOGE("CLIENT", "Error sending message, retrying in 10 seconds...");
    //         vTaskDelay(pdMS_TO_TICKS(10000)); // Retry after 10 seconds on failure
    //     } else {
    //         ESP_LOGI("CLIENT", "Transfer speed: %f KB/s", 16 / ((float)(transferEnd - transferStart)/ CLOCKS_PER_SEC));
    //         vTaskDelay(pdMS_TO_TICKS(5000));  // Wait 5 seconds between successful sends
    //         msgs++;
    //     }
    // }

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000)); // Let background tasks run
    }
}
