#include "spi.h"
#include "spi_ap.h"
#include "spi_station.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

#include "ring_link_payload.h"

esp_err_t spi_init(QueueHandle_t **rx_queue) {
    return ESP_OK;
}


esp_err_t spi_transmit(void *p, size_t len) {
    return ESP_OK;
}

esp_err_t spi_free_rx_buffer(void *p) {
    return ESP_OK;
}