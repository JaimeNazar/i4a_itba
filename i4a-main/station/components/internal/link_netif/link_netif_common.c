#include "link_netif_common.h"

static const char* TAG = "==> link_netif_common";

esp_netif_t* link_netif_new(const esp_netif_config_t* config)
{
    esp_netif_t *netif = esp_netif_new(config);

    if (netif == NULL) {
        ESP_LOGE(TAG, "esp_netif_new failed!");
    }
    return netif;
}

esp_err_t link_netif_esp_netif_attach(esp_netif_t * esp_netif, esp_err_t (*post_attach_callback)(esp_netif_t *, void *))
{

    link_netif_driver_t driver = calloc(1, sizeof(struct link_netif_driver));
    if (driver == NULL)
    {
        ESP_LOGE(TAG, "No memory to create a ring-link interface handle");
        return ESP_FAIL;
    }

    driver->base.post_attach = post_attach_callback;
    ESP_LOGI(TAG, "esp_link_create_if_driver() called");
    
    if (driver == NULL)
    {
        ESP_LOGE(TAG, "Failed to create ring-link interface handle");
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "link_netif_esp_netif_attach(esp_netif_t * esp_netif) called");

    return esp_netif_attach(esp_netif, driver);
}
