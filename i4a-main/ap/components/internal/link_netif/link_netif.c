#include "link_netif.h"

static const char* TAG = "==> link_netif";
static QueueHandle_t link_netif_queue = NULL;


static esp_err_t link_netif_handler(link_payload_t *p)
{
    if (link_payload_is_for_device(p))  // payload for me
    {
        return link_rx_netif_receive(p);
    }
    else  // not for me, warn and discard
    {
        ESP_LOGW(TAG, "Discarding packet. id '%i' ('%s').", p->id, p->buffer);
        return ESP_OK;        
    }
}

static void link_netif_process_task(void *pvParameters)
{
    link_payload_t *payload;
    esp_err_t rc;
    
    while (true) {
        if (xQueueReceive(link_netif_queue, &payload, portMAX_DELAY) == pdTRUE) {
            rc = link_netif_handler(payload);
            // ESP_ERROR_CHECK_WITHOUT_ABORT(rc);
            link_lowlevel_free_rx_buffer(payload);
            taskYIELD();
        }
    }
}

esp_err_t link_netif_init(QueueHandle_t **queue)
{
    ESP_ERROR_CHECK(link_rx_netif_init());
    ESP_ERROR_CHECK(link_tx_netif_init());

    link_netif_queue = xQueueCreate(LINK_NETIF_QUEUE_SIZE, sizeof(link_payload_t*));
    
    if (link_netif_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create queues");
        return ESP_FAIL;
    }
    *queue = &link_netif_queue;

    BaseType_t ret = xTaskCreatePinnedToCore(
        link_netif_process_task,
        "link_netif_process",
        LINK_NETIF_MEM_TASK,
        NULL,
        (tskIDLE_PRIORITY + 4),
        NULL,
        1
    );
    if (ret != pdTRUE) {
        ESP_LOGE(TAG, "Failed to create netif process task");
        return ESP_FAIL;
    }

    return ESP_OK;
}
