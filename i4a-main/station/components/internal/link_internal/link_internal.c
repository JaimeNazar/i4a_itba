#include "link_internal.h"

static const char* TAG = "==> link_internal";
static QueueHandle_t link_internal_queue = NULL;


static esp_err_t link_internal_handler(link_payload_t *p)
{
    if (link_payload_is_broadcast(p))  // broadcast
    {
        return broadcast_handler(p);
    }
    else if (link_payload_is_for_device(p))  // payload for me
    {
        return link_internal_process(p);
    }
    else  // not for me, forwarding
    {
        return link_lowlevel_forward_payload(p);        
    }
}

static void link_internal_process_task(void *pvParameters)
{
    link_payload_t *payload;
    esp_err_t rc;
    
    while (true) {
        if (xQueueReceive(link_internal_queue, &payload, portMAX_DELAY) == pdTRUE) {
            rc = link_internal_handler(payload);
            // ESP_ERROR_CHECK_WITHOUT_ABORT(rc);
            link_lowlevel_free_rx_buffer(payload);
            taskYIELD();
        }
    }
}

esp_err_t link_internal_init(QueueHandle_t **queue)
{
    ESP_ERROR_CHECK(broadcast_init());

    link_internal_queue = xQueueCreate(LINK_INTERNAL_QUEUE_SIZE, sizeof(link_payload_t*));
    
    if (link_internal_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create queues");
        return ESP_FAIL;
    }
    *queue = &link_internal_queue;

    BaseType_t ret = xTaskCreatePinnedToCore(
        link_internal_process_task,
        "link_internal_process",
        LINK_INTERNAL_MEM_TASK,
        NULL,
        (tskIDLE_PRIORITY + 2),
        NULL,
        1
    );
    if (ret != pdTRUE) {
        ESP_LOGE(TAG, "Failed to create internal process task");
        return ESP_FAIL;
    }

    return ESP_OK;
}

esp_err_t link_internal_process(link_payload_t *p)
{
    ESP_LOGD(TAG, "call on_sibling_message(%s, %i)\n", p->buffer, p->len);
    return ESP_OK;
}