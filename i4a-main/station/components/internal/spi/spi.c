#include "spi.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

#include "ring_link_payload.h"

#define NUM_BUFFERS 8

static spi_device_handle_t s_spi_device_handle = {0};
static const char* TAG = "==> SPI_STATION";

DMA_ATTR static ring_link_payload_t buffer_pool[NUM_BUFFERS] __attribute__((aligned(4)));  // Buffers preasignados
static QueueHandle_t free_buf_queue = NULL;       // Buffers libres
static QueueHandle_t spi_rx_queue = NULL;         // Mensajes recibidos

// Structure to hold transaction data
typedef struct {
    uint8_t     data[sizeof(ring_link_payload_t)];
    size_t      length;
    uint32_t    timestamp;
} spi_transaction_data_t;

// Semaphore for transaction completion
SemaphoreHandle_t spi_trans_semaphore;

// Buffers for transactions
DMA_ATTR static uint8_t dma_tx_buf[sizeof(ring_link_payload_t)];

/*
 * Wait for a free buffer and poll the master for new data
*/
static void spi_polling_task(void *pvParameters) {
    ring_link_payload_t *payload;

    while (1) {
        // Esperar un buffer libre del pool
        if (xQueueReceive(free_buf_queue, &payload, portMAX_DELAY) != pdTRUE) continue;

        spi_slave_transaction_t t = { 0 };
        t.length = sizeof(ring_link_payload_t) * 8;
        t.rx_buffer = payload;

        esp_err_t ret = spi_slave_transmit(SPI_HOST_USED, &t, portMAX_DELAY);

        if (ret != ESP_OK) {
            // Si hubo error, devolver el buffer al pool
            ESP_LOGE(TAG, "Failed to spi_slave_queue_trans");
            xQueueSend(free_buf_queue, &payload, 0);
        }
        taskYIELD();
    }
}

void IRAM_ATTR spi_slave_post_trans_cb(spi_slave_transaction_t *trans) {
    ring_link_payload_t *payload = (ring_link_payload_t *) trans->rx_buffer;

    // Signal that transaction is complete
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    
    if (xQueueSendFromISR(spi_rx_queue, &payload, &xHigherPriorityTaskWoken) != pdTRUE) {
        // Cola llena, descartar el mensaje (¡devolver buffer!)
        xQueueSendFromISR(free_buf_queue, &payload, &xHigherPriorityTaskWoken);
    }

    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}

/* 
 * Don't forget the CS pin!
 * Set up the pin used to send the INTR signal to the master.
 * The interrupt will be triggered on a signal edge(falling), detected by the master.
 */
static esp_err_t spi_intr_init() {

    ESP_LOGD(TAG, "Setting up interrupt pin");

    // Interrupt pin configuration
    gpio_config_t io_conf = {
        .mode           = GPIO_MODE_OUTPUT,
        .pin_bit_mask   = (1ULL << SPI_GPIO_INTR),
        .pull_up_en     = GPIO_PULLUP_DISABLE,
        .pull_down_en   = GPIO_PULLDOWN_DISABLE,
        .intr_type      = GPIO_INTR_DISABLE,  // This is irrelevant on output pins
    };

    gpio_config(&io_conf);
    gpio_set_level(SPI_GPIO_INTR, 1);  // Idle high

    return ESP_OK;
}

esp_err_t spi_init(QueueHandle_t **rx_queue) {

    ESP_LOGD(TAG, "Setting up SPI bus");

    // Create semaphore and queue
    spi_trans_semaphore = xSemaphoreCreateBinary();
    
    if (spi_trans_semaphore == NULL) {
        ESP_LOGE(TAG, "Failed to create semaphore");
        return ESP_FAIL;
    }

    // Configuration for the SPI slave interface
    spi_slave_interface_config_t slvcfg={
        .mode           =   SPI_MODE,                     // SPI mode 0 
        .spics_io_num   =   SPI_GPIO_CS,
        .queue_size     =   SPI_QUEUE_SIZE,
        .flags          =   0,
        //.post_setup_cb  = spi_slave_pre_trans_cb,
        .post_trans_cb  = spi_slave_post_trans_cb
    };

    // SPI bus setup
    spi_bus_config_t buscfg={
        .mosi_io_num    =   SPI_GPIO_MOSI,
        .miso_io_num    =   SPI_GPIO_MISO,
        .sclk_io_num    =   SPI_GPIO_SCLK,
        .quadwp_io_num      = -1,
        .quadhd_io_num      = -1,
        .max_transfer_sz    = SPI_BUFFER_SIZE,
    };

    // Initialize SPI slave interface
    ESP_ERROR_CHECK(spi_slave_initialize(SPI_HOST_USED, &buscfg, &slvcfg, SPI_DMA_CH_AUTO));

    // Initialize queues
    free_buf_queue = xQueueCreate(NUM_BUFFERS, sizeof(ring_link_payload_t *));
    spi_rx_queue = xQueueCreate(NUM_BUFFERS, sizeof(ring_link_payload_t *));
    if (free_buf_queue == NULL || spi_rx_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create queue");
        return ESP_FAIL;
    }
    *rx_queue = &spi_rx_queue;

    // Initialize buffer pool
    for (int i = 0; i < NUM_BUFFERS; i++) {
        ring_link_payload_t *ptr = &buffer_pool[i];
        xQueueSend(free_buf_queue, &ptr, 0);
    }

    // Initialize polling task
    xTaskCreatePinnedToCore(spi_polling_task, "spi_polling_task", 4096, NULL, 10, NULL, 1);

    // Setup interrupt pin
    ESP_ERROR_CHECK(spi_intr_init());

    return ESP_OK;
}

/*
 * Triggers INTR and waits for master response before transmiting
*/
esp_err_t spi_transmit(void *p, size_t len) {
    ring_link_payload_t* tx_payload = (ring_link_payload_t*)p;
    ring_link_payload_t* rx_payload;

    if (!tx_payload) return ESP_ERR_INVALID_ARG;
    esp_err_t ret;

    // Check payload size
    if (sizeof(ring_link_payload_t) > sizeof(*tx_payload)) {
        ESP_LOGE(TAG, "Payload size too large: %d (max %d)",
                 sizeof(*tx_payload), sizeof(ring_link_payload_t));
        return ESP_ERR_NO_MEM;
    }

    // Try to acquire a free buffer from the pool (non-blocking, 10ms timeout)
    if (xQueueReceive(free_buf_queue, &rx_payload, pdMS_TO_TICKS(10)) != pdTRUE) {
        ESP_LOGW(TAG, "No free buffer available, dropping payload ID %d", tx_payload->id);
        return ESP_ERR_NO_MEM;
    }

    // Copy payload into DMA buffer
    memcpy(dma_tx_buf, tx_payload, sizeof(ring_link_payload_t));

    spi_slave_transaction_t trans = {
        .length = sizeof(ring_link_payload_t) * 8,
        .tx_buffer = dma_tx_buf,
        .rx_buffer = rx_payload
    };

    // Queue transaction non-blocking
    ret = spi_slave_queue_trans(SPI_HOST_USED, &trans, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to queue SPI transaction: %s", esp_err_to_name(ret));
        xQueueSend(free_buf_queue, &rx_payload, 0);
        return ret;
    }

    // Trigger SPI master with a short pulse
    gpio_set_level(SPI_GPIO_INTR, 0);
    vTaskDelay(pdMS_TO_TICKS(2));  // very short pulse
    gpio_set_level(SPI_GPIO_INTR, 1);

    // Wait for completion with a reasonable timeout
    spi_slave_transaction_t *ret_trans = NULL;
    ret = spi_slave_get_trans_result(SPI_HOST_USED, &ret_trans, pdMS_TO_TICKS(100));
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "SPI transaction timeout or failed: %s", esp_err_to_name(ret));
        // Return buffer to pool so we don't leak
        xQueueSend(free_buf_queue, &rx_payload, 0);
        return ret;
    }

    // Transaction successful
    xQueueSend(free_buf_queue, &rx_payload, 0);
    ESP_LOGI(TAG, "SPI transmit ID %d completed successfully", tx_payload->id);
    return ESP_OK;
}

esp_err_t spi_free_rx_buffer(void *p)
{
    xQueueSend(free_buf_queue, &p, 0);
    return ESP_OK;
}
