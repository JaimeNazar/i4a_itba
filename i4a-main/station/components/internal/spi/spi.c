#include "spi.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

#include "link_payload.h"


static spi_device_handle_t s_spi_device_handle = {0};
static const char* TAG = "==> SPI_STATION";

#define NUM_BUFFERS  8

DMA_ATTR static link_payload_t buffer_pool[NUM_BUFFERS] __attribute__((aligned(4)));  // Buffers preasignados
static QueueHandle_t free_tx_queue = NULL;   // Used only by spi_transmit
static QueueHandle_t free_rx_queue = NULL;   // Used only by polling task
static QueueHandle_t spi_rx_queue = NULL;         // Mensajes recibidos

/*
 * Wait for a free buffer and poll the master for new data
*/
static void spi_polling_task(void *pvParameters) {
    link_payload_t *payload;

    while (1) {
        // Esperar un buffer libre del pool
        if (xQueueReceive(free_rx_queue, &payload, portMAX_DELAY) != pdTRUE) continue;

        spi_slave_transaction_t t = { 0 };
        t.length = sizeof(link_payload_t) * 8;
        t.rx_buffer = payload;
        t.tx_buffer = NULL; // polling, no TX

        esp_err_t ret = spi_slave_queue_trans(SPI_HOST_USED, &t, portMAX_DELAY);
        if (ret != ESP_OK) {
            // Si hubo error, devolver el buffer al pool
            ESP_LOGE(TAG, "Failed to spi_slave_queue_trans");
            xQueueSend(free_rx_queue, &payload, 0);
        }
        taskYIELD();
    }
}

void IRAM_ATTR spi_post_trans_cb(spi_slave_transaction_t *trans) {
    link_payload_t *rx_buf = (link_payload_t*)trans->rx_buffer;

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    // Always enqueue RX buffer for processing
    if (xQueueSendFromISR(spi_rx_queue, &rx_buf, &xHigherPriorityTaskWoken) != pdTRUE) {
        // If RX queue is full, return to free pool
        xQueueSendFromISR(free_rx_queue, &rx_buf, &xHigherPriorityTaskWoken);
    }

    if (xHigherPriorityTaskWoken) portYIELD_FROM_ISR();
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

    // SPI bus setup
    spi_bus_config_t buscfg={
        .mosi_io_num    =   SPI_GPIO_MOSI,
        .miso_io_num    =   SPI_GPIO_MISO,
        .sclk_io_num    =   SPI_GPIO_SCLK,
        .quadwp_io_num  =   -1,
        .quadhd_io_num  =   -1,
    };

    // Configuration for the SPI slave interface
    spi_slave_interface_config_t slvcfg={
        .mode           =   SPI_MODE,                     // SPI mode 0 
        .spics_io_num   =   SPI_GPIO_CS,
        .queue_size     =   SPI_QUEUE_SIZE,
        .flags          =   0,
        //.post_setup_cb=spi_post_setup_cb,
        .post_trans_cb=spi_post_trans_cb
    };

    // Initialize SPI slave interface
    ESP_ERROR_CHECK(spi_slave_initialize(SPI_HOST_USED, &buscfg, &slvcfg, SPI_DMA_CH_AUTO));

    // Initialize RX queues
    free_tx_queue = xQueueCreate(NUM_BUFFERS / 2, sizeof(link_payload_t*));
    free_rx_queue = xQueueCreate(NUM_BUFFERS / 2, sizeof(link_payload_t*));
    spi_rx_queue = xQueueCreate(NUM_BUFFERS, sizeof(link_payload_t*));

    if (!free_tx_queue || !free_rx_queue || !spi_rx_queue) {
        ESP_LOGE(TAG, "Failed to create queues");
        return ESP_FAIL;
    }
    *rx_queue = &spi_rx_queue;

    // Initialize RX buffers
    for (int i = 0; i < NUM_BUFFERS; i++) {
        link_payload_t *buf = &buffer_pool[i];
        if (i < NUM_BUFFERS / 2) {
            xQueueSend(free_tx_queue, &buf, 0);
        } else {
            xQueueSend(free_rx_queue, &buf, 0);
        }
    }

    // inicializo tarea de polling
    xTaskCreatePinnedToCore(spi_polling_task, "spi_polling_task", 4096, NULL, 10, NULL, 1);

    // Setup interrupt pin
    ESP_ERROR_CHECK(spi_intr_init());

    return ESP_OK;
}

/*
 * Triggers INTR and waits for master response before transmiting
*/
esp_err_t spi_transmit(void *p, size_t len) {
    link_payload_t* tx_payload = (link_payload_t*)p;
    link_payload_t* rx_payload;

    ESP_LOGD(TAG, "Pre-transmit payload - Type: 0x%02x, ID: %d, TTL: %d", 
             tx_payload->buffer_type, tx_payload->id, tx_payload->ttl);

    // Esperar un buffer libre del pool
    xQueueReceive(free_rx_queue, &rx_payload, portMAX_DELAY);

    spi_slave_transaction_t t = {
        .length = len * 8,
        .tx_buffer = p,
        .rx_buffer = rx_payload,
    };
    
    // Enqueue and wait for master
    esp_err_t ret = spi_slave_queue_trans(SPI_HOST_USED, &t, portMAX_DELAY);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to queue SPI transmit");
        xQueueSend(free_tx_queue, &rx_payload, 0);
        return ret;
    }

    // Interrupt master
    gpio_set_level(SPI_GPIO_INTR, 0);
    vTaskDelay(pdMS_TO_TICKS(1));       // Short pulse
    gpio_set_level(SPI_GPIO_INTR, 1);   // Return to idle (high)

    spi_slave_transaction_t *ret_trans;
    ret = spi_slave_get_trans_result(SPI_HOST_USED, &ret_trans, portMAX_DELAY);
    if (ret != ESP_OK) {
        ESP_LOGE("SPI_STATION", "SPI transaction failed");
        xQueueSend(free_tx_queue, &rx_payload, 0);
        return ret;
    }

    return ESP_OK;
}

// TODO: Change to TX queue and process end of comms with master

esp_err_t spi_free_rx_buffer(void *p)
{
    xQueueSend(free_tx_queue, &p, 0);
    return ESP_OK;
}