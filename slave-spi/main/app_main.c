/* Based on Claude (Sonnet 4) and SPI Slave example, receiver
*/
#include <stdio.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <freertos/queue.h>
#include <driver/spi_slave.h>
#include <driver/gpio.h>
#include <esp_log.h>
#include <esp_mac.h>

// SPI host configuration
#define SPI_HOST_USED VSPI_HOST  // Use VSPI host

// SPI pins (VSPI) - must match master configuration
#define PIN_NUM_MISO 19
#define PIN_NUM_MOSI 23
#define PIN_NUM_CLK  18
#define PIN_NUM_CS   5

#define PIN_NUM_INTR 12

// Other SPI configuration constants
#define SPI_CLOCK_SPEED_HZ  500000ULL  // 1 MHz
#define SPI_DUTY_CYCLE      128         // 50% duty cycle
#define SPI_MODE            0           // SPI mode 0
#define SPI_CMD_BITS        0
#define SPI_ADDRESS_BITS    0
#define SPI_DUMMY_BITS      0
#define SPI_QUEUE_SIZE      3
#define SPI_ENAPOSTRANS     3
#define SPI_MAX_TRN_SZ      64         // Maximum transfer size in bytes

// Buffer size for SPI transactions
#define SPI_BUFFER_SIZE     SPI_MAX_TRN_SZ

static const char *TAG = "SPI_SLAVE";

// Transaction buffers
WORD_ALIGNED_ATTR uint8_t rx_buffer[SPI_BUFFER_SIZE];
WORD_ALIGNED_ATTR uint8_t tx_buffer[SPI_BUFFER_SIZE];

// Queue for handling received data
QueueHandle_t spi_data_queue;

// Structure to hold transaction data
typedef struct {
    uint8_t     data[SPI_BUFFER_SIZE];
    size_t      length;
    uint32_t    timestamp;
} spi_transaction_data_t;

// Semaphore for transaction completion
SemaphoreHandle_t spi_trans_semaphore;

// Pre-transaction callback - called before transaction starts
void spi_slave_pre_trans_cb(spi_slave_transaction_t *trans) {
    // Prepare response data here if needed
    // This example sends back incremented values
    // for (int i = 0; i < SPI_BUFFER_SIZE; i++) {
    //     tx_buffer[i] = i + 0x10; // Simple response pattern
    // }
}

// Post-transaction callback - called after transaction completes
void spi_slave_post_trans_cb(spi_slave_transaction_t *trans) {
    // Signal that transaction is complete
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    
    ESP_EARLY_LOGI(TAG, "Post-trans callback called");
    
    // Prepare data to send to processing task
    spi_transaction_data_t trans_data;
    trans_data.length       = trans->trans_len / 8; // Convert bits to bytes
    trans_data.timestamp    = esp_log_timestamp();
    memcpy(trans_data.data, trans->rx_buffer, trans_data.length);

    // Send data to queue for processing
    if (xQueueSendFromISR(spi_data_queue, &trans_data, &xHigherPriorityTaskWoken) != pdTRUE) {
        // Queue full, data lost
        ESP_EARLY_LOGW(TAG, "Queue full, data lost");
    }
    
    // Give semaphore to signal completion
    xSemaphoreGiveFromISR(spi_trans_semaphore, &xHigherPriorityTaskWoken);
    
    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}

// Initialize SPI slave
esp_err_t spi_slave_init(void) {
    esp_err_t ret;

    // Clear buffers
    memset(rx_buffer, 0, SPI_BUFFER_SIZE);
    memset(tx_buffer, 0, SPI_BUFFER_SIZE);

    // Create semaphore and queue
    spi_trans_semaphore = xSemaphoreCreateBinary();
    spi_data_queue = xQueueCreate(10, sizeof(spi_transaction_data_t));
    
    if (spi_trans_semaphore == NULL || spi_data_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create semaphore or queue");
        return ESP_FAIL;
    }
    
    // Configuration for the SPI slave interface
    spi_slave_interface_config_t slvcfg = {
        .spics_io_num   = PIN_NUM_CS,
        .flags          = 0,
        .queue_size     = SPI_QUEUE_SIZE,
        .mode           = SPI_MODE,                          // SPI mode 0
        .post_setup_cb  = spi_slave_pre_trans_cb,
        .post_trans_cb  = spi_slave_post_trans_cb
    };
    
    // Configuration for the SPI bus
    spi_bus_config_t buscfg = {
        .mosi_io_num        = PIN_NUM_MOSI,
        .miso_io_num        = PIN_NUM_MISO,
        .sclk_io_num        = PIN_NUM_CLK,
        .quadwp_io_num      = -1,
        .quadhd_io_num      = -1,
        .max_transfer_sz    = SPI_BUFFER_SIZE,
    };
    
    // Initialize SPI slave interface
    ret = spi_slave_initialize(SPI_HOST_USED, &buscfg, &slvcfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize SPI slave: %s", esp_err_to_name(ret));
        return ret;
    }
    
    ESP_LOGI(TAG, "SPI slave initialized successfully");
    ESP_LOGI(TAG, "MISO: %d, MOSI: %d, CLK: %d, CS: %d", 
             PIN_NUM_MISO, PIN_NUM_MOSI, PIN_NUM_CLK, PIN_NUM_CS);
    
    return ESP_OK;
}

// Task to handle SPI transactions
void spi_slave_task(void *pvParameters) {
    spi_slave_transaction_t trans;
    esp_err_t ret;
    
    while (1) {

        // Clear buffers
        memset(rx_buffer, 0, SPI_BUFFER_SIZE);
        //memset(tx_buffer, 0, SPI_BUFFER_SIZE);
        
        // Set up transaction
        memset(&trans, 0, sizeof(trans));
        trans.length    = SPI_BUFFER_SIZE * 8; // Length in bits
        trans.rx_buffer = rx_buffer;
        trans.tx_buffer = tx_buffer;
        
        // Queue transaction and wait for completion
        ret = spi_slave_queue_trans(SPI_HOST_USED, &trans, portMAX_DELAY);

        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to queue transaction: %s", esp_err_to_name(ret));
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        
        // Trigger interrupt, pull the INTR line low to notify AP
        ESP_LOGI(TAG, "Interrupting master with pin %d", PIN_NUM_INTR);

        gpio_set_level(PIN_NUM_INTR, 0);
        vTaskDelay(pdMS_TO_TICKS(1));  // Short pulse
        gpio_set_level(PIN_NUM_INTR, 1);  // Return to idle (high)

        // Wait for transaction to complete (signaled by ISR)
        if (xSemaphoreTake(spi_trans_semaphore, portMAX_DELAY) == pdTRUE) {
            // Get transaction result
            spi_slave_transaction_t *rtrans;
            ret = spi_slave_get_trans_result(SPI_HOST_USED, &rtrans, portMAX_DELAY);
            if (ret == ESP_OK) {
                size_t received_bytes = rtrans->trans_len / 8;
                ESP_LOGI(TAG, "Transaction completed, received %d bytes", received_bytes);
                
                // Log received data
                ESP_LOG_BUFFER_HEX(TAG, rx_buffer, received_bytes);
            } else {
                ESP_LOGE(TAG, "Failed to get transaction result: %s", esp_err_to_name(ret));
            }
        }
        
        // Small delay before next transaction
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// Task to process received SPI data
void spi_data_processing_task(void *pvParameters) {
    spi_transaction_data_t received_data;
    static int n = 0;
    while (1) {
        // Wait for data from SPI transaction
        if (xQueueReceive(spi_data_queue, &received_data, portMAX_DELAY) == pdTRUE) {
            ESP_LOGI(TAG, "Processing data received at %lu ms, length: %d", 
                     received_data.timestamp, received_data.length);
            
            // Process the received data here
            // Example: Check for specific command patterns
            if (received_data.length >= 1) {
                memset(tx_buffer, 0, SPI_BUFFER_SIZE);
                int res = snprintf((char*)tx_buffer, sizeof(tx_buffer)-1,
                           "I am slave number %01i. Transmission no. %03i.", received_data.data[0], n++);
                ESP_LOGI(TAG, "Response: %s", tx_buffer);
                if (res >= sizeof(tx_buffer)) {
                    ESP_LOGE(TAG, "Data truncated");
                }                
            }
            // Log raw data in hex format
            ESP_LOG_BUFFER_HEX_LEVEL(TAG, received_data.data, received_data.length, ESP_LOG_DEBUG);
        }
    }
}

// Status monitoring task
void status_task(void *pvParameters) {
    uint32_t transaction_count = 0;
    
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(5000)); // Every 5 seconds
        
        // Get queue status
        UBaseType_t queue_items = uxQueueMessagesWaiting(spi_data_queue);
        UBaseType_t queue_spaces = uxQueueSpacesAvailable(spi_data_queue);
        
        ESP_LOGI(TAG, "Status - Transactions: %lu, Queue: %d/%d items", 
                 transaction_count++, queue_items, queue_items + queue_spaces);
        
        // Check for queue overflow
        if (queue_spaces == 0) {
            ESP_LOGW(TAG, "Warning: SPI data queue is full!");
        }
    }
}

void app_main(void) {
    ESP_LOGI(TAG, "Starting SPI Slave with interrupt-based communication");
    
    // Initialize SPI slave
    esp_err_t ret = spi_slave_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPI slave initialization failed");
        return;
    }
    
    // Create tasks
    xTaskCreate(spi_slave_task, "spi_slave_task", 4096, NULL, 6, NULL);
    xTaskCreate(spi_data_processing_task, "spi_data_proc", 4096, NULL, 5, NULL);
    xTaskCreate(status_task, "status_task", 2048, NULL, 3, NULL);

    // Interrupt pin configuration
    gpio_config_t io_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << PIN_NUM_INTR),
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,  // this is irrelevant on output pins
    };

    gpio_config(&io_conf);
    gpio_set_level(PIN_NUM_INTR, 1);  // Idle high

    ESP_LOGI(TAG, "SPI Slave started successfully...");

}