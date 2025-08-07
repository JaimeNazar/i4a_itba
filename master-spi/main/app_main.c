/* Mezcla de código provisto por Claude (Sonnet 4) y 
   SPI Slave example, sender (uses SPI master driver)
*/
#include <stdio.h>
#include <string.h>
#include <sys/unistd.h>
#include <sys/stat.h>
#include "esp_err.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"

#define ORIENTATION_NORTH   0
#define ORIENTATION_SOUTH   1
#define ORIENTATION_EAST    2
#define ORIENTATION_WEST    3
#define ORIENTATION_NONE    9

static const char *TAG = "MULTI_SPI_INT";

// SPI host configuration
#define SPI_HOST_USED VSPI_HOST  // Use VSPI host

// SPI pins for VSPI
#define PIN_NUM_MISO    19
#define PIN_NUM_MOSI    23
#define PIN_NUM_CLK     18

// CS pins for multiple slaves, N=0, S, E, W.
static const int cs_pins[] = {5, 4, 17, 16};

// INT pins for multiple slaves, N=0, S, E, W.
static const int intr_pins[] = {26, 12, 27, 14};

#define ESP_INTR_FLAG_DEFAULT 0

// Other SPI configuration constants
#define SPI_CLOCK_SPEED_HZ  500000ULL  // 500 kHz
#define SPI_DUTY_CYCLE      128         // 50% duty cycle
#define SPI_MODE            0           // SPI mode 0
#define SPI_CMD_BITS        0
#define SPI_ADDRESS_BITS    0
#define SPI_DUMMY_BITS      0
#define SPI_QUEUE_SIZE      10
#define SPI_ENAPOSTRANS     10
#define SPI_MAX_TRN_SZ      64         // Maximum transfer size in bytes

#define NO_SLAVES               4
#define MAX_SPI_DEVICES         3  // ESP-IDF limitation

#define TRANSACTION_POOL_SIZE   20

#define MAX_GPIO_PIN 27
#define NO_INTR -1

// Transaction completion callback function type
typedef void (*spi_completion_cb_t)(int slave_index, esp_err_t result, uint8_t *rx_buffer);

// SPI transaction structure
typedef struct {
    int                 slave_index;
    uint8_t             *tx_data;
    uint8_t             *rx_data;
    size_t              length;
    spi_completion_cb_t completion_cb;
    void                *user_data;
    spi_transaction_t   spi_trans;
    bool                in_use;
} spi_async_trans_t;

// SPI slave configuration
typedef struct {
    int         cs_pin;
    int         intr_pin;
    int         device_index;           // Which of the 3 SPI devices this slave uses
    int         pending_transactions;
    bool        initialized;
} spi_slave_config_t;

// SPI device handle mapping
typedef struct {
    spi_device_handle_t handle;
    bool                in_use;
} spi_device_t;

// Global variables
static spi_slave_config_t   slaves[NO_SLAVES];
static spi_device_t         spi_devices[MAX_SPI_DEVICES];
static spi_async_trans_t    transaction_pool[TRANSACTION_POOL_SIZE];
static QueueHandle_t        free_trans_queue;
static SemaphoreHandle_t    spi_mutex;
static TaskHandle_t         spi_task_handle;
static QueueHandle_t        completion_queue;
static QueueHandle_t         gpio_evt_queue; // Queue for ISR -> task communication

// Lookup table for improved performance
static int gpio_to_index[MAX_GPIO_PIN];

// Completion notification structure
typedef struct {
    int                 slave_index;
    esp_err_t           result;
    spi_completion_cb_t callback;
    uint8_t             *rx_buffer;
} completion_notification_t;

// Manual CS control functions
#define select_slave(slave_index)     gpio_set_level(slaves[slave_index].cs_pin, 0)
#define deselect_slave(slave_index)   gpio_set_level(slaves[slave_index].cs_pin, 1)

// == SPI untils ==

void deselect_all_slaves() {
    for (int i = 0; i < NO_SLAVES; i++) {
        if (slaves[i].initialized) {
            deselect_slave(i);
        }
    }
}

// Pre-transmission callback - select the correct CS
void cs_pre_cb(spi_transaction_t *t) {
    spi_async_trans_t *async_trans = (spi_async_trans_t*)t->user;
    if (async_trans) {
        deselect_all_slaves();                  // Set all CS pins high first (deselect all)
        select_slave(async_trans->slave_index);    // Then select the target slave
    }
}

// Post-transmission callback - deselect all CS pins
void cs_post_cb(spi_transaction_t *t) {
    spi_async_trans_t *async_trans = (spi_async_trans_t*)t->user;
    if (async_trans) {
        // Deselect all slaves
        deselect_all_slaves();
        
        // Decrement pending transaction counter
        if (xSemaphoreTake(spi_mutex, portMAX_DELAY)) {
            slaves[async_trans->slave_index].pending_transactions--;
            xSemaphoreGive(spi_mutex);
        }
        
        // Send completion notification
        if (async_trans->completion_cb) {
            // Get free rx buffer from pool
            completion_notification_t notification = {
                .slave_index = async_trans->slave_index,
                .result      = ESP_OK,
                .callback    = async_trans->completion_cb,
                .rx_buffer   = async_trans->spi_trans.rx_buffer
            };
            //ESP_LOGI(TAG, "%s", async_trans->spi_trans.rx_buffer);
            xQueueSend(completion_queue, &notification, 0);
        }
        
        // Return transaction to pool
        async_trans->in_use = false;
        xQueueSend(free_trans_queue, &async_trans, 0);
    }
}

// Task to handle completion callbacks
void spi_completion_task(void *pvParameters) {
    completion_notification_t notification;
    
    while (1) {
        if (xQueueReceive(completion_queue, &notification, portMAX_DELAY)) {
            if (notification.callback) {
                notification.callback(notification.slave_index, notification.result, notification.rx_buffer);
            }

        }
    }
}

// Initialize transaction pool and queues
esp_err_t init_transaction_system() {
    // Initialize transaction pool
    for (int i = 0; i < TRANSACTION_POOL_SIZE; i++) {
        transaction_pool[i].in_use = false;
    }
    
    // Create free transaction queue
    free_trans_queue = xQueueCreate(TRANSACTION_POOL_SIZE, sizeof(spi_async_trans_t*));
    if (!free_trans_queue) {
        ESP_LOGE(TAG, "Failed to create free transaction queue");
        return ESP_ERR_NO_MEM;
    }
    
    // Fill the queue with available transactions
    for (int i = 0; i < TRANSACTION_POOL_SIZE; i++) {
        spi_async_trans_t *trans = &transaction_pool[i];
        xQueueSend(free_trans_queue, &trans, 0);
    }
    
    // Create completion queue
    completion_queue = xQueueCreate(TRANSACTION_POOL_SIZE, sizeof(completion_notification_t));
    if (!completion_queue) {
        ESP_LOGE(TAG, "Failed to create completion queue");
        return ESP_ERR_NO_MEM;
    }
    
    // Create mutex
    spi_mutex = xSemaphoreCreateMutex();
    if (!spi_mutex) {
        ESP_LOGE(TAG, "Failed to create SPI mutex");
        return ESP_ERR_NO_MEM;
    }
    
    // Create completion task
    xTaskCreate(spi_completion_task, "spi_completion", 4096, NULL, 5, &spi_task_handle);
    
    ESP_LOGI(TAG, "Transaction system initialized");
    return ESP_OK;
}

// Create an SPI device handle with matching parameters
int create_spi_device(int slave_index) {
    
    if (slave_index < 0 || slave_index >= NO_SLAVES) {
        ESP_LOGE(TAG, "Invalid slave index %d", slave_index);
        return -1;
    }
    // Which device to use based on slave index
    int device_index = slave_index % MAX_SPI_DEVICES;

    ESP_LOGI(TAG, "Creating SPI device for slave %d (device index %d)", slave_index, device_index);
    // If it hasn't been created yet, create a new one
    if (!spi_devices[device_index].in_use) {
        spi_device_interface_config_t devcfg = {
                .command_bits       = SPI_CMD_BITS,
                .address_bits       = SPI_ADDRESS_BITS,
                .dummy_bits         = SPI_DUMMY_BITS,
                .clock_speed_hz     = SPI_CLOCK_SPEED_HZ,
                .duty_cycle_pos     = SPI_DUTY_CYCLE,
                .mode               = SPI_MODE,
                .spics_io_num       = -1,  // Manual CS control
                .cs_ena_posttrans   = SPI_ENAPOSTRANS,
                .queue_size         = SPI_QUEUE_SIZE,
                .pre_cb             = cs_pre_cb,
                .post_cb            = cs_post_cb,
            };
            ESP_LOGI(TAG, "Creating SPI device for slave %d (device index %d)", slave_index, device_index);
            esp_err_t ret = spi_bus_add_device(SPI_HOST_USED, &devcfg, &spi_devices[device_index].handle);
            if (ret != ESP_OK) {
                ESP_LOGI(TAG, "Creating SPI device for slave %d (device index %d)", slave_index, device_index);
                ESP_LOGE(TAG, "Failed to add SPI device %d", device_index);
                return -1;
            }
            ESP_LOGI(TAG, "Creating SPI device for slave %d (device index %d)", slave_index, device_index);
            spi_devices[device_index].in_use = true;

            ESP_LOGI(TAG, "Created SPI device %d ", device_index);
    }
    return device_index;
}

// Example data
WORD_ALIGNED_ATTR uint8_t txdata[NO_SLAVES][SPI_MAX_TRN_SZ];
WORD_ALIGNED_ATTR uint8_t rxdata[NO_SLAVES][SPI_MAX_TRN_SZ];

// Initialize SPI bus
esp_err_t init_spi_bus() {
    esp_err_t ret;
    
    // Initialize arrays
    memset(slaves, 0, sizeof(slaves));
    memset(spi_devices, 0, sizeof(spi_devices));
    for (int i = 0; i < NO_SLAVES; i++) {
        memset(txdata[i], 0, SPI_MAX_TRN_SZ);
        memset(rxdata[i], 0, SPI_MAX_TRN_SZ);
    }
  
    // Initialize transaction system first
    ret = init_transaction_system();
    if (ret != ESP_OK) {
        return ret;
    }
    
    // Configure SPI bus
    spi_bus_config_t buscfg = {
        .miso_io_num        = PIN_NUM_MISO,
        .mosi_io_num        = PIN_NUM_MOSI,
        .sclk_io_num        = PIN_NUM_CLK,
        .quadwp_io_num      = -1,
        .quadhd_io_num      = -1,
        .max_transfer_sz    = SPI_MAX_TRN_SZ,
    };
    
    // Initialize the SPI bus
    ret = spi_bus_initialize(SPI_HOST_USED, &buscfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize SPI bus");
        return ret;
    }
    
    ESP_LOGI(TAG, "SPI bus initialized successfully");
    return ESP_OK;
}

esp_err_t add_spi_slave(int slave_index) {

    if (slave_index < 0 || slave_index >= NO_SLAVES) {
        ESP_LOGE(TAG, "Invalid slave index %d", slave_index);
        return ESP_ERR_INVALID_ARG;
    }
    
    if (slaves[slave_index].initialized) {
        ESP_LOGW(TAG, "Slave %d already initialized", slave_index);
        return ESP_ERR_INVALID_STATE;
    }
    
    // Configure CS pin
    gpio_config_t io_conf = {
        .pin_bit_mask   = (1ULL << cs_pins[slave_index]),
        .mode           = GPIO_MODE_OUTPUT,
        .pull_up_en     = GPIO_PULLUP_ENABLE,
        .pull_down_en   = GPIO_PULLDOWN_DISABLE,
        .intr_type      = GPIO_INTR_DISABLE,
    };
    gpio_config(&io_conf);
    gpio_set_level(cs_pins[slave_index], 1);  // CS idle high

    // Find or create appropriate SPI device handle
    int device_index = create_spi_device(slave_index);
    if (device_index < 0) {
        ESP_LOGE(TAG, "Cannot assign SPI device to slave %d", slave_index);
        return ESP_ERR_NO_MEM;
    }
    
    // Configure slave
    slaves[slave_index].cs_pin                  = cs_pins[slave_index];
    slaves[slave_index].intr_pin                = intr_pins[slave_index];
    slaves[slave_index].device_index            = device_index;
    slaves[slave_index].pending_transactions    = 0;
    slaves[slave_index].initialized             = true;

    ESP_LOGI(TAG, "Added SPI slave %d: CS pin %d, INTR pin %d, device %d", 
             slave_index, cs_pins[slave_index], intr_pins[slave_index], device_index);

    return ESP_OK;
}

// Generic async transaction function
esp_err_t spi_async_transaction(int slave_index, 
                               uint8_t *tx_buffer, uint8_t *rx_buffer, size_t len,
                               spi_completion_cb_t completion_cb, void *user_data) {
    
    if (slave_index >= NO_SLAVES || !slaves[slave_index].initialized) {
        ESP_LOGE(TAG, "Invalid or uninitialized slave index %d", slave_index);
        return ESP_ERR_INVALID_ARG;
    }
    
    // Get free transaction from pool
    spi_async_trans_t *async_trans;
    if (xQueueReceive(free_trans_queue, &async_trans, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGE(TAG, "No free transactions available");
        return ESP_ERR_NO_MEM;
    }
    
    // Configure async transaction
    async_trans->slave_index   = slave_index;
    async_trans->tx_data       = tx_buffer;
    async_trans->rx_data       = rx_buffer;
    async_trans->length        = len;
    async_trans->completion_cb = completion_cb;
    async_trans->user_data     = user_data;
    async_trans->in_use        = true;

    // Configure SPI transaction
    memset(&async_trans->spi_trans, 0, sizeof(spi_transaction_t));
    async_trans->spi_trans.length    = len * 8;
    async_trans->spi_trans.user      = async_trans;
    async_trans->spi_trans.tx_buffer = tx_buffer;
    async_trans->spi_trans.rx_buffer = rx_buffer;

    // Increment pending transaction counter
    if (xSemaphoreTake(spi_mutex, pdMS_TO_TICKS(100))) {
        slaves[slave_index].pending_transactions++;
        xSemaphoreGive(spi_mutex);
    }
    
    // Get the appropriate device handle
    int device_index = slaves[slave_index].device_index;
    spi_device_handle_t device_handle = spi_devices[device_index].handle;
    
    // Queue the transaction
    esp_err_t ret = spi_device_queue_trans(device_handle, &async_trans->spi_trans, portMAX_DELAY);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to queue SPI transaction for slave %d", slave_index);
        
        // Cleanup on failure
        if (xSemaphoreTake(spi_mutex, pdMS_TO_TICKS(100))) {
            slaves[slave_index].pending_transactions--;
            xSemaphoreGive(spi_mutex);
        }
        async_trans->in_use = false;
        xQueueSend(free_trans_queue, &async_trans, 0);
        return ret;
    }
    
    ESP_LOGI(TAG, "Queued async transaction for slave %d (device %d)", slave_index, device_index);
    return ESP_OK;
}

// Get number of pending transactions for a slave
int spi_get_pending_transactions(int slave_index) {
    if (slave_index < 0 || slave_index >= NO_SLAVES) {
        ESP_LOGE(TAG, "Invalid slave index %d", slave_index);
        return -1;
    }
    if (!slaves[slave_index].initialized) {
        ESP_LOGE(TAG, "Slave %d not initialized", slave_index);
        return -1;
    }
    int pending = 0;
    if (xSemaphoreTake(spi_mutex, pdMS_TO_TICKS(100))) {
        pending = slaves[slave_index].pending_transactions;
        xSemaphoreGive(spi_mutex);
    }
    return pending;
}

// Wait for all transactions to complete for a specific slave
esp_err_t spi_wait_slave_idle(int slave_index, TickType_t timeout) {
    if (slave_index < 0 || slave_index >= NO_SLAVES) {
        ESP_LOGE(TAG, "Invalid slave index %d", slave_index);
        return ESP_ERR_INVALID_ARG;
    }
    if (!slaves[slave_index].initialized) {
        ESP_LOGE(TAG, "Slave %d not initialized", slave_index);
        return ESP_ERR_INVALID_ARG;
    }
    
    TickType_t start_time = xTaskGetTickCount();    
    while ((xTaskGetTickCount() - start_time) < timeout) {
        if (spi_get_pending_transactions(slave_index) == 0) {
            return ESP_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(1));
    }
    
    return ESP_ERR_TIMEOUT;
}

// Example completion callbacks
void completion_cb(int slave_id, esp_err_t result, uint8_t *rx_buffer) {
    if (result == ESP_OK) {
        ESP_LOGI(TAG, "Transaction completed successfully for slave %d", slave_id);
        if(rx_buffer == NULL) {
            ESP_LOGE(TAG, "No receive buffer provided for slave %d", slave_id);
        } else {
            if( rx_buffer[0] == 0 ) {
                ESP_LOGI(TAG, "Received empty data from slave %d", slave_id);
            } else {
                // Assuming rx_buffer is a null-terminated string for demonstration
                ESP_LOGI(TAG, "Read completed for slave %d: %s", slave_id, rx_buffer);
            }
        }
    } else {
        ESP_LOGE(TAG, "Transaction failed for slave %d: %s", slave_id, esp_err_to_name(result));
    }
}

// Cleanup function to free resources
void cleanup_spi() {
    // Wait for all pending transactions to complete
    for (int i = 0; i < NO_SLAVES; i++) {
        if (slaves[i].initialized) {
            spi_wait_slave_idle(i, pdMS_TO_TICKS(5000));
        }
    }
    
    // Remove all SPI devices
    for (int i = 0; i < MAX_SPI_DEVICES; i++) {
        if (spi_devices[i].in_use) {
            spi_bus_remove_device(spi_devices[i].handle);
            spi_devices[i].in_use = false;
        }
    }
    
    spi_bus_free(SPI_HOST_USED);
    
    // Cleanup FreeRTOS objects
    if (spi_task_handle) {
        vTaskDelete(spi_task_handle);
    }
    if (free_trans_queue) {
        vQueueDelete(free_trans_queue);
    }
    if (completion_queue) {
        vQueueDelete(completion_queue);
    }
    if (spi_mutex) {
        vSemaphoreDelete(spi_mutex);
    }
    
    ESP_LOGI(TAG, "SPI system cleaned up");
}

// == Interrupts untils ==

static void init_gpio_mapping() {
    gpio_to_index[12] = ORIENTATION_SOUTH;
    gpio_to_index[14] = ORIENTATION_WEST;
    gpio_to_index[27] = ORIENTATION_EAST;
    gpio_to_index[26] = ORIENTATION_NORTH;
}

// ISR(Interrupt Service Routine) handler
static void IRAM_ATTR gpio_isr_handler(void* arg) {

    int slave_id = (int) arg;
    
    xQueueSendFromISR(gpio_evt_queue, &slave_id, NULL);
}

// Task to handle interrupt
static void gpio_task(void* arg) {
    uint32_t slave_id;

    while(xQueueReceive(gpio_evt_queue, &slave_id, portMAX_DELAY)) {

        ESP_LOGI(TAG, "Interrupt request from slave %d", slave_id);

        // Bounds check
        if (slave_id < 0 || slave_id >= NO_SLAVES) {
            ESP_LOGW(TAG, "Invalid slave ID: %d", slave_id);
            continue;
        }

        // Proccess de current interrupt
        if (slaves[slave_id].initialized) {
            memset(txdata[slave_id], (uint8_t)slave_id, SPI_MAX_TRN_SZ);     // Fill with test data
            memset(rxdata[slave_id], 0, SPI_MAX_TRN_SZ);                             // Clear receive buffer
            ESP_ERROR_CHECK(spi_async_transaction(slave_id, 
                                                txdata[slave_id], rxdata[slave_id], SPI_MAX_TRN_SZ, 
                                                completion_cb, NULL));
                                                    
            ESP_LOGI(TAG, "Transaction started for slave %d", slave_id);
        }
        
        // TODO: Avoid requests pileup
        // Wait between requests
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main() {

    //// SPI setup

    ESP_LOGI(TAG, "Starting Multi-Slave (>3) Interrupt-Based SPI Example");
    
    // Initialize SPI bus and transaction system
    ESP_ERROR_CHECK(init_spi_bus());
    
    // Add multiple SPI slaves (more than 3!)
    // Slaves with same clock speed and mode will share SPI device handles
    ESP_ERROR_CHECK(add_spi_slave(ORIENTATION_NORTH));
    ESP_ERROR_CHECK(add_spi_slave(ORIENTATION_SOUTH));
    ESP_ERROR_CHECK(add_spi_slave(ORIENTATION_EAST));
    ESP_ERROR_CHECK(add_spi_slave(ORIENTATION_WEST));
    
    // Show device assignments
    ESP_LOGI(TAG, "Device assignments:");
    for (int i = 0; i < NO_SLAVES; i++) {
        if (slaves[i].initialized) {
            ESP_LOGI(TAG, "Slave %d -> SPI Device %d (CS: %d)", 
                     i, slaves[i].device_index, slaves[i].cs_pin);
        }
    }
        
    ESP_LOGI(TAG, "Starting async SPI communications with all %d slaves...", NO_SLAVES);

    //// Interrupts setup

    init_gpio_mapping();

    // Configure GPIO INTR lines
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_NEGEDGE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << intr_pins[ORIENTATION_NORTH]) | (1ULL << intr_pins[ORIENTATION_SOUTH])
                            | (1ULL << intr_pins[ORIENTATION_EAST]) | (1ULL << intr_pins[ORIENTATION_WEST]),
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE
    };

    gpio_config(&io_conf);

    // Create queue
    gpio_evt_queue = xQueueCreate(10, sizeof(uint32_t));

    // Install ISR service and hook ISR handler
    ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_DEFAULT));

    gpio_isr_handler_add(intr_pins[ORIENTATION_NORTH], gpio_isr_handler, (void *)ORIENTATION_NORTH);
    gpio_isr_handler_add(intr_pins[ORIENTATION_SOUTH], gpio_isr_handler, (void *)ORIENTATION_SOUTH);
    gpio_isr_handler_add(intr_pins[ORIENTATION_EAST], gpio_isr_handler, (void *)ORIENTATION_EAST);
    gpio_isr_handler_add(intr_pins[ORIENTATION_WEST], gpio_isr_handler, (void *)ORIENTATION_WEST);

    ESP_LOGI(TAG, "GPIO interrupt example initialized");

    // Create a task to handle GPIO events
    xTaskCreate(gpio_task, "gpio_task", 2048, NULL, 10, NULL);

    vTaskSuspend(NULL);  // suspends the current task (app_main) and only answer interrupts

   // ESP_LOGI(TAG, "All transactions completed");
   // cleanup_spi();
}