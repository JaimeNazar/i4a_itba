#include "spi.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

#include "link_payload.h"

static const char* TAG = "==> SPI_AP";

// SPI transaction structure
typedef struct {
    int                 slave_index;
    uint8_t             *tx_data;
    uint8_t             *rx_data;
    size_t              length;
    void                *user_data;
    spi_transaction_t   spi_trans;
    bool                in_use;
} spi_trans_t;

// SPI slave configuration
typedef struct {
    int         cs_pin;
    int         intr_pin;
    int         device_index;           // Which of the 3 SPI devices this slave uses
    int         pending_transactions;
    bool        initialized;
} spi_slave_config_t;

#define NUM_BUFFERS  8
#define SPI_WORK_QUEUE_LEN 10

DMA_ATTR static link_payload_t buffer_pool[NUM_BUFFERS] __attribute__((aligned(4)));  // Buffers preasignados
static QueueHandle_t free_buf_queue = NULL;       // Buffers libres
static QueueHandle_t free_trans_queue;
static QueueHandle_t spi_work_queue;
static SemaphoreHandle_t spi_mutex; // Mutex for the spi bus

// SPI device handle mapping
typedef struct {
    spi_device_handle_t handle;
    bool                in_use;
} spi_device_t;

// Global variables
static spi_slave_config_t   slaves[SPI_NO_SLAVES];
static spi_device_t         spi_devices[SPI_MAX_DEVICES]; // The actual 3 devices that the SPI bus support
static spi_trans_t          current_trans;

static TaskHandle_t         spi_task_handle;

// CS pins for multiple slaves, N=0, S, E, W.
static const int cs_pins[] = {5, 4, 17, 16};

// INT pins for multiple slaves, N=0, S, E, W.
static const int intr_pins[] = {26, 12, 27, 14};

#define NUM_BUFFERS  8

static spi_trans_t transaction_pool[TRANSACTION_POOL_SIZE];
static QueueHandle_t spi_rx_queue = NULL;           // Mensajes recibidos
static QueueHandle_t gpio_int_queue = NULL;         // Slave interrupts

// Manual CS control functions
#define select_slave(slave_index)     gpio_set_level(slaves[slave_index].cs_pin, 0)
#define deselect_slave(slave_index)   gpio_set_level(slaves[slave_index].cs_pin, 1)

static void spi_deselect_all_slaves() {
    for (int i = 0; i < SPI_NO_SLAVES; i++) {
        if (slaves[i].initialized) {
            deselect_slave(i);
        }
    }
}

// Pre-transmission callback - select the correct CS
void cs_pre_cb(spi_transaction_t *t) {
    spi_trans_t *trans = (spi_trans_t*)t->user;
    
    if (trans) {
        spi_deselect_all_slaves();                  // Set all CS pins high first (deselect all)
        select_slave(trans->slave_index);    // Then select the target slave
    }
}


// Structure to pass info to SPI handler task
typedef struct {
    spi_trans_t *trans;
    link_payload_t *payload;
} spi_work_item_t;

void cs_post_cb(spi_transaction_t *t) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    spi_trans_t *trans = (spi_trans_t*)t->user;
    link_payload_t *payload = (link_payload_t*)t->rx_buffer;

    spi_work_item_t work_item = {
        .trans = trans,
        .payload = payload
    };

    // Queue work for SPI task
    xQueueSendFromISR(spi_work_queue, &work_item, &xHigherPriorityTaskWoken);

    if (xHigherPriorityTaskWoken) portYIELD_FROM_ISR();
}

void spi_task(void *arg) {
    spi_work_item_t work;

    while (1) {
        if (xQueueReceive(spi_work_queue, &work, portMAX_DELAY) == pdTRUE) {

            // Deselect all slaves (safe in task context)
            spi_deselect_all_slaves();

            // Return RX buffer to free pool
            if (work.payload) {
                xQueueSend(free_buf_queue, &work.payload, portMAX_DELAY);
            }

            // Return transaction to free pool and decrement counter
            if (work.trans) {
                if (xSemaphoreTake(spi_mutex, pdMS_TO_TICKS(100))) {
                    slaves[work.trans->slave_index].pending_transactions--;
                    xSemaphoreGive(spi_mutex);
                }

                work.trans->in_use = false;
                xQueueSend(free_trans_queue, &work.trans, portMAX_DELAY);
            }
        }
    }
}
// // Post-transmission callback - deselect all CS pins
// void cs_post_cb(spi_transaction_t *t) {

//     link_payload_t *payload = (link_payload_t *)t->rx_buffer;
//     spi_trans_t *trans = (spi_trans_t*)t->user;
    
//     BaseType_t xHigherPriorityTaskWoken = pdFALSE;

//     if (payload) {
//         // Cola llena, descartar el mensaje (¡devolver buffer!)
//         xQueueSendFromISR(free_buf_queue, &payload, &xHigherPriorityTaskWoken);
//     }

//     if (trans) {
//         // Deselect all slaves
//        spi_deselect_all_slaves();
        
//         // Decrement pending transaction counter
//         if (xSemaphoreTake(spi_mutex, portMAX_DELAY)) {
//             slaves[trans->slave_index].pending_transactions--;
//             xSemaphoreGive(spi_mutex);
//         }
        
//         // Return transaction to pool
//         trans->in_use = false;
//         xQueueSendFromISR(free_trans_queue, &trans, 0);
//     }

//     if (xHigherPriorityTaskWoken) portYIELD_FROM_ISR();
    
// }

/*
 * Create an SPI device handle with matching parameters
 */
int create_spi_device(int slave_index) {
    
    if (slave_index < 0 || slave_index >= SPI_NO_SLAVES) {
        ESP_LOGE(TAG, "Invalid slave index %d", slave_index);
        return -1;
    }
    // Which device to use based on slave index
    int device_index = slave_index % SPI_MAX_DEVICES;

    ESP_LOGD(TAG, "Creating SPI device for slave %d (device index %d)", slave_index, device_index);
    // If it hasn't been created yet, create a new one
    if (!spi_devices[device_index].in_use) {
        spi_device_interface_config_t devcfg = {
                .spics_io_num       = -1,  // Manual CS control
                .queue_size=SPI_QUEUE_SIZE,
                .flags=0,
                .command_bits       = SPI_CMD_BITS,
                .address_bits       = SPI_ADDRESS_BITS,
                .dummy_bits         = SPI_DUMMY_BITS,
                .clock_speed_hz     = SPI_CLOCK_SPEED_HZ,
                .duty_cycle_pos     = SPI_DUTY_CYCLE,
                .cs_ena_posttrans   = SPI_ENAPOSTRANS,
                .queue_size         = SPI_QUEUE_SIZE,
                .pre_cb             = cs_pre_cb,
                .post_cb            = cs_post_cb,
            };
            ESP_LOGD(TAG, "Creating SPI device for slave %d (device index %d)", slave_index, device_index);
            esp_err_t ret = spi_bus_add_device(SPI_HOST_USED, &devcfg, &spi_devices[device_index].handle);
            if (ret != ESP_OK) {
                ESP_LOGI(TAG, "Creating SPI device for slave %d (device index %d)", slave_index, device_index);
                ESP_LOGE(TAG, "Failed to add SPI device %d", device_index);
                return -1;
            }
            ESP_LOGD(TAG, "Creating SPI device for slave %d (device index %d)", slave_index, device_index);
            spi_devices[device_index].in_use = true;

            ESP_LOGD(TAG, "Created SPI device %d ", device_index);
    }
    return device_index;
}

// Generic transaction function
esp_err_t spi_transaction(int slave_index, 
                               uint8_t *tx_buffer, uint8_t *rx_buffer, size_t len,
                               void *user_data) {
    
    if (slave_index >= SPI_NO_SLAVES || !slaves[slave_index].initialized) {
        ESP_LOGE(TAG, "Invalid or uninitialized slave index %d", slave_index);
        return ESP_ERR_INVALID_ARG;
    }
    
    // Get free transaction from pool
    spi_trans_t *trans;
    if (xQueueReceive(free_trans_queue, &trans, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGE(TAG, "No free transactions available");
        return ESP_ERR_NO_MEM;
    }
    
    // Configure async transaction
    trans->slave_index   = slave_index;
    trans->tx_data       = tx_buffer;
    trans->rx_data       = rx_buffer;
    trans->length        = len;
    trans->user_data     = user_data;
    trans->in_use        = true;

    // Configure SPI transaction
    memset(&trans->spi_trans, 0, sizeof(spi_transaction_t));
    trans->spi_trans.length    = len * 8;
    trans->spi_trans.user      = trans;
    trans->spi_trans.tx_buffer = tx_buffer;
    trans->spi_trans.rx_buffer = rx_buffer;

    // Increment pending transaction counter
    if (xSemaphoreTake(spi_mutex, pdMS_TO_TICKS(100))) {
        slaves[slave_index].pending_transactions++;
        xSemaphoreGive(spi_mutex);
    }
    
    // Get the appropriate device handle
    int device_index = slaves[slave_index].device_index;

    spi_device_handle_t device_handle = spi_devices[device_index].handle;
    
    if (device_handle== NULL) {
        ESP_LOGE(TAG, "Device handle for slave %d is NULL", slave_index);
        return ESP_FAIL;
    }

    // Queue the transaction
   // esp_err_t ret = spi_device_transmit(device_handle, &trans->spi_trans);

    // esp_err_t ret = spi_device_queue_trans(device_handle, &trans->spi_trans, portMAX_DELAY);

    // if (ret != ESP_OK) {
    //     ESP_LOGE(TAG, "Failed to queue SPI transaction for slave %d", slave_index);
        
    //     // Cleanup on failure
    //     if (xSemaphoreTake(spi_mutex, pdMS_TO_TICKS(100))) {
    //         slaves[slave_index].pending_transactions--;
    //         xSemaphoreGive(spi_mutex);
    //     }
    //     trans->in_use = false;
    //     xQueueSend(free_trans_queue, &trans, 0);
    //     return ret;
    // }
    
    // ESP_LOGI(TAG, "Queued async transaction for slave %d (device %d)", slave_index, device_index);
    // return ESP_OK;

    return spi_device_queue_trans(device_handle, &trans->spi_trans, portMAX_DELAY);
}

// ISR(Interrupt Service Routine) handler
static void IRAM_ATTR gpio_isr_handler(void* arg) {
    int slave_id = (int) arg;

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    xQueueSendFromISR(gpio_int_queue, &slave_id, NULL);

    // Yield if a higher-priority task was woken
    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
        // or on some FreeRTOS versions: portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
    }
}

// Task to handle interrupts
static void gpio_int_task(void* arg) {
    link_payload_t *payload;
    uint32_t slave_id;

    while(1) {

        // Block process until the queue recieves something
        xQueueReceive(gpio_int_queue, &slave_id, portMAX_DELAY);

        ESP_LOGD(TAG, "Interrupt request from slave %d", slave_id);

        // Bounds check
        if (slave_id < 0 || slave_id >= SPI_NO_SLAVES) {
            ESP_LOGW(TAG, "Invalid slave ID: %d", slave_id);
            continue;
        }

        // Proccess de current interrupt
        if (slaves[slave_id].initialized) {

            // Wait for a free buffer
            if (xQueueReceive(free_buf_queue, &payload, portMAX_DELAY) != pdTRUE) continue;

            // TODO: Fill TX with dummy data, CHANGE SIZE
            // Blocking transmission
            esp_err_t ret = spi_transaction(slave_id, NULL, (uint8_t*)payload, 4096, NULL);

            if (ret != ESP_OK) {
                // Si hubo error, devolver el buffer al pool
                ESP_LOGE(TAG, "Failed to spi_slave_queue_trans");
                xQueueSend(free_buf_queue, &payload, 0);
            }
        }
        
        // TODO: Avoid requests pileup
    }
}

esp_err_t spi_add_slave(int slave_index) {

    if (slave_index < 0 || slave_index >= SPI_NO_SLAVES) {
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

    ESP_LOGD(TAG, "Added SPI slave %d: CS pin %d, INTR pin %d, device %d", 
             slave_index, cs_pins[slave_index], intr_pins[slave_index], device_index);

    return ESP_OK;
}

// Initialize transaction pool and queues
esp_err_t init_transaction_system() {
    // Initialize transaction pool
    for (int i = 0; i < TRANSACTION_POOL_SIZE; i++) {
        transaction_pool[i].in_use = false;
    }
    
    // Create free transaction queue
    free_trans_queue = xQueueCreate(TRANSACTION_POOL_SIZE, sizeof(spi_trans_t*));
    if (!free_trans_queue) {
        ESP_LOGE(TAG, "Failed to create free transaction queue");
        return ESP_ERR_NO_MEM;
    }
    
    // Fill the queue with available transactions
    for (int i = 0; i < TRANSACTION_POOL_SIZE; i++) {
        spi_trans_t *trans = &transaction_pool[i];
        xQueueSend(free_trans_queue, &trans, 0);
    }
    
    // Create mutex
    spi_mutex = xSemaphoreCreateMutex();
    if (!spi_mutex) {
        ESP_LOGE(TAG, "Failed to create SPI mutex");
        return ESP_ERR_NO_MEM;
    }
    
    ESP_LOGI(TAG, "Transaction system initialized");
    return ESP_OK;
}

// Initialize SPI bus
static esp_err_t spi_init_bus() {
    esp_err_t ret;
    
    // Initialize arrays
    memset(slaves, 0, sizeof(slaves));
    memset(spi_devices, 0, sizeof(spi_devices));
  
    // Initialize transaction system first
    ret = init_transaction_system();
    if (ret != ESP_OK) {
        return ret;
    }

    // Configure SPI bus
    spi_bus_config_t buscfg = {
        .miso_io_num        = SPI_GPIO_MISO,
        .mosi_io_num        = SPI_GPIO_MOSI,
        .sclk_io_num        = SPI_GPIO_SCLK,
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

    ESP_LOGD(TAG, "SPI bus initialized successfully");
    return ESP_OK;
}

// Initialize INT handling
static esp_err_t intr_init() {

    // Configure GPIO INTR lines
    gpio_config_t io_conf = {
        .intr_type = GPIO_INTR_NEGEDGE,
        .mode = GPIO_MODE_INPUT,
        .pin_bit_mask = (1ULL << intr_pins[CONFIG_ORIENTATION_NORTH]) 
                        | (1ULL << intr_pins[CONFIG_ORIENTATION_SOUTH])
                        | (1ULL << intr_pins[CONFIG_ORIENTATION_EAST]) 
                        | (1ULL << intr_pins[CONFIG_ORIENTATION_WEST]),
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE
    };

    gpio_config(&io_conf);

    // Create queue
    gpio_int_queue = xQueueCreate(10, sizeof(uint32_t));

    // Install ISR service and hook ISR handler
    ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_DEFAULT));

    // Setup interrupt pins
    gpio_isr_handler_add(intr_pins[CONFIG_ORIENTATION_NORTH], gpio_isr_handler, 
        (void *)CONFIG_ORIENTATION_NORTH);

    gpio_isr_handler_add(intr_pins[CONFIG_ORIENTATION_SOUTH], gpio_isr_handler, 
        (void *)CONFIG_ORIENTATION_SOUTH);

    gpio_isr_handler_add(intr_pins[CONFIG_ORIENTATION_EAST], gpio_isr_handler, 
        (void *)CONFIG_ORIENTATION_EAST);

    gpio_isr_handler_add(intr_pins[CONFIG_ORIENTATION_WEST], gpio_isr_handler, 
        (void *)CONFIG_ORIENTATION_WEST);

    // Create a task to handle GPIO events
    xTaskCreate(gpio_int_task, "gpio_int_task", 8192, NULL, 10, NULL);

    return ESP_OK;
}

esp_err_t spi_init(QueueHandle_t **rx_queue) {
    spi_work_queue = xQueueCreate(SPI_WORK_QUEUE_LEN, sizeof(spi_work_item_t));
    xTaskCreate(spi_task, "spi_task", 8192, NULL, 10, NULL);
    // Initialize SPI bus and transaction system
    ESP_ERROR_CHECK(spi_init_bus());

    // Add multiple SPI slaves (more than 3!)
    // Slaves with same clock speed and mode will share SPI device handles
    ESP_ERROR_CHECK(spi_add_slave(CONFIG_ORIENTATION_NORTH));
    ESP_ERROR_CHECK(spi_add_slave(CONFIG_ORIENTATION_SOUTH));
    ESP_ERROR_CHECK(spi_add_slave(CONFIG_ORIENTATION_EAST));
    ESP_ERROR_CHECK(spi_add_slave(CONFIG_ORIENTATION_WEST));

    // Setup interrupts
    ESP_ERROR_CHECK(intr_init());

    // Show device assignments
    ESP_LOGD(TAG, "Device assignments:");
    for (int i = 0; i < SPI_NO_SLAVES; i++) {
        if (slaves[i].initialized) {
            ESP_LOGD(TAG, "Slave %d -> SPI Device %d (CS: %d)", 
                     i, slaves[i].device_index, slaves[i].cs_pin);
        }
    }

    // Init queues pointers
    free_buf_queue = xQueueCreate(NUM_BUFFERS, sizeof(link_payload_t *));
    spi_rx_queue = xQueueCreate(NUM_BUFFERS, sizeof(link_payload_t *));

    if (free_buf_queue == NULL || spi_rx_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create queue");
        return ESP_FAIL;
    }
    *rx_queue = &spi_rx_queue;

    // Init buffer pool
    for (int i = 0; i < NUM_BUFFERS; i++) {
        link_payload_t *ptr = &buffer_pool[i];
        xQueueSend(free_buf_queue, &ptr, 0);
    }

    return ESP_OK;
}

esp_err_t spi_transmit(void *p, size_t len) {
    if (p == NULL)
        return ESP_FAIL;

    link_payload_t* tx_payload = (link_payload_t*)p;
    link_payload_t* rx_payload;
    
    // Get the payload destination
    uint32_t dst_id = tx_payload->dst_id;

    if (dst_id == CONFIG_ID_ALL || dst_id == CONFIG_ID_ANY) {
        esp_err_t ret;

        // Go through all the slaves and transmit the payload
        for (int i = 0; i < SPI_NO_SLAVES; i++) {

            if (!slaves[i].initialized) continue; 

            // Wait for a free buffer, in case the slaves transmits something
            if(xQueueReceive(free_buf_queue, &rx_payload, 0) != pdTRUE) {
                ESP_LOGW(TAG, "No free DMA buffer, dropping packet");
                return ESP_ERR_NO_MEM;
            }

            ret = spi_transaction(i, (uint8_t*)tx_payload,(uint8_t*)rx_payload, len, NULL);
            if (ret != ESP_OK) {
                ESP_LOGE(TAG, "Failed to transmit payload to all");
                return ret;
            }
        }

        return ESP_OK;
    } else if (dst_id < CONFIG_ID_CENTER) {
        if(xQueueReceive(free_buf_queue, &rx_payload, 0) != pdTRUE) {
            ESP_LOGW(TAG, "No free DMA buffer, dropping packet");
            return ESP_ERR_NO_MEM;
        }
                
        return spi_transaction(dst_id, (uint8_t*)tx_payload,(uint8_t*)rx_payload, len, NULL);
    } else {
        ESP_LOGE(TAG, "Failed to transmit payload, invalid destination: %d", tx_payload->dst_id);
    }
        
    return ESP_FAIL;
}

esp_err_t spi_free_rx_buffer(void *p) {
    link_payload_t *buf = (link_payload_t*)p;
    xQueueSend(free_buf_queue, &buf, 0);
    return ESP_OK;
}