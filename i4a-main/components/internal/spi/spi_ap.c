#include "spi_ap.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"

#include "ring_link_payload.h"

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

// SPI device handle mapping
typedef struct {
    spi_device_handle_t handle;
    bool                in_use;
} spi_device_t;

// Global variables
static spi_slave_config_t slaves[SPI_NO_SLAVES];
static spi_device_t       spi_devices[SPI_MAX_DEVICES]; // The actual 3 devices that the SPI bus support
static spi_trans_t        current_trans;

// CS pins for multiple slaves, N=0, S, E, W.
static const int cs_pins[] = {5, 4, 17, 16};

// INT pins for multiple slaves, N=0, S, E, W.
static const int intr_pins[] = {26, 12, 27, 14};

#define NUM_BUFFERS  8

static ring_link_payload_t buffer_pool[NUM_BUFFERS];// Buffers preasignados
static QueueHandle_t free_buf_queue = NULL;         // Buffers libres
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
        spi_deselect_all_slaves();                     // Set all CS pins high first (deselect all)
        select_slave(trans->slave_index);              // Then select the target slave
    }
}

// Post-transmission callback - deselect all CS pins
void cs_post_cb(spi_transaction_t *t) {
    spi_trans_t *trans = (spi_trans_t*)t->user;
    if (trans) {
        // Deselect all slaves
        spi_deselect_all_slaves();
        
        // Now set it as free to use
        trans->in_use = false;
    }
}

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

// ISR(Interrupt Service Routine) handler
static void IRAM_ATTR gpio_isr_handler(void* arg) {

    int slave_id = (int) arg;
    // TODO: Manage queue size limitations

    // Add it to the queue
    xQueueSendFromISR(gpio_int_queue, &slave_id, NULL);
}

// Task to handle interrupts
static void gpio_int_task(void* arg) {
    ring_link_payload_t *payload;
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

            // TODO: Fill TX with dummy data
            spi_transaction_t t = { 0 };
            t.length = SPI_BUFFER_SIZE * 8;
            t.rx_buffer = payload;

            // Get the appropriate device handle
            int device_index = slaves[slave_id].device_index;
            spi_device_handle_t device_handle = spi_devices[device_index].handle;
            
            // Blocking transmission
            esp_err_t ret = spi_device_transmit(device_handle, &t);          

            if (ret != ESP_OK) {
                // Si hubo error, devolver el buffer al pool
                ESP_LOGE(TAG, "Failed to spi_slave_queue_trans");
                xQueueSend(free_buf_queue, &payload, 0);
            }

            BaseType_t xHigherPriorityTaskWoken = pdFALSE;

            // Enqueue rx buffer for processing
            if (xQueueSendFromISR(spi_rx_queue, &payload, &xHigherPriorityTaskWoken) != pdTRUE) {
                // Cola llena, descartar el mensaje (¡devolver buffer!)
                xQueueSendFromISR(free_buf_queue, &payload, &xHigherPriorityTaskWoken);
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

// Initialize SPI bus
static esp_err_t spi_init_bus() {
    esp_err_t ret;
    
    // Initialize arrays
    memset(slaves, 0, sizeof(slaves));
    memset(spi_devices, 0, sizeof(spi_devices));
    
    //Configuration for the SPI device on the other side of the bus
    spi_device_interface_config_t devcfg={
        .command_bits=0,
        .address_bits=0,
        .dummy_bits=0,
        .clock_speed_hz=SPI_FREQ,
        .duty_cycle_pos=128,        //50% duty cycle
        .mode=0,
        .spics_io_num=SPI_SENDER_GPIO_CS,
        .cs_ena_pretrans = 3,   
        .cs_ena_posttrans = 10,        //Keep the CS low 3 cycles after transaction, to stop slave from missing the last bit when CS has less propagation delay than CLK
        .queue_size=SPI_QUEUE_SIZE
    };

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

    //Initialize the SPI bus and add the device we want to send stuff to.
    ESP_ERROR_CHECK(spi_bus_initialize(SPI_HOST_USED, &buscfg, SPI_DMA_CH_AUTO));
    
    ESP_LOGD(TAG, "SPI bus initialized successfully");
    return ESP_OK;
}

esp_err_t spi_init(QueueHandle_t **rx_queue) {

    // Initialize SPI bus and transaction system
    ESP_ERROR_CHECK(spi_init_bus());

    // Add multiple SPI slaves (more than 3!)
    // Slaves with same clock speed and mode will share SPI device handles
    ESP_ERROR_CHECK(spi_add_slave(CONFIG_ORIENTATION_NORTH));
    ESP_ERROR_CHECK(spi_add_slave(CONFIG_ORIENTATION_SOUTH));
    ESP_ERROR_CHECK(spi_add_slave(CONFIG_ORIENTATION_EAST));
    ESP_ERROR_CHECK(spi_add_slave(CONFIG_ORIENTATION_WEST));

    // Show device assignments
    ESP_LOGD(TAG, "Device assignments:");
    for (int i = 0; i < SPI_NO_SLAVES; i++) {
        if (slaves[i].initialized) {
            ESP_LOGD(TAG, "Slave %d -> SPI Device %d (CS: %d)", 
                     i, slaves[i].device_index, slaves[i].cs_pin);
        }
    }

    // Setup interrupts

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
    xTaskCreate(gpio_int_task, "gpio_int_task", 2048, NULL, 10, NULL);

    // inicializo punteros a queues
    free_buf_queue = xQueueCreate(NUM_BUFFERS, sizeof(ring_link_payload_t *));
    spi_rx_queue = xQueueCreate(NUM_BUFFERS, sizeof(ring_link_payload_t *));

    if (free_buf_queue == NULL || spi_rx_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create queue");
        return ESP_FAIL;
    }
    *rx_queue = &spi_rx_queue;

    // Inicializar pool de buffers
    for (int i = 0; i < NUM_BUFFERS; i++) {
        ring_link_payload_t *ptr = &buffer_pool[i];
        xQueueSend(free_buf_queue, &ptr, 0);
    }

    return ESP_OK;
}


esp_err_t spi_transmit(void *p, size_t len) {
    ring_link_payload_t* payload = (ring_link_payload_t*)p;
    ESP_LOGD(TAG, "Pre-transmit payload - Type: 0x%02x, ID: %d, TTL: %d", 
             payload->buffer_type, payload->id, payload->ttl);
             
    spi_transaction_t t = {
        .length = len * 8,
        .tx_buffer = p,
    };

    // Get the payload destination
    uint32_t slave_id = payload->dst_id;

    // NOTE: Upper level function should handle other types
    if (slave_id >= CONFIG_ID_CENTER) {
        ESP_LOGE(TAG, "Failed to transmit payload, invalid destination");
        return ESP_FAIL;
    }

    // Get the appropriate device handle
    spi_device_handle_t device_handle;

    if (slaves[slave_id].initialized) {
            int device_index = slaves[slave_id].device_index;
            device_handle = spi_devices[device_index].handle;
    } else {
        ESP_LOGE(TAG, "Failed to transmit payload, device not initilized");
        return ESP_FAIL;
    }

    return spi_device_transmit(device_handle, &t);
}

esp_err_t spi_free_rx_buffer(void *p)
{
    xQueueSend(free_buf_queue, &p, 0);
    return ESP_OK;
}