#include "spi.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "task_config.h"

#include "ring_link_payload.h"

static const char* TAG = "==> SPI_AP";

// Buffers DMA-safe para transmisiones
DMA_ATTR static uint8_t dma_tx_buf[sizeof(ring_link_payload_t)];
static QueueHandle_t spi_tx_queue = NULL;         // Mensajes a transmitir

// Funcion callback para fin de transmision(usado para debuggear)
typedef void (*spi_completion_cb_t)(int slave_index, esp_err_t result, ring_link_payload_t *rx_buffer);

// Transaccion SPI
typedef struct {
    int                 slave_index;
    ring_link_payload_t *    tx_data;
    ring_link_payload_t *    rx_data;
    size_t              length;
    spi_completion_cb_t completion_cb;
    void                *user_data;
    spi_transaction_t   spi_trans;
    bool                in_use;
} spi_trans_t;

// Configuracion SPI para cada slave(se virtualizan 4, en realidad el bus solo soporta 3)
typedef struct {
    int         cs_pin;
    int         intr_pin;
    int         device_index;           // Cual de los 3 slave reales esta usando este slave virtual
    int         pending_transactions;
    bool        initialized;
} spi_slave_config_t;

// Representacion del slave virtual
typedef struct {
    spi_device_handle_t handle;
    bool                in_use;
} spi_device_t;

// Notificacion de transmision completada
typedef struct {
    int                 slave_index;
    esp_err_t           result;
    spi_completion_cb_t callback;
    ring_link_payload_t *    rx_buffer;
} completion_notification_t;

#define NUM_BUFFERS  20

#define SPI_MODE            0           // SPI mode 0
#define TRANSACTION_POOL_SIZE   20

// Pool de buffers DMA-safe
DMA_ATTR static spi_trans_t transaction_pool[TRANSACTION_POOL_SIZE] __attribute__((aligned(4)));

static SemaphoreHandle_t spi_mutex; // Mutex del bus SPI
static TaskHandle_t  spi_task_handle;

static SemaphoreHandle_t spi_trans_semaphore;

static QueueHandle_t free_trans_queue;
static QueueHandle_t completion_queue;  // Cola de transmisiones completadas
static QueueHandle_t gpio_evt_queue;    // Cola de solicitudes de transmision

static spi_slave_config_t   slaves[SPI_NO_SLAVES];
static spi_device_t         spi_devices[SPI_MAX_DEVICES]; // Slaves reales que hay en el bus

DMA_ATTR static ring_link_payload_t buffer_pool[NUM_BUFFERS] __attribute__((aligned(4)));  // Buffers preasignados

static QueueHandle_t free_buf_queue = NULL;       // Buffers disponibles para almacenar transmisiones de los slave
static QueueHandle_t spi_rx_queue = NULL;         // Buffer RX procesado en ring_link

// Control manual de los CS
#define select_slave(slave_index)     gpio_set_level(slaves[slave_index].cs_pin, 0)
#define deselect_slave(slave_index)   gpio_set_level(slaves[slave_index].cs_pin, 1)

// Pins CS de cada slave, N=0, S, E, W.
static const int cs_pins[] = {5, 4, 17, 16};

// Pins de interrupcion de cada slave, N=0, S, E, W.
static const int intr_pins[] = {26, 12, 27, 14};

static void spi_deselect_all_slaves() {
    for (int i = 0; i < SPI_NO_SLAVES; i++) {
        if (slaves[i].initialized) {
            deselect_slave(i);
        }
    }
}

/*
 * Antes de transmitir deseleccionar cualquier slave que haya quedado y seleccionar el requerido
 * Manualmente activa el CS
*/
void IRAM_ATTR cs_pre_cb(spi_transaction_t *t) {
    spi_trans_t *trans = (spi_trans_t*)t->user;

    if (trans) {
        spi_deselect_all_slaves();
        select_slave(trans->slave_index);  // Seleccionar slave para la transmision()
    }
}

/*
 * Si se recibio algo, mandar a la cola RX para ser procesado
 * Caso contrario, liberar slave y devolver el buffer
*/
void IRAM_ATTR cs_post_cb(spi_transaction_t *t) {
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    spi_trans_t *trans = (spi_trans_t*)t->user;

    if (trans) {
        spi_deselect_all_slaves();

        // Notificar que se complio la transmision
        if (trans->completion_cb) {
            completion_notification_t notification = {
                .slave_index = trans->slave_index,
                .result      = ESP_OK,
                .callback    = trans->completion_cb,
                .rx_buffer   = trans->spi_trans.rx_buffer
            };

            
            xQueueSendFromISR(completion_queue, &notification, &xHigherPriorityTaskWoken);
        }

        // Obtener el buffer
        ring_link_payload_t *payload = (ring_link_payload_t *) trans->spi_trans.rx_buffer;

        // Si fuera nulo, no devolver a la cola
        if (payload != NULL) {
            if (xQueueSendFromISR(spi_rx_queue, &payload, &xHigherPriorityTaskWoken) != pdTRUE) {
                xQueueSendFromISR(free_buf_queue, &payload, &xHigherPriorityTaskWoken);
            }
        }
        
        // Liberar transaccion
        trans->in_use = false;
        xQueueSendFromISR(free_trans_queue, &trans, &xHigherPriorityTaskWoken);
    }

    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}

/*
 * Crear el dispositivo SPI seleccionado
 */
int create_spi_device(int slave_index) {
    
    if (slave_index < 0 || slave_index >= SPI_NO_SLAVES) {
        ESP_LOGE(TAG, "Invalid slave index %d", slave_index);
        return -1;
    }
    // Seleccionar que slave real se va a usar
    int device_index = slave_index % SPI_MAX_DEVICES;

    ESP_LOGD(TAG, "Creating SPI device for slave %d (device index %d)", slave_index, device_index);
    
    // Si todavia no fue initializado, crearlo
    if (!spi_devices[device_index].in_use) {
        spi_device_interface_config_t devcfg = {
                .command_bits       = SPI_CMD_BITS,
                .address_bits       = SPI_ADDRESS_BITS,
                .dummy_bits         = SPI_DUMMY_BITS,
                .clock_speed_hz     = SPI_FREQ,
                .duty_cycle_pos     = SPI_DUTY_CYCLE,
                .mode               = SPI_MODE,
                .spics_io_num       = -1,  // Manual CS control
                .cs_ena_pretrans = 3,   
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

/*
 * Si se completo transaccion, notificar(para debuggear)
*/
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

void completion_cb(int slave_id, esp_err_t result, ring_link_payload_t *rx_buffer) {
    if (result != ESP_OK) {
        ESP_LOGE(TAG, "Transaction failed for slave %d: %s", slave_id, esp_err_to_name(result));
    }
}

/*
 * Funcion de transaccion, central para la comunicacion con los slaves
*/
esp_err_t spi_transaction(int slave_index, ring_link_payload_t *tx_buffer, size_t len,
                               spi_completion_cb_t completion_cb, void *user_data) {
    
    // Esperar a mi turno para transmitir
    xSemaphoreTake(spi_trans_semaphore, portMAX_DELAY);

    if (slave_index >= SPI_NO_SLAVES || !slaves[slave_index].initialized) {
        ESP_LOGE(TAG, "Invalid or uninitialized slave index %d", slave_index);

        // Liberar bus
        xSemaphoreGive(spi_trans_semaphore);
        return ESP_ERR_INVALID_ARG;
    }
    
    // Verificar limites
    if (sizeof(ring_link_payload_t) < len) {
        ESP_LOGE(TAG, "Payload size too large: %d(Expected: %d)", len, sizeof(ring_link_payload_t));

        // Liberar bus
        xSemaphoreGive(spi_trans_semaphore);
        return ESP_ERR_NO_MEM;
    }

    // Obtener un buffer de transaccion
    spi_trans_t *trans;
    if (xQueueReceive(free_trans_queue, &trans, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGE(TAG, "No free transactions available");

        // Liberar bus
        xSemaphoreGive(spi_trans_semaphore);
        return ESP_ERR_NO_MEM;
    }

    // Preparar el buffer RX, obtenerlo de la cola con buffers DMA
    ring_link_payload_t* rx_buffer = NULL;

    if (xQueueReceive(free_buf_queue, &rx_buffer, pdMS_TO_TICKS(100)) != pdTRUE) {
        ESP_LOGW(TAG, "No free DMA buffer, dropping packet");

        // Liberar bus
        xQueueSend(free_trans_queue, &trans, 0);
        xSemaphoreGive(spi_trans_semaphore);
        return ESP_ERR_NO_MEM;
    }

    // Configurar transaccion
    trans->length = SPI_BUFFER_SIZE;
    trans->tx_data = tx_buffer;
    trans->rx_data = rx_buffer;

    trans->slave_index   = slave_index;
    trans->completion_cb = completion_cb;
    trans->user_data     = user_data;
    trans->in_use        = true;

    memset(&trans->spi_trans, 0, sizeof(spi_transaction_t));
    trans->spi_trans.length    = trans->length * 8;
    trans->spi_trans.user      = trans;
    trans->spi_trans.tx_buffer = tx_buffer;
    trans->spi_trans.rx_buffer = rx_buffer;
        
    // Incrementar contador de transacciones
    if (xSemaphoreTake(spi_mutex, pdMS_TO_TICKS(100))) {
        slaves[slave_index].pending_transactions++;
        xSemaphoreGive(spi_mutex);
    }
    
    // Obtener el slave real a partir del slave virtual
    int device_index = slaves[slave_index].device_index;

    spi_device_handle_t device_handle = spi_devices[device_index].handle;
    
    // Transmitir, bloquea hasta que se complete
    esp_err_t ret = spi_device_transmit(device_handle, &trans->spi_trans);

    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed SPI transaction for slave %d", slave_index);
        
        // Limpiar todo en caso de falla
        if (xSemaphoreTake(spi_mutex, pdMS_TO_TICKS(100))) {
            slaves[slave_index].pending_transactions--;
            xSemaphoreGive(spi_mutex);
        }
        trans->in_use = false;
        xQueueSend(free_trans_queue, &trans, 0);

        if (rx_buffer != NULL)
            xQueueSend(free_buf_queue, &rx_buffer, 0);

        // Liberar bus
        xSemaphoreGive(spi_trans_semaphore);
        return ret;
    }

    // Decrementar el contador de transacciones pendientes
    if (xSemaphoreTake(spi_mutex, portMAX_DELAY)) {
        slaves[trans->slave_index].pending_transactions--;
        xSemaphoreGive(spi_mutex);
    }
        
    // Liberar bus
    xSemaphoreGive(spi_trans_semaphore);

    return ESP_OK;
}

/*
 * Espera a que haya algo para transmitir
 * Teniendo un task separado se evita bloquear el task principal
*/
static void spi_tx_task(void *pvParameters) {
    ring_link_payload_t *tx_payload;
    ring_link_payload_t *rx_payload;

    spi_slave_transaction_t t = { 0 };

    while (1) {

        esp_err_t ret;

        // Resetear transaccion
        memset(&t, 0, sizeof(t));
        
        // Armar transmision solo para recibir
        t.length = SPI_BUFFER_SIZE * 8;
        t.rx_buffer = NULL;
        t.tx_buffer = NULL;

        // Si hay algo para transmitir, agregarlo
        if (xQueueReceive(spi_tx_queue, &tx_payload, portMAX_DELAY)) {

            // Obtener el destino
            uint32_t dst_id = tx_payload->dst_id;

            // Si es para todos, mandar a todos los slave
            if (dst_id == CONFIG_ID_ALL || dst_id == CONFIG_ID_ANY) {
                esp_err_t ret;

                for (int i = 0; i < SPI_NO_SLAVES; i++) {

                    if (!slaves[i].initialized) continue; 

                    ret = spi_transaction(i, tx_payload, tx_payload->len, completion_cb, NULL);
                    if (ret != ESP_OK) {
                        ESP_LOGE(TAG, "Failed to transmit payload to all");
                    }
                }

            } else if (dst_id < CONFIG_ID_CENTER) { // Si es para uno en particular, transmitir particularmente
                ret = spi_transaction(dst_id, tx_payload, tx_payload->len, completion_cb, NULL);
                if (ret != ESP_OK) {
                    ESP_LOGE(TAG, "Failed to transmit payload to all");
                }
            } else {
                ESP_LOGE(TAG, "Failed to transmit payload, invalid destination: %d", tx_payload->dst_id);
            }
        }

        taskYIELD();
    }
}

/*
 * Manejador de interrupciones provenientes de los slave
*/
static void IRAM_ATTR gpio_isr_handler(void* arg) {
    int slave_id = (int) arg;

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    // Mandar solicitud a cola para ser procesada
    xQueueSendFromISR(gpio_evt_queue, &slave_id, NULL);

    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}

/*
 * Procesar solicitudes de interrupcion de los slave
*/
static void gpio_int_task(void* arg) {
    uint32_t slave_id;

    while(1) {

        // Esperar a una solicitud(bloqueante)
        xQueueReceive(gpio_evt_queue, &slave_id, portMAX_DELAY);

        if (slave_id < 0 || slave_id >= SPI_NO_SLAVES) {
            ESP_LOGW(TAG, "Invalid slave ID: %d", slave_id);
            continue;
        }

        if (slaves[slave_id].initialized) {
            
            esp_err_t ret = spi_transaction(
                slave_id,
                NULL,
                sizeof(ring_link_payload_t),
                completion_cb,
                NULL);

        } else {
            ESP_LOGE(TAG, "Not initialized");
        }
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
    
    // Configurar el pin CS manualmente
    gpio_config_t io_conf = {
        .pin_bit_mask   = (1ULL << cs_pins[slave_index]),
        .mode           = GPIO_MODE_OUTPUT,
        .pull_up_en     = GPIO_PULLUP_ENABLE,
        .pull_down_en   = GPIO_PULLDOWN_DISABLE,
        .intr_type      = GPIO_INTR_DISABLE,
    };
    
    gpio_config(&io_conf);
    gpio_set_level(cs_pins[slave_index], 1);

    // Asignarle un slave real al slave virtual
    int device_index = create_spi_device(slave_index);
    if (device_index < 0) {
        ESP_LOGE(TAG, "Cannot assign SPI device to slave %d", slave_index);
        return ESP_ERR_NO_MEM;
    }
    
    // Configurar slave
    slaves[slave_index].cs_pin                  = cs_pins[slave_index];
    slaves[slave_index].intr_pin                = intr_pins[slave_index];
    slaves[slave_index].device_index            = device_index;
    slaves[slave_index].pending_transactions    = 0;
    slaves[slave_index].initialized             = true;

    ESP_LOGD(TAG, "Added SPI slave %d: CS pin %d, INTR pin %d, device %d", 
             slave_index, cs_pins[slave_index], intr_pins[slave_index], device_index);

    return ESP_OK;
}

/*
 * Inicializar colas y el sistema de transmisiones
*/
esp_err_t init_transaction_system() {
    
    for (int i = 0; i < TRANSACTION_POOL_SIZE; i++) {
        transaction_pool[i].in_use = false;
    }
    
    // Crear la cola de buffers DMA
    free_trans_queue = xQueueCreate(TRANSACTION_POOL_SIZE, sizeof(spi_trans_t*));
    if (!free_trans_queue) {
        ESP_LOGE(TAG, "Failed to create free transaction queue");
        return ESP_ERR_NO_MEM;
    }
    
    // Llenar con buffers DMA del pool
    for (int i = 0; i < TRANSACTION_POOL_SIZE; i++) {
        spi_trans_t *trans = &transaction_pool[i];
        xQueueSend(free_trans_queue, &trans, 0);
    }
    
    completion_queue = xQueueCreate(TRANSACTION_POOL_SIZE, sizeof(completion_notification_t));
    if (!completion_queue) {
        ESP_LOGE(TAG, "Failed to create completion queue");
        return ESP_ERR_NO_MEM;
    }

    // Semaforo de transacciones
    spi_trans_semaphore = xSemaphoreCreateMutex();
    if (!spi_trans_semaphore) {
        ESP_LOGE(TAG, "Failed to create SPI transaction mutex");
        return ESP_ERR_NO_MEM;
    }

    // Mutex del contador de transacciones pendientes
    spi_mutex = xSemaphoreCreateMutex();
    if (!spi_mutex) {
        ESP_LOGE(TAG, "Failed to create SPI mutex");
        return ESP_ERR_NO_MEM;
    }
    
    xTaskCreate(spi_completion_task, "spi_completion", 4096, NULL, 5, &spi_task_handle);
    
    ESP_LOGI(TAG, "Transaction system initialized");
    return ESP_OK;
}

/*
 * Initializar el bus SPI
*/
static esp_err_t spi_init_bus() {
    esp_err_t ret;
    
    memset(slaves, 0, sizeof(slaves));
    memset(spi_devices, 0, sizeof(spi_devices));
  
    // Primero el sistema de transacciones
    ret = init_transaction_system();
    if (ret != ESP_OK) {
        return ret;
    }

    // Configurara el bus SPI
    spi_bus_config_t buscfg = {
        .miso_io_num        = SPI_GPIO_MISO,
        .mosi_io_num        = SPI_GPIO_MOSI,
        .sclk_io_num        = SPI_GPIO_SCLK,
        .quadwp_io_num      = -1,
        .quadhd_io_num      = -1,
    };
    
    ret = spi_bus_initialize(SPI_HOST_USED, &buscfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to initialize SPI bus");
        return ret;
    }

    ESP_LOGD(TAG, "SPI bus initialized successfully");
    return ESP_OK;
}

/*
 * Initializar manejador de interrupciones
*/
static esp_err_t intr_init() {

    // Configurar los pines de interrupcion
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

    // Cola de interrupciones/solicitudes
    gpio_evt_queue = xQueueCreate(10, sizeof(uint32_t));

    ESP_ERROR_CHECK(gpio_install_isr_service(ESP_INTR_FLAG_DEFAULT));

    // Configurar pines de interrupcion
    gpio_isr_handler_add(intr_pins[CONFIG_ORIENTATION_NORTH], gpio_isr_handler, 
        (void *)CONFIG_ORIENTATION_NORTH);

    gpio_isr_handler_add(intr_pins[CONFIG_ORIENTATION_SOUTH], gpio_isr_handler, 
        (void *)CONFIG_ORIENTATION_SOUTH);

    gpio_isr_handler_add(intr_pins[CONFIG_ORIENTATION_EAST], gpio_isr_handler, 
        (void *)CONFIG_ORIENTATION_EAST);

    gpio_isr_handler_add(intr_pins[CONFIG_ORIENTATION_WEST], gpio_isr_handler, 
        (void *)CONFIG_ORIENTATION_WEST);

    return ESP_OK;
}

esp_err_t spi_init(QueueHandle_t **rx_queue) {

    ESP_LOGI(TAG, "Starting SPI interface");
    // Initializar bus SPI y sistema de transacciones
    ESP_ERROR_CHECK(spi_init_bus());

    // Initializar interrupciones
    ESP_ERROR_CHECK(intr_init());

    // Agregar los slave virtuales
    ESP_ERROR_CHECK(spi_add_slave(CONFIG_ORIENTATION_NORTH));
    ESP_ERROR_CHECK(spi_add_slave(CONFIG_ORIENTATION_SOUTH));
    ESP_ERROR_CHECK(spi_add_slave(CONFIG_ORIENTATION_EAST));
    ESP_ERROR_CHECK(spi_add_slave(CONFIG_ORIENTATION_WEST));

    // Mostrar asignaciones
    ESP_LOGD(TAG, "Device assignments:");
    for (int i = 0; i < SPI_NO_SLAVES; i++) {
        if (slaves[i].initialized) {
            ESP_LOGD(TAG, "Slave %d -> SPI Device %d (CS: %d)", 
                     i, slaves[i].device_index, slaves[i].cs_pin);
        }
    }

    // Initializar las colas
    free_buf_queue = xQueueCreate(NUM_BUFFERS, sizeof(ring_link_payload_t *));
    spi_rx_queue = xQueueCreate(NUM_BUFFERS, sizeof(ring_link_payload_t *));
    spi_tx_queue = xQueueCreate(NUM_BUFFERS, sizeof(ring_link_payload_t *));

    if (free_buf_queue == NULL || spi_rx_queue == NULL || spi_tx_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create queue");
        return ESP_FAIL;
    }
    *rx_queue = &spi_rx_queue;

    // Llenar cola con buffers DMA
    for (int i = 0; i < NUM_BUFFERS; i++) {
        ring_link_payload_t *ptr = &buffer_pool[i];
        xQueueSend(free_buf_queue, &ptr, 0);
    }

    // Crear task para manejar solicitudes de transmisiones
    xTaskCreatePinnedToCore(gpio_int_task, "gpio_int_task", TASK_SPI_STACK, NULL, TASK_SPI_PRIORITY, NULL, TASK_SPI_CORE);

    // Crear task para manejar las transmisiones
    xTaskCreatePinnedToCore(spi_tx_task, "spi_tx_task", TASK_SPI_STACK, NULL, TASK_SPI_PRIORITY, NULL, TASK_SPI_CORE);

    return ESP_OK;
}

/*
 * Solicita transmision y regresa
*/
esp_err_t spi_transmit(void *p, size_t len) {
    ring_link_payload_t* tx_payload = (ring_link_payload_t*)p;
    ring_link_payload_t* rx_payload;

    if (!tx_payload) return ESP_ERR_INVALID_ARG; 

    if (sizeof(ring_link_payload_t) > sizeof(*tx_payload)) {
        ESP_LOGE(TAG, "Payload size too large: %d (max %d)",
                 sizeof(*tx_payload), sizeof(ring_link_payload_t));
        return ESP_ERR_NO_MEM;
    }

    // Mandar a queue para que polling task se encargue de transmitir
    xQueueSend(spi_tx_queue, &tx_payload, 10 / portTICK_PERIOD_MS);

    return ESP_OK;
}

/*
 * Funcion para liberar el buffer una vez procesado desde ring_link
*/
esp_err_t spi_free_rx_buffer(void *p) {
    ring_link_payload_t *buf = (ring_link_payload_t*)p;
    xQueueSend(free_buf_queue, &buf, 0);
    return ESP_OK;
}