#include "spi.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "task_config.h"

#include "ring_link_payload.h"

#define NUM_BUFFERS 8
#define TRANSACTION_POOL_SIZE   20

static spi_device_handle_t s_spi_device_handle = {0};
static const char* TAG = "==> SPI_STATION";

DMA_ATTR static ring_link_payload_t buffer_pool[NUM_BUFFERS] __attribute__((aligned(4)));  // Buffers preasignados para DMA

static QueueHandle_t free_buf_queue = NULL;       // Buffers libres
static QueueHandle_t spi_rx_queue = NULL;         // Mensajes recibidos
static QueueHandle_t spi_tx_queue = NULL;         // Mensajes a transmitir

// Pool de buffers para las transacciones solicitadas, uno con las libres y otras con las pendientes
DMA_ATTR static spi_slave_transaction_t transaction_pool[TRANSACTION_POOL_SIZE] __attribute__((aligned(4)));
static QueueHandle_t free_trans_queue = NULL; 
static QueueHandle_t pending_trans_queue = NULL; 

// Estructura de transacciones
typedef struct {
    uint8_t     data[sizeof(ring_link_payload_t)];
    size_t      length;
    uint32_t    timestamp;
} spi_transaction_data_t;

// Semaforo para evitar condiciones de carrera
SemaphoreHandle_t spi_trans_semaphore;

// Buffers DMA-safe para las transacciones
DMA_ATTR static uint8_t dma_tx_buf[sizeof(ring_link_payload_t)];

/*
 * Esperar a que el master tenga algo para transmitir.
*/
static void spi_polling_task(void *pvParameters) {
    ring_link_payload_t *tx_payload;
    ring_link_payload_t *rx_payload;

    while (1) {
            

        taskYIELD();
    }
}

static void spi_add_rx_trans() {

    ring_link_payload_t *rx_payload;

    spi_slave_transaction_t* t = NULL;

    // Obtener el buffer para la transmision
    if (xQueueReceive(free_trans_queue, &t, 100 / portTICK_PERIOD_MS) != pdTRUE) {
        ESP_LOGE(TAG, "Queue of free transactions is empty");
        return ;
    }
                
    // Obtener el buffer para rx
    if (xQueueReceive(free_buf_queue, &rx_payload, 100 / portTICK_PERIOD_MS) != pdTRUE) {
        ESP_LOGW(TAG, "Queue of free DMA buffers is empty");

        // Liberar transmision, no la usaremos
        xQueueSend(free_trans_queue, &t, 0);
        return ;
    }
        
    // Armar transmision, solo para recibir
    t->length = SPI_BUFFER_SIZE * 8;
    t->rx_buffer = rx_payload;
    t->tx_buffer = NULL;

    // Mandar a queue para que se transmita apenas pueda
    esp_err_t ret = spi_slave_queue_trans(SPI_HOST_USED, t, 100 / portTICK_PERIOD_MS);

    if (ret != ESP_OK)  {

        // Liberar todo
        xQueueSend(free_trans_queue, &t, 0);
        xQueueSend(free_buf_queue, &rx_payload, 0);
        return ;
    }

    xQueueSend(pending_trans_queue, &t, 0); // Enviar a la cola de espera

}

/*
 * Esperar a que se atiendan las transacciones pendientes al master.
*/
static void spi_tx_wait_task(void *pvParameters) {
    while (1) {
        spi_slave_transaction_t* t = NULL;
            
        // Obtener alguna transaccion pendiente
        if (xQueueReceive(pending_trans_queue, &t, 100 / portTICK_PERIOD_MS) != pdTRUE) {

            // Si no hay nada pendiente, dejar una por lo menos por si el master transmite algo
            spi_add_rx_trans();
            continue;
        }

        // Verificar su estado
        esp_err_t ret = spi_slave_get_trans_result(SPI_HOST_USED, &t, 500 / portTICK_PERIOD_MS);

        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "Failed to transmit, dropping transaction");

            // Liberar buffers
            xQueueSend(free_buf_queue, &t->rx_buffer, 0);
            xQueueSend(free_trans_queue, &t, 0);
        } else {

            // Solo liberar buffer de transmision
            xQueueSend(free_trans_queue, &t, 0);
        }

        taskYIELD();
    }
}

/*
 * Luego de transmitir, agregar a la cola de RX si es que se recibio algo
 * Caso contrario liberar buffer para transacciones futuras
*/
void IRAM_ATTR spi_slave_post_trans_cb(spi_slave_transaction_t *trans) {
    ring_link_payload_t *payload = (ring_link_payload_t *) trans->rx_buffer;

    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    // Si el mensaje es invalido (probablemente un TX NULL), devolver buffer
    if (payload == NULL || payload->len > sizeof(ring_link_payload_t) || payload->len == 0) {
        if (payload != NULL)
            xQueueSendFromISR(free_buf_queue, &payload, &xHigherPriorityTaskWoken);

    } else if (xQueueSendFromISR(spi_rx_queue, &payload, &xHigherPriorityTaskWoken) != pdTRUE) {
        // Si la cola esta llena, descartar paquete
        xQueueSendFromISR(free_buf_queue, &payload, &xHigherPriorityTaskWoken);
    }

    if (xHigherPriorityTaskWoken) {
        portYIELD_FROM_ISR();
    }
}

/* 
 * Initializar pin de interrupcion para comunicacion con el master
 * Si pasa de 1 a 0 ocurrira una interrupcion en el master
 */
static esp_err_t spi_intr_init() {

    ESP_LOGD(TAG, "Setting up interrupt pin");

    // Interrupt pin configuration
    gpio_config_t io_conf = {
        .mode           = GPIO_MODE_OUTPUT,
        .pin_bit_mask   = (1ULL << SPI_GPIO_INTR),
        .pull_up_en     = GPIO_PULLUP_DISABLE,
        .pull_down_en   = GPIO_PULLDOWN_DISABLE,
        .intr_type      = GPIO_INTR_DISABLE,
    };

    gpio_config(&io_conf);
    gpio_set_level(SPI_GPIO_INTR, 1);  // Siempre en 1

    return ESP_OK;
}

esp_err_t spi_init(QueueHandle_t **rx_queue) {

    ESP_LOGD(TAG, "Setting up SPI bus");

    // Create semaphore and queue
    spi_trans_semaphore = xSemaphoreCreateMutex();
    
    if (spi_trans_semaphore == NULL) {
        ESP_LOGE(TAG, "Failed to create semaphore");
        return ESP_FAIL;
    }

    // Configuracion de interfaz SPI
    spi_slave_interface_config_t slvcfg={
        .mode           =   SPI_MODE,                     // SPI mode 0 
        .spics_io_num   =   SPI_GPIO_CS,
        .queue_size     =   SPI_QUEUE_SIZE,
        .flags          =   0,
        //.post_setup_cb  = spi_slave_pre_trans_cb,
        .post_trans_cb  = spi_slave_post_trans_cb
    };

    // Configuracion del bus
    spi_bus_config_t buscfg={
        .mosi_io_num    =   SPI_GPIO_MOSI,
        .miso_io_num    =   SPI_GPIO_MISO,
        .sclk_io_num    =   SPI_GPIO_SCLK,
        .quadwp_io_num      = -1,
        .quadhd_io_num      = -1,
    };

    // Configurar como slave
    ESP_ERROR_CHECK(spi_slave_initialize(SPI_HOST_USED, &buscfg, &slvcfg, SPI_DMA_CH_AUTO));

    // Initializar colas
    free_buf_queue = xQueueCreate(NUM_BUFFERS, sizeof(ring_link_payload_t *));
    free_trans_queue = xQueueCreate(NUM_BUFFERS, sizeof(spi_slave_transaction_t *));
    pending_trans_queue = xQueueCreate(NUM_BUFFERS, sizeof(spi_slave_transaction_t *));
    spi_rx_queue = xQueueCreate(NUM_BUFFERS, sizeof(ring_link_payload_t *));
    spi_tx_queue = xQueueCreate(NUM_BUFFERS, sizeof(ring_link_payload_t *));

    if (free_buf_queue == NULL || spi_rx_queue == NULL || spi_tx_queue == NULL || free_trans_queue == NULL || pending_trans_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create queue");
        return ESP_FAIL;
    }

    
    // Llenar con buffers DMA del pool para transacciones salientes
    for (int i = 0; i < TRANSACTION_POOL_SIZE; i++) {
        spi_slave_transaction_t *trans = &transaction_pool[i];
        xQueueSend(free_trans_queue, &trans, 0);
    }

    *rx_queue = &spi_rx_queue;

    // Initializar pool de buffers para DMA
    for (int i = 0; i < NUM_BUFFERS; i++) {
        ring_link_payload_t *ptr = &buffer_pool[i];
        xQueueSend(free_buf_queue, &ptr, 0);
    }

    // Configurar pin de interrupcion
    ESP_ERROR_CHECK(spi_intr_init());

    // Iniciar tasks de polling
    //xTaskCreatePinnedToCore(spi_polling_task, "spi_polling_task", TASK_SPI_STACK, NULL, TASK_SPI_PRIORITY, NULL, TASK_SPI_CORE);
    xTaskCreatePinnedToCore(spi_tx_wait_task, "spi_tx_wait_task", TASK_SPI_STACK, NULL, TASK_SPI_PRIORITY, NULL, TASK_SPI_CORE);

    return ESP_OK;
}

/*
 * Pone la transmision en cola e initializa el master para que comience una transmision
 * Retorna rapidamente para que continue la ejecucion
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

    spi_slave_transaction_t* t = NULL;

    // Obtener el buffer para la transmision
    if (xQueueReceive(free_trans_queue, &t, 100 / portTICK_PERIOD_MS) != pdTRUE) {
        ESP_LOGE(TAG, "Queue of free transactions is empty for TX");
        return ESP_ERR_NO_MEM;
    }
            
    // Obtener el buffer para rx, en caso de que el master quiera transmitir
    if (xQueueReceive(free_buf_queue, &rx_payload, 100 / portTICK_PERIOD_MS) != pdTRUE) {
        ESP_LOGW(TAG, "Queue of free buffers is empty for TX");

        // Liberar transmision, no la usaremos
        xQueueSend(free_trans_queue, &t, 0);
        return ESP_ERR_NO_MEM;
    }
    
    // Armar transmision
    t->length = SPI_BUFFER_SIZE * 8;
    t->rx_buffer = rx_payload;
    t->tx_buffer = tx_payload;

    // Mandar a queue para que se transmita apenas pueda
    esp_err_t ret = spi_slave_queue_trans(SPI_HOST_USED, t, 100 / portTICK_PERIOD_MS);

    if (ret == ESP_OK) {
        // Interrupcion al master
        gpio_set_level(SPI_GPIO_INTR, 0);
        vTaskDelay(pdMS_TO_TICKS(10));  // No hace falta que sea muy largo
        gpio_set_level(SPI_GPIO_INTR, 1);
    } else {

        // Liberar todo
        xQueueSend(free_trans_queue, &t, 0);
        xQueueSend(free_buf_queue, &rx_payload, 0);

        return ret;
    }

    xQueueSend(pending_trans_queue, &t, 0); // Enviar a la cola de espera

    return ret;
}

esp_err_t spi_free_rx_buffer(void *p)
{
    xQueueSend(free_buf_queue, &p, 0);
    return ESP_OK;
}
