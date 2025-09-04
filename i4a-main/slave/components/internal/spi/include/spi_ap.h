#pragma once

// C libraries
#include <stdio.h>
#include <stdint.h>
#include <string.h>

// ESP32 libraries
#include "driver/spi_master.h"
#include "driver/spi_slave.h"

// For orientation ids
#include "config.h"

#ifdef __cplusplus
extern "C" {
#endif

// TODO: Tune the constanst for best performance
// Other SPI configuration constants; from multiple slaves example
#define SPI_CLOCK_SPEED_HZ  500000ULL  // 500 kHz
#define SPI_DUTY_CYCLE      128         // 50% duty cycle
#define SPI_MODE            0           // SPI mode 0
#define SPI_CMD_BITS        0
#define SPI_ADDRESS_BITS    0
#define SPI_DUMMY_BITS      0
#define SPI_QUEUE_SIZE      10
#define SPI_ENAPOSTRANS     10
#define SPI_MAX_TRN_SZ      64         // Maximum transfer size in bytes

#define SPI_BUFFER_SIZE CONFIG_SPI_BUFFER_SIZE
#define SPI_QUEUE_SIZE 40

#define SPI_GPIO_MOSI 23
#define SPI_GPIO_MISO 19
#define SPI_GPIO_SCLK 18

#define SPI_HOST_USED VSPI_HOST

#define SPI_NO_SLAVES   4
#define SPI_MAX_DEVICES 3  // ESP-IDF limitation
#define TRANSACTION_POOL_SIZE   20

#define ESP_INTR_FLAG_DEFAULT 0

#if CONFIG_SPI_FREQ_8M
#define SPI_FREQ SPI_MASTER_FREQ_8M
#elif CONFIG_SPI_FREQ_9M
#define SPI_FREQ SPI_MASTER_FREQ_9M
#elif CONFIG_SPI_FREQ_10M
#define SPI_FREQ SPI_MASTER_FREQ_10M
#elif CONFIG_SPI_FREQ_11M
#define SPI_FREQ SPI_MASTER_FREQ_11M
#elif CONFIG_SPI_FREQ_13M
#define SPI_FREQ SPI_MASTER_FREQ_13M
#elif CONFIG_SPI_FREQ_16M
#define SPI_FREQ SPI_MASTER_FREQ_16M
#elif CONFIG_SPI_FREQ_20M
#define SPI_FREQ SPI_MASTER_FREQ_20M
#elif CONFIG_SPI_FREQ_26M
#define SPI_FREQ SPI_MASTER_FREQ_26M
#elif CONFIG_SPI_FREQ_40M
#define SPI_FREQ SPI_MASTER_FREQ_40M
#elif CONFIG_SPI_FREQ_80M
#define SPI_FREQ SPI_MASTER_FREQ_80M
#endif

esp_err_t spi_ap_init(QueueHandle_t **rx_queue);
esp_err_t spi_ap_transmit(void *p, size_t len);
esp_err_t spi_ap_free_rx_buffer(void *p);


#ifdef __cplusplus
}
#endif

