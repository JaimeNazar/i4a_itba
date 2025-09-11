#pragma once


// ESP32 libraries
#include "esp_check.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "link_payload.h"
#include "link_lowlevel_impl.h"
#include "config.h"

#ifdef __cplusplus
extern "C" {
#endif


#define LINK_READ_MEM_TASK 16384 * 2
#define LINK_READ_QUEUE_SIZE 40

esp_err_t link_lowlevel_init(QueueHandle_t **queue);

esp_err_t link_lowlevel_transmit_payload(link_payload_t *p);

esp_err_t link_lowlevel_forward_payload(link_payload_t *p);

esp_err_t link_lowlevel_free_rx_buffer(void *p);

#ifdef __cplusplus
}
#endif

