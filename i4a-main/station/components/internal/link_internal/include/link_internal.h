#pragma once

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "link_payload.h"
#include "link_lowlevel.h"

#include "broadcast.h"

#define LINK_INTERNAL_MEM_TASK 8192
#define LINK_INTERNAL_QUEUE_SIZE 5

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t link_internal_init(QueueHandle_t **queue);
esp_err_t link_internal_process(link_payload_t *p);

#ifdef __cplusplus
}
#endif

