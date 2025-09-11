#pragma once

#include "link_netif_rx.h"
#include "link_netif_tx.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LINK_NETIF_MEM_TASK (16384 * 2)
#define LINK_NETIF_QUEUE_SIZE 40


esp_err_t link_netif_init(QueueHandle_t **queue);

#ifdef __cplusplus
}
#endif
