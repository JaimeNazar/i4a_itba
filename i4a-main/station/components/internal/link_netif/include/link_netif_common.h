#pragma once

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_mac.h"
#include "esp_event.h"
#include "esp_log.h"

#include "lwip/err.h"
#include "lwip/sys.h"
#include "lwip/netif.h"
#include "lwip/udp.h"
#include "lwip/stats.h"
#include "lwip/inet_chksum.h"

#include "esp_netif.h"
#include "netif/etharp.h"
#include "lwip/esp_netif_net_stack.h"
#include "esp_netif_net_stack.h"
#include "lwip/esp_pbuf_ref.h"
#include "arpa/inet.h" // for ntohs, etc.

#include "link_payload.h"
#include "link_lowlevel.h"
#include "config.h"
#include "utils.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LINK_NETIF_MTU LINK_PAYLOAD_BUFFER_SIZE

typedef enum
{
    LINK_EVENT_START, /**< ESP32 soft-AP start */
    LINK_EVENT_STOP, /**< ESP32 soft-AP stop */
    LINK_EVENT_NEW_ROUTE, /**< ESP32 soft-AP stop */
} network_link_event_t;

struct link_netif_driver
{
    esp_netif_driver_base_t base; /*!< base structure reserved as esp-netif driver */
    void *interface;    /*!< handle of driver implementation */
};

typedef struct link_netif_driver *link_netif_driver_t;

esp_netif_t* link_netif_new(const esp_netif_config_t* config);

esp_err_t link_netif_esp_netif_attach(esp_netif_t *esp_netif, esp_err_t (*post_attach_callback)(esp_netif_t *, void *));

#ifdef __cplusplus
}
#endif
