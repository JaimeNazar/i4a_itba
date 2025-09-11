#pragma once

// C libraries
#include <stdio.h>
#include <stdint.h>

#include "config.h"
#include "link_lowlevel_impl.h"

#ifdef __cplusplus
extern "C" {
#endif


#define PADDING_SIZE(x) (4 - ((x) % 4))
#define LINK_PAYLOAD_BUFFER_SIZE (LINK_LOWLEVEL_BUFFER_SIZE + PADDING_SIZE(LINK_LOWLEVEL_BUFFER_SIZE))
#define LINK_PAYLOAD_TTL 4

/**
 * @brief Types of payloads in the ring link communication.
 *
 * This enumeration defines the various types of payloads that can be
 * transmitted in the ring link system. The values are carefully chosen
 * to distinguish between internal and external payloads.
 *
 * Internal payloads (< 0x80):
 * - Used for communication within the ring link system itself.
 * - Include types like regular internal messages and heartbeats.
 *
 * External payloads (>= 0x80):
 * - Used for payloads originating from or destined to external systems.
 * - Include types like ESP-NETIF messages.
 */
typedef enum __attribute__((__packed__)) {
    LINK_PAYLOAD_TYPE_INTERNAL = 0x11,
    LINK_PAYLOAD_TYPE_ESP_NETIF = 0x80,
} link_payload_buffer_type_t;

typedef uint8_t link_payload_id_t;

typedef struct
{
    link_payload_id_t id;
    link_payload_buffer_type_t buffer_type;
    uint16_t len;
    uint8_t ttl;
    config_id_t src_id;
    config_id_t dst_id;
    char buffer[LINK_PAYLOAD_BUFFER_SIZE];
} link_payload_t;

bool link_payload_is_for_device(link_payload_t *p);

bool link_payload_is_from_device(link_payload_t *p);

bool link_payload_is_broadcast(link_payload_t *p);

bool link_payload_is_internal(link_payload_t *p);

bool link_payload_is_esp_netif(link_payload_t *p);


#ifdef __cplusplus
}
#endif

