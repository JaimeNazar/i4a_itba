#include "link_payload.h"

static const char* TAG = "==> link_payload";


bool link_payload_is_for_device(link_payload_t *p)
{
    return p != NULL && (p->dst_id == config_get_id() \
        || (p->dst_id == CONFIG_ID_ANY));
}

bool link_payload_is_from_device(link_payload_t *p)
{
    return p != NULL && p->src_id == config_get_id();
}

bool link_payload_is_broadcast(link_payload_t *p)
{
    return p != NULL && p->dst_id == CONFIG_ID_ALL;
}

bool link_payload_is_internal(link_payload_t *p)
{
    return p != NULL && p->buffer_type == LINK_PAYLOAD_TYPE_INTERNAL;
}

bool link_payload_is_esp_netif(link_payload_t *p)
{
    return p != NULL && p->buffer_type == LINK_PAYLOAD_TYPE_ESP_NETIF;
}
