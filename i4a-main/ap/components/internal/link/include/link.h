#pragma once

#include "link_lowlevel.h"
#include "link_internal.h"
#include "link_netif.h"

#ifdef __cplusplus
extern "C" {
#endif

#define LINK_MEM_TASK 16384

esp_err_t link_init(void);


#ifdef __cplusplus
}
#endif

