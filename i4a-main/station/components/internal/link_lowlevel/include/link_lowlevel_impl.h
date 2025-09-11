#ifndef __LINK_LOWLEVEL_IMPL_H
#define __LINK_LOWLEVEL_IMPL_H

#ifdef CONFIG_LINK_LOWLEVEL_IMPL_SPI
#include "spi.h"

#define LINK_LOWLEVEL_BUFFER_SIZE          SPI_BUFFER_SIZE
#define LINK_LOWLEVEL_IMPL_INIT            spi_init
#define LINK_LOWLEVEL_IMPL_TRANSMIT        spi_transmit
#define LINK_LOWLEVEL_IMPL_FREE_RX_BUFFER  spi_free_rx_buffer
#endif

#ifdef CONFIG_LINK_LOWLEVEL_IMPL_PHYSIM
#include "physim.h"

#define LINK_LOWLEVEL_BUFFER_SIZE      PHYSIM_BUFFER_SIZE
#define LINK_LOWLEVEL_IMPL_INIT        physim_init
#define LINK_LOWLEVEL_IMPL_TRANSMIT    physim_transmit
#define LINK_LOWLEVEL_IMPL_RECEIVE     physim_receive
#endif

#endif
