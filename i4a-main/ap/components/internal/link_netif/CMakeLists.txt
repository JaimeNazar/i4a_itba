idf_component_register(SRCS 
        "link_netif_common.c"
        "link_netif_rx.c"
        "link_netif_tx.c"
        "link_netif.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES lwip_custom_hooks
    REQUIRES esp_netif link_lowlevel utils
)