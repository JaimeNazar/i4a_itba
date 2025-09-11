idf_component_register(SRCS 
     "link.c"
    INCLUDE_DIRS "include"
    REQUIRES link_lowlevel link_internal link_netif
)