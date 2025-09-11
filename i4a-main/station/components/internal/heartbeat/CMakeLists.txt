idf_component_register(SRCS 
     "heartbeat.c"
    INCLUDE_DIRS "include"
    REQUIRES link_internal esp_timer
)