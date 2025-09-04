idf_component_register(SRCS 
       "spi.c" "spi_station.c" "spi_ap.c"
    INCLUDE_DIRS "include"
    REQUIRES driver config ring_link_lowlevel
)