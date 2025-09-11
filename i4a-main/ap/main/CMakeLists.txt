idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES device config link wifi utils client)
