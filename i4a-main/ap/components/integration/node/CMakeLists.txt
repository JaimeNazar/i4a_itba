idf_component_register(SRCS "node_debug.c"
                    INCLUDE_DIRS "."
                    REQUIRES config device ring_link callbacks channel_manager reset_manager internal_messages traffic info_manager)


