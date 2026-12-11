idf_component_register(
    SRCS "flash_logger.c"
    INCLUDE_DIRS "include"
    REQUIRES data_pipeline joltwallet__littlefs freertos esp_timer
)
