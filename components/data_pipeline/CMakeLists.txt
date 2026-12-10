idf_component_register(
    SRCS "data_pipeline.c"
    INCLUDE_DIRS "include"
    REQUIRES lsm6ds esp_timer freertos
)
