idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "."
    REQUIRES lsm6ds data_pipeline transport storage nvs_flash esp_event esp_netif
)
