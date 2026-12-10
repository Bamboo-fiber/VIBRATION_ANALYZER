idf_component_register(
    SRCS "usb_stream.c" "wifi_udp.c"
    INCLUDE_DIRS "include"
    REQUIRES data_pipeline driver esp_wifi esp_netif esp_event lwip freertos
)
