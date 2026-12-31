idf_component_register(SRCS "main.cpp" PRIV_REQUIRES sendspin_server esp_wifi esp_event
    esp_netif nvs_flash esp_driver_uart esp_driver_i2s heap freertos)
