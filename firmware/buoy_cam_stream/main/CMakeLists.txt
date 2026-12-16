idf_component_register(SRCS "app_main.cpp"
                       INCLUDE_DIRS "."
                       REQUIRES esp32-camera esp_http_server esp_wifi esp_event esp_netif nvs_flash)
