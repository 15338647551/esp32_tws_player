idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp-adf-libs audio_sal audio_hal audio_pipeline audio_stream
                             esp_peripherals bt nvs_flash esp_wifi esp_netif esp_system
                             esp_http_server esp_http_client json)
