idf_component_register(SRCS "main.c"
                            "camera_driver.c"
                            "servo_driver.c"
                            "gimbal_controller.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp_wifi nvs_flash esp_http_server esp_netif esp_event driver esp_timer esp_driver_gpio esp_driver_ledc)