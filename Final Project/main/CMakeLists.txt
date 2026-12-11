idf_component_register(
                    SRCS "robot_web.cpp" "motor.cpp" "mpu.cpp" "wifi.cpp" "main.cpp"
                    INCLUDE_DIRS "." "include"
                    EMBED_TXTFILES "robot.html"
                    REQUIRES esp_http_server esp_wifi esp_netif esp_event nvs_flash freertos esp_driver_spi esp_driver_gpio esp_timer heap led_strip esp_driver_ledc esp_driver_pcnt)
