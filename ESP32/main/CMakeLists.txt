idf_component_register(SRCS "ApplicationMain.cpp"
                            "RobotServices.cpp"
                            "Encoder.cpp"
                            "Wheel.cpp"
                            "PID.cpp"
                            "Movements.cpp"
                    PRIV_REQUIRES esp_wifi nvs_flash esp_netif esp_system log driver esp_driver_gpio esp_driver_i2c esp_driver_uart esp_driver_ledc esp_timer freertos lwip
                    INCLUDE_DIRS ".")

add_subdirectory(network)
add_subdirectory(robot)

target_compile_features(${COMPONENT_LIB} PRIVATE cxx_std_17)
