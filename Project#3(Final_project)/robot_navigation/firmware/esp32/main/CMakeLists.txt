idf_component_register(
    SRCS "main.cpp" "lidar_scan.cpp"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_uart esp_timer lwip
)
