idf_component_register(SRCS "main.c" "motor_control.c" "link_protocol.c" "upper_link.c" "range_diag.c" "guard_service.cpp" "cliff_guard_checks.cpp"
    INCLUDE_DIRS "."
    PRIV_REQUIRES esp_driver_gpio esp_driver_ledc esp_driver_usb_serial_jtag esp_driver_uart esp_timer esp_wifi esp_event
                  esp_netif esp_http_server nvs_flash esp_driver_i2c vl53l0x
    EMBED_TXTFILES "web/index.html")
