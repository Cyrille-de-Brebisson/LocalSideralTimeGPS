idf_component_register(SRCS "main.cpp"
                    INCLUDE_DIRS "." 
                    REQUIRES ble_uart esp_driver_gptimer esp_driver_usb_serial_jtag esp_http_server esp_driver_uart esp_driver_i2c)