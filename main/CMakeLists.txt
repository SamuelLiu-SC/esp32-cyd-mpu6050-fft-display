idf_component_register(SRCS "mpu6050_display.c"
                       INCLUDE_DIRS "."
                       REQUIRES driver esp_driver_gpio esp_driver_i2c nvs_flash esp_lcd esp_lcd_ili9341 esp_ringbuf esp_timer)
