idf_component_register(
    SRCS "sx1262.c" "lora_link.c"
    INCLUDE_DIRS "."
    REQUIRES freertos
    PRIV_REQUIRES driver esp_driver_spi esp_driver_gpio proto config ui
)
