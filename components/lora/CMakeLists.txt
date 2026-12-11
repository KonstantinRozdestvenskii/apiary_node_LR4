idf_component_register(
    SRCS "sx1262.c" "lora_link.c"
    INCLUDE_DIRS "."
    REQUIRES driver proto freertos config ui
)