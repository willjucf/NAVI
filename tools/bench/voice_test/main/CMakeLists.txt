idf_component_register(
    SRCS "main.cpp"
    REQUIRES
        esp_driver_gpio
        esp_driver_ledc
        esp_driver_gptimer
    EMBED_FILES "voice.raw"
)
