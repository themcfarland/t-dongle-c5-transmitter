idf_component_register(
    SRCS "main.c" "tx_ble.c"
    INCLUDE_DIRS "."
    EMBED_FILES
        "espargos_logo.rgb565"
        "home_logo_mask.gray"
    REQUIRES bt driver esp_event esp_lcd esp_timer esp_wifi lvgl nvs_flash
)
