idf_component_register(
    SRCS "main.c"
    INCLUDE_DIRS "../include"
    REQUIRES freertos nvs_flash esp_timer
             esp32_p4_function_ev_board
             lvgl_ui
             microros_node
)
