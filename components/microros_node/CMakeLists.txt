set(MICROROS_INC "${CMAKE_CURRENT_LIST_DIR}/../../.pio/libdeps/esp32p4/micro_ros_platformio/libmicroros/include")
set(WIFI_REMOTE_INJ "${CMAKE_CURRENT_LIST_DIR}/../../managed_components/espressif__esp_wifi_remote/idf_v5.5/include/injected")
idf_component_register(
    SRCS "microros_node.c"
    INCLUDE_DIRS "." "../../include" "${MICROROS_INC}" "${WIFI_REMOTE_INJ}"
    REQUIRES freertos driver esp_wifi_remote esp_netif nvs_flash esp_hosted
)
