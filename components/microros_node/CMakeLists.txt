set(MICROROS_INC "${CMAKE_CURRENT_LIST_DIR}/../../.pio/libdeps/esp32p4/micro_ros_platformio/libmicroros/include")
idf_component_register(
    SRCS "microros_node.c"
    INCLUDE_DIRS "." "../../include" "${MICROROS_INC}"
    REQUIRES freertos driver
)
