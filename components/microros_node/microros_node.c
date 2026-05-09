/**
 * @file microros_node.c
 * @brief micro-ROS 通信实现 — WiFi 通过 C6 AT 命令
 *
 * AT 命令说明:
 *   ESP32-C6-MINI 预烧 ESP-AT 固件，通过 UART 发送 AT 命令控制。
 *   P4 的 UART2 连接到 C6 的 UART0。
 *
 *   AT+CWMODE=1               — Station 模式
 *   AT+CWJAP="SSID","PWD"     — 连接 WiFi
 *   AT+CIPSTA?                — 查询 IP
 *   AT+CIPSTART="UDP","192.168.1.100",8888,0,0  — 打开 UDP socket
 *   AT+CIPSEND=<len>           — 发送数据
 *
 *   收到数据时 C6 主动上报: +IPD,<len>:<data>
 *
 * 注意: 这是简化版实现，生产环境建议使用 esp_wifi_remote (SDIO) 替代 AT 命令
 */

#include "microros_node.h"
#include "fishbot_state.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_log.h"

// micro-ROS
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/laser_scan.h>
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/bool.h>
#include <rmw_microros/rmw_microros.h>

static const char *TAG = "microros";

// ================ WiFi 配置 ================
#define WIFI_SSID     "iPhone"
#define WIFI_PASS     "88888888"
#define AGENT_IP      "172.20.10.3"
#define AGENT_PORT    8888

// ================ C6 连接配置（原理图: C6_EN=GPIO54, C6_WAKEUP=GPIO53）================
// C6 通过 UART 连接到 P4，用于发送 AT 命令控制 WiFi
// 原理图: C6_U0TXD → P4 GPIO22 (U2RXD), C6_U0RXD ← P4 GPIO23 (U2TXD)
#define C6_UART_PORT      UART_NUM_2
#define C6_UART_TX        23   // P4 TX → C6 RX (C6_U0RXD)
#define C6_UART_RX        22   // P4 RX ← C6 TX (C6_U0TXD)
#define C6_EN_GPIO        54   // C6 使能引脚
#define C6_WAKEUP_GPIO    53   // C6 唤醒引脚
#define C6_UART_BAUD      115200
#define C6_UART_BUF_SIZE  2048

// ================ ROS 实体 ================
static rcl_publisher_t  cmd_vel_pub;
static rcl_publisher_t  follow_pub;
static rcl_subscription_t odom_sub, imu_sub, scan_sub;
static rclc_executor_t  executor;
static rclc_support_t   support;
static rcl_allocator_t  allocator;
static rcl_node_t       node;

// 消息
static geometry_msgs__msg__Twist   cmd_vel_msg;
static std_msgs__msg__Bool         follow_msg;
static nav_msgs__msg__Odometry     odom_msg;
static sensor_msgs__msg__Imu       imu_msg;
static sensor_msgs__msg__LaserScan scan_msg;

// 状态缓存（线程安全：仅在回调中修改，spin 完后由 main 任务读取）
static fishbot_state_t g_state = {0};
static SemaphoreHandle_t g_mutex = NULL;

// ================ AT 命令封装 ================

// 发送 AT 命令并等待响应
static bool at_send_cmd(const char *cmd, const char *expect, int timeout_ms) {
    uart_write_bytes(C6_UART_PORT, cmd, strlen(cmd));
    uart_write_bytes(C6_UART_PORT, "\r\n", 2);

    // 简化版：等待固定时间后检查响应
    vTaskDelay(pdMS_TO_TICKS(timeout_ms));

    uint8_t buf[256] = {0};
    int len = uart_read_bytes(C6_UART_PORT, buf, sizeof(buf) - 1, pdMS_TO_TICKS(100));
    if (len > 0) {
        buf[len] = 0;
        ESP_LOGI(TAG, "AT resp: %s", buf);
        return (expect == NULL) || (strstr((char*)buf, expect) != NULL);
    }
    return false;
}

// 初始化 C6 UART 和控制引脚
static void c6_uart_init(void) {
    // 使能 C6 模块（低电平复位，高电平运行）
    gpio_set_direction(C6_EN_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_direction(C6_WAKEUP_GPIO, GPIO_MODE_OUTPUT);
    gpio_set_level(C6_EN_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(100));
    gpio_set_level(C6_EN_GPIO, 1);  // 拉高使能
    gpio_set_level(C6_WAKEUP_GPIO, 1);
    vTaskDelay(pdMS_TO_TICKS(500)); // 等待 C6 启动

    uart_config_t uart_cfg = {
        .baud_rate  = C6_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_param_config(C6_UART_PORT, &uart_cfg);
    uart_set_pin(C6_UART_PORT, C6_UART_TX, C6_UART_RX, -1, -1);
    uart_driver_install(C6_UART_PORT, C6_UART_BUF_SIZE, C6_UART_BUF_SIZE, 0, NULL, 0);
}

// 通过 AT 命令连接 WiFi
static bool wifi_connect(void) {
    c6_uart_init();
    vTaskDelay(pdMS_TO_TICKS(1000));  // 等 C6 初始化

    ESP_LOGI(TAG, "Initializing C6 WiFi via AT commands...");

    // 检查 C6 是否响应
    if (!at_send_cmd("AT", "OK", 500)) {
        ESP_LOGE(TAG, "C6 not responding. Check UART wiring.");
        return false;
    }

    // Station 模式 + 连接 WiFi
    at_send_cmd("AT+CWMODE=1", "OK", 500);
    char cmd[128];
    snprintf(cmd, sizeof(cmd), "AT+CWJAP=\"%s\",\"%s\"", WIFI_SSID, WIFI_PASS);
    if (!at_send_cmd(cmd, "OK", 15000)) {
        ESP_LOGE(TAG, "WiFi connection failed");
        return false;
    }

    ESP_LOGI(TAG, "WiFi connected!");
    return true;
}

// ================ micro-ROS 自定义传输层 ================

// 通过已建立的 UDP socket 发送/接收数据
// 这里需要实现 micro-ROS 的 rmw_uros_set_custom_transport 回调
// 简化版：直接用 UART 透传（假设 C6 已进入透传模式）

static bool custom_transport_open(struct uxrCustomTransport *transport) {
    // C6 已连接 WiFi，打开 UDP socket 到 Agent
    char cmd[128];
    snprintf(cmd, sizeof(cmd),
             "AT+CIPSTART=\"UDP\",\"%s\",%d,0,0", AGENT_IP, AGENT_PORT);
    return at_send_cmd(cmd, "CONNECT", 5000);
}

static bool custom_transport_close(struct uxrCustomTransport *transport) {
    at_send_cmd("AT+CIPCLOSE", "OK", 1000);
    return true;
}

static size_t custom_transport_write(struct uxrCustomTransport *transport,
                                      const uint8_t *buf, size_t len, uint8_t *err) {
    // AT+CIPSEND=<len> 等待 ">"，然后发送数据
    char cmd[32];
    snprintf(cmd, sizeof(cmd), "AT+CIPSEND=%d", (int)len);
    uart_write_bytes(C6_UART_PORT, cmd, strlen(cmd));
    uart_write_bytes(C6_UART_PORT, "\r\n", 2);

    // 等待 ">" 提示符
    uint8_t resp[8];
    uart_read_bytes(C6_UART_PORT, resp, 3, pdMS_TO_TICKS(500));

    uart_write_bytes(C6_UART_PORT, (const char*)buf, len);
    return len;
}

static size_t custom_transport_read(struct uxrCustomTransport *transport,
                                     uint8_t *buf, size_t len, int timeout_ms, uint8_t *err) {
    // 检查 +IPD,<len>: 提示
    int avail = uart_read_bytes(C6_UART_PORT, buf, len,
                                 pdMS_TO_TICKS(timeout_ms));
    return (avail > 0) ? avail : 0;
}

// ================ ROS 订阅回调 ================

// /odom 回调: 更新位置和速度
static void odom_callback(const void *msgin) {
    const nav_msgs__msg__Odometry *msg = (const nav_msgs__msg__Odometry *)msgin;

    xSemaphoreTake(g_mutex, portMAX_DELAY);
    g_state.odom_x   = msg->pose.pose.position.x;
    g_state.odom_y   = msg->pose.pose.position.y;
    g_state.odom_yaw = atan2f(2.0f * (msg->pose.pose.orientation.w *
                                       msg->pose.pose.orientation.z),
                              1.0f - 2.0f * (msg->pose.pose.orientation.z *
                                              msg->pose.pose.orientation.z));
    g_state.linear_x = msg->twist.twist.linear.x;
    g_state.linear_y = msg->twist.twist.linear.y;
    g_state.angular  = msg->twist.twist.angular.z;
    xSemaphoreGive(g_mutex);
}

// /imu 回调: 更新姿态
static void imu_callback(const void *msgin) {
    const sensor_msgs__msg__Imu *msg = (const sensor_msgs__msg__Imu *)msgin;

    xSemaphoreTake(g_mutex, portMAX_DELAY);
    // 四元数 → 欧拉角（简化，仅 Yaw）
    float qw = msg->orientation.w, qz = msg->orientation.z;
    g_state.imu_yaw = atan2f(2.0f * qw * qz, 1.0f - 2.0f * qz * qz);
    // Roll 和 Pitch 简化处理（仅用于显示）
    g_state.imu_roll  = 0;
    g_state.imu_pitch = 0;
    xSemaphoreGive(g_mutex);
}

// /scan 回调: 缓存雷达点云（给雷达可视化页用）
static void scan_callback(const void *msgin) {
    const sensor_msgs__msg__LaserScan *msg = (const sensor_msgs__msg__LaserScan *)msgin;

    xSemaphoreTake(g_mutex, portMAX_DELAY);
    int n = (msg->ranges.size < SCAN_POINTS) ? msg->ranges.size : SCAN_POINTS;
    memcpy(g_state.scan_ranges, msg->ranges.data, n * sizeof(float));
    g_state.scan_ready = true;
    xSemaphoreGive(g_mutex);
}

// ================ 公共接口 ================

void microros_node_init(void) {
    ESP_LOGI(TAG, "Starting micro-ROS node...");

    g_mutex = xSemaphoreCreateMutex();

    // 1. WiFi 连接
    if (!wifi_connect()) {
        ESP_LOGE(TAG, "WiFi init failed. Check C6 and credentials.");
        return;
    }

    // 2. 配置自定义传输（通过 C6 AT socket）
    rmw_uros_set_custom_transport(
        false,
        NULL,
        custom_transport_open,
        custom_transport_close,
        custom_transport_write,
        custom_transport_read
    );

    // 3. 初始化 micro-ROS
    allocator = rcl_get_default_allocator();
    rclc_support_init(&support, 0, NULL, &allocator);
    rclc_node_init_default(&node, "p4_controller", "", &support);

    // 4. 发布者
    rclc_publisher_init_default(&cmd_vel_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "/cmd_vel");
    rclc_publisher_init_default(&follow_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "/leader_follow");

    // 5. 订阅者
    rclc_subscription_init_default(&odom_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "/odom");
    rclc_subscription_init_default(&imu_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "/imu");
    rclc_subscription_init_default(&scan_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), "/scan");

    // 6. Executor
    rclc_executor_init(&executor, &support.context, 3, &allocator);
    rclc_executor_add_subscription(&executor, &odom_sub, &odom_msg, odom_callback, ON_NEW_DATA);
    rclc_executor_add_subscription(&executor, &imu_sub, &imu_msg, imu_callback, ON_NEW_DATA);
    rclc_executor_add_subscription(&executor, &scan_sub, &scan_msg, scan_callback, ON_NEW_DATA);
    rclc_executor_add_subscription(&executor, &odom_sub, &odom_msg,
                                    odom_callback, ON_NEW_DATA);
    rclc_executor_add_subscription(&executor, &imu_sub,  &imu_msg,
                                    imu_callback, ON_NEW_DATA);
    rclc_executor_add_subscription(&executor, &scan_sub, &scan_msg,
                                    scan_callback, ON_NEW_DATA);

    ESP_LOGI(TAG, "micro-ROS ready!");
}

void microros_node_spin(void) {
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
}

void microros_node_publish_cmd_vel(float vx, float vy, float w) {
    cmd_vel_msg.linear.x  = vx;
    cmd_vel_msg.linear.y  = vy;
    cmd_vel_msg.angular.z = w;
    rcl_publish(&cmd_vel_pub, &cmd_vel_msg, NULL);
}

void microros_node_publish_follow(bool enable) {
    follow_msg.data = enable;
    rcl_publish(&follow_pub, &follow_msg, NULL);
}

void microros_node_get_state(fishbot_state_t *out) {
    xSemaphoreTake(g_mutex, portMAX_DELAY);
    memcpy(out, &g_state, sizeof(fishbot_state_t));
    xSemaphoreGive(g_mutex);
}
