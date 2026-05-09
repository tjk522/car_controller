#include "microros_node.h"
#include "fishbot_state.h"

#include <stdio.h>
#include <string.h>
#include <math.h>
#include <sys/socket.h>
#include <netdb.h>
#include <arpa/inet.h>
#include <errno.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_wifi_remote.h"
#include "esp_hosted.h"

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

#define WIFI_SSID     "iPhone"
#define WIFI_PASS     "88888888"
#define AGENT_IP      "172.20.10.3"
#define AGENT_PORT    8888

static rcl_publisher_t  cmd_vel_pub;
static rcl_publisher_t  follow_pub;
static rcl_subscription_t odom_sub, imu_sub, scan_sub;
static rclc_executor_t  executor;
static rclc_support_t   support;
static rcl_allocator_t  allocator;
static rcl_node_t       node;

static geometry_msgs__msg__Twist   cmd_vel_msg;
static std_msgs__msg__Bool         follow_msg;
static nav_msgs__msg__Odometry     odom_msg;
static sensor_msgs__msg__Imu       imu_msg;
static sensor_msgs__msg__LaserScan scan_msg;

static fishbot_state_t g_state = {0};
static SemaphoreHandle_t g_mutex = NULL;

// WiFi event group
static EventGroupHandle_t wifi_event_group;
static const int WIFI_CONNECTED_BIT = BIT0;

// Micro-ROS transport socket
static int g_sock = -1;

// ================ WiFi ================

static void wifi_event_handler(void *arg, esp_event_base_t base,
                                int32_t id, void *event_data) {
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

// ================ micro-ROS socket transport ================

static bool transport_open(struct uxrCustomTransport *transport) {
    g_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (g_sock < 0) { ESP_LOGE(TAG, "socket fail"); return false; }

    struct timeval tv = { .tv_sec = 1, .tv_usec = 0 };
    setsockopt(g_sock, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

    struct sockaddr_in addr = {
        .sin_family = AF_INET,
        .sin_port = htons(AGENT_PORT),
    };
    inet_aton(AGENT_IP, &addr.sin_addr);
    if (connect(g_sock, (struct sockaddr *)&addr, sizeof(addr)) < 0) {
        ESP_LOGE(TAG, "connect fail: errno=%d", errno); close(g_sock); g_sock = -1; return false;
    }
    ESP_LOGI(TAG, "UDP connected to %s:%d", AGENT_IP, AGENT_PORT);
    return true;
}

static bool transport_close(struct uxrCustomTransport *transport) {
    if (g_sock >= 0) { close(g_sock); g_sock = -1; }
    return true;
}

static size_t transport_write(struct uxrCustomTransport *transport,
                               const uint8_t *buf, size_t len, uint8_t *err) {
    ssize_t sent = send(g_sock, buf, len, 0);
    if (sent < 0) { *err = 1; return 0; }
    return sent;
}

static size_t transport_read(struct uxrCustomTransport *transport,
                              uint8_t *buf, size_t len, int timeout_ms, uint8_t *err) {
    fd_set fds; FD_ZERO(&fds); FD_SET(g_sock, &fds);
    struct timeval tv = { .tv_sec = timeout_ms / 1000, .tv_usec = (timeout_ms % 1000) * 1000 };
    int ret = select(g_sock + 1, &fds, NULL, NULL, &tv);
    if (ret <= 0) { return 0; }
    ssize_t n = recv(g_sock, buf, len, 0);
    if (n <= 0) { *err = 1; return 0; }
    return n;
}

// ================ ROS callbacks ================

static void odom_callback(const void *msgin) {
    const nav_msgs__msg__Odometry *msg = (const nav_msgs__msg__Odometry *)msgin;
    xSemaphoreTake(g_mutex, portMAX_DELAY);
    g_state.odom_x   = msg->pose.pose.position.x;
    g_state.odom_y   = msg->pose.pose.position.y;
    g_state.odom_yaw = atan2f(2.0f * msg->pose.pose.orientation.w * msg->pose.pose.orientation.z,
                              1.0f - 2.0f * msg->pose.pose.orientation.z * msg->pose.pose.orientation.z);
    g_state.linear_x = msg->twist.twist.linear.x;
    g_state.linear_y = msg->twist.twist.linear.y;
    g_state.angular  = msg->twist.twist.angular.z;
    xSemaphoreGive(g_mutex);
}

static void imu_callback(const void *msgin) {
    const sensor_msgs__msg__Imu *msg = (const sensor_msgs__msg__Imu *)msgin;
    xSemaphoreTake(g_mutex, portMAX_DELAY);
    float qw = msg->orientation.w, qz = msg->orientation.z;
    g_state.imu_yaw = atan2f(2.0f * qw * qz, 1.0f - 2.0f * qz * qz);
    g_state.imu_roll  = 0;
    g_state.imu_pitch = 0;
    xSemaphoreGive(g_mutex);
}

static void scan_callback(const void *msgin) {
    const sensor_msgs__msg__LaserScan *msg = (const sensor_msgs__msg__LaserScan *)msgin;
    xSemaphoreTake(g_mutex, portMAX_DELAY);
    int n = (msg->ranges.size < SCAN_POINTS) ? msg->ranges.size : SCAN_POINTS;
    memcpy(g_state.scan_ranges, msg->ranges.data, n * sizeof(float));
    g_state.scan_ready = true;
    xSemaphoreGive(g_mutex);
}

// ================ public API ================

void microros_node_init(void) {
    ESP_LOGI(TAG, "Starting micro-ROS via esp_wifi_remote...");
    g_mutex = xSemaphoreCreateMutex();

    // 1. Init networking + WiFi via C6 SDIO
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_event_group = xEventGroupCreate();
    wifi_init_config_t wifi_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_hosted_init());
    ESP_ERROR_CHECK(esp_wifi_remote_init(&wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_init(&wifi_cfg));

    // Register event handlers before starting WiFi
    esp_event_handler_instance_t inst_any, inst_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, &inst_any));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, &inst_ip));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    wifi_config_t sta_cfg = { .sta = { .ssid = WIFI_SSID, .password = WIFI_PASS }};
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &sta_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());

    // Wait for connection
    ESP_LOGI(TAG, "Connecting WiFi: %s...", WIFI_SSID);
    EventBits_t bits = xEventGroupWaitBits(wifi_event_group, WIFI_CONNECTED_BIT,
                                            pdFALSE, pdTRUE, pdMS_TO_TICKS(20000));
    if (!(bits & WIFI_CONNECTED_BIT)) {
        ESP_LOGE(TAG, "WiFi connect timeout");
        return;
    }
    ESP_LOGI(TAG, "WiFi connected");

    // 2. Micro-ROS socket transport
    rmw_uros_set_custom_transport(false, NULL,
        transport_open, transport_close, transport_write, transport_read);

    allocator = rcl_get_default_allocator();
    rclc_support_init(&support, 0, NULL, &allocator);
    rclc_node_init_default(&node, "p4_controller", "", &support);

    rclc_publisher_init_default(&cmd_vel_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel");
    rclc_publisher_init_default(&follow_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool), "leader_follow");

    rclc_subscription_init_default(&odom_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom");
    rclc_subscription_init_default(&imu_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu");
    rclc_subscription_init_default(&scan_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, LaserScan), "scan");

    rclc_executor_init(&executor, &support.context, 3, &allocator);
    rclc_executor_add_subscription(&executor, &odom_sub, &odom_msg, odom_callback, ON_NEW_DATA);
    rclc_executor_add_subscription(&executor, &imu_sub, &imu_msg, imu_callback, ON_NEW_DATA);
    rclc_executor_add_subscription(&executor, &scan_sub, &scan_msg, scan_callback, ON_NEW_DATA);

    // Fill initial state dummy data
    g_state.battery_voltage = 12.6f;
    g_state.wifi_status = 0;
    snprintf(g_state.wifi_ip, sizeof(g_state.wifi_ip), "%s", AGENT_IP);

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
    if (g_mutex) {
        xSemaphoreTake(g_mutex, portMAX_DELAY);
        memcpy(out, &g_state, sizeof(fishbot_state_t));
        xSemaphoreGive(g_mutex);
    }
}
