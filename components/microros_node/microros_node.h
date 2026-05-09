/**
 * @file microros_node.h
 * @brief micro-ROS 通信节点 — WiFi 连接 + 话题订阅/发布
 *
 * 通信链路:
 *   ESP32-P4 ←(UART)→ ESP32-C6-MINI ←(WiFi)→ micro-ROS Agent(PC) ←→ FishBot
 *
 * C6 运行 ESP-AT 固件，P4 通过 AT 命令控制 WiFi:
 *   1. AT+CWMODE=1          — Station 模式
 *   2. AT+CWJAP="SSID","PWD" — 连接 WiFi
 *   3. AT+CIPSTART="UDP",... — 打开 UDP socket 到 Agent
 *
 * 话题:
 *   订阅: /odom (nav_msgs/Odometry)   → 位置/速度
 *         /imu  (sensor_msgs/Imu)      → 姿态
 *         /scan (sensor_msgs/LaserScan) → 雷达点云
 *   发布: /cmd_vel (geometry_msgs/Twist) → 速度控制
 *         /leader_follow (std_msgs/Bool)→ 跟随开关
 */

#ifndef MICROROS_NODE_H
#define MICROROS_NODE_H

#include <stdint.h>
#include <stdbool.h>

// 和 main.c 共享的状态结构
#include "fishbot_state.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 micro-ROS 节点
 *
 * 1. 通过 AT 命令连接 WiFi (经 C6 UART)
 * 2. 打开 UDP socket 到 Agent
 * 3. 初始化 micro-ROS: rclc_support + node + executor
 * 4. 创建发布者和订阅者
 */
void microros_node_init(void);

/**
 * @brief 处理挂起的 micro-ROS 消息（一次 spin）
 *
 * 必须在高频率循环中调用（建议 ≥ 50Hz）
 */
void microros_node_spin(void);

/**
 * @brief 发布 /cmd_vel
 */
void microros_node_publish_cmd_vel(float vx, float vy, float w);

/**
 * @brief 发布 /leader_follow 开关
 */
void microros_node_publish_follow(bool enable);

/**
 * @brief 获取最新的 FishBot 状态（从订阅回调中填充）
 */
void microros_node_get_state(fishbot_state_t *out);

#ifdef __cplusplus
}
#endif

#endif
