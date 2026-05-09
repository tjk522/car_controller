/**
 * @file fishbot_state.h
 * @brief 跨模块共享数据结构
 */

#ifndef FISHBOT_STATE_H
#define FISHBOT_STATE_H

#include <stdint.h>
#include <stdbool.h>

#define SCAN_POINTS 180  // 2° 分辨率

typedef struct {
    // 里程计
    float odom_x, odom_y, odom_yaw;
    float linear_x, linear_y, angular;

    // IMU
    float imu_roll, imu_pitch, imu_yaw;

    // 系统状态
    float battery_voltage;
    int   wifi_status;
    char  wifi_ip[16];

    // 雷达扫描帧
    float scan_ranges[SCAN_POINTS];
    bool  scan_ready;
} fishbot_state_t;

#endif
