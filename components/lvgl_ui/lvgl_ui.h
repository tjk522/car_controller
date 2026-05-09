/**
 * @file lvgl_ui.h
 * @brief LVGL 用户界面 — 4 页切换
 *
 * 页面:
 *   Page 0: 仪表盘 — 速度表、电量、WiFi 状态、里程计
 *   Page 1: 雷达视图 — 激光点云俯视图 + 机器人位置
 *   Page 2: 虚拟摇杆 — 触摸拖动遥控小车
 *   Page 3: 设置页 — 跟随模式开关、Agent IP、WiFi 凭据
 *
 * 页面切换: 底部 Tab 栏（触摸点击切换）
 */

#ifndef LVGL_UI_H
#define LVGL_UI_H

#include "fishbot_state.h"
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 初始化 LVGL UI（创建所有页面和 Tab 栏）
 */
void lvgl_ui_init(void);

/**
 * @brief 更新所有页面的数据（每帧调用）
 */
void lvgl_ui_update(const fishbot_state_t *state);

/**
 * @brief 获取当前控制指令（由摇杆/按钮页面填充）
 */
void lvgl_ui_get_control_cmd(float *vx, float *vy, float *w, bool *active);

/**
 * @brief 获取跟随模式开关状态
 */
bool lvgl_ui_get_follow_mode(void);

#ifdef __cplusplus
}
#endif

#endif
