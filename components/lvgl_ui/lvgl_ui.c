/**
 * @file lvgl_ui.c
 * @brief LVGL UI 主框架 — Tab 栏 + 4 页面
 *
 * LVGL 设计要点:
 *   - 所有 UI 对象 (lv_obj_t) 必须在 LVGL 任务中操作（非线程安全）
 *   - 使用 lv_tabview 实现页面切换
 *   - 仪表盘用 lv_arc 画速度弧、lv_bar 画电量
 *   - 雷达页用 lv_canvas 绘制点云（高效像素操作）
 *   - 摇杆页用 lv_obj 拖拽事件计算方向/幅度
 */

#include "lvgl_ui.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
#include "esp_log.h"
#include "esp_heap_caps.h"

static const char *TAG = "lvgl_ui";

// ================ 全局 UI 对象 ================
static lv_obj_t *g_tabview = NULL;

// ---- 仪表盘页控件 ----
static lv_obj_t *g_label_speed;      // 速度数值
static lv_obj_t *g_label_odom;       // 里程计坐标
static lv_obj_t *g_label_wifi;       // WiFi 状态
static lv_obj_t *g_bar_battery;      // 电量条
static lv_obj_t *g_label_battery;    // 电量数值
static lv_obj_t *g_arc_angular;      // 角速度弧

// ---- 雷达页控件 ----
static lv_obj_t *g_canvas_radar;     // 雷达画布
static lv_color_t *g_radar_buf;      // 画布像素缓冲

// ---- 摇杆页控件 ----
static lv_obj_t *g_joystick_base;    // 摇杆底盘
static lv_obj_t *g_joystick_knob;    // 摇杆旋钮
static lv_coord_t g_joystick_x, g_joystick_y;  // 当前摇杆位置 (-100 ~ 100)
static bool       g_joystick_active = false;    // 摇杆是否在操控

// ---- 设置页控件 ----
static lv_obj_t *g_btn_follow;       // 跟随开关按钮
static bool      g_follow_enabled = false;

// ---- 控制状态 ----
static float g_cmd_vx = 0, g_cmd_vy = 0, g_cmd_w = 0;
static bool  g_cmd_active = false;

// ================ 仪表盘页 ================

static void create_page_dashboard(lv_obj_t *parent) {
    // 标题
    lv_obj_t *title = lv_label_create(parent);
    lv_label_set_text(title, "FishBot Dashboard");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 10);

    // 速度显示（大字号）
    g_label_speed = lv_label_create(parent);
    lv_label_set_text(g_label_speed, "0.00 m/s");
    lv_obj_set_style_text_font(g_label_speed, &lv_font_montserrat_48, 0);
    lv_obj_align(g_label_speed, LV_ALIGN_CENTER, 0, -40);

    // 角速度弧
    g_arc_angular = lv_arc_create(parent);
    lv_obj_set_size(g_arc_angular, 150, 150);
    lv_arc_set_range(g_arc_angular, -100, 100);
    lv_arc_set_value(g_arc_angular, 0);
    lv_obj_align(g_arc_angular, LV_ALIGN_CENTER, 0, 40);

    // 里程计坐标
    g_label_odom = lv_label_create(parent);
    lv_label_set_text(g_label_odom, "X:0.00 Y:0.00 Yaw:0°");
    lv_obj_align(g_label_odom, LV_ALIGN_BOTTOM_LEFT, 10, -60);

    // 电量条
    g_bar_battery = lv_bar_create(parent);
    lv_obj_set_size(g_bar_battery, 200, 20);
    lv_bar_set_range(g_bar_battery, 0, 100);
    lv_obj_align(g_bar_battery, LV_ALIGN_BOTTOM_LEFT, 10, -35);

    g_label_battery = lv_label_create(parent);
    lv_label_set_text(g_label_battery, "12.6V");
    lv_obj_align_to(g_label_battery, g_bar_battery, LV_ALIGN_OUT_RIGHT_MID, 10, 0);

    // WiFi 状态
    g_label_wifi = lv_label_create(parent);
    lv_label_set_text(g_label_wifi, "WiFi: --");
    lv_obj_align(g_label_wifi, LV_ALIGN_BOTTOM_RIGHT, -10, -10);
}

// ================ 雷达页 ================

#define RADAR_SIZE 300  // 雷达画布大小 (像素), 300x300x2=180KB
#define RADAR_SCALE 50  // 每米像素数 (300px / 6m = 50)

static void create_page_radar(lv_obj_t *parent) {
    // 标题
    lv_obj_t *title = lv_label_create(parent);
    lv_label_set_text(title, "LiDAR Radar View");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 5);

    // 画布（用于绘制雷达点云）
    g_canvas_radar = lv_canvas_create(parent);
    lv_obj_set_size(g_canvas_radar, RADAR_SIZE, RADAR_SIZE);
    lv_obj_align(g_canvas_radar, LV_ALIGN_CENTER, 0, 10);

    // 分配画布缓冲（DMA 对齐，避免渲染撕裂）
    size_t buf_size = LV_CANVAS_BUF_SIZE_TRUE_COLOR(RADAR_SIZE, RADAR_SIZE);
    g_radar_buf = heap_caps_malloc(buf_size, MALLOC_CAP_DMA);
    if (!g_radar_buf) {
        ESP_LOGE(TAG, "Canvas buf alloc failed (%d bytes)", buf_size);
        return;
    }
    memset(g_radar_buf, 0, buf_size);
    lv_canvas_set_buffer(g_canvas_radar, g_radar_buf, RADAR_SIZE, RADAR_SIZE, LV_IMG_CF_TRUE_COLOR);
}

// 绘制雷达点云
static void update_radar_page(const fishbot_state_t *state) {
    if (!g_radar_buf || !state->scan_ready) return;

    // 清空画布（黑色背景）
    lv_canvas_fill_bg(g_canvas_radar, lv_color_black(), LV_OPA_COVER);

    // 绘制中心点（机器人位置）
    int cx = RADAR_SIZE / 2;
    int cy = RADAR_SIZE - 50;  // 偏下，前方在上面
    lv_canvas_set_px_color(g_canvas_radar, cx, cy, lv_color_make(0, 255, 0));

    // 绘制扫描点
    for (int i = 0; i < SCAN_POINTS; i++) {
        float range = state->scan_ranges[i];
        if (range <= 0.01f || range > 10.0f) continue;

        // 角度 (2° 分辨率)
        float angle_rad = i * (2.0f * 3.14159f / SCAN_POINTS);
        // 笛卡尔转换（机器人坐标系: x=前, y=左）
        float px =  range * cosf(angle_rad);
        float py = -range * sinf(angle_rad);

        int sx = cx - (int)(py * RADAR_SCALE);  // y → 屏幕 x (左负右正)
        int sy = cy - (int)(px * RADAR_SCALE);  // x → 屏幕 y (前上后下)

        if (sx >= 0 && sx < RADAR_SIZE && sy >= 0 && sy < RADAR_SIZE) {
            lv_color_t color = (range < 0.5f) ? lv_color_make(255, 0, 0) :
                               (range < 1.0f) ? lv_color_make(255, 255, 0) :
                               lv_color_make(0, 255, 0);
            lv_canvas_set_px_color(g_canvas_radar, sx, sy, color);
        }
    }
}

// ================ 摇杆页 ================

static void joystick_event_cb(lv_event_t *e) {
    lv_obj_t *obj = lv_event_get_target(e);
    lv_indev_t *indev = lv_indev_get_act();
    lv_event_code_t code = lv_event_get_code(e);

    if (code == LV_EVENT_RELEASED) {
        lv_obj_set_pos(g_joystick_knob, 0, 0);
        g_joystick_x = 0; g_joystick_y = 0;
        g_joystick_active = false;
        return;
    }

    lv_point_t point;
    lv_indev_get_vect(indev, &point);
    int dx = point.x, dy = point.y;

    // 死区: 位移小于 5px 忽略，避免触摸抖动
    if (abs(dx) < 5 && abs(dy) < 5) return;

    // 限制摇杆范围 (max 80px)
    int max_r = 80;
    if (dx * dx + dy * dy > max_r * max_r) {
        float scale = max_r / sqrtf(dx * dx + dy * dy);
        dx *= scale; dy *= scale;
    }

    lv_obj_set_pos(g_joystick_knob, dx, dy);
    g_joystick_x = (dx * 100) / max_r;
    g_joystick_y = (dy * 100) / max_r;
    g_joystick_active = true;
}

static void create_page_joystick(lv_obj_t *parent) {
    lv_obj_t *title = lv_label_create(parent);
    lv_label_set_text(title, "Virtual Joystick");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 10);

    // 摇杆底座（大圆）
    g_joystick_base = lv_obj_create(parent);
    lv_obj_set_size(g_joystick_base, 200, 200);
    lv_obj_set_style_radius(g_joystick_base, 100, 0);
    lv_obj_set_style_bg_color(g_joystick_base, lv_color_make(50, 50, 50), 0);
    lv_obj_align(g_joystick_base, LV_ALIGN_CENTER, 0, 30);

    // 摇杆旋钮（小圆，可拖动）
    g_joystick_knob = lv_obj_create(g_joystick_base);
    lv_obj_set_size(g_joystick_knob, 60, 60);
    lv_obj_set_style_radius(g_joystick_knob, 30, 0);
    lv_obj_set_style_bg_color(g_joystick_knob, lv_color_make(233, 69, 96), 0);
    lv_obj_center(g_joystick_knob);
    lv_obj_add_flag(g_joystick_knob, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_add_event_cb(g_joystick_knob, joystick_event_cb, LV_EVENT_PRESSING, NULL);
    lv_obj_add_event_cb(g_joystick_knob, joystick_event_cb, LV_EVENT_RELEASED, NULL);

    // 说明文字
    lv_obj_t *hint = lv_label_create(parent);
    lv_label_set_text(hint, "拖动红色按钮遥控小车");
    lv_obj_align(hint, LV_ALIGN_BOTTOM_MID, 0, -50);

    // 速度显示
    // 横移（vy）独立控制可以用左右划动，这里简化：上下=前进/后退，左右=旋转
    lv_obj_t *info = lv_label_create(parent);
    lv_label_set_text(info, "^v: 前进/后退   <->: 旋转");
    lv_obj_align(info, LV_ALIGN_BOTTOM_MID, 0, -30);
}

// ================ 设置页 ================

static void btn_follow_event_cb(lv_event_t *e) {
    g_follow_enabled = !g_follow_enabled;
    if (g_follow_enabled) {
        lv_obj_set_style_bg_color(g_btn_follow, lv_color_make(78, 204, 163), 0);
        lv_label_set_text(lv_obj_get_child(g_btn_follow, 0), "跟随: ON");
    } else {
        lv_obj_set_style_bg_color(g_btn_follow, lv_color_make(239, 68, 68), 0);
        lv_label_set_text(lv_obj_get_child(g_btn_follow, 0), "跟随: OFF");
    }
}

static void create_page_settings(lv_obj_t *parent) {
    lv_obj_t *title = lv_label_create(parent);
    lv_label_set_text(title, "Settings");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 10);

    // 跟随模式开关
    g_btn_follow = lv_btn_create(parent);
    lv_obj_set_size(g_btn_follow, 200, 60);
    lv_obj_align(g_btn_follow, LV_ALIGN_CENTER, 0, -40);
    lv_obj_set_style_bg_color(g_btn_follow, lv_color_make(239, 68, 68), 0);
    lv_obj_add_event_cb(g_btn_follow, btn_follow_event_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *btn_label = lv_label_create(g_btn_follow);
    lv_label_set_text(btn_label, "跟随: OFF");
    lv_obj_center(btn_label);

    // 紧急停止按钮
    lv_obj_t *btn_stop = lv_btn_create(parent);
    lv_obj_set_size(btn_stop, 200, 80);
    lv_obj_align(btn_stop, LV_ALIGN_CENTER, 0, 60);
    lv_obj_set_style_bg_color(btn_stop, lv_color_make(200, 0, 0), 0);

    lv_obj_t *stop_label = lv_label_create(btn_stop);
    lv_label_set_text(stop_label, "EMERGENCY STOP");
    lv_obj_center(stop_label);

    lv_obj_add_event_cb(btn_stop, NULL, LV_EVENT_CLICKED, NULL);

    // WiFi 信息
    lv_obj_t *info = lv_label_create(parent);
    lv_label_set_text(info,
        "WiFi: iPhone\n"
        "Agent: 172.20.10.3:8888\n"
        "FishBot: yuyu_robot_base");
    lv_obj_align(info, LV_ALIGN_BOTTOM_LEFT, 10, -10);
}

// ================ 公共接口 ================

void lvgl_ui_init(void) {
    ESP_LOGI(TAG, "Creating LVGL UI...");

    // 创建 TabView（底部 Tab 栏切换页面）
    g_tabview = lv_tabview_create(lv_scr_act(), LV_DIR_BOTTOM, 50);

    // 添加 4 个页面
    lv_obj_t *tab_dash  = lv_tabview_add_tab(g_tabview, "仪表盘");
    lv_obj_t *tab_radar = lv_tabview_add_tab(g_tabview, "雷达");
    lv_obj_t *tab_joy   = lv_tabview_add_tab(g_tabview, "摇杆");
    lv_obj_t *tab_set   = lv_tabview_add_tab(g_tabview, "设置");

    // 构建各页面
    create_page_dashboard(tab_dash);
    create_page_radar(tab_radar);
    create_page_joystick(tab_joy);
    create_page_settings(tab_set);

    ESP_LOGI(TAG, "LVGL UI ready.");
}

void lvgl_ui_update(const fishbot_state_t *state) {
    if (!state) return;

    // ---- 仪表盘页 ----
    char buf[64];
    snprintf(buf, sizeof(buf), "%.2f m/s", state->linear_x);
    lv_label_set_text(g_label_speed, buf);

    snprintf(buf, sizeof(buf), "X:%.2f Y:%.2f Yaw:%.0f°",
             state->odom_x, state->odom_y, state->odom_yaw * 57.3f);
    lv_label_set_text(g_label_odom, buf);

    // WiFi 状态
    const char *wifi_text = (state->wifi_status == 0) ? "WiFi: OK" :
                            (state->wifi_status == 1) ? "WiFi: No Signal" :
                            "WiFi: Connecting";
    snprintf(buf, sizeof(buf), "%s\n%s", wifi_text, state->wifi_ip);
    lv_label_set_text(g_label_wifi, buf);

    // 电量（模拟 12.6V 满电 → 10% = 10.8V）
    int battery_pct = (int)((state->battery_voltage > 10.8f) ?
                            ((state->battery_voltage - 10.8f) / 1.8f * 100.0f) : 0);
    if (battery_pct > 100) battery_pct = 100;
    if (battery_pct < 0)  battery_pct = 0;
    lv_bar_set_value(g_bar_battery, battery_pct, LV_ANIM_OFF);
    snprintf(buf, sizeof(buf), "%.1fV", state->battery_voltage);
    lv_label_set_text(g_label_battery, buf);

    // 角速度弧
    int ang_pct = (int)(state->angular * 57.3f);  // rad/s → °/s
    if (ang_pct > 100) ang_pct = 100;
    if (ang_pct < -100) ang_pct = -100;
    lv_arc_set_value(g_arc_angular, ang_pct);

    // ---- 雷达页 ----
    update_radar_page(state);

    // ---- 摇杆页 → 控制指令 ----
    if (g_joystick_active) {
        // 上下 = 前进/后退，左右 = 旋转
        float vx = g_joystick_y * -0.003f;   // -100→100 映射到 -0.3→0.3 m/s
        float w  = g_joystick_x *  0.01f;    // -100→100 映射到 -1.0→1.0 rad/s

        g_cmd_vx = vx; g_cmd_vy = 0; g_cmd_w = w;
        g_cmd_active = true;
    } else {
        g_cmd_active = false;
    }
}

void lvgl_ui_get_control_cmd(float *vx, float *vy, float *w, bool *active) {
    *vx = g_cmd_vx; *vy = g_cmd_vy; *w = g_cmd_w;
    *active = g_cmd_active && !g_follow_enabled;  // 跟随模式下摇杆不生效
}

bool lvgl_ui_get_follow_mode(void) {
    return g_follow_enabled;
}
