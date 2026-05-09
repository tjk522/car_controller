#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "bsp/esp-bsp.h"
#include "lvgl_ui.h"
#include "microros_node.h"

static const char *TAG = "main";

// ================ shared state ================

static fishbot_state_t g_fb_state = {0};
static SemaphoreHandle_t g_state_mutex = NULL;

typedef struct {
    float vx, vy, w;
    bool  active;
    bool  follow_mode;
} control_cmd_t;

static control_cmd_t g_control_cmd = {0};
static SemaphoreHandle_t g_cmd_mutex = NULL;

void get_fishbot_state(fishbot_state_t *out) {
    if (g_state_mutex) {
        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        memcpy(out, &g_fb_state, sizeof(fishbot_state_t));
        xSemaphoreGive(g_state_mutex);
    }
}

void set_fishbot_state(const fishbot_state_t *in) {
    if (g_state_mutex) {
        xSemaphoreTake(g_state_mutex, portMAX_DELAY);
        memcpy(&g_fb_state, in, sizeof(fishbot_state_t));
        xSemaphoreGive(g_state_mutex);
    }
}

void get_control_cmd(control_cmd_t *out) {
    if (g_cmd_mutex) {
        xSemaphoreTake(g_cmd_mutex, portMAX_DELAY);
        memcpy(out, &g_control_cmd, sizeof(control_cmd_t));
        xSemaphoreGive(g_cmd_mutex);
    }
}

void set_control_cmd(const control_cmd_t *in) {
    if (g_cmd_mutex) {
        xSemaphoreTake(g_cmd_mutex, portMAX_DELAY);
        memcpy(&g_control_cmd, in, sizeof(control_cmd_t));
        xSemaphoreGive(g_cmd_mutex);
    }
}

// ================ LVGL UI task (Core 0) ================

static void task_lvgl_update(void *arg) {
    bsp_display_lock(0);
    lvgl_ui_init();
    bsp_display_unlock();

    const TickType_t period = pdMS_TO_TICKS(50);
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        fishbot_state_t state;
        get_fishbot_state(&state);

        if (bsp_display_lock(0)) {
            lvgl_ui_update(&state);

            // 读取摇杆控制指令，更新共享状态
            control_cmd_t cmd;
            lvgl_ui_get_control_cmd(&cmd.vx, &cmd.vy, &cmd.w, &cmd.active);
            cmd.follow_mode = lvgl_ui_get_follow_mode();
            set_control_cmd(&cmd);

            bsp_display_unlock();
        }

        vTaskDelayUntil(&last_wake, period);
    }
}

// ================ micro-ROS task (Core 1) ================

static void task_microros(void *arg) {
    microros_node_init();

    const TickType_t period = pdMS_TO_TICKS(10);
    TickType_t last_wake = xTaskGetTickCount();
    int tick = 0;

    while (1) {
        microros_node_spin();

        control_cmd_t cmd;
        get_control_cmd(&cmd);
        if (cmd.active) {
            microros_node_publish_cmd_vel(cmd.vx, cmd.vy, cmd.w);
            if (++tick % 100 == 0) {  // log every ~1s
                ESP_LOGI(TAG, "PUB cmd_vel: vx=%.2f w=%.2f", cmd.vx, cmd.w);
            }
        }
        if (cmd.follow_mode) {
            microros_node_publish_follow(true);
        }

        fishbot_state_t state;
        microros_node_get_state(&state);
        set_fishbot_state(&state);

        vTaskDelayUntil(&last_wake, period);
    }
}

// ================ main ================

void app_main(void) {
    ESP_LOGI(TAG, "=== FishBot P4 Controller Starting ===");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    bsp_display_start();
    bsp_display_backlight_on();
    ESP_LOGI(TAG, "Display ready");

    g_state_mutex = xSemaphoreCreateMutex();
    g_cmd_mutex   = xSemaphoreCreateMutex();

    xTaskCreatePinnedToCore(task_lvgl_update, "lvgl_ui", 32768, NULL, 5, NULL, 0);
    xTaskCreatePinnedToCore(task_microros, "microros", 32768, NULL, 4, NULL, 1);

    ESP_LOGI(TAG, "System ready.");
}
