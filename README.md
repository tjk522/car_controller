# ESP32-P4 FishBot Controller

基于 ESP32-P4-Function-EV-Board 的 FishBot 遥控器 + 可视化终端。

## 硬件
- **ESP32-P4-Function-EV-Board** (主控，双核 360MHz RISC-V)
- **ESP32-C6-MINI** (WiFi 模组，通过 UART AT 命令连接)
- **7" MIPI DSI 电容触摸屏** (1024×600)

## 架构

```
ESP32-P4 Controller
├─ Core 0: LVGL 触摸屏 UI (60fps)
│  ├─ 仪表盘页 — 速度表、里程计、电量
│  ├─ 雷达页   — 180点激光点云可视化
│  ├─ 摇杆页   — 虚拟摇杆遥控
│  └─ 设置页   — 跟随模式、WiFi 配置
│
└─ Core 1: micro-ROS 通信
   ├─ 订阅 /odom → 位置/速度
   ├─ 订阅 /imu  → 姿态
   ├─ 订阅 /scan → 雷达点云
   ├─ 发布 /cmd_vel → 遥控速度
   └─ 发布 /leader_follow → 跟随开关
```

## 数据流

```
FishBot ESP32-S3 ──/scan──→┐
                            ├── micro-ROS Agent(PC) ──→ ESP32-P4 屏显
                            │
ESP32-P4 触摸摇杆 ──/cmd_vel──→ micro-ROS Agent ──→ FishBot 执行
```

## 编译 & 烧录

### 前置条件
1. ESP32-C6-MINI 已烧录 ESP-AT 固件
2. micro-ROS Agent 在 PC 上运行

### 编译

```bash
cd esp32p4_controller
pio run
```

### 烧录 & 监视

```bash
pio run -t upload
pio device monitor
```

## 注意事项

1. **显示驱动芯片** — 代码默认使用 EK79007 面板驱动，如果实际屏幕是 ILI9881C 或 ST7701，需修改 `display_driver.c` 中的 `esp_lcd_new_panel_*()` 调用。

2. **触摸驱动** — 默认 GT911，如果是 FT5x06 需替换 `esp_lcd_touch_new_i2c_gt911` 为 `esp_lcd_touch_new_i2c_ft5x06`。

3. **C6 通信** — 代码使用 AT 命令方案。如果希望更高性能，可以用 `esp_wifi_remote` (SDIO) 替代，此时 C6 表现为标准 WiFi 网卡，micro-ROS 可直接使用标准 WiFi UDP 传输。

4. **引脚配置** — 根据实际原理图检查 `display_driver.c` 和 `microros_node.c` 中的引脚定义。


lib_deps 中的库安装在 .pio/libdeps/ 中，但 ESP-IDF 的 CMake 不知道这个路径。最简单的修复方式是在 CMakeLists.txt 中把 libdeps 路径加入 EXTRA_COMPONENT_DIRS


编译成功。

总结一下改了哪些东西：

问题	修改
platform_packages 指定 git URL 导致下载损坏	删除 platform_packages，用平台自带的 ESP-IDF 5.5.4
lvgl/wifi-remote 作为 lib_deps 找不到 Kconfig	移到 components/ 下作为 ESP-IDF 组件
CMake 找不到 libdeps 里的组件	CMakeLists.txt 添加 managed_components/ 到 EXTRA_COMPONENT_DIRS
fishbot_state_t 重复定义	删除 main.c 里的重复 typedef
LVGL miss millis()	build_flags 加 -DLV_TICK_CUSTOM=0
esp-wifi-remote 缺少 Kconfig	移入 components/ 后自动解析
display_driver API 过期 (DSI/GT911/LVGL flush)	更新到 ESP-IDF 5.5.4 API
lvgl_ui 缺少 stdio.h/math.h/字体	添加头文件和字体 sdkconfig
micro-ROS 头文件路径找不到	CMakeLists.txt 添加 libmicroros/include
micro-ROS API 过期 (transport/subscription)	更新回调签名和 subscription API


Platform	   pioarduino/platform-espressif32
Board	      esp32-p4
LVGL	      lvgl/lvgl == 8.3.11 (锁定 v8)
BSP	      espressif/esp32_p4_function_ev_board
Flash	      board_upload.flash_size = 16MB
显示	       bsp_display_start()


闪屏是 LVGL 缓冲区刷新冲突。BSP 默认单缓冲 + 没开防撕裂