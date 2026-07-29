// ESP-IDF 日志工具，供 ESP_LOGI 等日志宏使用。
#include "esp_log.h"

// FreeRTOS 类型与延时函数，主固件循环会用到。
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// BLE HID 键盘传输模块。
#include "ble_keyboard.h"

// 物理键盘矩阵扫描与 HID 报告生成模块。
#include "keyboard_matrix.h"

// I2S 麦克风采集与 PCM 缓冲模块。
#include "mic_i2s.h"

// RGB 状态灯模块，用于按键、麦克风和告警反馈。
#include "rgb_status.h"

// USB HID 键盘和 USB 音频麦克风传输模块。
#include "usb_keyboard.h"

// 当前主应用文件使用的日志标签。
static const char *TAG = "vibekeyboard";

// 将应用扫描循环保持在约 100Hz，同时避免某些 FreeRTOS tick 配置下出现 0 tick 延时。
static TickType_t app_loop_delay_ticks(void)
{
    // 把目标 10ms 循环周期转换成调度器 tick 数。
    const TickType_t ticks = pdMS_TO_TICKS(10);

    // 这里不能延时 0 tick，所以至少返回 1 tick。
    return (ticks > 0) ? ticks : 1;
}

// ESP-IDF 在系统和调度器就绪后调用 app_main() 一次。
void app_main(void)
{
    // 启动后的第一条日志，用于确认当前固件已经运行。
    ESP_LOGI(TAG, "Starting VibeCoding keyboard");

    // 初始化输入、状态反馈、音频采集，以及面向主机的 USB/BLE 传输。
    // ESP_ERROR_CHECK 会在任一关键子系统初始化失败时提前停止启动流程。

    // 配置键盘矩阵行列和旋钮编码器输入。
    ESP_ERROR_CHECK(keyboard_matrix_init());

    // 配置 RGB LED 输出通道，并清空灯光状态。
    ESP_ERROR_CHECK(rgb_status_init());

    // 配置 I2S 麦克风采集；默认静音，直到麦克风键被按住。
    ESP_ERROR_CHECK(mic_i2s_init());

    // 安装 USB 复合设备：HID 键盘 + USB 音频麦克风。
    ESP_ERROR_CHECK(vibekeyboard_usb_init());

    // 启动 BLE HID 广播，并准备无线键盘报告。
    ESP_ERROR_CHECK(ble_keyboard_init());

    // 复用已计算好的循环延时，避免每轮循环重复转换毫秒。
    const TickType_t loop_delay = app_loop_delay_ticks();

    // 当前键盘 HID 报告，USB 和 BLE 两种传输都会使用。
    keyboard_hid_report_t report = {0};

    // 上一轮的麦克风键状态，用于只在新按下时触发告警闪灯。
    bool last_mic_key_pressed = false;

    // 上一轮的 BLE 激活状态，用于在传输切换时发送按键释放报告。
    bool last_ble_keyboard_active = false;

    // 主固件循环：扫描输入、更新输出，并处理 USB/BLE 传输。
    while (true) {
        // 每轮都根据物理键盘状态生成一份 HID 报告。
        const bool report_changed = keyboard_matrix_scan(&report);

        // 读取专用麦克风键当前是否被按住。
        const bool mic_key_pressed = keyboard_matrix_is_mic_key_pressed();

        // USB 已挂载表示有线主机已经枚举了这个复合设备。
        const bool wired_active = vibekeyboard_usb_is_mounted();

        // BLE 已连接表示无线主机已经配对并连接。
        const bool ble_connected = ble_keyboard_is_connected();

        // USB 在线时优先走 USB；只有 BLE 已连接且没有 USB 主机挂载时，才通过 BLE 发送键盘报告。
        const bool ble_keyboard_active = ble_connected && !wired_active;

        // 麦克风流只通过 USB 暴露，并且只有物理麦克风键被按住时才启用。
        const bool mic_enabled = mic_key_pressed && wired_active;

        // 麦克风只支持 USB 音频；如果当前键盘走 BLE 且用户按下麦克风键，就红灯闪烁提示不可用。
        if (ble_keyboard_active && mic_key_pressed && (!last_mic_key_pressed || !last_ble_keyboard_active)) {
            rgb_status_flash_red(3);
        }

        // 保存本轮麦克风键状态，供下一轮判断边沿变化。
        last_mic_key_pressed = mic_key_pressed;

        // 根据当前传输和按键状态，同步控制麦克风采集。
        mic_i2s_set_enabled(mic_enabled);

        // 更新 RGB：按键灯显示按下状态，麦克风活动时显示语音状态。
        rgb_status_update(keyboard_matrix_get_rgb_led_mask(), mic_i2s_is_voice_active());

        // USB HID 在主机挂载并准备好时接收键盘报告；USB 音频任务初始化后独立运行。
        vibekeyboard_usb_task(&report, report_changed);

        // BLE 键盘是 USB 未挂载时的备用传输。
        if (ble_keyboard_active) {
            // BLE 刚变为激活时强制发送一次报告，让无线主机立刻获得当前按键状态。
            ble_keyboard_task(&report, report_changed || !last_ble_keyboard_active);
        } else if (last_ble_keyboard_active) {
            // 离开 BLE 激活状态前发送空报告，释放无线主机上可能仍被认为按住的按键。
            const keyboard_hid_report_t empty_report = {0};
            ble_keyboard_task(&empty_report, true);
        }

        // 保存本轮 BLE 激活状态，供下一轮处理传输切换。
        last_ble_keyboard_active = ble_keyboard_active;

        // 让出 CPU 给 FreeRTOS，在设定周期后再次执行主循环。
        vTaskDelay(loop_delay);
    }
}
