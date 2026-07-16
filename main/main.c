#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "ble_keyboard.h"
#include "keyboard_matrix.h"
#include "mic_i2s.h"
#include "rgb_status.h"
#include "usb_keyboard.h"

static const char *TAG = "vibekeyboard";

static TickType_t app_loop_delay_ticks(void)
{
    const TickType_t ticks = pdMS_TO_TICKS(10);
    return (ticks > 0) ? ticks : 1;
}

void app_main(void)
{
    ESP_LOGI(TAG, "Starting VibeCoding keyboard");

    ESP_ERROR_CHECK(keyboard_matrix_init());
    ESP_ERROR_CHECK(rgb_status_init());
    ESP_ERROR_CHECK(mic_i2s_init());
    ESP_ERROR_CHECK(vibekeyboard_usb_init());
    ESP_ERROR_CHECK(ble_keyboard_init());

    const TickType_t loop_delay = app_loop_delay_ticks();
    keyboard_hid_report_t report = {0};
    bool last_mic_key_pressed = false;
    bool last_ble_keyboard_active = false;
    while (true) {
        const bool report_changed = keyboard_matrix_scan(&report);
        const bool mic_key_pressed = keyboard_matrix_is_mic_key_pressed();
        const bool wired_active = vibekeyboard_usb_is_mounted();
        const bool ble_connected = ble_keyboard_is_connected();
        const bool ble_keyboard_active = ble_connected && !wired_active;
        const bool mic_enabled = mic_key_pressed && wired_active;

        if (ble_keyboard_active && mic_key_pressed && (!last_mic_key_pressed || !last_ble_keyboard_active)) {
            rgb_status_flash_red(3);
        }
        last_mic_key_pressed = mic_key_pressed;

        mic_i2s_set_enabled(mic_enabled);
        rgb_status_update(keyboard_matrix_get_rgb_led_mask(), mic_i2s_is_voice_active());
        vibekeyboard_usb_task(&report, report_changed);
        if (ble_keyboard_active) {
            ble_keyboard_task(&report, report_changed || !last_ble_keyboard_active);
        } else if (last_ble_keyboard_active) {
            const keyboard_hid_report_t empty_report = {0};
            ble_keyboard_task(&empty_report, true);
        }
        last_ble_keyboard_active = ble_keyboard_active;
        vTaskDelay(loop_delay);
    }
}
