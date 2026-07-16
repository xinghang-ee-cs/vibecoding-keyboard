#include "rgb_status.h"

#include <stdbool.h>
#include <string.h>
#include "board_pins.h"
#include "driver/rmt_common.h"
#include "driver/rmt_encoder.h"
#include "driver/rmt_tx.h"
#include "esp_timer.h"
#include "esp_log.h"

static const char *TAG = "rgb_status";

#define RGB_RMT_RESOLUTION_HZ 10000000
#define RGB_KEY_GREEN 10
#define RGB_KEY_BLUE 41
#define RGB_MIC_BLUE 41
#define RGB_ALERT_RED 41
#define RGB_OUTPUT_MAX 41
#define RGB_FADE_IN_US 35000
#define RGB_FADE_OUT_US 180000
#define RGB_ALERT_PHASE_US 110000
#define RGB_LED_MASK_ALL ((uint8_t)((1U << KEYBOARD_RGB_LED_COUNT) - 1U))

typedef struct {
    uint8_t green;
    uint8_t red;
    uint8_t blue;
} rgb_color_t;

static rmt_channel_handle_t tx_channel;
static rmt_encoder_handle_t bytes_encoder;
static bool initialized;
static rgb_color_t led_color[KEYBOARD_RGB_LED_COUNT];
static uint8_t led_payload[KEYBOARD_RGB_LED_COUNT * 3];
static int64_t last_update_us;
static int64_t alert_started_us;
static uint8_t alert_phase_count;

static uint8_t fade_channel(uint8_t current, uint8_t target, uint32_t elapsed_us)
{
    if (current == target) {
        return current;
    }

    const uint32_t fade_us = (target > current) ? RGB_FADE_IN_US : RGB_FADE_OUT_US;
    uint32_t step = (uint32_t)(((uint64_t)RGB_OUTPUT_MAX * elapsed_us + fade_us - 1U) / fade_us);
    if (step == 0) {
        step = 1;
    }

    if (target > current) {
        const uint32_t next = (uint32_t)current + step;
        return (next > target) ? target : (uint8_t)next;
    }

    return (step > current) ? target : (uint8_t)(current - step);
}

static esp_err_t rgb_status_write(void)
{
    if (!initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    for (int i = 0; i < KEYBOARD_RGB_LED_COUNT; i++) {
        led_payload[i * 3 + 0] = led_color[i].green;
        led_payload[i * 3 + 1] = led_color[i].red;
        led_payload[i * 3 + 2] = led_color[i].blue;
    }

    const rmt_transmit_config_t tx_config = {
        .loop_count = 0,
        .flags.eot_level = 0,
    };

    esp_err_t ret = rmt_transmit(tx_channel, bytes_encoder, led_payload, sizeof(led_payload), &tx_config);
    if (ret != ESP_OK) {
        return ret;
    }

    return rmt_tx_wait_all_done(tx_channel, 20);
}

static bool rgb_alert_target(rgb_color_t *target)
{
    if (target == NULL || alert_phase_count == 0) {
        return false;
    }

    const int64_t elapsed_us = esp_timer_get_time() - alert_started_us;
    if (elapsed_us < 0) {
        alert_phase_count = 0;
        return false;
    }

    const uint8_t phase = (uint8_t)(elapsed_us / RGB_ALERT_PHASE_US);
    if (phase >= alert_phase_count) {
        alert_phase_count = 0;
        return false;
    }

    if ((phase & 1U) == 0) {
        target->red = RGB_ALERT_RED;
    }
    return true;
}

esp_err_t rgb_status_init(void)
{
    rmt_tx_channel_config_t tx_config = {
        .gpio_num = KEYBOARD_RGB_DIN_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = RGB_RMT_RESOLUTION_HZ,
        .mem_block_symbols = 64,
        .trans_queue_depth = 1,
        .flags.init_level = 0,
    };

    esp_err_t ret = rmt_new_tx_channel(&tx_config, &tx_channel);
    if (ret != ESP_OK) {
        return ret;
    }

    const rmt_bytes_encoder_config_t encoder_config = {
        .bit0 = {
            .level0 = 1,
            .duration0 = 3,
            .level1 = 0,
            .duration1 = 9,
        },
        .bit1 = {
            .level0 = 1,
            .duration0 = 9,
            .level1 = 0,
            .duration1 = 3,
        },
        .flags.msb_first = 1,
    };

    ret = rmt_new_bytes_encoder(&encoder_config, &bytes_encoder);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = rmt_enable(tx_channel);
    if (ret != ESP_OK) {
        return ret;
    }

    initialized = true;
    memset(led_color, 0, sizeof(led_color));
    last_update_us = esp_timer_get_time();
    alert_started_us = 0;
    alert_phase_count = 0;
    ret = rgb_status_write();
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "RGB status ready on GPIO%d, LEDs=%d", KEYBOARD_RGB_DIN_GPIO, KEYBOARD_RGB_LED_COUNT);
    }
    return ret;
}

void rgb_status_update(uint8_t pressed_led_mask, bool mic_active)
{
    if (!initialized) {
        return;
    }

    pressed_led_mask &= RGB_LED_MASK_ALL;

    const int64_t now_us = esp_timer_get_time();
    uint32_t elapsed_us = 0;
    if (now_us > last_update_us) {
        elapsed_us = (uint32_t)(now_us - last_update_us);
    }
    last_update_us = now_us;

    bool changed = false;
    for (int i = 0; i < KEYBOARD_RGB_LED_COUNT; i++) {
        rgb_color_t target = {0};
        const bool alert_active = rgb_alert_target(&target);
        if (!alert_active && mic_active) {
            target.blue = RGB_MIC_BLUE;
        } else if (!alert_active && (pressed_led_mask & (uint8_t)(1U << i))) {
            target.green = RGB_KEY_GREEN;
            target.blue = RGB_KEY_BLUE;
        }

        const rgb_color_t next = alert_active ?
                                 target :
                                 (rgb_color_t) {
                                     .green = fade_channel(led_color[i].green, target.green, elapsed_us),
                                     .red = fade_channel(led_color[i].red, target.red, elapsed_us),
                                     .blue = fade_channel(led_color[i].blue, target.blue, elapsed_us),
                                 };

        changed = changed || memcmp(&next, &led_color[i], sizeof(next)) != 0;
        led_color[i] = next;
    }

    if (!changed) {
        return;
    }

    esp_err_t ret = rgb_status_write();
    if (ret != ESP_OK) {
        ESP_LOGW(TAG, "RGB update failed: %s", esp_err_to_name(ret));
    }
}

void rgb_status_flash_red(uint8_t times)
{
    if (!initialized || times == 0) {
        return;
    }

    alert_started_us = esp_timer_get_time();
    alert_phase_count = (uint8_t)(times * 2U);
    memset(led_color, 0, sizeof(led_color));
}
