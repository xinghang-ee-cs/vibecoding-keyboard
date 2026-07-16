#include "keyboard_matrix.h"

#include <string.h>
#include "board_pins.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_rom_sys.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "class/hid/hid.h"

static const char *TAG = "keyboard_matrix";

#define MATRIX_ROWS 2
#define MATRIX_COLS 4
#define MATRIX_KEY_COUNT (MATRIX_ROWS * MATRIX_COLS)
#define MATRIX_KEY_INDEX(row, col) ((row) * MATRIX_COLS + (col))
#define MATRIX_MIC_KEY_INDEX MATRIX_KEY_INDEX(1, 3)
#define MATRIX_DEBOUNCE_MS 12
#define ENCODER_DETENT_STEPS 4
#define ENCODER_EVENT_GUARD_MS 20

static const gpio_num_t row_pins[MATRIX_ROWS] = {
    KEYBOARD_ROW0_GPIO,
    KEYBOARD_ROW1_GPIO,
};

static const gpio_num_t col_pins[MATRIX_COLS] = {
    KEYBOARD_COL0_GPIO,
    KEYBOARD_COL1_GPIO,
    KEYBOARD_COL2_GPIO,
    KEYBOARD_COL3_GPIO,
};

static const gpio_num_t encoder_a_pin = KEYBOARD_ENCODER_A_GPIO;
static const gpio_num_t encoder_b_pin = KEYBOARD_ENCODER_B_GPIO;

static const uint8_t matrix_keymap[MATRIX_KEY_COUNT] = {
    HID_KEY_A, HID_KEY_B, HID_KEY_C, HID_KEY_D,
    HID_KEY_E, HID_KEY_F, HID_KEY_G, HID_KEY_NONE,
};

static const int8_t matrix_led_map[MATRIX_KEY_COUNT] = {
    0, 1, 2, -1,
    3, 4, 5, 6,
};

static uint8_t raw_state;
static uint8_t debounced_state;
static uint8_t last_report_state;
static TickType_t raw_changed_tick;
static uint8_t encoder_last_state;
static int8_t encoder_accum;
static TickType_t encoder_last_event_tick;
static uint8_t pending_encoder_key;
static keyboard_hid_report_t last_report;

static esp_err_t configure_input_pullup(gpio_num_t pin)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    return gpio_config(&cfg);
}

static esp_err_t configure_row(gpio_num_t pin)
{
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << pin,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };

    return gpio_config(&cfg);
}

static uint8_t read_matrix_raw(void)
{
    uint8_t state = 0;

    for (int row = 0; row < MATRIX_ROWS; row++) {
        gpio_set_level(row_pins[row], 0);
        gpio_set_direction(row_pins[row], GPIO_MODE_OUTPUT);
        esp_rom_delay_us(30);

        for (int col = 0; col < MATRIX_COLS; col++) {
            if (gpio_get_level(col_pins[col]) == 0) {
                state |= (uint8_t)(1U << (row * MATRIX_COLS + col));
            }
        }

        gpio_set_direction(row_pins[row], GPIO_MODE_INPUT);
    }

    return state;
}

static uint8_t read_encoder_state(void)
{
    const uint8_t a = (uint8_t)gpio_get_level(encoder_a_pin);
    const uint8_t b = (uint8_t)gpio_get_level(encoder_b_pin);
    return (uint8_t)((a << 1) | b);
}

static void scan_encoder(void)
{
    static const int8_t transition_table[16] = {
        0, -1,  1,  0,
        1,  0,  0, -1,
       -1,  0,  0,  1,
        0,  1, -1,  0,
    };

    const uint8_t current = read_encoder_state();
    const uint8_t transition = (uint8_t)((encoder_last_state << 2) | current);
    encoder_last_state = current;

    const int8_t delta = transition_table[transition];
    if (delta == 0) {
        return;
    }

    encoder_accum += delta;
    const TickType_t now = xTaskGetTickCount();
    if (encoder_accum >= ENCODER_DETENT_STEPS) {
        encoder_accum = 0;
        if ((now - encoder_last_event_tick) < pdMS_TO_TICKS(ENCODER_EVENT_GUARD_MS)) {
            return;
        }
        encoder_last_event_tick = now;
        pending_encoder_key = HID_KEY_I;
        ESP_LOGD(TAG, "Encoder clockwise -> I");
    } else if (encoder_accum <= -ENCODER_DETENT_STEPS) {
        encoder_accum = 0;
        if ((now - encoder_last_event_tick) < pdMS_TO_TICKS(ENCODER_EVENT_GUARD_MS)) {
            return;
        }
        encoder_last_event_tick = now;
        pending_encoder_key = HID_KEY_J;
        ESP_LOGD(TAG, "Encoder counter-clockwise -> J");
    }
}

static void build_report(uint8_t state, uint8_t one_shot_key, keyboard_hid_report_t *report)
{
    memset(report, 0, sizeof(*report));

    int out = 0;
    for (int key = 0; key < MATRIX_KEY_COUNT && out < 6; key++) {
        if (state & (uint8_t)(1U << key)) {
            const uint8_t keycode = matrix_keymap[key];
            if (keycode != HID_KEY_NONE) {
                report->keycode[out++] = keycode;
            }
        }
    }

    if (one_shot_key != 0 && out < 6) {
        report->keycode[out++] = one_shot_key;
    }
}

esp_err_t keyboard_matrix_init(void)
{
    esp_err_t ret = ESP_OK;

    for (int row = 0; row < MATRIX_ROWS; row++) {
        ret |= configure_row(row_pins[row]);
    }

    for (int col = 0; col < MATRIX_COLS; col++) {
        ret |= configure_input_pullup(col_pins[col]);
    }

    ret |= configure_input_pullup(encoder_a_pin);
    ret |= configure_input_pullup(encoder_b_pin);
    if (ret != ESP_OK) {
        return ret;
    }

    raw_state = read_matrix_raw();
    debounced_state = raw_state;
    last_report_state = debounced_state;
    raw_changed_tick = xTaskGetTickCount();
    encoder_last_state = read_encoder_state();
    encoder_accum = 0;
    encoder_last_event_tick = xTaskGetTickCount();
    pending_encoder_key = 0;
    memset(&last_report, 0, sizeof(last_report));

    ESP_LOGI(TAG, "Matrix ready: ROW0=GPIO6 ROW1=GPIO7 COL0=GPIO17 COL1=GPIO18 COL2=GPIO8 COL3=GPIO9 ECA=GPIO5 ECB=GPIO4");
    return ESP_OK;
}

bool keyboard_matrix_scan(keyboard_hid_report_t *report)
{
    if (report == NULL) {
        return false;
    }

    const TickType_t now = xTaskGetTickCount();
    const uint8_t current_raw = read_matrix_raw();

    if (current_raw != raw_state) {
        raw_state = current_raw;
        raw_changed_tick = now;
    } else if (debounced_state != raw_state &&
               (now - raw_changed_tick) >= pdMS_TO_TICKS(MATRIX_DEBOUNCE_MS)) {
        debounced_state = raw_state;
        ESP_LOGD(TAG, "Matrix state changed: 0x%02x", debounced_state);
    }

    scan_encoder();

    const uint8_t one_shot_key = pending_encoder_key;
    pending_encoder_key = 0;

    build_report(debounced_state, one_shot_key, report);

    const bool changed = (debounced_state != last_report_state) ||
                         (memcmp(report, &last_report, sizeof(*report)) != 0);
    last_report_state = debounced_state;
    last_report = *report;
    return changed;
}

uint8_t keyboard_matrix_get_rgb_led_mask(void)
{
    uint8_t led_mask = 0;

    for (int key = 0; key < MATRIX_KEY_COUNT; key++) {
        const int8_t led_index = matrix_led_map[key];
        if (led_index >= 0 && (debounced_state & (uint8_t)(1U << key))) {
            led_mask |= (uint8_t)(1U << led_index);
        }
    }

    return led_mask;
}

bool keyboard_matrix_is_mic_key_pressed(void)
{
    return (debounced_state & (uint8_t)(1U << MATRIX_MIC_KEY_INDEX)) != 0;
}
