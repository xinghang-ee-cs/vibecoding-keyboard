#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t modifier;
    uint8_t keycode[6];
} keyboard_hid_report_t;

esp_err_t keyboard_matrix_init(void);
bool keyboard_matrix_scan(keyboard_hid_report_t *report);
uint8_t keyboard_matrix_get_rgb_led_mask(void);
bool keyboard_matrix_is_mic_key_pressed(void);

#ifdef __cplusplus
}
#endif
