#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "keyboard_matrix.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t ble_keyboard_init(void);
void ble_keyboard_task(const keyboard_hid_report_t *report, bool report_changed);
bool ble_keyboard_is_connected(void);

#ifdef __cplusplus
}
#endif
