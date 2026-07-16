#pragma once

#include <stdbool.h>
#include "esp_err.h"
#include "keyboard_matrix.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t vibekeyboard_usb_init(void);
void vibekeyboard_usb_task(const keyboard_hid_report_t *report, bool report_changed);
bool vibekeyboard_usb_is_mounted(void);

#ifdef __cplusplus
}
#endif
