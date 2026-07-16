#pragma once

#include <stdint.h>
#include "esp_err.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t rgb_status_init(void);
void rgb_status_update(uint8_t pressed_led_mask, bool mic_active);
void rgb_status_flash_red(uint8_t times);

#ifdef __cplusplus
}
#endif
