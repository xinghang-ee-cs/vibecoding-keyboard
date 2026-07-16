#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t vibekeyboard_usb_audio_init(void);
void vibekeyboard_usb_audio_task(void);
bool vibekeyboard_usb_audio_is_mounted(void);
bool vibekeyboard_usb_audio_is_streaming(void);

#ifdef __cplusplus
}
#endif
