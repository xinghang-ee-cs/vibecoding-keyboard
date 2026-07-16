#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t mic_i2s_init(void);
void mic_i2s_set_enabled(bool enabled);
bool mic_i2s_is_enabled(void);
bool mic_i2s_is_voice_active(void);
uint32_t mic_i2s_get_level(void);
size_t mic_i2s_read_pcm16(int16_t *dst, size_t max_samples);
size_t mic_i2s_pcm_available(void);

#ifdef __cplusplus
}
#endif
