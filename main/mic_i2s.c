#include "mic_i2s.h"

#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "board_pins.h"
#include "driver/i2s_common.h"
#include "driver/i2s_std.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "usb_audio_descriptors.h"

static const char *TAG = "mic_i2s";

#define MIC_SAMPLE_RATE_HZ USB_AUDIO_SAMPLE_RATE_HZ
#define MIC_FRAME_COUNT 256
#define MIC_LOG_INTERVAL_MS 1000
#define MIC_READ_TIMEOUT_MS 100
#define MIC_TASK_STACK_SIZE 4096
#define MIC_TASK_PRIORITY 4
#define MIC_VOICE_HOLD_MS 300
#define MIC_VOICE_LEVEL_DELTA 600
#define MIC_PCM_FIFO_SAMPLES 4096
#define MIC_OUTPUT_GAIN_Q8 1024
#define MIC_OUTPUT_GAIN_DENOMINATOR_Q8 256
#define MIC_SHELF_ALPHA_Q15 16384
#define MIC_SHELF_HIGH_GAIN_Q15 22938
#define MIC_GATE_OPEN_LEVEL_DELTA 700
#define MIC_GATE_CLOSE_LEVEL_DELTA 450
#define MIC_GATE_HOLD_MS 180
#define MIC_GATE_Q15 32768
#define MIC_GATE_ATTACK_STEP_Q15 128
#define MIC_GATE_RELEASE_STEP_Q15 10

static i2s_chan_handle_t rx_channel;
static int32_t sample_buffer[MIC_FRAME_COUNT * 2];
static int16_t pcm_frame_buffer[MIC_FRAME_COUNT];
static volatile bool mic_enabled;
static volatile bool voice_active;
static volatile uint32_t voice_level;
static int16_t pcm_fifo[MIC_PCM_FIFO_SAMPLES];
static size_t pcm_fifo_head;
static size_t pcm_fifo_tail;
static size_t pcm_fifo_count;
static volatile uint32_t pcm_fifo_overruns;
static portMUX_TYPE pcm_fifo_mux = portMUX_INITIALIZER_UNLOCKED;

typedef struct {
    int64_t sum;
    uint64_t sum_abs;
    uint32_t peak;
    int32_t min;
    int32_t max;
} mic_channel_stats_t;

static void mic_reset_channel_stats(mic_channel_stats_t *stats)
{
    *stats = (mic_channel_stats_t) {
        .sum = 0,
        .sum_abs = 0,
        .peak = 0,
        .min = INT32_MAX,
        .max = INT32_MIN,
    };
}

static uint32_t abs_i32(int32_t value)
{
    return (value < 0) ? (uint32_t)(-(int64_t)value) : (uint32_t)value;
}

static void mic_update_channel_stats(mic_channel_stats_t *stats, int32_t sample)
{
    const uint32_t abs_sample = abs_i32(sample);

    stats->sum += sample;
    stats->sum_abs += abs_sample;
    if (abs_sample > stats->peak) {
        stats->peak = abs_sample;
    }
    if (sample < stats->min) {
        stats->min = sample;
    }
    if (sample > stats->max) {
        stats->max = sample;
    }
}

static uint32_t mic_channel_span(const mic_channel_stats_t *stats)
{
    if (stats->max <= stats->min) {
        return 0;
    }

    return (uint32_t)(stats->max - stats->min);
}

static int16_t clamp_pcm16(int32_t sample)
{
    if (sample > INT16_MAX) {
        return INT16_MAX;
    }
    if (sample < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)sample;
}

static int32_t step_gate_gain(int32_t current_gain_q15, int32_t target_gain_q15)
{
    if (current_gain_q15 < target_gain_q15) {
        current_gain_q15 += MIC_GATE_ATTACK_STEP_Q15;
        if (current_gain_q15 > target_gain_q15) {
            current_gain_q15 = target_gain_q15;
        }
    } else if (current_gain_q15 > target_gain_q15) {
        current_gain_q15 -= MIC_GATE_RELEASE_STEP_Q15;
        if (current_gain_q15 < target_gain_q15) {
            current_gain_q15 = target_gain_q15;
        }
    }

    return current_gain_q15;
}

static int32_t apply_high_shelf_cut(int32_t sample, int32_t *low_state)
{
    const int32_t low = *low_state +
                        (int32_t)(((int64_t)(sample - *low_state) * MIC_SHELF_ALPHA_Q15) / MIC_GATE_Q15);
    const int32_t high = sample - low;

    *low_state = low;
    return low + (int32_t)(((int64_t)high * MIC_SHELF_HIGH_GAIN_Q15) / MIC_GATE_Q15);
}

static int16_t process_pcm_sample(int32_t sample,
                                  int32_t dc_offset,
                                  int32_t gate_gain_q15,
                                  int32_t *shelf_low_state)
{
    int32_t processed = sample - dc_offset;
    processed = apply_high_shelf_cut(processed, shelf_low_state);
    processed = (processed * MIC_OUTPUT_GAIN_Q8) / MIC_OUTPUT_GAIN_DENOMINATOR_Q8;
    processed = (int32_t)(((int64_t)processed * gate_gain_q15) / MIC_GATE_Q15);
    return clamp_pcm16(processed);
}

static void mic_pcm_fifo_push(const int16_t *samples, size_t sample_count)
{
    if (samples == NULL || sample_count == 0) {
        return;
    }

    taskENTER_CRITICAL(&pcm_fifo_mux);
    for (size_t i = 0; i < sample_count; i++) {
        if (pcm_fifo_count == MIC_PCM_FIFO_SAMPLES) {
            pcm_fifo_tail = (pcm_fifo_tail + 1U) % MIC_PCM_FIFO_SAMPLES;
            pcm_fifo_count--;
            pcm_fifo_overruns++;
        }

        pcm_fifo[pcm_fifo_head] = samples[i];
        pcm_fifo_head = (pcm_fifo_head + 1U) % MIC_PCM_FIFO_SAMPLES;
        pcm_fifo_count++;
    }
    taskEXIT_CRITICAL(&pcm_fifo_mux);
}

static void mic_pcm_fifo_clear(void)
{
    taskENTER_CRITICAL(&pcm_fifo_mux);
    pcm_fifo_head = 0;
    pcm_fifo_tail = 0;
    pcm_fifo_count = 0;
    taskEXIT_CRITICAL(&pcm_fifo_mux);
}

static void mic_task(void *arg)
{
    (void)arg;

    mic_channel_stats_t left;
    mic_channel_stats_t right;
    mic_reset_channel_stats(&left);
    mic_reset_channel_stats(&right);

    uint32_t frames_accumulated = 0;
    uint32_t read_timeouts = 0;
    uint32_t noise_floor = 0;
    uint32_t max_level = 0;
    uint32_t max_peak = 0;
    TickType_t voice_hold_until_tick = 0;
    TickType_t gate_hold_until_tick = 0;
    int32_t gate_gain_q15 = 0;
    int32_t shelf_low_state = 0;
    bool gate_target_open = false;
    bool gate_output_open = false;
    TickType_t last_log_tick = xTaskGetTickCount();

    while (true) {
        if (!mic_enabled) {
            size_t bytes_read = 0;
            (void)i2s_channel_read(rx_channel,
                                   sample_buffer,
                                   sizeof(sample_buffer),
                                   &bytes_read,
                                   0);

            voice_active = false;
            voice_level = 0;
            gate_hold_until_tick = 0;
            gate_gain_q15 = 0;
            shelf_low_state = 0;
            gate_target_open = false;
            gate_output_open = false;
            mic_reset_channel_stats(&left);
            mic_reset_channel_stats(&right);
            frames_accumulated = 0;
            read_timeouts = 0;
            max_level = 0;
            max_peak = 0;

            const TickType_t now = xTaskGetTickCount();
            if ((now - last_log_tick) >= pdMS_TO_TICKS(MIC_LOG_INTERVAL_MS)) {
                ESP_LOGI(TAG, "MIC: enabled=0 active=0 gate=0 level=0 noise=%lu pcm_drop=%lu",
                         (unsigned long)noise_floor,
                         (unsigned long)pcm_fifo_overruns);
                last_log_tick = now;
            }

            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        size_t bytes_read = 0;
        const esp_err_t ret = i2s_channel_read(rx_channel,
                                               sample_buffer,
                                               sizeof(sample_buffer),
                                               &bytes_read,
                                               MIC_READ_TIMEOUT_MS);
        if (ret == ESP_ERR_TIMEOUT) {
            read_timeouts++;
            if ((int32_t)(xTaskGetTickCount() - voice_hold_until_tick) >= 0) {
                voice_active = false;
            }
        } else if (ret != ESP_OK) {
            ESP_LOGW(TAG, "I2S read failed: %s", esp_err_to_name(ret));
            vTaskDelay(pdMS_TO_TICKS(50));
        } else {
            const uint32_t frames_read = (uint32_t)(bytes_read / (sizeof(int32_t) * 2));
            mic_channel_stats_t window_left;
            mic_channel_stats_t window_right;
            mic_reset_channel_stats(&window_left);
            mic_reset_channel_stats(&window_right);

            for (uint32_t frame = 0; frame < frames_read; frame++) {
                const int32_t left_sample = sample_buffer[frame * 2] >> 16;
                const int32_t right_sample = sample_buffer[frame * 2 + 1] >> 16;

                mic_update_channel_stats(&left, left_sample);
                mic_update_channel_stats(&right, right_sample);
                mic_update_channel_stats(&window_left, left_sample);
                mic_update_channel_stats(&window_right, right_sample);
            }
            frames_accumulated += frames_read;

            if (frames_read > 0) {
                const uint32_t left_level = mic_channel_span(&window_left);
                const uint32_t right_level = mic_channel_span(&window_right);
                const bool use_left_channel = left_level >= right_level;
                const uint32_t current_level = (left_level > right_level) ? left_level : right_level;
                const uint32_t current_peak = (window_left.peak > window_right.peak) ? window_left.peak : window_right.peak;
                const mic_channel_stats_t *selected_window = use_left_channel ? &window_left : &window_right;
                const int32_t selected_dc_offset = (int32_t)(selected_window->sum / frames_read);
                const TickType_t now = xTaskGetTickCount();

                if (noise_floor == 0) {
                    noise_floor = current_level;
                }

                const bool active_now = current_level > (noise_floor + MIC_VOICE_LEVEL_DELTA);
                const bool gate_opening = current_level > (noise_floor + MIC_GATE_OPEN_LEVEL_DELTA);
                const bool gate_sustain = current_level > (noise_floor + MIC_GATE_CLOSE_LEVEL_DELTA);
                if (gate_opening || (gate_target_open && gate_sustain)) {
                    gate_hold_until_tick = now + pdMS_TO_TICKS(MIC_GATE_HOLD_MS);
                }
                gate_target_open = gate_opening || ((int32_t)(now - gate_hold_until_tick) < 0);
                const int32_t gate_target_gain_q15 = gate_target_open ? MIC_GATE_Q15 : 0;

                for (uint32_t frame = 0; frame < frames_read; frame++) {
                    const int32_t mono_sample = use_left_channel ?
                                                (sample_buffer[frame * 2] >> 16) :
                                                (sample_buffer[frame * 2 + 1] >> 16);
                    gate_gain_q15 = step_gate_gain(gate_gain_q15, gate_target_gain_q15);
                    pcm_frame_buffer[frame] = process_pcm_sample(mono_sample,
                                                                 selected_dc_offset,
                                                                 gate_gain_q15,
                                                                 &shelf_low_state);
                }
                gate_output_open = gate_target_open || gate_gain_q15 > 0;
                mic_pcm_fifo_push(pcm_frame_buffer, frames_read);

                if (active_now) {
                    voice_hold_until_tick = now + pdMS_TO_TICKS(MIC_VOICE_HOLD_MS);
                } else if ((int32_t)(now - voice_hold_until_tick) >= 0) {
                    voice_active = false;
                }

                if (!active_now) {
                    noise_floor = (noise_floor * 31U + current_level) / 32U;
                }

                voice_active = active_now || ((int32_t)(now - voice_hold_until_tick) < 0);
                voice_level = current_level;
                if (current_level > max_level) {
                    max_level = current_level;
                }
                if (current_peak > max_peak) {
                    max_peak = current_peak;
                }
            }
        }

        const TickType_t now = xTaskGetTickCount();
        if ((now - last_log_tick) >= pdMS_TO_TICKS(MIC_LOG_INTERVAL_MS)) {
            if (frames_accumulated > 0) {
                const uint32_t left_avg_abs = (uint32_t)(left.sum_abs / frames_accumulated);
                const uint32_t right_avg_abs = (uint32_t)(right.sum_abs / frames_accumulated);
                const uint32_t left_span = mic_channel_span(&left);
                const uint32_t right_span = mic_channel_span(&right);
                const char dominant_channel = (left_span >= right_span) ? 'L' : 'R';

                ESP_LOGI(TAG,
                         "MIC: active=%d gate=%d level=%lu noise=%lu ch=%c L(avg=%lu span=%lu dc=%lld) R(avg=%lu span=%lu dc=%lld) peak=%lu to=%lu pcm_drop=%lu",
                         voice_active,
                         gate_output_open,
                         (unsigned long)max_level,
                         (unsigned long)noise_floor,
                         dominant_channel,
                         (unsigned long)left_avg_abs,
                         (unsigned long)left_span,
                         (long long)(left.sum / frames_accumulated),
                         (unsigned long)right_avg_abs,
                         (unsigned long)right_span,
                         (long long)(right.sum / frames_accumulated),
                         (unsigned long)max_peak,
                         (unsigned long)read_timeouts,
                         (unsigned long)pcm_fifo_overruns);
            } else {
                ESP_LOGW(TAG, "MIC: no frames, timeouts=%lu", (unsigned long)read_timeouts);
            }

            mic_reset_channel_stats(&left);
            mic_reset_channel_stats(&right);
            frames_accumulated = 0;
            read_timeouts = 0;
            max_level = 0;
            max_peak = 0;
            last_log_tick = now;
        }
    }
}

bool mic_i2s_is_voice_active(void)
{
    return mic_enabled && voice_active;
}

uint32_t mic_i2s_get_level(void)
{
    return mic_enabled ? voice_level : 0;
}

size_t mic_i2s_read_pcm16(int16_t *dst, size_t max_samples)
{
    if (dst == NULL || max_samples == 0 || !mic_enabled) {
        return 0;
    }

    size_t samples_read = 0;
    taskENTER_CRITICAL(&pcm_fifo_mux);
    while (samples_read < max_samples && pcm_fifo_count > 0) {
        dst[samples_read++] = pcm_fifo[pcm_fifo_tail];
        pcm_fifo_tail = (pcm_fifo_tail + 1U) % MIC_PCM_FIFO_SAMPLES;
        pcm_fifo_count--;
    }
    taskEXIT_CRITICAL(&pcm_fifo_mux);

    return samples_read;
}

size_t mic_i2s_pcm_available(void)
{
    if (!mic_enabled) {
        return 0;
    }

    size_t available;
    taskENTER_CRITICAL(&pcm_fifo_mux);
    available = pcm_fifo_count;
    taskEXIT_CRITICAL(&pcm_fifo_mux);
    return available;
}

void mic_i2s_set_enabled(bool enabled)
{
    if (mic_enabled == enabled) {
        return;
    }

    mic_enabled = enabled;
    voice_active = false;
    voice_level = 0;
    mic_pcm_fifo_clear();
    ESP_LOGI(TAG, "MIC input %s", enabled ? "enabled" : "muted");
}

bool mic_i2s_is_enabled(void)
{
    return mic_enabled;
}

esp_err_t mic_i2s_init(void)
{
    i2s_chan_config_t channel_config = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    channel_config.dma_desc_num = 4;
    channel_config.dma_frame_num = MIC_FRAME_COUNT;

    esp_err_t ret = i2s_new_channel(&channel_config, NULL, &rx_channel);
    if (ret != ESP_OK) {
        return ret;
    }

    i2s_std_config_t std_config = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(MIC_SAMPLE_RATE_HZ),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = MIC_I2S_SCK_GPIO,
            .ws = MIC_I2S_WS_GPIO,
            .dout = I2S_GPIO_UNUSED,
            .din = MIC_I2S_SD_GPIO,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };

    ret = i2s_channel_init_std_mode(rx_channel, &std_config);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = i2s_channel_enable(rx_channel);
    if (ret != ESP_OK) {
        return ret;
    }

    BaseType_t task_ret = xTaskCreate(mic_task,
                                      "mic_i2s",
                                      MIC_TASK_STACK_SIZE,
                                      NULL,
                                      MIC_TASK_PRIORITY,
                                      NULL);
    if (task_ret != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG,
             "I2S MIC ready: SCK=GPIO%d SD=GPIO%d WS=GPIO%d rate=%dHz stereo 32-bit slot gain=%u/%u shelf_high=%u/%u gate_open_delta=%u gate_close_delta=%u default=muted",
             MIC_I2S_SCK_GPIO,
             MIC_I2S_SD_GPIO,
             MIC_I2S_WS_GPIO,
             MIC_SAMPLE_RATE_HZ,
             MIC_OUTPUT_GAIN_Q8,
             MIC_OUTPUT_GAIN_DENOMINATOR_Q8,
             MIC_SHELF_HIGH_GAIN_Q15,
             MIC_GATE_Q15,
             MIC_GATE_OPEN_LEVEL_DELTA,
             MIC_GATE_CLOSE_LEVEL_DELTA);
    return ESP_OK;
}
