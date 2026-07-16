#include "usb_audio.h"

#include <string.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "mic_i2s.h"
#include "tusb.h"
#include "usb_audio_descriptors.h"

static const char *TAG = "vibekeyboard_audio";

#define USB_AUDIO_BYTES_PER_SAMPLE CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX
#define USB_AUDIO_CHANNEL_COUNT CFG_TUD_AUDIO_FUNC_1_N_CHANNELS_TX
#define USB_AUDIO_TASK_STACK_SIZE 4096
#define USB_AUDIO_TASK_PRIORITY 5
#define USB_AUDIO_TASK_MAX_SAMPLES 1024
#define USB_AUDIO_LOG_INTERVAL_MS 2000
#define USB_AUDIO_STREAMING_INTERFACE 2
#define USB_AUDIO_FIFO_TARGET_DIVISOR 2
#define USB_AUDIO_VOLUME_MIN_DB (-50 * 256)
#define USB_AUDIO_VOLUME_MAX_DB 0
#define USB_AUDIO_VOLUME_RES_DB 256

static TaskHandle_t audio_task_handle;
static volatile bool audio_streaming;
static bool mute[USB_AUDIO_CHANNEL_COUNT + 1];
static int16_t volume[USB_AUDIO_CHANNEL_COUNT + 1];
static uint32_t sample_freq = USB_AUDIO_SAMPLE_RATE_HZ;
static uint8_t clk_valid = 1;
static audio_control_range_4_n_t(1) sample_freq_range = {
    .wNumSubRanges = 1,
    .subrange = {
        {
            .bMin = USB_AUDIO_SAMPLE_RATE_HZ,
            .bMax = USB_AUDIO_SAMPLE_RATE_HZ,
            .bRes = 0,
        },
    },
};
static audio_control_range_2_n_t(1) volume_range = {
    .wNumSubRanges = 1,
    .subrange = {
        {
            .bMin = USB_AUDIO_VOLUME_MIN_DB,
            .bMax = USB_AUDIO_VOLUME_MAX_DB,
            .bRes = USB_AUDIO_VOLUME_RES_DB,
        },
    },
};
static int16_t audio_samples[USB_AUDIO_TASK_MAX_SAMPLES];
static uint32_t usb_audio_samples_written;
static uint32_t usb_audio_zero_filled;
static uint32_t usb_audio_short_writes;

static bool is_supported_sample_rate(uint32_t rate)
{
    return rate == USB_AUDIO_SAMPLE_RATE_HZ;
}

static TickType_t one_tick_delay(void)
{
    const TickType_t ticks = pdMS_TO_TICKS(1);
    return (ticks > 0) ? ticks : 1;
}

static void fill_audio_fifo(void)
{
    if (!tud_audio_mounted() || !audio_streaming) {
        return;
    }

    tu_fifo_t *fifo = tud_audio_get_ep_in_ff();
    if (fifo == NULL) {
        return;
    }

    const uint16_t depth = tu_fifo_depth(fifo);
    const uint16_t used = tu_fifo_count(fifo);
    const uint16_t target_bytes = depth / USB_AUDIO_FIFO_TARGET_DIVISOR;
    if (used >= target_bytes) {
        return;
    }

    uint16_t free_bytes = target_bytes - used;
    free_bytes &= (uint16_t)~(USB_AUDIO_BYTES_PER_SAMPLE - 1U);
    if (free_bytes == 0) {
        return;
    }

    size_t samples_to_write = free_bytes / USB_AUDIO_BYTES_PER_SAMPLE;
    if (samples_to_write > USB_AUDIO_TASK_MAX_SAMPLES) {
        samples_to_write = USB_AUDIO_TASK_MAX_SAMPLES;
    }

    if (!mic_i2s_is_enabled()) {
        memset(audio_samples, 0, samples_to_write * sizeof(audio_samples[0]));
    } else {
        const size_t samples_read = mic_i2s_read_pcm16(audio_samples, samples_to_write);
        if (samples_read < samples_to_write) {
            memset(&audio_samples[samples_read], 0, (samples_to_write - samples_read) * sizeof(audio_samples[0]));
            usb_audio_zero_filled += (uint32_t)(samples_to_write - samples_read);
        }
    }

    const uint16_t bytes_to_write = (uint16_t)(samples_to_write * USB_AUDIO_BYTES_PER_SAMPLE);
    const uint16_t bytes_written = tud_audio_write(audio_samples, bytes_to_write);
    usb_audio_samples_written += bytes_written / USB_AUDIO_BYTES_PER_SAMPLE;
    if (bytes_written != bytes_to_write) {
        usb_audio_short_writes++;
        ESP_LOGD(TAG, "Audio FIFO short write: %u/%u", bytes_written, bytes_to_write);
    }
}

static void audio_task(void *arg)
{
    (void)arg;

    const TickType_t delay = one_tick_delay();
    TickType_t last_log_tick = xTaskGetTickCount();
    bool last_mounted = false;
    bool last_streaming = false;

    while (true) {
        fill_audio_fifo();

        const TickType_t now = xTaskGetTickCount();
        const bool mounted = tud_audio_mounted();
        const bool streaming = audio_streaming;
        if (mounted != last_mounted || streaming != last_streaming ||
            (now - last_log_tick) >= pdMS_TO_TICKS(USB_AUDIO_LOG_INTERVAL_MS)) {
            ESP_LOGI(TAG, "USB audio: mounted=%d streaming=%d mic_enabled=%d mic_fifo=%u tx_samples=%lu zero_fill=%lu short=%lu",
                     mounted,
                     streaming,
                     mic_i2s_is_enabled(),
                     (unsigned)mic_i2s_pcm_available(),
                     (unsigned long)usb_audio_samples_written,
                     (unsigned long)usb_audio_zero_filled,
                     (unsigned long)usb_audio_short_writes);
            last_mounted = mounted;
            last_streaming = streaming;
            last_log_tick = now;
        }

        vTaskDelay(delay);
    }
}

esp_err_t vibekeyboard_usb_audio_init(void)
{
    if (audio_task_handle != NULL) {
        return ESP_OK;
    }

    BaseType_t ret = xTaskCreate(audio_task,
                                 "usb_audio",
                                 USB_AUDIO_TASK_STACK_SIZE,
                                 NULL,
                                 USB_AUDIO_TASK_PRIORITY,
                                 &audio_task_handle);
    if (ret != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "USB microphone stream ready: %d Hz mono %d-bit",
             USB_AUDIO_SAMPLE_RATE_HZ,
             USB_AUDIO_BYTES_PER_SAMPLE * 8);
    return ESP_OK;
}

void vibekeyboard_usb_audio_task(void)
{
}

bool vibekeyboard_usb_audio_is_mounted(void)
{
    return tud_audio_mounted();
}

bool vibekeyboard_usb_audio_is_streaming(void)
{
    return audio_streaming;
}

bool tud_audio_set_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void)rhport;

    const uint8_t itf = TU_U16_LOW(p_request->wIndex);
    const uint8_t alt = TU_U16_LOW(p_request->wValue);

    if (itf != USB_AUDIO_STREAMING_INTERFACE) {
        return true;
    }

    const bool streaming = alt != 0;

    if (streaming) {
        tud_audio_clear_ep_in_ff();
    }

    if (audio_streaming != streaming) {
        audio_streaming = streaming;
        ESP_LOGI(TAG, "Audio streaming %s (itf=%u alt=%u)",
                 streaming ? "started" : "stopped",
                 itf,
                 alt);
    }

    return true;
}

bool tud_audio_set_itf_close_ep_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void)rhport;
    (void)p_request;

    return true;
}

bool tud_audio_set_req_ep_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *pBuff)
{
    (void)rhport;
    (void)p_request;
    (void)pBuff;
    return false;
}

bool tud_audio_set_req_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *pBuff)
{
    (void)rhport;
    (void)p_request;
    (void)pBuff;
    return false;
}

bool tud_audio_set_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request, uint8_t *pBuff)
{
    (void)rhport;

    const uint8_t channel = TU_U16_LOW(p_request->wValue);
    const uint8_t ctrl = TU_U16_HIGH(p_request->wValue);
    const uint8_t entity = TU_U16_HIGH(p_request->wIndex);

    if (p_request->bRequest != AUDIO_CS_REQ_CUR) {
        return false;
    }

    if (entity == USB_AUDIO_ENTITY_FEATURE_UNIT) {
        if (channel > USB_AUDIO_CHANNEL_COUNT) {
            return false;
        }

        switch (ctrl) {
        case AUDIO_FU_CTRL_MUTE:
            if (p_request->wLength != sizeof(audio_control_cur_1_t)) {
                return false;
            }
            mute[channel] = ((audio_control_cur_1_t *)pBuff)->bCur != 0;
            return true;
        case AUDIO_FU_CTRL_VOLUME:
            if (p_request->wLength != sizeof(audio_control_cur_2_t)) {
                return false;
            }
            volume[channel] = ((audio_control_cur_2_t *)pBuff)->bCur;
            return true;
        default:
            return false;
        }
    }

    if (entity == USB_AUDIO_ENTITY_CLOCK_SOURCE && ctrl == AUDIO_CS_CTRL_SAM_FREQ) {
        if (p_request->wLength != sizeof(audio_control_cur_4_t)) {
            return false;
        }

        const uint32_t requested_rate = (uint32_t)((audio_control_cur_4_t *)pBuff)->bCur;
        if (!is_supported_sample_rate(requested_rate)) {
            ESP_LOGW(TAG, "Unsupported USB audio sample rate requested: %lu", (unsigned long)requested_rate);
            return false;
        }

        sample_freq = requested_rate;
        return true;
    }

    return false;
}

bool tud_audio_get_req_ep_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void)rhport;
    (void)p_request;
    return false;
}

bool tud_audio_get_req_itf_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    (void)rhport;
    (void)p_request;
    return false;
}

bool tud_audio_get_req_entity_cb(uint8_t rhport, tusb_control_request_t const *p_request)
{
    const uint8_t channel = TU_U16_LOW(p_request->wValue);
    const uint8_t ctrl = TU_U16_HIGH(p_request->wValue);
    const uint8_t entity = TU_U16_HIGH(p_request->wIndex);

    if (entity == USB_AUDIO_ENTITY_INPUT_TERMINAL && ctrl == AUDIO_TE_CTRL_CONNECTOR) {
        if (p_request->bRequest != AUDIO_CS_REQ_CUR) {
            return false;
        }

        audio_desc_channel_cluster_t cluster = {
            .bNrChannels = USB_AUDIO_CHANNEL_COUNT,
            .bmChannelConfig = AUDIO_CHANNEL_CONFIG_NON_PREDEFINED,
            .iChannelNames = 0,
        };
        return tud_audio_buffer_and_schedule_control_xfer(rhport, p_request, &cluster, sizeof(cluster));
    }

    if (entity == USB_AUDIO_ENTITY_FEATURE_UNIT && channel <= USB_AUDIO_CHANNEL_COUNT) {
        switch (ctrl) {
        case AUDIO_FU_CTRL_MUTE: {
            if (p_request->bRequest != AUDIO_CS_REQ_CUR) {
                return false;
            }

            audio_control_cur_1_t cur_mute = {
                .bCur = mute[channel] ? 1 : 0,
            };
            return tud_audio_buffer_and_schedule_control_xfer(rhport,
                                                              p_request,
                                                              &cur_mute,
                                                              sizeof(cur_mute));
        }
        case AUDIO_FU_CTRL_VOLUME:
            if (p_request->bRequest == AUDIO_CS_REQ_CUR) {
                audio_control_cur_2_t cur_volume = {
                    .bCur = volume[channel],
                };
                return tud_audio_buffer_and_schedule_control_xfer(rhport,
                                                                  p_request,
                                                                  &cur_volume,
                                                                  sizeof(cur_volume));
            }
            if (p_request->bRequest == AUDIO_CS_REQ_RANGE) {
                return tud_audio_buffer_and_schedule_control_xfer(rhport,
                                                                  p_request,
                                                                  &volume_range,
                                                                  sizeof(volume_range));
            }
            return false;
        default:
            return false;
        }
    }

    if (entity == USB_AUDIO_ENTITY_CLOCK_SOURCE) {
        switch (ctrl) {
        case AUDIO_CS_CTRL_SAM_FREQ:
            if (p_request->bRequest == AUDIO_CS_REQ_CUR) {
                audio_control_cur_4_t cur_freq = {
                    .bCur = (int32_t)sample_freq,
                };
                return tud_audio_buffer_and_schedule_control_xfer(rhport,
                                                                  p_request,
                                                                  &cur_freq,
                                                                  sizeof(cur_freq));
            }
            if (p_request->bRequest == AUDIO_CS_REQ_RANGE) {
                return tud_audio_buffer_and_schedule_control_xfer(rhport,
                                                                  p_request,
                                                                  &sample_freq_range,
                                                                  sizeof(sample_freq_range));
            }
            return false;
        case AUDIO_CS_CTRL_CLK_VALID:
            if (p_request->bRequest == AUDIO_CS_REQ_CUR) {
                audio_control_cur_1_t cur_valid = {
                    .bCur = clk_valid,
                };
                return tud_audio_buffer_and_schedule_control_xfer(rhport,
                                                                  p_request,
                                                                  &cur_valid,
                                                                  sizeof(cur_valid));
            }
            return false;
        default:
            return false;
        }
    }

    return false;
}
