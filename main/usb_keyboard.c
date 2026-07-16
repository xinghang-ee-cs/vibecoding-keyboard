#include "usb_keyboard.h"

#include <string.h>
#define USB_VERBOSE_PHY_LOG 0
#if USB_VERBOSE_PHY_LOG
#include "esp_efuse.h"
#include "esp_efuse_table.h"
#include "sdkconfig.h"
#include "soc/rtc_cntl_struct.h"
#include "soc/usb_wrap_struct.h"
#endif
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tinyusb.h"
#include "tinyusb_default_config.h"
#include "class/hid/hid_device.h"
#include "usb_audio.h"
#include "usb_audio_descriptors.h"

static const char *TAG = "vibekeyboard_usb";

#define USB_VID 0x303A
#define USB_PID 0x4012
#define USB_BCD_DEVICE 0x0103
#define HID_EP_SIZE 8
#define HID_EP_IN 0x81
#define AUDIO_EP_IN 0x82
#define USB_DESC_TOTAL_LEN (TUD_CONFIG_DESC_LEN + TUD_HID_DESC_LEN + VIBE_AUDIO_MIC_ONE_CH_DESC_LEN)
#define USB_STATE_HEARTBEAT_MS 30000

enum {
    ITF_NUM_HID = 0,
    ITF_NUM_AUDIO_CONTROL,
    ITF_NUM_AUDIO_STREAMING,
    ITF_NUM_TOTAL,
};

static const tusb_desc_device_t device_descriptor = {
    .bLength = sizeof(device_descriptor),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = USB_VID,
    .idProduct = USB_PID,
    .bcdDevice = USB_BCD_DEVICE,
    .iManufacturer = 1,
    .iProduct = 2,
    .iSerialNumber = 3,
    .bNumConfigurations = 1,
};

static const uint8_t hid_report_descriptor[] = {
    TUD_HID_REPORT_DESC_KEYBOARD(),
};

static const char *hid_string_descriptor[] = {
    (char[]){0x09, 0x04},
    "VibeCoding",
    "VibeCoding Keyboard Mic",
    "VKBDMIC0002",
    "Keyboard Interface",
    "VibeCoding Microphone",
};

static const uint8_t hid_configuration_descriptor[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_NUM_TOTAL, 0, USB_DESC_TOTAL_LEN, TUSB_DESC_CONFIG_ATT_REMOTE_WAKEUP, 100),
    TUD_HID_DESCRIPTOR(ITF_NUM_HID, 4, HID_ITF_PROTOCOL_KEYBOARD, sizeof(hid_report_descriptor), HID_EP_IN, HID_EP_SIZE, 10),
    VIBE_AUDIO_MIC_ONE_CH_DESCRIPTOR(ITF_NUM_AUDIO_CONTROL,
                                     5,
                                     CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX,
                                     CFG_TUD_AUDIO_FUNC_1_N_BYTES_PER_SAMPLE_TX * 8,
                                     AUDIO_EP_IN,
                                     CFG_TUD_AUDIO_EP_SZ_IN),
};

static bool last_connected;
static bool last_mounted;
static bool last_suspended;
static bool last_hid_ready;
static bool last_audio_mounted;
static bool last_audio_streaming;
static bool usb_state_logged;
static bool initial_report_pending = true;
static TickType_t last_state_log_tick;

#define REPORT_QUEUE_DEPTH 8

static keyboard_hid_report_t report_queue[REPORT_QUEUE_DEPTH];
static size_t report_queue_head;
static size_t report_queue_tail;
static size_t report_queue_count;

static bool report_equal(const keyboard_hid_report_t *a, const keyboard_hid_report_t *b)
{
    return memcmp(a, b, sizeof(*a)) == 0;
}

static void enqueue_report(const keyboard_hid_report_t *report)
{
    if (report_queue_count > 0) {
        const size_t last_index = (report_queue_tail + REPORT_QUEUE_DEPTH - 1) % REPORT_QUEUE_DEPTH;
        if (report_equal(&report_queue[last_index], report)) {
            return;
        }
    }

    if (report_queue_count == REPORT_QUEUE_DEPTH) {
        report_queue_head = (report_queue_head + 1) % REPORT_QUEUE_DEPTH;
        report_queue_count--;
        ESP_LOGW(TAG, "HID report queue overflow; dropped oldest report");
    }

    report_queue[report_queue_tail] = *report;
    report_queue_tail = (report_queue_tail + 1) % REPORT_QUEUE_DEPTH;
    report_queue_count++;
}

static bool dequeue_report(keyboard_hid_report_t *report)
{
    if (report_queue_count == 0) {
        return false;
    }

    *report = report_queue[report_queue_head];
    report_queue_head = (report_queue_head + 1) % REPORT_QUEUE_DEPTH;
    report_queue_count--;
    return true;
}

static void requeue_report_front(const keyboard_hid_report_t *report)
{
    if (report_queue_count == REPORT_QUEUE_DEPTH) {
        ESP_LOGW(TAG, "HID report queue is full; cannot restore failed report");
        return;
    }

    report_queue_head = (report_queue_head + REPORT_QUEUE_DEPTH - 1) % REPORT_QUEUE_DEPTH;
    report_queue[report_queue_head] = *report;
    report_queue_count++;
}

static void force_usb_attach_pulse(void)
{
    ESP_LOGI(TAG, "Forcing USB soft reconnect so the host starts a fresh enumeration");
    tud_disconnect();
    vTaskDelay(pdMS_TO_TICKS(250));
    tud_connect();
    vTaskDelay(pdMS_TO_TICKS(50));
}

#if USB_VERBOSE_PHY_LOG
static void log_usb_phy_state(const char *phase)
{
    const bool efuse_usb_phy_sel = esp_efuse_read_field_bit(ESP_EFUSE_USB_PHY_SEL);
    const bool efuse_dis_usb_otg = esp_efuse_read_field_bit(ESP_EFUSE_DIS_USB_OTG);
    const bool efuse_dis_usb_serial_jtag = esp_efuse_read_field_bit(ESP_EFUSE_DIS_USB_SERIAL_JTAG);

    ESP_LOGI(TAG, "[%s] eFuse USB_PHY_SEL=%d (1=internal PHY to USB-OTG), DIS_USB_OTG=%d, DIS_USB_SERIAL_JTAG=%d",
             phase, efuse_usb_phy_sel, efuse_dis_usb_otg, efuse_dis_usb_serial_jtag);
    ESP_LOGI(TAG, "[%s] RTC USB mux: sw_hw_usb_phy_sel=%d, sw_usb_phy_sel=%d (1=internal PHY to USB-OTG)",
             phase, RTCCNTL.usb_conf.sw_hw_usb_phy_sel, RTCCNTL.usb_conf.sw_usb_phy_sel);
    ESP_LOGI(TAG, "[%s] USB_WRAP: phy_sel=%d (0=internal), pad_enable=%d, pull_override=%d, dp_pu=%d, dp_pd=%d, dm_pu=%d, dm_pd=%d",
             phase,
             USB_WRAP.otg_conf.phy_sel,
             USB_WRAP.otg_conf.pad_enable,
             USB_WRAP.otg_conf.pad_pull_override,
             USB_WRAP.otg_conf.dp_pullup,
             USB_WRAP.otg_conf.dp_pulldown,
             USB_WRAP.otg_conf.dm_pullup,
             USB_WRAP.otg_conf.dm_pulldown);

#ifdef CONFIG_USJ_ENABLE_USB_SERIAL_JTAG
    const int cfg_usj_enabled = 1;
#else
    const int cfg_usj_enabled = 0;
#endif
#ifdef CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
    const int cfg_secondary_usj = 1;
#else
    const int cfg_secondary_usj = 0;
#endif
    ESP_LOGI(TAG, "[%s] sdkconfig: USJ_ENABLE=%d, SECONDARY_USB_SERIAL_JTAG=%d, TINYUSB_DEBUG=%d",
             phase, cfg_usj_enabled, cfg_secondary_usj, CONFIG_TINYUSB_DEBUG_LEVEL);
}
#endif

uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance)
{
    (void)instance;
    return hid_report_descriptor;
}

static void tinyusb_device_event_handler(tinyusb_event_t *event, void *arg)
{
    (void)arg;

    switch (event->id) {
    case TINYUSB_EVENT_ATTACHED:
        initial_report_pending = true;
        ESP_LOGI(TAG, "USB host configured the composite device on port %u", event->rhport);
        break;
    case TINYUSB_EVENT_DETACHED:
        initial_report_pending = true;
        ESP_LOGW(TAG, "USB host detached the composite device on port %u", event->rhport);
        break;
#ifdef CONFIG_TINYUSB_SUSPEND_CALLBACK
    case TINYUSB_EVENT_SUSPENDED:
        ESP_LOGW(TAG, "USB bus suspended on port %u, remote_wakeup=%d",
                 event->rhport, event->suspended.remote_wakeup);
        break;
#endif
#ifdef CONFIG_TINYUSB_RESUME_CALLBACK
    case TINYUSB_EVENT_RESUMED:
        ESP_LOGI(TAG, "USB bus resumed on port %u", event->rhport);
        break;
#endif
    default:
        ESP_LOGI(TAG, "USB event %d on port %u", event->id, event->rhport);
        break;
    }
}

uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type,
                               uint8_t *buffer, uint16_t reqlen)
{
    (void)instance;
    (void)report_id;
    (void)report_type;
    (void)buffer;
    (void)reqlen;

    return 0;
}

void tud_hid_set_report_cb(uint8_t instance, uint8_t report_id, hid_report_type_t report_type,
                           uint8_t const *buffer, uint16_t bufsize)
{
    (void)instance;
    (void)report_id;
    (void)report_type;
    (void)buffer;
    (void)bufsize;
}

esp_err_t vibekeyboard_usb_init(void)
{
    ESP_LOGI(TAG, "Initializing USB HID keyboard + UAC2 microphone");
#if USB_VERBOSE_PHY_LOG
    log_usb_phy_state("before TinyUSB");
#endif

    tinyusb_config_t tusb_cfg = TINYUSB_DEFAULT_CONFIG(tinyusb_device_event_handler);
    tusb_cfg.descriptor.device = &device_descriptor;
    tusb_cfg.descriptor.full_speed_config = hid_configuration_descriptor;
    tusb_cfg.descriptor.string = hid_string_descriptor;
    tusb_cfg.descriptor.string_count = sizeof(hid_string_descriptor) / sizeof(hid_string_descriptor[0]);
#if (TUD_OPT_HIGH_SPEED)
    tusb_cfg.descriptor.high_speed_config = hid_configuration_descriptor;
#endif

    esp_err_t ret = tinyusb_driver_install(&tusb_cfg);
    if (ret != ESP_OK) {
        return ret;
    }

    ret = vibekeyboard_usb_audio_init();
    if (ret != ESP_OK) {
        return ret;
    }

    ESP_LOGI(TAG, "USB composite device ready; waiting for host enumeration");
#if USB_VERBOSE_PHY_LOG
    log_usb_phy_state("after TinyUSB");
#endif
    force_usb_attach_pulse();
#if USB_VERBOSE_PHY_LOG
    log_usb_phy_state("after attach pulse");
#endif
    return ESP_OK;
}

void vibekeyboard_usb_task(const keyboard_hid_report_t *report, bool report_changed)
{
    if (report == NULL) {
        return;
    }

    const bool connected = tud_connected();
    const bool mounted = tud_mounted();
    const bool suspended = tud_suspended();
    const bool hid_ready = tud_hid_ready();
    const bool audio_mounted = vibekeyboard_usb_audio_is_mounted();
    const bool audio_streaming = vibekeyboard_usb_audio_is_streaming();
    const TickType_t now = xTaskGetTickCount();
    const bool state_changed = !usb_state_logged ||
                               connected != last_connected ||
                               mounted != last_mounted ||
                               suspended != last_suspended ||
                               hid_ready != last_hid_ready ||
                               audio_mounted != last_audio_mounted ||
                               audio_streaming != last_audio_streaming;
    const bool heartbeat_due = usb_state_logged &&
                               (now - last_state_log_tick) >= pdMS_TO_TICKS(USB_STATE_HEARTBEAT_MS);

    if (state_changed || heartbeat_due) {
        ESP_LOGI(TAG, "USB state: connected=%d, mounted=%d, suspended=%d, hid_ready=%d, audio_mounted=%d, audio_streaming=%d",
                 connected, mounted, suspended, hid_ready, audio_mounted, audio_streaming);
        last_connected = connected;
        last_mounted = mounted;
        last_suspended = suspended;
        last_hid_ready = hid_ready;
        last_audio_mounted = audio_mounted;
        last_audio_streaming = audio_streaming;
        usb_state_logged = true;
        last_state_log_tick = now;
    }

    if (initial_report_pending) {
        const keyboard_hid_report_t empty_report = {0};
        enqueue_report(&empty_report);
        initial_report_pending = false;
    }

    if (report_changed) {
        enqueue_report(report);
    }

    if (mounted && hid_ready && report_queue_count > 0) {
        keyboard_hid_report_t next_report;
        if (dequeue_report(&next_report)) {
            if (!tud_hid_keyboard_report(0, next_report.modifier, next_report.keycode)) {
                requeue_report_front(&next_report);
            }
        }
    }

}

bool vibekeyboard_usb_is_mounted(void)
{
    return tud_mounted();
}
