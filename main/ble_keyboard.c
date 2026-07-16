#include "ble_keyboard.h"

#include <string.h>
#include "esp_bt.h"
#include "esp_hidd.h"
#include "esp_log.h"
#include "host/ble_gap.h"
#include "host/ble_hs.h"
#include "host/ble_hs_adv.h"
#include "host/ble_sm.h"
#include "host/ble_store.h"
#include "host/util/util.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "nvs_flash.h"
#include "services/gap/ble_svc_gap.h"
#include "store/config/ble_store_config.h"

static const char *TAG = "ble_keyboard";

extern void ble_store_config_init(void);

#define BLE_KEYBOARD_NAME "Bealux KeyCode"
#define BLE_KEYBOARD_REPORT_ID 1
#define BLE_HID_SERVICE_UUID 0x1812
#define BLE_ADV_MIN_INTERVAL_MS 30
#define BLE_ADV_MAX_INTERVAL_MS 50

static esp_hidd_dev_t *hid_dev;
static bool initialized;
static volatile bool connected;
static uint8_t own_addr_type = BLE_OWN_ADDR_PUBLIC;
static ble_uuid16_t hid_service_uuid = BLE_UUID16_INIT(BLE_HID_SERVICE_UUID);
static struct ble_hs_adv_fields adv_fields;

static int ble_keyboard_gap_event(struct ble_gap_event *event, void *arg);

static const uint8_t keyboard_report_map[] = {
    0x05, 0x01,        /* Usage Page (Generic Desktop) */
    0x09, 0x06,        /* Usage (Keyboard) */
    0xA1, 0x01,        /* Collection (Application) */
    0x85, BLE_KEYBOARD_REPORT_ID,
    0x05, 0x07,        /* Usage Page (Keyboard/Keypad) */
    0x19, 0xE0,        /* Usage Minimum (Left Control) */
    0x29, 0xE7,        /* Usage Maximum (Right GUI) */
    0x15, 0x00,        /* Logical Minimum (0) */
    0x25, 0x01,        /* Logical Maximum (1) */
    0x75, 0x01,        /* Report Size (1) */
    0x95, 0x08,        /* Report Count (8) */
    0x81, 0x02,        /* Input (Data, Variable, Absolute) */
    0x95, 0x01,        /* Report Count (1) */
    0x75, 0x08,        /* Report Size (8) */
    0x81, 0x03,        /* Input (Constant) */
    0x95, 0x05,        /* Report Count (5) */
    0x75, 0x01,        /* Report Size (1) */
    0x05, 0x08,        /* Usage Page (LEDs) */
    0x19, 0x01,        /* Usage Minimum (Num Lock) */
    0x29, 0x05,        /* Usage Maximum (Kana) */
    0x91, 0x02,        /* Output (Data, Variable, Absolute) */
    0x95, 0x01,        /* Report Count (1) */
    0x75, 0x03,        /* Report Size (3) */
    0x91, 0x03,        /* Output (Constant) */
    0x95, 0x06,        /* Report Count (6) */
    0x75, 0x08,        /* Report Size (8) */
    0x15, 0x00,        /* Logical Minimum (0) */
    0x25, 0x65,        /* Logical Maximum (101) */
    0x05, 0x07,        /* Usage Page (Keyboard/Keypad) */
    0x19, 0x00,        /* Usage Minimum (0) */
    0x29, 0x65,        /* Usage Maximum (101) */
    0x81, 0x00,        /* Input (Data, Array, Absolute) */
    0xC0,              /* End Collection */
};

static esp_hid_raw_report_map_t report_maps[] = {
    {
        .data = keyboard_report_map,
        .len = sizeof(keyboard_report_map),
    },
};

static esp_hid_device_config_t hid_config = {
    .vendor_id = 0x303A,
    .product_id = 0x4013,
    .version = 0x0100,
    .device_name = BLE_KEYBOARD_NAME,
    .manufacturer_name = "VibeCoding",
    .serial_number = "VKBD-BLE-0001",
    .report_maps = report_maps,
    .report_maps_len = 1,
};

static esp_err_t ble_keyboard_nvs_init(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    return ret;
}

static void ble_keyboard_configure_advertising(void)
{
    memset(&adv_fields, 0, sizeof(adv_fields));
    adv_fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    adv_fields.appearance = ESP_HID_APPEARANCE_KEYBOARD;
    adv_fields.appearance_is_present = 1;
    adv_fields.name = (uint8_t *)BLE_KEYBOARD_NAME;
    adv_fields.name_len = strlen(BLE_KEYBOARD_NAME);
    adv_fields.name_is_complete = 1;
    adv_fields.uuids16 = &hid_service_uuid;
    adv_fields.num_uuids16 = 1;
    adv_fields.uuids16_is_complete = 1;

    ble_hs_cfg.sm_io_cap = BLE_SM_IO_CAP_NO_IO;
    ble_hs_cfg.sm_bonding = 1;
    ble_hs_cfg.sm_mitm = 0;
    ble_hs_cfg.sm_sc = 1;
    ble_hs_cfg.sm_our_key_dist = BLE_SM_PAIR_KEY_DIST_ID | BLE_SM_PAIR_KEY_DIST_ENC;
    ble_hs_cfg.sm_their_key_dist = BLE_SM_PAIR_KEY_DIST_ID | BLE_SM_PAIR_KEY_DIST_ENC;
}

static esp_err_t ble_keyboard_start_advertising(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGW(TAG, "BLE address init failed: %d", rc);
        return ESP_FAIL;
    }

    rc = ble_hs_id_infer_auto(0, &own_addr_type);
    if (rc != 0) {
        ESP_LOGW(TAG, "BLE address type infer failed: %d", rc);
        return ESP_FAIL;
    }

    rc = ble_gap_adv_set_fields(&adv_fields);
    if (rc != 0) {
        ESP_LOGW(TAG, "BLE advertising fields failed: %d", rc);
        return ESP_FAIL;
    }

    struct ble_gap_adv_params adv_params = {0};
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    adv_params.itvl_min = BLE_GAP_ADV_ITVL_MS(BLE_ADV_MIN_INTERVAL_MS);
    adv_params.itvl_max = BLE_GAP_ADV_ITVL_MS(BLE_ADV_MAX_INTERVAL_MS);

    rc = ble_gap_adv_start(own_addr_type, NULL, BLE_HS_FOREVER,
                           &adv_params, ble_keyboard_gap_event, NULL);
    if (rc != 0) {
        ESP_LOGW(TAG, "BLE advertising start failed: %d", rc);
        return ESP_FAIL;
    }

    ESP_LOGI(TAG, "BLE keyboard advertising as \"%s\"", BLE_KEYBOARD_NAME);
    return ESP_OK;
}

static int ble_keyboard_gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;

    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status != 0) {
            ESP_LOGW(TAG, "BLE connect failed: status=%d", event->connect.status);
            (void)ble_keyboard_start_advertising();
        }
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        if (!connected) {
            ESP_LOGI(TAG, "BLE advertising completed; restarting");
            (void)ble_keyboard_start_advertising();
        }
        return 0;

    case BLE_GAP_EVENT_REPEAT_PAIRING: {
        struct ble_gap_conn_desc desc;
        const int rc = ble_gap_conn_find(event->repeat_pairing.conn_handle, &desc);
        if (rc == 0) {
            ble_store_util_delete_peer(&desc.peer_id_addr);
        }
        return BLE_GAP_REPEAT_PAIRING_RETRY;
    }

    default:
        return 0;
    }
}

static void ble_keyboard_host_task(void *param)
{
    (void)param;
    ESP_LOGI(TAG, "BLE host task started");
    nimble_port_run();
    nimble_port_freertos_deinit();
}

static void ble_keyboard_hidd_event(void *handler_args,
                                    esp_event_base_t base,
                                    int32_t id,
                                    void *event_data)
{
    (void)handler_args;
    (void)base;

    const esp_hidd_event_t event = (esp_hidd_event_t)id;
    esp_hidd_event_data_t *param = (esp_hidd_event_data_t *)event_data;

    switch (event) {
    case ESP_HIDD_START_EVENT:
        ESP_LOGI(TAG, "BLE HID started");
        (void)ble_keyboard_start_advertising();
        break;

    case ESP_HIDD_CONNECT_EVENT:
        connected = true;
        ESP_LOGI(TAG, "BLE keyboard connected");
        break;

    case ESP_HIDD_DISCONNECT_EVENT:
        connected = false;
        ESP_LOGI(TAG, "BLE keyboard disconnected: reason=%d",
                 param != NULL ? param->disconnect.reason : 0);
        (void)ble_keyboard_start_advertising();
        break;

    case ESP_HIDD_OUTPUT_EVENT:
        ESP_LOGD(TAG, "BLE HID output report: id=%u len=%u",
                 param != NULL ? (unsigned)param->output.report_id : 0,
                 param != NULL ? (unsigned)param->output.length : 0);
        break;

    default:
        break;
    }
}

esp_err_t ble_keyboard_init(void)
{
    if (initialized) {
        return ESP_OK;
    }

    ESP_ERROR_CHECK(ble_keyboard_nvs_init());

    esp_err_t ret = nimble_port_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ble_keyboard_configure_advertising();
    int rc = ble_svc_gap_device_name_set(BLE_KEYBOARD_NAME);
    if (rc != 0) {
        ESP_LOGE(TAG, "BLE GAP name set failed: %d", rc);
        return ESP_FAIL;
    }

    ret = esp_hidd_dev_init(&hid_config,
                            ESP_HID_TRANSPORT_BLE,
                            ble_keyboard_hidd_event,
                            &hid_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "BLE HID init failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ble_store_config_init();
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    nimble_port_freertos_init(ble_keyboard_host_task);
    initialized = true;
    ESP_LOGI(TAG, "BLE HID keyboard ready");
    return ESP_OK;
}

void ble_keyboard_task(const keyboard_hid_report_t *report, bool report_changed)
{
    if (!initialized || !connected || !report_changed || report == NULL || hid_dev == NULL) {
        return;
    }

    uint8_t ble_report[8] = {
        report->modifier,
        0,
        report->keycode[0],
        report->keycode[1],
        report->keycode[2],
        report->keycode[3],
        report->keycode[4],
        report->keycode[5],
    };

    const esp_err_t ret = esp_hidd_dev_input_set(hid_dev,
                                                 0,
                                                 BLE_KEYBOARD_REPORT_ID,
                                                 ble_report,
                                                 sizeof(ble_report));
    if (ret != ESP_OK) {
        ESP_LOGD(TAG, "BLE keyboard report skipped: %s", esp_err_to_name(ret));
    }
}

bool ble_keyboard_is_connected(void)
{
    return connected;
}
