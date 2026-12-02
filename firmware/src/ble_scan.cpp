// Bluetooth Remote ID receiver using the Bluedroid BLE 5 extended scan API.
//
// Remote ID over Bluetooth is AD type 0x16 (Service Data, 16-bit UUID) with
// UUID 0xFFFA and application code 0x0D, followed by a message counter and:
//  - Bluetooth 4 legacy advertising: one 25-byte message
//  - Bluetooth 5 Long Range (Coded PHY, extended advertising): a message pack
// An extended scan with the 1M and Coded PHY covers both.
#include "ble_scan.h"
#include "frame_queue.h"

#include <esp_bt.h>
#include <esp_bt_main.h>
#include <esp_gap_ble_api.h>
#include <esp32-hal-bt.h>

namespace {

constexpr uint8_t kAdServiceData16 = 0x16;
constexpr uint8_t kOdidUuidLo = 0xFA;  // UUID 0xFFFA, little endian
constexpr uint8_t kOdidUuidHi = 0xFF;
constexpr uint8_t kOdidAppCode = 0x0D;

// Interval and window in units of 0.625 ms. The controller alternates
// between the two PHYs, so each gets its own full window.
esp_ble_ext_scan_params_t s_scanParams = {
    .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
    .filter_policy = BLE_SCAN_FILTER_ALLOW_ALL,
    .scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE,
    .cfg_mask = ESP_BLE_GAP_EXT_SCAN_CFG_UNCODE_MASK | ESP_BLE_GAP_EXT_SCAN_CFG_CODE_MASK,
    .uncoded_cfg = {BLE_SCAN_TYPE_PASSIVE, 0x40, 0x40},
    .coded_cfg = {BLE_SCAN_TYPE_PASSIVE, 0x40, 0x40},
};

volatile uint32_t s_reports = 0;   // every advertising report, Remote ID or not
volatile uint32_t s_coded = 0;     // reports received on the Coded PHY (Long Range)

void handleReport(const esp_ble_gap_ext_adv_reprot_t &r) {
    s_reports++;
    if (r.primary_phy == ESP_BLE_GAP_PHY_CODED) s_coded++;
    if (r.data_status != ESP_BLE_GAP_EXT_ADV_DATA_COMPLETE) return;

    const uint8_t *adv = r.adv_data;
    size_t len = r.adv_data_len;
    size_t pos = 0;
    while (pos + 1 < len) {
        uint8_t fieldLen = adv[pos];  // includes the type byte
        if (fieldLen == 0 || pos + 1 + fieldLen > len) return;
        const uint8_t *field = adv + pos + 1;
        // type(1) + UUID(2) + app code(1) + counter(1) + message(>=25)
        if (field[0] == kAdServiceData16 && fieldLen >= 1 + 2 + 1 + 1 + 25 &&
            field[1] == kOdidUuidLo && field[2] == kOdidUuidHi && field[3] == kOdidAppCode) {
            RawFrame f;
            size_t payloadLen = fieldLen - 5;
            if (payloadLen > sizeof(f.data)) return;
            memcpy(f.mac, r.addr, 6);
            f.rssi = r.rssi;
            bool legacy = (r.event_type & ESP_BLE_GAP_SET_EXT_ADV_PROP_LEGACY) != 0;
            f.transport = legacy ? Transport::BtLegacy : Transport::BtLongRange;
            f.channel = 0;
            f.len = (uint16_t)payloadLen;
            memcpy(f.data, field + 5, payloadLen);
            xQueueSend(g_frameQueue, &f, 0);
            return;
        }
        pos += 1 + fieldLen;
    }
}

void gapCallback(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
    switch (event) {
    case ESP_GAP_BLE_SET_EXT_SCAN_PARAMS_COMPLETE_EVT:
        if (param->set_ext_scan_params.status == ESP_BT_STATUS_SUCCESS) {
            esp_ble_gap_start_ext_scan(0, 0);  // scan forever
        } else {
            Serial.printf("[ble] set scan params failed: %d\n", param->set_ext_scan_params.status);
        }
        break;
    case ESP_GAP_BLE_EXT_SCAN_START_COMPLETE_EVT:
        Serial.printf("[ble] extended scan %s (1M + Coded PHY)\n",
                      param->ext_scan_start.status == ESP_BT_STATUS_SUCCESS ? "running" : "FAILED");
        break;
    case ESP_GAP_BLE_EXT_ADV_REPORT_EVT:
        handleReport(param->ext_adv_report.params);
        break;
    default:
        break;
    }
}

}  // namespace

uint32_t bleReportCount() { return s_reports; }
uint32_t bleCodedCount() { return s_coded; }

bool bleScanBegin() {
    if (!btStarted() && !btStart()) {
        Serial.println("[ble] controller start failed");
        return false;
    }
    if (esp_bluedroid_get_status() == ESP_BLUEDROID_STATUS_UNINITIALIZED &&
        esp_bluedroid_init() != ESP_OK) {
        Serial.println("[ble] bluedroid init failed");
        return false;
    }
    if (esp_bluedroid_get_status() != ESP_BLUEDROID_STATUS_ENABLED &&
        esp_bluedroid_enable() != ESP_OK) {
        Serial.println("[ble] bluedroid enable failed");
        return false;
    }
    if (esp_ble_gap_register_callback(gapCallback) != ESP_OK) {
        Serial.println("[ble] gap callback registration failed");
        return false;
    }
    // Scanning starts from the callback once the parameters are accepted.
    return esp_ble_gap_set_ext_scan_params(&s_scanParams) == ESP_OK;
}
