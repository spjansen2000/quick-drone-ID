// Quick Drone ID - Open Drone ID (Remote ID) detector for the ESP32-S3.
//
// Listens on Wi-Fi (beacon + NAN) and Bluetooth (BT4 legacy + BT5 Long Range)
// at the same time and prints the drones it decodes to the serial port.
#include <Arduino.h>

#include "beacon.h"
#include "ble_scan.h"
#include "drones.h"
#include "frame_queue.h"
#include "wifi_scan.h"

// Set to false to stay on channel 6 (NAN) instead of hopping 1-13.
constexpr bool kWifiChannelHopping = true;
constexpr uint32_t kReportIntervalMs = 2000;   // human-readable report
constexpr uint32_t kJsonIntervalMs = 1000;     // JSON lines for web/index.html
constexpr uint32_t kActiveWindowMs = 10000;    // beacon blinks while a drone was heard this recently

QueueHandle_t g_frameQueue = nullptr;

namespace {
uint32_t s_lastReport = 0;
uint32_t s_received = 0;
uint32_t s_decoded = 0;
}  // namespace

void setup() {
    Serial.begin(115200);
    delay(1500);  // give the serial monitor a moment to attach
    Serial.println();
    Serial.println("Quick Drone ID - Open Drone ID detector");

    g_frameQueue = xQueueCreate(16, sizeof(RawFrame));
    beaconBegin();

    wifiScanBegin(kWifiChannelHopping);
    Serial.printf("[wifi] promiscuous capture started (%s)\n",
                  kWifiChannelHopping ? "hopping, favouring ch6" : "fixed on ch6");

    if (!bleScanBegin()) Serial.println("[ble] Bluetooth scan NOT running");
}

void loop() {
    RawFrame f;
    while (xQueueReceive(g_frameQueue, &f, 0) == pdTRUE) {
        s_received++;
        bool isNew = false;
        Drone *d = dronesHandleFrame(f, &isNew);
        if (!d) continue;
        s_decoded++;
        if (isNew) {
            Serial.print("[new] ");
            dronesPrintShort(*d);
        }
    }

    wifiScanLoop();

    // Machine-readable state for the web interface, once a second.
    static uint32_t lastJson = 0;
    if (millis() - lastJson >= kJsonIntervalMs) {
        lastJson = millis();
        dronesExpire();
        dronesPrintJson();
        Serial.printf("{\"type\":\"status\",\"uptime_s\":%lu,\"frames\":%lu,\"decoded\":%lu,"
                      "\"wifi_ch\":%u,\"active\":%u,\"heap\":%u,"
                      "\"ble_adv\":%lu,\"ble_coded\":%lu,\"wifi_mgmt\":%lu,\"wifi_beacons\":%lu}\n",
                      (unsigned long)(millis() / 1000), (unsigned long)s_received,
                      (unsigned long)s_decoded, wifiScanChannel(),
                      (unsigned)dronesActiveCount(kActiveWindowMs), (unsigned)ESP.getFreeHeap(),
                      (unsigned long)bleReportCount(), (unsigned long)bleCodedCount(),
                      (unsigned long)wifiMgmtCount(), (unsigned long)wifiBeaconCount());
    }

    beaconUpdate(dronesActiveCount(kActiveWindowMs) > 0);

    if (millis() - s_lastReport >= kReportIntervalMs) {
        s_lastReport = millis();
        dronesPrintReport();
        static uint32_t lastStatus = 0;
        if (millis() - lastStatus >= 30000) {
            lastStatus = millis();
            Serial.printf("[status] uptime %lu s, %lu Remote ID frames, %lu decoded, free heap %u | "
                          "radio: BLE adv %lu (coded %lu), Wi-Fi mgmt %lu (beacons %lu)\n",
                          (unsigned long)(millis() / 1000), (unsigned long)s_received,
                          (unsigned long)s_decoded, (unsigned)ESP.getFreeHeap(),
                          (unsigned long)bleReportCount(), (unsigned long)bleCodedCount(),
                          (unsigned long)wifiMgmtCount(), (unsigned long)wifiBeaconCount());
        }
    }
    delay(5);
}
