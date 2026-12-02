// Raw Remote ID payloads handed from the radio callbacks to the main loop.
//
// The Wi-Fi and Bluetooth callbacks run in the radio driver tasks and must
// return quickly, so they only filter and copy. Decoding happens in loop().
#pragma once

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

enum class Transport : uint8_t {
    BtLegacy,      // Bluetooth 4 legacy advertising (single 25-byte messages)
    BtLongRange,   // Bluetooth 5 extended advertising (message packs, often Coded PHY)
    WifiBeacon,    // Wi-Fi beacon with ODID vendor IE (message pack)
    WifiNan,       // Wi-Fi NAN action frame (message pack); data holds the whole frame
};

const char *transportName(Transport t);

struct RawFrame {
    uint8_t mac[6];
    int8_t rssi;
    Transport transport;
    uint8_t channel;   // Wi-Fi channel, 0 for Bluetooth
    uint16_t len;
    uint8_t data[320];
};

extern QueueHandle_t g_frameQueue;
