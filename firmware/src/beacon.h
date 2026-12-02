// Detection beacon on the board's RGB LED (WS2812).
//  - drone active: red double strobe every second, like an aircraft anti-collision light
//  - idle: short dim green blink every 3 seconds, to show the detector is running
#pragma once
#include <Arduino.h>

// Most ESP32-S3 N16R8 DevKitC boards have the RGB LED on GPIO48, some newer
// revisions on GPIO38. Override with -DBEACON_LED_PIN=38 in platformio.ini.
#ifndef BEACON_LED_PIN
#define BEACON_LED_PIN 48
#endif

void beaconBegin();
// Call often from loop(). active = at least one drone heard recently.
void beaconUpdate(bool active);
