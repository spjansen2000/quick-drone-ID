#pragma once
#include <Arduino.h>

// Start Wi-Fi promiscuous capture. With hop=false the radio stays on channel 6.
void wifiScanBegin(bool hop);
// Call from loop(): handles channel hopping.
void wifiScanLoop();
uint8_t wifiScanChannel();

// Diagnostics: all management frames received, and beacons among them.
uint32_t wifiMgmtCount();
uint32_t wifiBeaconCount();
