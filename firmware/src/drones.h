// Table of drones seen recently. A drone is matched on its UAS ID when the
// payload carries one, otherwise on the transmitter MAC address, so a drone that
// rotates its MAC or transmits on Bluetooth and Wi-Fi stays one entry.
#pragma once

#include "frame_queue.h"
#include "opendroneid.h"

struct Drone {
    bool used;
    uint8_t mac[6];       // first MAC heard: stable key for the web interface
    uint8_t lastMac[6];   // most recent MAC (random BLE addresses can rotate)
    Transport transport;
    int8_t rssi;
    uint8_t channel;
    uint32_t firstSeen;   // millis()
    uint32_t lastSeen;    // millis()
    uint32_t messages;    // payloads decoded successfully
    ODID_UAS_Data uas;    // accumulated: each field keeps its last valid value
};

constexpr size_t kMaxDrones = 16;
constexpr uint32_t kDroneTimeoutMs = 60000;

// Decode one queued payload into the table. Returns the drone it updated, or
// nullptr if the payload was not valid Open Drone ID.
Drone *dronesHandleFrame(const RawFrame &f, bool *isNew);
void dronesExpire();
// Number of drones heard within the last withinMs milliseconds.
size_t dronesActiveCount(uint32_t withinMs);
void dronesPrintReport();
// One JSON object per line ({"type":"drone",...}) for the web interface.
void dronesPrintJson();
void dronesPrintShort(const Drone &d);
