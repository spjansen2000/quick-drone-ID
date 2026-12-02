// Table of drones seen recently, keyed by transmitter MAC address.
#pragma once

#include "frame_queue.h"
#include "opendroneid.h"

struct Drone {
    bool used;
    uint8_t mac[6];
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
void dronesPrintReport();
// One JSON object per line ({"type":"drone",...}) for the web interface.
void dronesPrintJson();
void dronesPrintShort(const Drone &d);
