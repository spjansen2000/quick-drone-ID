#include "drones.h"

namespace {

Drone s_drones[kMaxDrones];

const char *idTypeName(ODID_idtype_t t) {
    switch (t) {
    case ODID_IDTYPE_SERIAL_NUMBER: return "serial";
    case ODID_IDTYPE_CAA_REGISTRATION_ID: return "CAA reg";
    case ODID_IDTYPE_UTM_ASSIGNED_UUID: return "UTM UUID";
    case ODID_IDTYPE_SPECIFIC_SESSION_ID: return "session";
    default: return "none";
    }
}

bool sameUasId(const ODID_UAS_Data &a, const ODID_UAS_Data &b) {
    for (int i = 0; i < ODID_BASIC_ID_MAX_MESSAGES; i++) {
        if (!b.BasicIDValid[i] || b.BasicID[i].UASID[0] == 0) continue;
        for (int j = 0; j < ODID_BASIC_ID_MAX_MESSAGES; j++) {
            if (a.BasicIDValid[j] && a.BasicID[j].IDType == b.BasicID[i].IDType &&
                strncmp(a.BasicID[j].UASID, b.BasicID[i].UASID, ODID_ID_SIZE) == 0)
                return true;
        }
    }
    return false;
}

Drone *findOrCreate(const uint8_t *mac, const ODID_UAS_Data &incoming, bool *isNew) {
    *isNew = false;
    // 1. Same UAS ID: the strongest match, survives MAC rotation and transport changes.
    for (auto &d : s_drones) {
        if (d.used && sameUasId(d.uas, incoming)) return &d;
    }
    // 2. Same transmitter address.
    Drone *freeSlot = nullptr;
    Drone *oldest = nullptr;
    for (auto &d : s_drones) {
        if (d.used && (memcmp(d.mac, mac, 6) == 0 || memcmp(d.lastMac, mac, 6) == 0)) return &d;
        if (!d.used && !freeSlot) freeSlot = &d;
        if (d.used && (!oldest || d.lastSeen < oldest->lastSeen)) oldest = &d;
    }
    Drone *d = freeSlot ? freeSlot : oldest;  // table full: reuse the stalest entry
    memset(d, 0, sizeof(*d));
    d->used = true;
    memcpy(d->mac, mac, 6);
    odid_initUasData(&d->uas);
    d->firstSeen = millis();
    *isNew = true;
    return d;
}

// A message pack is: header(1) + single message size(1) + count(1) + count * 25 bytes.
bool decodePack(ODID_UAS_Data *uas, const uint8_t *data, size_t len) {
    if (len < 3 || (data[0] >> 4) != ODID_MESSAGETYPE_PACKED) return false;
    if (data[1] != ODID_MESSAGE_SIZE || data[2] == 0 || data[2] > ODID_PACK_MAX_MESSAGES) return false;
    if (len < 3 + (size_t)data[2] * ODID_MESSAGE_SIZE) return false;
    return decodeMessagePack(uas, reinterpret_cast<const ODID_MessagePack_encoded *>(data)) == ODID_SUCCESS;
}

bool decodeSingleOrPack(ODID_UAS_Data *uas, const uint8_t *data, size_t len) {
    if (len < ODID_MESSAGE_SIZE) return false;
    if ((data[0] >> 4) == ODID_MESSAGETYPE_PACKED) return decodePack(uas, data, len);
    return decodeOpenDroneID(uas, data) != ODID_MESSAGETYPE_INVALID;
}

// Copy every valid part of src into dst, keeping what dst already had otherwise.
void mergeUas(ODID_UAS_Data *dst, const ODID_UAS_Data *src) {
    for (int i = 0; i < ODID_BASIC_ID_MAX_MESSAGES; i++) {
        if (!src->BasicIDValid[i]) continue;
        // Keep one slot per ID type, like decodeOpenDroneID does.
        for (int j = 0; j < ODID_BASIC_ID_MAX_MESSAGES; j++) {
            if (!dst->BasicIDValid[j] || dst->BasicID[j].IDType == src->BasicID[i].IDType) {
                dst->BasicID[j] = src->BasicID[i];
                dst->BasicIDValid[j] = 1;
                break;
            }
        }
    }
    if (src->LocationValid) { dst->Location = src->Location; dst->LocationValid = 1; }
    for (int i = 0; i < ODID_AUTH_MAX_PAGES; i++) {
        if (src->AuthValid[i]) { dst->Auth[i] = src->Auth[i]; dst->AuthValid[i] = 1; }
    }
    if (src->SelfIDValid) { dst->SelfID = src->SelfID; dst->SelfIDValid = 1; }
    if (src->SystemValid) { dst->System = src->System; dst->SystemValid = 1; }
    if (src->OperatorIDValid) { dst->OperatorID = src->OperatorID; dst->OperatorIDValid = 1; }
}

// Print a C string as a JSON string literal, escaping anything unsafe.
void printJsonString(const char *s) {
    Serial.print('"');
    for (; *s; s++) {
        unsigned char c = (unsigned char)*s;
        if (c == '"' || c == '\\') {
            Serial.print('\\');
            Serial.print((char)c);
        } else if (c < 0x20 || c >= 0x7F) {
            Serial.printf("\\u%04x", c);
        } else {
            Serial.print((char)c);
        }
    }
    Serial.print('"');
}

void printMac(const uint8_t *m) {
    Serial.printf("%02X:%02X:%02X:%02X:%02X:%02X", m[0], m[1], m[2], m[3], m[4], m[5]);
}

}  // namespace

const char *transportName(Transport t) {
    switch (t) {
    case Transport::BtLegacy: return "BT4 legacy";
    case Transport::BtLongRange: return "BT5 long range";
    case Transport::WifiBeacon: return "Wi-Fi beacon";
    case Transport::WifiNan: return "Wi-Fi NAN";
    }
    return "?";
}

Drone *dronesHandleFrame(const RawFrame &f, bool *isNew) {
    // Decode into a scratch copy first so junk frames never create entries.
    static ODID_UAS_Data tmp;
    odid_initUasData(&tmp);
    uint8_t mac[6];
    memcpy(mac, f.mac, 6);

    bool ok = false;
    switch (f.transport) {
    case Transport::BtLegacy:
    case Transport::BtLongRange:
        ok = decodeSingleOrPack(&tmp, f.data, f.len);
        break;
    case Transport::WifiBeacon:
        ok = decodePack(&tmp, f.data, f.len);
        break;
    case Transport::WifiNan:
        ok = odid_wifi_receive_message_pack_nan_action_frame(
                 &tmp, reinterpret_cast<char *>(mac), f.data, f.len) == 0;
        break;
    }
    if (!ok) return nullptr;

    Drone *d = findOrCreate(mac, tmp, isNew);
    mergeUas(&d->uas, &tmp);
    memcpy(d->lastMac, mac, 6);
    d->transport = f.transport;
    d->rssi = f.rssi;
    d->channel = f.channel;
    d->lastSeen = millis();
    d->messages++;
    return d;
}

void dronesExpire() {
    uint32_t now = millis();
    for (auto &d : s_drones) {
        if (d.used && now - d.lastSeen > kDroneTimeoutMs) {
            Serial.print("[gone] ");
            printMac(d.mac);
            Serial.println();
            Serial.printf("{\"type\":\"gone\",\"mac\":\"%02X:%02X:%02X:%02X:%02X:%02X\"}\n",
                          d.mac[0], d.mac[1], d.mac[2], d.mac[3], d.mac[4], d.mac[5]);
            d.used = false;
        }
    }
}

size_t dronesActiveCount(uint32_t withinMs) {
    uint32_t now = millis();
    size_t n = 0;
    for (const auto &d : s_drones) {
        if (d.used && now - d.lastSeen <= withinMs) n++;
    }
    return n;
}

void dronesPrintShort(const Drone &d) {
    printMac(d.mac);
    Serial.printf("  %s", transportName(d.transport));
    if (d.channel) Serial.printf(" ch%u", d.channel);
    Serial.printf("  rssi %d", d.rssi);
    for (int i = 0; i < ODID_BASIC_ID_MAX_MESSAGES; i++) {
        if (d.uas.BasicIDValid[i]) Serial.printf("  id %s", d.uas.BasicID[i].UASID);
    }
    Serial.println();
}

void dronesPrintReport() {
    size_t count = 0;
    for (const auto &d : s_drones) count += d.used;
    if (count == 0) return;

    uint32_t now = millis();
    Serial.printf("\n=== %u drone(s) ===\n", (unsigned)count);
    int n = 0;
    for (const auto &d : s_drones) {
        if (!d.used) continue;
        const ODID_UAS_Data &u = d.uas;
        Serial.printf("[%d] ", ++n);
        printMac(d.mac);
        Serial.printf("  %s", transportName(d.transport));
        if (d.channel) Serial.printf(" ch%u", d.channel);
        Serial.printf("  rssi %d dBm  %lu msgs  last %.1f s ago\n", d.rssi,
                      (unsigned long)d.messages, (now - d.lastSeen) / 1000.0f);

        for (int i = 0; i < ODID_BASIC_ID_MAX_MESSAGES; i++) {
            if (u.BasicIDValid[i])
                Serial.printf("    UAS ID (%s): %s\n", idTypeName(u.BasicID[i].IDType), u.BasicID[i].UASID);
        }
        if (u.LocationValid) {
            const ODID_Location_data &l = u.Location;
            Serial.printf("    position: %.6f, %.6f  alt %.1f m  height %.1f m\n",
                          l.Latitude, l.Longitude, l.AltitudeGeo, l.Height);
            Serial.printf("    speed %.1f m/s  vertical %.1f m/s  heading %.0f deg\n",
                          l.SpeedHorizontal, l.SpeedVertical, l.Direction);
        }
        if (u.SystemValid) {
            Serial.printf("    operator: %.6f, %.6f\n", u.System.OperatorLatitude, u.System.OperatorLongitude);
        }
        if (u.OperatorIDValid) Serial.printf("    operator ID: %s\n", u.OperatorID.OperatorId);
        if (u.SelfIDValid) Serial.printf("    self ID: %s\n", u.SelfID.Desc);
    }
}

void dronesPrintJson() {
    uint32_t now = millis();
    for (const auto &d : s_drones) {
        if (!d.used) continue;
        const ODID_UAS_Data &u = d.uas;
        Serial.printf("{\"type\":\"drone\",\"mac\":\"%02X:%02X:%02X:%02X:%02X:%02X\"",
                      d.mac[0], d.mac[1], d.mac[2], d.mac[3], d.mac[4], d.mac[5]);
        Serial.print(",\"transport\":");
        printJsonString(transportName(d.transport));
        Serial.printf(",\"ch\":%u,\"rssi\":%d,\"msgs\":%lu,\"age_ms\":%lu", d.channel, d.rssi,
                      (unsigned long)d.messages, (unsigned long)(now - d.lastSeen));

        Serial.print(",\"ids\":[");
        bool first = true;
        for (int i = 0; i < ODID_BASIC_ID_MAX_MESSAGES; i++) {
            if (!u.BasicIDValid[i]) continue;
            if (!first) Serial.print(',');
            first = false;
            Serial.print("{\"id_type\":");
            printJsonString(idTypeName(u.BasicID[i].IDType));
            Serial.printf(",\"ua_type\":%d,\"id\":", (int)u.BasicID[i].UAType);
            printJsonString(u.BasicID[i].UASID);
            Serial.print('}');
        }
        Serial.print(']');

        if (u.LocationValid) {
            const ODID_Location_data &l = u.Location;
            Serial.printf(",\"loc\":{\"lat\":%.7f,\"lon\":%.7f,\"alt_geo\":%.1f,\"alt_baro\":%.1f,"
                          "\"height\":%.1f,\"height_ref\":%d,\"speed\":%.2f,\"vspeed\":%.2f,"
                          "\"dir\":%.1f,\"status\":%d}",
                          l.Latitude, l.Longitude, l.AltitudeGeo, l.AltitudeBaro, l.Height,
                          (int)l.HeightType, l.SpeedHorizontal, l.SpeedVertical, l.Direction,
                          (int)l.Status);
        }
        if (u.SystemValid) {
            const ODID_System_data &s = u.System;
            Serial.printf(",\"system\":{\"op_lat\":%.7f,\"op_lon\":%.7f,\"op_alt\":%.1f,"
                          "\"op_loc_type\":%d,\"class_type\":%d,\"eu_category\":%d,\"eu_class\":%d,"
                          "\"area_count\":%u,\"area_radius\":%u}",
                          s.OperatorLatitude, s.OperatorLongitude, s.OperatorAltitudeGeo,
                          (int)s.OperatorLocationType, (int)s.ClassificationType,
                          (int)s.CategoryEU, (int)s.ClassEU, s.AreaCount, s.AreaRadius);
        }
        if (u.OperatorIDValid) {
            Serial.print(",\"operator_id\":");
            printJsonString(u.OperatorID.OperatorId);
        }
        if (u.SelfIDValid) {
            Serial.print(",\"self_id\":");
            printJsonString(u.SelfID.Desc);
        }
        Serial.println('}');
    }
}
