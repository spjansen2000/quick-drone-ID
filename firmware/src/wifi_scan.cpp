// Wi-Fi Remote ID receiver: promiscuous mode, management frames only.
//
// Two Wi-Fi transports are defined by ASTM F3411 / EN 4709-002:
//  - Beacon: a vendor specific IE (OUI FA:0B:BC, type 0x0D) carrying a message
//    counter and a message pack. Can be on any 2.4 GHz channel.
//  - NAN: a NAN Service Discovery action frame to 51:6F:9A:01:00:00, normally on
//    channel 6. Parsing is left to opendroneid-core-c in the main loop.
#include "wifi_scan.h"
#include "frame_queue.h"

#include <WiFi.h>
#include <esp_wifi.h>

namespace {

constexpr uint8_t kNanChannel = 6;
constexpr uint32_t kDwellMs = 250;
// Every other step goes back to channel 6, where NAN and most beacons are.
constexpr uint8_t kOtherChannels[] = {1, 11, 2, 7, 3, 8, 4, 9, 5, 10, 12, 13};

volatile uint8_t s_channel = kNanChannel;
bool s_hopping = true;
size_t s_hopStep = 0;
uint32_t s_lastHop = 0;

const uint8_t kOdidOui[3] = {0xFA, 0x0B, 0xBC};
constexpr uint8_t kOdidOuiType = 0x0D;
const uint8_t kNanDest[6] = {0x51, 0x6F, 0x9A, 0x01, 0x00, 0x00};

constexpr size_t kMgmtHeaderLen = 24;
constexpr size_t kBeaconFixedLen = 12;  // timestamp(8) + interval(2) + capability(2)

void enqueue(const uint8_t *mac, int8_t rssi, Transport t, const uint8_t *data, size_t len) {
    RawFrame f;
    if (len > sizeof(f.data)) return;
    memcpy(f.mac, mac, 6);
    f.rssi = rssi;
    f.transport = t;
    f.channel = s_channel;
    f.len = (uint16_t)len;
    memcpy(f.data, data, len);
    xQueueSend(g_frameQueue, &f, 0);  // drop if the main loop falls behind
}

void handleBeacon(const uint8_t *frame, size_t len, int8_t rssi) {
    const uint8_t *src = frame + 10;
    size_t pos = kMgmtHeaderLen + kBeaconFixedLen;
    while (pos + 2 <= len) {
        uint8_t id = frame[pos];
        uint8_t ieLen = frame[pos + 1];
        if (pos + 2 + ieLen > len) return;
        const uint8_t *ie = frame + pos + 2;
        // OUI(3) + type(1) + message counter(1) + message pack header(3)
        if (id == 221 && ieLen >= 8 && memcmp(ie, kOdidOui, 3) == 0 && ie[3] == kOdidOuiType) {
            enqueue(src, rssi, Transport::WifiBeacon, ie + 5, ieLen - 5);
            return;
        }
        pos += 2 + ieLen;
    }
}

volatile uint32_t s_mgmtFrames = 0;   // every management frame, Remote ID or not
volatile uint32_t s_beacons = 0;

void promiscuousCb(void *buf, wifi_promiscuous_pkt_type_t type) {
    if (type != WIFI_PKT_MGMT) return;
    s_mgmtFrames++;
    const auto *pkt = static_cast<const wifi_promiscuous_pkt_t *>(buf);
    size_t len = pkt->rx_ctrl.sig_len;
    if (len > 4) len -= 4;  // strip FCS
    const uint8_t *frame = pkt->payload;
    if (len < kMgmtHeaderLen) return;
    int8_t rssi = pkt->rx_ctrl.rssi;

    uint8_t subtype = (frame[0] >> 4) & 0x0F;
    if (subtype == 0x8) s_beacons++;
    if (subtype == 0x8) {                       // beacon
        if (len > kMgmtHeaderLen + kBeaconFixedLen) handleBeacon(frame, len, rssi);
    } else if (subtype == 0xD) {                // action
        if (memcmp(frame + 4, kNanDest, 6) == 0) {
            enqueue(frame + 10, rssi, Transport::WifiNan, frame, len);
        }
    }
}

void setChannel(uint8_t ch) {
    s_channel = ch;
    esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
}

}  // namespace

void wifiScanBegin(bool hop) {
    s_hopping = hop;
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();

    wifi_promiscuous_filter_t filter = {};
    filter.filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT;
    esp_wifi_set_promiscuous_filter(&filter);
    esp_wifi_set_promiscuous_rx_cb(promiscuousCb);
    esp_wifi_set_promiscuous(true);
    setChannel(kNanChannel);
    s_lastHop = millis();
}

void wifiScanLoop() {
    if (!s_hopping || millis() - s_lastHop < kDwellMs) return;
    s_lastHop = millis();
    s_hopStep++;
    if (s_hopStep % 2 == 0) {
        setChannel(kNanChannel);
    } else {
        size_t i = (s_hopStep / 2) % sizeof(kOtherChannels);
        setChannel(kOtherChannels[i]);
    }
}

uint8_t wifiScanChannel() { return s_channel; }
uint32_t wifiMgmtCount() { return s_mgmtFrames; }
uint32_t wifiBeaconCount() { return s_beacons; }
