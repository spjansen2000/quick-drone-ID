#include "beacon.h"

namespace {

struct Rgb { uint8_t r, g, b; };
constexpr Rgb kOff = {0, 0, 0};
constexpr Rgb kRed = {255, 0, 0};
constexpr Rgb kIdleGreen = {0, 12, 0};

Rgb s_current = {1, 1, 1};  // force the first write

void setLed(Rgb c) {
    if (c.r == s_current.r && c.g == s_current.g && c.b == s_current.b) return;
    s_current = c;
    neopixelWrite(BEACON_LED_PIN, c.r, c.g, c.b);
}

}  // namespace

void beaconBegin() {
    // Self-test at boot: red, green, blue. If nothing lights up, the LED is on
    // another pin (see BEACON_LED_PIN in beacon.h).
    setLed({40, 0, 0}); delay(300);
    setLed({0, 40, 0}); delay(300);
    setLed({0, 0, 40}); delay(300);
    setLed(kOff);
}

void beaconUpdate(bool active) {
    uint32_t now = millis();
    if (active) {
        // 1 s cycle: flash 0-60 ms, flash 150-210 ms, dark for the rest.
        uint32_t t = now % 1000;
        bool on = t < 60 || (t >= 150 && t < 210);
        setLed(on ? kRed : kOff);
    } else {
        uint32_t t = now % 3000;
        setLed(t < 40 ? kIdleGreen : kOff);
    }
}
