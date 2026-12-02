# Quick Drone ID

An **Open Drone ID (Remote ID) detector** built on an ESP32-S3 (N16R8) board.
It listens for the drone identification broadcasts that modern drones send over
Wi-Fi (beacon / NAN) and Bluetooth (legacy advertising and Long Range), decodes them
using the ASTM F3411 / ASD-STAN EN 4709-002 message format, and shows what it finds.

This project is also a **training in how to work with AI**: the research, hardware
choices and firmware are built step by step together with an AI assistant, and the
repository keeps the result.

## What it does (planned)

- Receive Open Drone ID broadcasts over Wi-Fi and Bluetooth 5 (LE Long Range).
- Decode Basic ID, Location/Vector, System, Operator ID and Self-ID messages.
- Show detected drones (ID, position, altitude, speed, operator location) on serial
  output, and later on a display or a small web page.

## Hardware

- ESP32-S3 dev board, N16R8 (16 MB flash, 8 MB PSRAM)
- USB-C cable for power and flashing
- Optional: display, external antenna

## Building

The firmware uses [PlatformIO](https://platformio.org/).

```bash
cd firmware
pio run              # build
pio run -t upload    # flash
pio device monitor   # serial output (115200 baud)
```

The firmware listens on Wi-Fi (promiscuous mode: beacons with the ODID vendor IE and
NAN action frames, hopping channels 1-13 and favouring channel 6) and on Bluetooth
(BLE 5 extended scan on the 1M and Coded PHY, so both BT4 legacy and BT5 Long Range)
at the same time. Detected drones are printed to serial every 2 seconds and dropped
after 60 seconds without a signal.

## Web interface

`web/index.html` shows the detected drones on a map (OpenStreetMap) with a card per
drone: UAS ID, position, height, speed, heading, pilot location and distance, operator
ID and Self-ID. It talks to the detector over USB with the Web Serial API, so the
ESP32 keeps its Wi-Fi radio free for scanning.

1. Open `web/index.html` in Chrome or Edge on a computer. If the browser refuses Web
   Serial from a local file, serve the folder: `python -m http.server -d web 8765` and
   open http://localhost:8765.
2. Click **Verbind met detector** and pick the board's serial port.
3. Click **Demo** to try the interface without a detector or drone.

Close any other serial monitor first: only one program can use the port at a time.
The firmware prints one JSON line per drone every second (`{"type":"drone",...}`),
next to the human-readable report.

## Serial port

Serial output goes to the board's native "USB" USB-C port. If you use the UART ("COM")
port instead, set `-DARDUINO_USB_CDC_ON_BOOT=0` in `platformio.ini`.

Decoding is based on the [opendroneid-core-c](https://github.com/opendroneid/opendroneid-core-c)
library (Apache-2.0).

## Repository layout

```
firmware/   PlatformIO project for the ESP32-S3
  src/                 Wi-Fi and BLE receivers, drone table, main loop
  lib/opendroneid/     vendored opendroneid-core-c decoder (Apache-2.0)
web/        Browser interface (map + drone list) over Web Serial
docs/       Hardware notes and Open Drone ID research
```

## Legal note

Receiving Remote ID broadcasts is passive and intended for awareness and education.
Check your local rules before using detection data for anything beyond that.

## License

MIT, see [LICENSE](LICENSE). Third-party libraries keep their own licenses.
