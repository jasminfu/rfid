# RFID Bird Projects

Instructions, code and design files for building RFID devices for ecological research.

**Website: https://jasminfu.github.io/rfid/**

| Project | Tags | Files |
|---|---|---|
| [PVC Tube Feeder](projects/pvc-feeder/) | `enclosures` `feeder` | [Feeder insert for 3D printing (STL)](projects/pvc-feeder/hardware/FeederInsert.stl) |
| [ESP32S3 + WL125 RFID Logger](projects/esp32s3-wl125-logger/) | `electronics` `nestbox` | [Arduino code](projects/esp32s3-wl125-logger/firmware/nestbox/nestbox.ino), [WL-125 carrier board (Gerber files)](projects/esp32s3-wl125-logger/hardware/wl125_carrier_gerber.zip) |
| [WW-124K RFID Logger + RP2040 Adalogger Carrier Board](projects/ww124k-logger/) | `electronics` | [Carrier board (Gerber files)](projects/ww124k-logger/hardware/ww124k_gerbers.zip), [Arduino code (shared with WL134)](projects/wl134-logger/firmware/rp2040_wl134/rp2040_wl134.ino) |
| [Antenna Cable](projects/antenna-cable/) | `electronics` | |
| [Solar Power](projects/solar-power/) | `electronics` | |
| [ESPNow Automated Feeder for Bird Cognition](projects/espnow-feeder/) | `electronics` `feeder` | [Arduino code](projects/espnow-feeder/firmware/espnow_worker2/espnow_worker2.ino), [5V ESP32-S3 feeder board (Gerber files)](projects/espnow-feeder/hardware/wl_carrier_2_gerber.zip) |
| [RFID Nest Box](projects/nestbox/) | `enclosures` `nestbox` | |
| [Adafruit + WL134 RFID Logger](projects/wl134-logger/) | `electronics` `feeder` `archived` | [Arduino code for the RP2040 Adalogger](projects/wl134-logger/firmware/rp2040_wl134/rp2040_wl134.ino) |
| [Nest Box Pilot](projects/nestbox-pilot/) | `enclosures` `electronics` `nestbox` `archived` | |

Projects with the `archived` tag not longer being updated.

## Description of Contents

- `index.html`: home page with the project cards and tag filters
- `pages/`: sends old links to the new pages
- `assets/`: styles and script shared by every page
- `projects/<name>/`: one folder per project
  - `index.html`: the project's page
  - `images/`: its photos
  - `firmware/<sketch>/<sketch>.ino`: Arduino code
  - `hardware/`: 3D print and circuit board files
