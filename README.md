# RFID Bird Projects

Instructions, code and design files for building RFID devices for ecological research.

**Website: https://jasminfu.github.io/rfid/**

| Project | Tags | Files |
|---|---|---|
| [PVC Tube Feeder](projects/pvc-feeder/) | `enclosures` `feeder` | [Feeder insert for 3D printing (STL)](projects/pvc-feeder/hardware/FeederInsert.stl) |
| [Nest Box](projects/nestbox/) | `enclosures` `electronics` `nestbox` | [Arduino code for the XIAO ESP32-S3](projects/nestbox/firmware/nestbox/nestbox.ino), [WL-125 carrier board (Gerber files)](projects/nestbox/hardware/wl125_carrier_gerber.zip) |
| [Adafruit + WL134 RFID Logger](projects/wl134-logger/) | `electronics` `feeder` `archived` | [Arduino code for the RP2040 Adalogger](projects/wl134-logger/firmware/rp2040_wl134/rp2040_wl134.ino) |
| [Nest Box Pilot](projects/nestbox-pilot/) | `enclosures` `electronics` `nestbox` `archived` | |

Projects with the `archived` tag not longer being updated.

## How this repository is organized

- `index.html`: home page with the project cards and tag filters
- `assets/`: styles and script shared by every page
- `projects/<name>/`: one folder per project
  - `index.html`: the project's page
  - `images/`: its photos (`thumb.jpg` is the home page card photo)
  - `firmware/<sketch>/<sketch>.ino`: Arduino code (the folder and sketch names must match)
  - `hardware/`: 3D print and circuit board files

**To add a project:** make a folder in `projects/`, then copy a card in the home page's `index.html` and set its `data-tags` and visible tags. A new tag also needs a filter button.

**To archive a project:** add the `archived` tag to its card (plus the `card-archived` class) and its page, copy the "Archived" note from another project's page, and update the table above. Leave the folder where it is so links keep working.
