# PulseSensor RLCD Dashboard

Known-working PulseSensor dashboard for the Waveshare ESP32-S3-RLCD-4.2.

This repo is the small, device-specific branch of the PulseSensor CYD work. It keeps the proven beat-detection behavior from `0.4.41-snappy-lock`, but targets the 400 x 300 monochrome ST7305 reflective LCD instead of the CYD color TFT.

Current firmware also integrates the RLCD battery runtime monitor: a compact charge gauge beside the live waveform, GPIO4 battery voltage sensing through a 3x divider, estimated Li-ion percentage, current runtime, estimated remaining time to the 10% auto-log point, and the latest saved 10% runtime. The firmware keeps the newest two runtime records in ESP32 NVS, but only the latest one is shown on the dashboard.

GitHub repo: <https://github.com/yury-g/PulseSensor_RLCD>

![Rendered RLCD dashboard with battery runtime overlay](docs/screenshots/rlcd-dashboard-battery-runtime-overlay.svg)

## Known Working State

- Board: Waveshare ESP32-S3-RLCD-4.2
- Chip/module: ESP32-S3 with 16 MB flash and 8 MB PSRAM
- Display: ST7305 400 x 300 monochrome reflective LCD
- Display pins: `SCK=11`, `MOSI=12`, `DC=5`, `CS=40`, `RST=41`
- PulseSensor signal: rear female header `GP1` / `GPIO1` / `ADC1_CH0`
- Buttons known on board: `BOOT/GPIO0`, `KEY/GPIO18`
- Battery ADC: `GPIO4` with a 3x divider
- Serial/upload port used during validation: `/dev/cu.usbmodem101`
- Firmware version string: `0.4.42-battery-runtime-rlcd`
- Hardware result: flashed and confirmed working on the RLCD device on May 29, 2026.

## Current Dashboard

- Full-width live PulseSensor waveform with beat markers.
- Strong dashed threshold reference line without the stale-looking `THR###` text label.
- Header shows `SEARCH` or `LOCK` plus the current signal coach state.
- Bottom row keeps `BPM`, `IBI`, and battery/runtime in separate outlined panels.
- Battery/runtime panel shows `BAT`, `RUN`, `EST`, and `LAST`.
- `EST` is estimated time remaining to the 10% auto-log point.

Physical-screen iteration was done through the laptop camera in Photo Booth. The repeatable workflow and notes are in [docs/workflows/camera-layout-iteration.md](docs/workflows/camera-layout-iteration.md). Automated camera-file capture from the terminal was blocked by macOS privacy controls, so the committed screenshot above is a rendered dashboard reference rather than a raw camera export.

## Wiring

Use the back 2 x 8 female header.

| PulseSensor wire | Waveshare header pin |
| --- | --- |
| Red / VCC | `3V3` |
| Black / GND | `GND` |
| Purple / Signal | `GP1` / `GPIO1` / `ADC1_CH0` |

Do not power the PulseSensor from `VBUS` for this firmware. Use `3V3` so the analog output stays inside the ESP32-S3 ADC range.

The purple signal wire goes to the lower-row `GP1` socket. In the photo orientation used during testing, that is the fourth lower socket from the left.

The battery sense input is `GPIO4`. The firmware expects the measured ADC input to be one third of pack voltage and multiplies `analogReadMilliVolts(GPIO4)` by `3.0`.

See:

- [Line art GP1 header](docs/wiring/back-header-line-art-gp1.svg)
- [Schematic wiring](docs/wiring/pulsesensor-rlcd-schematic.svg)
- [Block diagram](docs/wiring/pulsesensor-rlcd-block-diagram.svg)
- [Rendered RLCD dashboard hero](docs/screenshots/rlcd-dashboard-hero.svg)
- [Rendered battery/runtime dashboard](docs/screenshots/rlcd-dashboard-battery-runtime-overlay.svg)

## Build And Flash

```sh
pio run -e waveshare_rlcd42
pio run -e waveshare_rlcd42 -t upload --upload-port /dev/cu.usbmodem101
```

Serial monitor:

```sh
pio device monitor -p /dev/cu.usbmodem101 -b 115200
```

## Battery Runtime Controls

- `KEY` tap: pause or resume the current runtime timer
- `KEY` hold: reset the current runtime timer
- `BOOT` tap: manually save the current runtime
- `BOOT` hold: clear the two saved runtimes

The firmware automatically saves the current runtime the first time estimated charge reaches 10%. Only the newest two runtime records are kept in NVS under the `battmon` namespace. The dashboard shows the latest saved runtime and renders `--:--:--` when none has been recorded.

The `EST` estimate uses the current run's battery percentage drop once at least 2% has been consumed after one minute. Until then, it falls back to the latest saved 10% runtime when available.

## Signal Behavior

The foreground loop keeps `readPulseSensor()` as the first meaningful call after the readiness check. The firmware still uses:

- `analogReadResolution(10)`
- PulseSensor Playground `2.1.1`
- `getLatestSample()`
- `sawStartOfBeat()`
- `isInsideBeat()`
- `getBeatsPerMinute()`
- `getInterBeatIntervalMs()`
- `getPulseAmplitude()`
- dynamic threshold re-arm behavior from the CYD `0.4.41-snappy-lock` favorite

## Web Page Draft

The Shopify-style page mock for this device is in:

- [docs/shopify/page-waveshare-rlcd.html](docs/shopify/page-waveshare-rlcd.html)

Use it as the first draft for a future `pulsesensor.com/pages/waveshare-rlcd` tutorial page.

This repo also includes `manifest.json`, `index.html`, and `firmware/` artifacts for an ESP Web Tools installer once GitHub Pages is enabled.

## Changelog

See [CHANGELOG.md](CHANGELOG.md) for the working-state change log.

## License

MIT. Based on the PulseSensor CYD firmware by World Famous Electronics.
