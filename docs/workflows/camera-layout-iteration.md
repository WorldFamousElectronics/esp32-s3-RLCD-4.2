# Camera Layout Iteration Workflow

Use this workflow to decide quickly whether Codex can iterate on the RLCD UI by viewing the physical device through the laptop camera.

## Goal

Polish the Waveshare ESP32-S3-RLCD-4.2 interface by repeatedly:

1. changing the firmware layout,
2. building and flashing it,
3. viewing the physical reflective LCD through the laptop camera,
4. making small visual adjustments until the screen reads as shippable.

## Fast Feasibility Test

Start a new Codex chat and ask it to use Computer Use with Photo Booth:

```text
We are testing a camera-based UI iteration workflow for this repo:
/Users/narwhal26/Documents/broswer-use-experiment/PulseSensor_RLCD

Use Computer Use to open Photo Booth and inspect the laptop camera preview.
The device is a Waveshare ESP32-S3-RLCD-4.2 on /dev/cu.usbmodem101.
First, only prove whether you can see the physical RLCD screen clearly enough to critique layout.
Do not spend more than a few minutes on camera setup. If the preview is black or unreadable, stop and tell me the fallback.
```

The assistant should call `get_app_state` for Photo Booth and inspect the screenshot. If macOS asks for camera permission, the user can approve it manually or explicitly ask the assistant to click Allow.

## Success Criteria

Continue with live camera iteration only if all are true:

- The Photo Booth preview is not black.
- The RLCD fills enough of the preview that large labels and panel spacing are readable.
- The assistant can identify at least three UI regions, such as waveform, battery block, BPM, IBI, and signal.
- A second screenshot after moving the device or changing brightness still looks readable.

## Stop Conditions

Stop the camera experiment and use a fallback if any are true:

- Photo Booth remains black after reopening it once.
- The camera permission cannot be granted quickly.
- The screen is too reflective, small, blurred, or overexposed for layout critique.
- More than 10 minutes have passed without a readable screenshot.

Fallbacks:

- The user attaches a close phone photo of the screen after each flash.
- The user takes a macOS screenshot of another camera app and attaches it.
- Continue layout changes from code geometry and serial status only.

## Iteration Loop

When the camera is readable:

1. Inspect the current screen visually and list no more than three layout issues.
2. Make one focused layout change in `src/main.cpp`.
3. Build with:

```sh
pio run -e waveshare_rlcd42
```

4. Flash with:

```sh
pio run -e waveshare_rlcd42 -t upload --upload-port /dev/cu.usbmodem101
```

5. Wait for the RLCD to refresh, then inspect Photo Booth again.
6. Repeat until the layout is balanced, readable, and professional.

Keep changes small. Prefer moving, resizing, removing labels, and reducing visual weight before adding new UI.

## Current UI Context

The dashboard currently keeps:

- live PulseSensor waveform and status,
- BPM, IBI, and signal panels,
- compact battery charge gauge,
- battery voltage and percentage,
- current runtime,
- estimated time left to the 10% auto-log point,
- latest saved runtime.

The firmware still stores the newest two saved runtimes in NVS, but only the latest saved runtime is shown on screen.

## Notes From Probes

On the first probe, Computer Use successfully opened Photo Booth and captured its window, but the preview was black and the shutter button was disabled.

On the next probe, Photo Booth recovered and Computer Use could clearly see the physical RLCD screen through the laptop camera. The screen was mirrored by Photo Booth, but still readable enough to critique layout. The first useful visual observation was that the narrow right-side battery/runtime strip made `RUN`, `LEFT`, and `LAST` look like texture, while the waveform and BPM/IBI remained readable.

The follow-up layout change moved the battery/runtime display into the wider bottom-right panel and restored the waveform to full width. The first upload attempts were blocked by the device dropping serial data during esptool stub setup, but a physical USB reset made the normal `921600` upload path work again.

The camera loop then supported two useful layout passes:

- Move battery/runtime out of the narrow right-side strip and into the bottom row.
- Narrow BPM/IBI slightly and widen the battery/runtime panel so `BAT`, `RUN`, `EST`, and `LAST` read as one module.
- Add single-line bounding boxes around the graph, BPM, IBI, and battery/runtime modules.
- Remove graph text labels so the plot area is reserved for waveform, threshold, cursor, grid, and beat markers.

Automated camera image export was attempted with macOS `screencapture`, Photo Booth export, and `imagesnap`. In this environment, those paths were blocked by macOS privacy controls or Photo Booth library access. The practical workflow is still useful for interactive visual inspection; for committed camera photos, either grant camera/screen access to the terminal tooling or attach/export a photo manually.

If this happens again, try the cheapest recovery first:

1. unplug/replug USB-C,
2. confirm `/dev/cu.usbmodem101` is present with `pio device list`,
3. retry the normal upload command,
4. if it still fails after two attempts, stop and ask the user to physically unplug/replug USB-C or manually reset/enter bootloader mode.
