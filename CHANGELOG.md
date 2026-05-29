# Changelog

## 0.4.42-battery-runtime-rlcd

- Added GPIO4 battery voltage sensing using `analogReadMilliVolts()` and a 3x divider.
- Added Li-ion voltage curve percentage estimation.
- Added current runtime tracking with pause/resume and reset controls.
- Added automatic 10% runtime logging and manual runtime save.
- Stored the newest two saved runtimes in ESP32 NVS via Arduino `Preferences`.
- Added compact dashboard battery/runtime module with `BAT`, `RUN`, `EST`, and `LAST`.
- Added estimated time remaining to the 10% auto-log point.
- Preserved the PulseSensor waveform, BPM, IBI, lock/search state, and beat markers.
- Moved signal coach state out of the graph and into the header.
- Removed stale-looking `THR###` and `LIVE` graph labels.
- Changed waveform history to store raw ADC samples and map them at draw time so the trace and threshold line share the same current scale.
- Strengthened the dashed threshold reference line.
- Restored single-line bounding boxes around the waveform, BPM, IBI, and battery/runtime panels.
- Documented the camera-based physical-screen iteration workflow.
- Added rendered dashboard screenshot assets for README/GitHub visibility.

## 0.4.41-snappy-lock-rlcd

- Known-working PulseSensor dashboard port for Waveshare ESP32-S3-RLCD-4.2.
- ST7305 400 x 300 reflective LCD support.
- PulseSensor Playground 2.1.1 with dynamic threshold re-arm behavior.
