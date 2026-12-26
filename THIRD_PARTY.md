# Third-party notices

This repository is a standalone port ("anna board") derived from the
[StackChan Vibe Pet](https://github.com/ahuxxly/stackchan-vibe-pet)
project. Original contributions here are offered under the MIT license
(`LICENSE`); third-party code, drivers and dependencies retain their own
licenses and copyright notices.

- **M5GFX** — M5Stack's 2D graphics library, used for the canvas and
  framebuffer path. MIT. Pulled as a pinned PlatformIO dependency
  (commit `7cb26b44ab31bb41a0a597196dd2c6d868869a21`).
- **Arduino-ESP32 / ESP-IDF** — Espressif's Arduino core (esp_lcd, I2S,
  Wi-Fi, Preferences, Update, FreeRTOS). Apache-2.0 / LGPL-2.1. The
  build uses the pioarduino platform build of Arduino-ESP32 3.3.1.
- **CO5300 panel driver** (`src/display143/co5300/`) — written for this
  project (SPDX: Apache-2.0, "Anna Pet Project"); Espressif ships no
  CO5300 driver. Modelled on the AXS15231B QSPI command framing that
  Waveshare ships for its 3.49" board.
- **CST820 touch** — the driver logic in `src/display143/touch143.cpp`
  is in-tree; no vendored controller code.