# Anna Board

<p align="center">
  <img src="docs/images/anna-board.jpg" alt="Anna board desk-pet" width="420">
</p>

Desk-pet firmware for the **Waveshare ESP32-S3-Touch-AMOLED-1.43C**: an
expressive 466x466 round-AMOLED face with capacitive touch, speaker +
microphone, Wi-Fi speech sourced from a LAN rig service, and OTA updates
over the same connection.

This is the standalone anna-board port from the
[StackChan Vibe Pet](https://github.com/ahuxxly/stackchan-vibe-pet)
project (MIT). Firmware version: `0.1.61-expr100`.

## Hardware

- Waveshare ESP32-S3-Touch-AMOLED-1.43C (ESP32-S3, 8 MB flash, OPI PSRAM)
- 466x466 round AMOLED, CO5300 controller over QSPI
  (driver: `src/display143/co5300/`)
- CST820 capacitive touch on I2C
- I2S speaker output + microphone input
- Board details: `docs/ESP32-S3-AMOLED-1.43C.md`

## What Anna can do

**Her face.** An expressive animated face on the 466x466 round AMOLED —
a range of moods, blinks, gaze shifts and mouth shapes, drawn at up to
24 fps. While she speaks the renderer pushes only the mouth/eye bands
(partial-panel updates) so the QSPI wire stays cheap; the whole frame is
repainted only when the mood changes. The full expression catalog —
141 named expressions (41 active + 100 available) — is documented in
`docs/anna-expression-map.html`, a self-contained page with SVG previews
of every face. Open it in a browser to see all of them.

**Her voice.** She talks: the board polls the rig for the next line,
streams PCM to the ES8311 speaker, and moves her mouth in time with the
audio — lip-sync from the per-word timing the rig sends, so the mouth
follows the words and not a fixed clock.

**Touch.** The CST820 capacitive glass understands three gestures:

- a **tap** — finger up within 250 ms, staying put;
- a **double-tap** — she answers with a two-tone chirp;
- a **long press** — toggles mute.

**Mute.** Mute is owned by the rig; the face mirrors it (polled every
2 s) and a long press toggles it. A failed mute read is never treated as
"unmuted", so a dead rig can't accidentally unmute her.

**Listening.** An ES7210 microphone samples the room. Voice activation
exists but stays off by default — with it on she once answered her own
voice through speaker crosstalk.

**She keeps herself current.** Every 15 minutes she checks the rig's
firmware manifest and pulls a sha256-verified image into the spare app
slot — but only when the offered version actually differs from the one
she's running.

**Status.** A status strip above her face shows Wi-Fi bars, battery
level, and a red `NO RIG` mark when the rig is unreachable — so a silent
Anna is never mistaken for a broken one. A caption band below shows the
line she's speaking.

## Rig service contract

The board talks to ONE address on the LAN (a PC running the rig
services) over HTTP — port 8765 by default. The firmware uses:

| Endpoint              | Method | Purpose                                              |
|-----------------------|--------|------------------------------------------------------|
| `/next`               | GET    | the next line to speak (text + audio; exact wire    |
|                       |        | format lives in `speech143.cpp`)                    |
| `/speak`              | POST   | speak the given text (JSON `{"text": ...}`)         |
| `/mute-state`         | GET    | current mute state                                  |
| `/mute-toggle`        | POST   | toggle mute (long press)                            |
| `/firmware/manifest`  | GET    | OTA manifest: `{"version", "size", "sha256"}`       |
| `/firmware/app.bin`   | GET    | the app image, raw bytes                            |

`src/display143/speech143.cpp` and `src/display143/ota143.cpp` are the
reference clients — the exact request/response handling is there.

One design rule the code enforces: **only the speech task may hold a
WiFiClient.** Two live clients at once exhausted the heap and
crash-looped an earlier revision of this firmware.

`tools/ota_service.py` is a reference OTA router (FastAPI) implementing
the manifest contract, including the stale-image guard: it serves HTTP
409 when the image's embedded `STACKCHAN_BUILD=` version disagrees with
`platformio.ini`, so a board can never be offered an image the rig does
not expect (which would make it re-update forever).

The reference rig serves speech with **Kokoro** — a fully local onnx
text-to-speech engine, no cloud — behind a **Windows relay**. Neither the
engine nor the relay ships here; the board only speaks the HTTP contract
above, so any rig that implements it works. A dead relay reads the same as
a down rig: polls are retried, and after several consecutive failures the
glass shows `NO RIG` rather than the pet going silently quiet.

## Configure

Wi-Fi credentials and the rig address live in a gitignored header, so
they never enter the repository:

```sh
cp src/display143/speech_config.h.example src/display143/speech_config.h
# edit WIFI_SSID / WIFI_PASS / TTS_HOST / TTS_PORT
# or: tools/make_speech_config.sh "<ssid>" "<password>" "<rig-ip>" [port]
```

Without that header the firmware still builds and the face works — the
pet just stays quiet (and will not OTA).

## Build

```sh
pio run        # -> .pio/build/esp32s3-8mb/firmware.bin (+ firmware.factory.bin)
```

## Flash over USB

```sh
pip install esptool
scripts/flash-143c.sh /dev/ttyACM0     # Windows: COM6 etc.
```

The script builds, writes the merged factory image (bootloader +
partition table + boot_app0 + app) at offset `0x0`, and resets the
board. The flash mode is **DIO** — this board's OPI PSRAM forbids QIO.

## Layout

```
src/display143/           drivers: CO5300 panel, CST820 touch, I2S audio,
                          speech client, OTA client
src/display143_bringup/   main.cpp — face rendering, tasks, main loop
src/FirmwareVersion.h     version stamp embedded in the image
docs/                     board documentation + expression map (HTML)
scripts/                  flash + public-repo audit helpers
tools/                    reference OTA router, speech-config generator
```

## License

MIT — see `LICENSE`. Third-party components are listed in
`THIRD_PARTY.md`.