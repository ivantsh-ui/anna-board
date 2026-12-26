#!/usr/bin/env bash
# Build and flash the anna board over USB.
#
#   scripts/flash-143c.sh [PORT]
#
# PORT defaults to /dev/ttyACM0 (Linux); on Windows pass e.g. COM6 and
# run from a shell where esptool is available (pip install esptool),
# or use PlatformIO's upload target instead.
#
# The merged image firmware.factory.bin holds bootloader + partition
# table + boot_app0 + app at the offsets the 8MB OTA partition table
# specifies, so one write_flash at 0x0 is enough. The flash mode is
# DIO: this board's OPI PSRAM forbids QIO (the build config sets it).
set -euo pipefail

PORT="${1:-/dev/ttyACM0}"
PROJECT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BUILD_DIR="$PROJECT_DIR/.pio/build/esp32s3-8mb"

# Bare `pio` is often not on PATH; resolve it from known candidates.
PIO=""
for candidate in "$HOME/.platformio/penv/bin/pio" "$HOME/.venvs/pio/bin/pio" "$(command -v pio || true)"; do
  if [[ -n "$candidate" && -x "$candidate" ]]; then PIO="$candidate"; break; fi
done
if [[ -z "$PIO" ]]; then
  echo "ERROR: no PlatformIO CLI found -- install it from https://platformio.org" >&2
  exit 1
fi

cd "$PROJECT_DIR"
echo "=== build ==="
"$PIO" run -e esp32s3-8mb

if [[ ! -f "$BUILD_DIR/firmware.factory.bin" ]]; then
  echo "ERROR: firmware.factory.bin missing -- the build did not produce it" >&2
  exit 1
fi

echo "=== flash $PORT ==="
python3 -m esptool --chip esp32s3 --port "$PORT" --baud 921600 \
  write_flash 0x0 "$BUILD_DIR/firmware.factory.bin"

echo "=== reset ==="
python3 -m esptool --chip esp32s3 --port "$PORT" run || true
echo "DONE -- watch the boot log with: pio device monitor -p $PORT"