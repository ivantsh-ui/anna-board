// Over-the-air firmware update for the pet board.
//
// The board pulls a new image from the rig over plain HTTP and writes
// it into the app1 slot with the Update library, then reboots into it.
//
// WHY PULL AND NOT PUSH:
// The rig already serves HTTP to the board (the speech service), and
// the board already knows how to make HTTP requests. The rig has no
// way to open a connection TO the board -- the board sits behind the
// router. So the board asks, the rig answers with the bytes.
//
// THE SAFETY NET -- WHY A BROKEN UPDATE CANNOT BRICK THE BOARD:
//   1. The partition table keeps app0 at 0x20000 with the same size,
//      and app1 lives AFTER it. The running image stays valid.
//   2. The bootloader has CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE=y.
//      A new image boots in the PENDING_VERIFY state; until the app
//      calls esp_ota_mark_app_valid_cancel_rollback(), the next reset
//      rolls back to app0. So a new image that crashes or hangs
//      before confirming itself costs one reboot, not the board.
//   3. The image is verified BEFORE it is activated: the SHA-256 the
//      rig publishes is checked against the bytes that arrived, and a
//      mismatch aborts the update with app0 still the boot target.
//
// The one thing this cannot fix is an image that boots, confirms
// itself, and is then broken -- that is what the rig-side smoke test
// after the reboot is for.
#pragma once

#include <stdint.h>

namespace ota143 {

// Start the update task. It waits for WiFi, then checks the rig for a
// new image on a slow timer. Safe to call once.
void begin();

// True while an update is in progress (downloading or writing).
bool busy();

// The version string the board is running, e.g. "0.1.11-amoled143".
const char* version();

// The version the rig last reported as available, or "" if none.
const char* availableVersion();

// How many checks have run, and how many updates have completed.
uint32_t checks();
uint32_t applied();

}  // namespace ota143
