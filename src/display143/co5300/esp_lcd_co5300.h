#pragma once

// CO5300 AMOLED panel driver for the Waveshare ESP32-S3-Touch-AMOLED-1.43C.
//
// WHY THIS EXISTS
// ---------------
// The CO5300 is a Chipone AMOLED controller. Espressif's IDF ships no
// driver for it, and Waveshare's own factory firmware uses a driver that
// lives in a private component we cannot depend on. So this is a small
// self-contained esp_lcd panel driver, modelled on the same pattern the
// project already uses for the AXS15231B (src/display349/axs15231b/).
//
// It is a QSPI-only driver: the panel has no meaningful 4-wire path on
// this board (the CO5300 is wired for quad SPI), so the vendor config
// carries a use_qspi_interface flag just like the AXS15231B does.
//
// PORT NOTE
// ---------
// The AXS15231B driver in this project targets IDF 4.4 (arduino-esp32
// 2.0.17). This one is written against the same 4.4 API so both boards
// build from the same PlatformIO core.

#include "hal/spi_ll.h"
#include "esp_lcd_panel_dev.h"

#ifdef __cplusplus
extern "C" {
#endif

// LCD panel initialization commands.
typedef struct {
    int cmd;                // the specific LCD command
    const void *data;       // buffer holding the command specific data
    size_t data_bytes;      // size of `data` in memory, in bytes
    unsigned int delay_ms;  // delay in milliseconds after this command
} co5300_lcd_init_cmd_t;

// Panel vendor configuration.
typedef struct {
    const co5300_lcd_init_cmd_t *init_cmds;  // NULL to use the default table
    uint16_t init_cmds_size;                 // number of commands in the array
    struct {
        unsigned int use_qspi_interface: 1;  // set to 1 for quad SPI
    } flags;
} co5300_vendor_config_t;

// Create an LCD panel for the CO5300.
//
// @param[in]  io LCD panel IO handle
// @param[in]  panel_dev_config general panel device configuration
// @param[out] ret_panel returned panel handle
esp_err_t esp_lcd_new_panel_co5300(const esp_lcd_panel_io_handle_t io,
                                   const esp_lcd_panel_dev_config_t *panel_dev_config,
                                   esp_lcd_panel_handle_t *ret_panel);

// Set the AMOLED brightness, 0..100 percent.
//
// The CO5300 has no backlight pin: the panel is its own light, so
// brightness is a command (0x51). 0 leaves the panel dark.
esp_err_t esp_lcd_panel_co5300_set_brightness(esp_lcd_panel_handle_t panel, uint8_t percent);

#ifdef __cplusplus
}
#endif
