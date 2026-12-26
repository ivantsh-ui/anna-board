#pragma once

#include <driver/i2c_master.h>

// Physical display driver for the Waveshare ESP32-S3-Touch-AMOLED-1.43C.
//
// WHAT IS ON THE BOARD
// -------------------
// A 1.43" round AMOLED: 466 x 466, CO5300 driver, QSPI. There is no
// backlight pin -- the panel is its own light and brightness is the 0x51
// command.
//
// WHY THIS EXISTS
// ---------------
// The CO5300 is not supported by M5GFX (M5GFX ships no panel class for
// it, and no QSPI AMOLED panel at all), so this driver owns the physical
// panel directly through ESP-IDF's esp_lcd, exactly as the 3.49" board's
// AXS15231B driver does. The face is rendered into a standalone
// LovyanGFX sprite whose buffer is pushed to the panel.
//
// The CO5300 driver itself is in src/display143/co5300/.
//
// Pins (from Waveshare's own bsp_config.h for this board):
//   LCD  QSPI  CS=15  SCLK=14  D0=9  D1=10  D2=11  D3=12
//   LCD  RST   13
//   LCD  TE    8    (not used)
//   Touch (CST820) SDA=47 SCL=48, INT=17, RST=16
//
// Native panel geometry: 466 x 466 square (a round panel in a square
// framebuffer). The panel's memory has an 8-column gap on the left,
// which the driver applies as x_gap = 8.

namespace display143 {

static constexpr int WIDTH = 466;
static constexpr int HEIGHT = 466;

static constexpr int PIN_LCD_CS = 15;
static constexpr int PIN_LCD_SCLK = 14;
static constexpr int PIN_LCD_DATA0 = 9;
static constexpr int PIN_LCD_DATA1 = 10;
static constexpr int PIN_LCD_DATA2 = 11;
static constexpr int PIN_LCD_DATA3 = 12;
static constexpr int PIN_LCD_RST = 13;
static constexpr int PIN_TE = 8;

// The shared main I2C bus: touch (CST820), the audio codec (ES8311) and
// the microphone ADC (ES7210) all hang off it.
static constexpr int PIN_I2C_SDA = 47;
static constexpr int PIN_I2C_SCL = 48;

// Audio: the NS415 speaker amplifier enable and the codec's LDO enable.
static constexpr int PIN_AMP_EN = 46;
static constexpr int PIN_CODEC_LDO_EN = 18;

// Touch (CST820): reset and interrupt.
static constexpr int PIN_TOUCH_RST = 16;
static constexpr int PIN_TOUCH_INT = 17;

// Bring up the QSPI bus, the CO5300 panel and the touch controller.
// Returns false if a step fails.
bool begin();

// The shared main I2C bus (port 0). Created by begin(); nullptr if the
// bus could not be brought up.
i2c_master_bus_handle_t mainBus();

// Push a full RGB565 frame to the panel. `rgb565` is width*height*2 bytes
// as a 16-bit LovyanGFX sprite holds them -- native little-endian uint16.
// The CO5300 wants the high byte first, so the copy swaps them.
//
// The copy goes through a DMA-capable buffer because the sprite lives in
// PSRAM and PSRAM is not DMA-capable on the ESP32-S3.
void flush(const void* rgb565, int width, int height);

// Push ONE RECTANGLE of the framebuffer instead of the whole thing.
//
// A full frame is 466*466*2 = 434 kB, and at 40 MHz over QSPI that is
// ~22 ms of wire time -- so a full-frame redraw caps the face loop at
// about 16 fps no matter how fast the code asks for it. The mouth
// animation needs to be twice as quick as that, so while she speaks the
// mouth's rectangle is pushed on its own: ~98 kB, which is five times
// less traffic and leaves the loop time to actually redraw.
//
// `rgb565` is the SAME buffer flush() takes, with the SAME width -- it
// is the whole framebuffer, and the rectangle is addressed inside it.
// The rectangle is half-open: x0..x1 and y0..y1, x1/y1 EXCLUSIVE.
//
// The CO5300's x_gap is applied by the panel driver, not here, so the
// coordinates are the panel's own visible coordinates -- the same ones
// the full flush uses.
void flushRect(const void* rgb565, int width, int height,
               int x0, int y0, int x1, int y1);

// Prove that the rectangle push sends exactly the same bytes as the
// full-frame push would send for the same window.
//
// The panel is QSPI with no MISO, so it cannot be read back: the only
// way to know the partial push is correct is to check its bytes
// against the known-good full-frame path. Run it once at boot.
//
// Returns true if they match.
bool selfTestRectPacking(const uint16_t* framebuffer, int width, int height);

// AMOLED brightness, 0..100 percent. 0 leaves the panel dark.
void setBrightness(uint8_t percent);

// How many frames have been pushed to the panel, and how many of those
// failed.
uint32_t flushCount();
uint32_t flushErrors();

// Panel liveness: the tearing-effect line (TE, GPIO 8) toggles on every
// vertical blank while the panel is running. Counting its edges is the
// only objective check available for a QSPI-only panel -- there is no
// MISO, so the panel cannot be read back. A count that stays at zero
// means the panel is not scanning.
void pollTe();
uint32_t teEdges();

}  // namespace display143
