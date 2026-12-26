# Waveshare ESP32-S3-Touch-AMOLED-1.43C — hardware spec

Verified from Waveshare's own repo (`waveshareteam/ESP32-S3-Touch-AMOLED-1.43C`,
`examples/arduino/examples/05_LVGL_Widgets/bsp_config.h` and
`examples/factory/components/esp32_s3_touch_amoled_1_43c/`).

The board was identified from the user's product copy plus `esptool flash_id`:
ESP32-S3-PICO-1-N8R8, 8MB flash (XMC), 8MB PSRAM.

## MCU
- ESP32-S3-PICO-1-N8R8, dual-core LX7 @ 240MHz, 512KB SRAM, 8MB PSRAM, 8MB flash
- USB-Serial/JTAG (VID_303A&PID_1001), enumerates as a COM port on Windows

## Display — 1.43" round AMOLED, 466x466
| Property | Value |
|---|---|
| Driver IC | **CO5300** (Chipone) |
| Resolution | **466 x 466** |
| Colour | RGB565, 16-bit |
| Interface | **QSPI** (quad SPI), SPI2_HOST, 40 MHz |
| Byte order | **big endian** (`BSP_LCD_BIGENDIAN 1`) |
| Colour space | `LCD_RGB_ELEMENT_ORDER_RGB` (not BGR) |
| Gap | **x_gap = 8, y_gap = 0** (`esp_lcd_panel_set_gap(panel, 8, 0)`) |
| Orientation | `esp_lcd_panel_mirror(panel, true, true)` |
| Backlight | none — AMOLED, brightness is the **0x51 command** |

### Display pins
| Signal | GPIO |
|---|---|
| QSPI D0 | 9 |
| QSPI D1 | 10 |
| QSPI D2 | 11 |
| QSPI D3 | 12 |
| QSPI CLK | 14 |
| QSPI CS | 15 |
| RESET | 13 |
| TE | 8 |

### CO5300 init sequence (factory, verbatim)
```c
{0xfe, {0x00}, 1, 0}, {0xc4, {0x80}, 1, 0},
{0x35, {0x00}, 1, 10}, {0x53, {0x20}, 1, 10},
{0x51, {0x00}, 1, 10}, {0x63, {0xff}, 1, 10},
{0x11, NULL, 0, 120},
```
then `0x51` = brightness percent (0-255), and `0x29` display-on.
The panel is held dark (brightness 0) until the first frame is flushed.

**NOTE:** this board is NOT pin-compatible with the plain ESP32-S3-Touch-AMOLED-1.43
(QSPI moved from 9/10/11/12/14/15 to 9/10/11/12/14/15 with CS=15/RST=13 instead
of CS=9/RST=21), and it is not the SH8601 variant.

## Touch — CST820 (Hynitron), I2C
| Property | Value |
|---|---|
| I2C address | **0x15** |
| SDA / SCL | GPIO 47 / 48 |
| INT | GPIO 17 |
| RESET | GPIO 16 |
| X / Y | both **inverted** |

## Audio — ES8311 + ES7210 (SAME chips as the 3.49" board)
| Signal | GPIO |
|---|---|
| I2S MCLK | 38 |
| I2S SCLK | 39 |
| I2S LRCLK | 40 |
| I2S DSDIN | 41 |
| I2S DSOUT | 42 |
| Codec LDO EN | 18 |
| Speaker amp EN (NS415) | 46 |
| Codec I2C SDA / SCL | 47 / 48 |
| ES8311 I2C addr | 0x18 |
| ES7210 I2C addr | 0x40 |

Because the codec + mic addresses and the I2C bus pins match the 3.49" board
exactly, the existing `audio349` driver ports over with only the I2S pin
numbers changed.

## Power / misc
| Function | GPIO |
|---|---|
| BOOT button | 0 |
| Battery ADC | 4 |
| Battery LED | 5 |
| Charger status (ETA6098) | 7 |

## How the port differs from the 3.49" board
| | 3.49" (waveshare-349) | 1.43C (this board) |
|---|---|---|
| Panel driver | AXS15231B | **CO5300** |
| Resolution | 172 x 640 portrait | **466 x 466 round** |
| Flash | 16MB | **8MB** (needs its own partition table) |
| QSPI pins | CS 9, CLK 10, D0-3 11-14 | **CS 15, CLK 14, D0-3 9-12** |
| Panel reset | GPIO 21 | **GPIO 13** |
| Backlight | GPIO 8 / 42 PWM | **none (0x51 command)** |
| Touch | AXS15231B die, I2C 0x3b | **CST820, I2C 0x15** |
| I2S pins | (see audio143.h) | **MCLK 38, SCLK 39, LRCK 40, DOUT 41 (speaker), DIN 42 (mic)** |
| Byte order | swapped by hand | **big endian** |

## Face geometry
The 3.49" board's face constants are proportioned for a 172x640 *portrait*
panel: eyes in the upper third, mouth well below, everything scaled from a
172x640 base. On a 466x466 *round* panel that base shrinks the face to a
narrow band with dead space around it.

For the round panel the face has to be:
- **centred** on the 466x466 circle, and
- the eye shapes **closer together** than the portrait layout (the round
  panel is wide and short, so the portrait eye spacing reads as too wide).

The upstream firmware's own `STACKCHAN_ROUND_DISPLAY` branch (the 320x320
StopWatch) is the model to follow: a square base, eyes symmetric about the
centre, mouth on the vertical centre line.
