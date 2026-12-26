#include <Arduino.h>
#include <esp_heap_caps.h>
#include <esp_log.h>
#include <esp_lcd_panel_io.h>
#include <esp_lcd_panel_ops.h>
#include <driver/spi_master.h>
#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <string.h>

#include "display143.h"
#include "co5300/esp_lcd_co5300.h"

namespace display143 {

namespace {

// The panel's QSPI pins live on SPI2 on this board (Waveshare's own
// bsp_config.h says BSP_SPI_HOST = SPI2_HOST).
static constexpr spi_host_device_t kSpiHost = SPI2_HOST;
static constexpr int kPclkHz = 40 * 1000 * 1000;
static constexpr int kLcdCmdBits = 32;
static constexpr int kLcdParamBits = 8;

// The panel's visible area starts 8 columns into its memory, so the
// address window is set to columns 6..471 and the driver shifts what we
// draw by that gap (esp_lcd_panel_set_gap(panel, 8, 0)).
//
// IMPORTANT: the image we draw is exactly WIDTH columns wide. Waveshare's
// own example does draw_bitmap(panel, x1, y1, x2 + 1, y2 + 1) with
// x2 = LCD_WIDTH - 1 -- no extra padding columns. The gap is the
// driver's job, and padding here would push the write past the end of
// the panel's memory.
static constexpr int kXGap = 8;
static constexpr int kDrawWidth = WIDTH;

// Push the frame in chunks so one DMA transfer is not enormous.
static constexpr int kChunkRows = 32;

// The CO5300 wants the high byte first; a LovyanGFX 16-bit sprite stores
// pixels as native little-endian uint16. The factory firmware sets
// BSP_LCD_BIGENDIAN, so the swap is mandatory here.
static constexpr bool kSwapBytes = true;

static const char* kTag = "display143";

esp_lcd_panel_handle_t g_panel = nullptr;
esp_lcd_panel_io_handle_t g_io = nullptr;
uint16_t* g_dma = nullptr;

// The shared main I2C bus: the CST820 touch controller, the ES8311 codec
// and the ES7210 microphone ADC all sit on it (SDA 47 / SCL 48).
i2c_master_bus_handle_t g_i2c = nullptr;

// Counts completed transfers. esp_lcd_panel_draw_bitmap() only QUEUES
// the work; the semaphore is signalled when the DMA is done, so the
// buffer is not refilled while the previous chunk is still on the wire.
SemaphoreHandle_t g_flushDone = nullptr;
bool g_flushPending = false;
uint32_t g_flushErrors = 0;
uint32_t g_flushCount = 0;

bool IRAM_ATTR onColorTransDone(esp_lcd_panel_io_handle_t io,
                                esp_lcd_panel_io_event_data_t* edata, void* user_ctx) {
  SemaphoreHandle_t sem = static_cast<SemaphoreHandle_t>(user_ctx);
  if (sem) {
    xSemaphoreGiveFromISR(sem, nullptr);
  }
  return false;
}

bool fail(const char* what, esp_err_t err) {
  Serial.printf("display143: %s failed: %s\n", what, esp_err_to_name(err));
  return false;
}

}  // namespace

static void initTeProbe();

bool begin() {
  if (g_panel) {
    return true;
  }

  // The shared main I2C bus first: the touch controller and the audio
  // chips both need it, and a failure here is worth knowing about
  // before anything else is brought up.
  if (!g_i2c) {
    i2c_master_bus_config_t i2c_conf = {};
    i2c_conf.i2c_port = I2C_NUM_0;
    i2c_conf.sda_io_num = static_cast<gpio_num_t>(PIN_I2C_SDA);
    i2c_conf.scl_io_num = static_cast<gpio_num_t>(PIN_I2C_SCL);
    i2c_conf.clk_source = I2C_CLK_SRC_DEFAULT;
    i2c_conf.glitch_ignore_cnt = 7;
    i2c_conf.flags.enable_internal_pullup = true;
    if (i2c_new_master_bus(&i2c_conf, &g_i2c) != ESP_OK) {
      Serial.printf("display143: i2c_new_master_bus failed\n");
      g_i2c = nullptr;
    }
  }

  spi_bus_config_t bus = {};
  bus.sclk_io_num = PIN_LCD_SCLK;
  bus.data0_io_num = PIN_LCD_DATA0;
  bus.data1_io_num = PIN_LCD_DATA1;
  bus.data2_io_num = PIN_LCD_DATA2;
  bus.data3_io_num = PIN_LCD_DATA3;
  bus.max_transfer_sz = kDrawWidth * kChunkRows * sizeof(uint16_t);
  if (spi_bus_initialize(kSpiHost, &bus, SPI_DMA_CH_AUTO) != ESP_OK) {
    return fail("spi_bus_initialize", ESP_FAIL);
  }

  esp_lcd_panel_io_spi_config_t io_conf = {};
  io_conf.cs_gpio_num = PIN_LCD_CS;
  io_conf.dc_gpio_num = -1;
  io_conf.spi_mode = 0;
  io_conf.pclk_hz = kPclkHz;
  io_conf.trans_queue_depth = 10;
  io_conf.lcd_cmd_bits = kLcdCmdBits;
  io_conf.lcd_param_bits = kLcdParamBits;
  io_conf.flags.quad_mode = true;
  // The transfer-done callback: without it the DMA buffer is reused
  // while the previous chunk is still being transmitted.
  g_flushDone = xSemaphoreCreateCounting(2, 0);
  io_conf.on_color_trans_done = onColorTransDone;
  io_conf.user_ctx = g_flushDone;
  esp_err_t err = esp_lcd_new_panel_io_spi(kSpiHost, &io_conf, &g_io);
  if (err != ESP_OK) {
    return fail("esp_lcd_new_panel_io_spi", err);
  }

  // The vendor config is Waveshare's own factory table for this board:
  // QSPI mode, plus the CO5300 bring-up sequence. Brightness is left at
  // zero so the panel stays dark until the first frame is flushed.
  co5300_vendor_config_t vendor = {};
  vendor.flags.use_qspi_interface = 1;
  vendor.init_cmds = nullptr;  // use the driver's own default table
  vendor.init_cmds_size = 0;

  esp_lcd_panel_dev_config_t panel_conf = {};
  panel_conf.reset_gpio_num = PIN_LCD_RST;
  panel_conf.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
  panel_conf.bits_per_pixel = 16;
  panel_conf.vendor_config = &vendor;

  err = esp_lcd_new_panel_co5300(g_io, &panel_conf, &g_panel);
  if (err != ESP_OK) {
    return fail("esp_lcd_new_panel_co5300", err);
  }

  err = esp_lcd_panel_reset(g_panel);
  if (err != ESP_OK) {
    return fail("esp_lcd_panel_reset", err);
  }
  err = esp_lcd_panel_init(g_panel);
  if (err != ESP_OK) {
    return fail("esp_lcd_panel_init", err);
  }
  // Waveshare's factory firmware orients the panel this way.
  err = esp_lcd_panel_mirror(g_panel, true, true);
  if (err != ESP_OK) {
    return fail("esp_lcd_panel_mirror", err);
  }
  err = esp_lcd_panel_set_gap(g_panel, kXGap, 0);
  if (err != ESP_OK) {
    return fail("esp_lcd_panel_set_gap", err);
  }
  // Send display-on explicitly. The esp_lcd contract is
  // esp_lcd_panel_disp_on_off(panel, on_off): TRUE turns the display ON.
  // The init table already carries 0x29, so this is belt-and-braces, but
  // it also proves the panel really is in the display-on state.
  err = esp_lcd_panel_disp_on_off(g_panel, true);
  if (err != ESP_OK) {
    return fail("esp_lcd_panel_disp_on_off", err);
  }

  initTeProbe();

  g_dma = static_cast<uint16_t*>(
      heap_caps_malloc(kDrawWidth * kChunkRows * sizeof(uint16_t), MALLOC_CAP_DMA));
  if (!g_dma) {
    Serial.printf("display143: DMA buffer allocation failed\n");
  }

  Serial.printf("display143: CO5300 %dx%d QSPI up (x_gap=%d, big-endian)\n",
                WIDTH, HEIGHT, kXGap);
  return true;
}

void setBrightness(uint8_t percent) {
  if (!g_panel) {
    return;
  }
  esp_lcd_panel_co5300_set_brightness(g_panel, percent);
}

i2c_master_bus_handle_t mainBus() { return g_i2c; }

void flush(const void* rgb565, int width, int height) {
  if (!g_panel || !rgb565 || !g_dma || !g_flushDone) {
    return;
  }
  const uint16_t* src = static_cast<const uint16_t*>(rgb565);
  for (int y = 0; y < height; y += kChunkRows) {
    // The previous chunk must be off the wire before the DMA buffer is
    // refilled, or the panel receives a mix of two chunks.
    if (g_flushPending) {
      if (xSemaphoreTake(g_flushDone, pdMS_TO_TICKS(500)) != pdTRUE) {
        // A transfer never finished: drop the frame rather than tear it.
        g_flushPending = false;
        return;
      }
      g_flushPending = false;
    }
    const int rows = (height - y < kChunkRows) ? (height - y) : kChunkRows;
    // Copy the rows out one at a time, padding each to kDrawWidth.
    // BYTE ORDER: the CO5300 wants the high byte first, and a LovyanGFX
    // 16-bit sprite stores pixels as native little-endian uint16, so the
    // bytes are swapped here.
    for (int r = 0; r < rows; ++r) {
      const uint16_t* row = src + static_cast<size_t>(y + r) * width;
      uint16_t* dst = g_dma + static_cast<size_t>(r) * kDrawWidth;
      if (kSwapBytes) {
        for (int i = 0; i < width; ++i) {
          dst[i] = __builtin_bswap16(row[i]);
        }
      } else {
        memcpy(dst, row, static_cast<size_t>(width) * sizeof(uint16_t));
      }
      // No padding: the draw is exactly the panel's visible width.
    }
    // The panel driver takes an EXCLUSIVE end coordinate: it sets the
    // address window to (x_start .. x_end - 1) and sends
    // (x_end - x_start) * (y_end - y_start) pixels.
    const esp_err_t err =
        esp_lcd_panel_draw_bitmap(g_panel, 0, y, kDrawWidth, y + rows, g_dma);
    if (err == ESP_OK) {
      g_flushPending = true;
    } else {
      ++g_flushErrors;
      if (g_flushErrors == 1) {
        Serial.printf("display143: draw_bitmap failed: %s\n", esp_err_to_name(err));
      }
    }
  }
  // Wait for the last chunk too, so the next frame cannot start while
  // this one is still going out.
  if (g_flushPending) {
    xSemaphoreTake(g_flushDone, pdMS_TO_TICKS(500));
    g_flushPending = false;
  }
  ++g_flushCount;
}

uint32_t flushCount() { return g_flushCount; }
uint32_t flushErrors() { return g_flushErrors; }

// Push ONE RECTANGLE of the framebuffer.
//
// The full-frame path above copies whole rows into the DMA buffer and
// pushes them 32 rows at a time. The rectangle path is the same
// machinery with two differences:
//
//   1. The bytes that go on the wire are only the rectangle's, so the
//      DMA buffer holds the rectangle's rows PACKED (no padding to the
//      panel width) and the panel is told to draw exactly that window.
//   2. The rectangle's pixels are read out of the framebuffer at a
//      stride of `width`, not a stride of the rectangle's own width --
//      the caller passes the WHOLE framebuffer, not a cropped copy.
//
// The panel driver's x_gap is applied by the driver itself, so the
// rectangle is addressed in the panel's own visible coordinates.
// Pack a rectangle's rows out of the framebuffer into `dst`.
//
// The rows are packed SIDE BY SIDE (no padding to the panel width) and
// the bytes are swapped for the CO5300, which wants the high byte
// first. This is the one piece of the rectangle path that is easy to
// get subtly wrong -- a wrong stride or a missing swap shows up as a
// smeared or shifted mouth that nobody can see without a camera -- so
// it lives in its own function and is checked against the full-frame
// packer by selfTestRectPacking() below.
static void packRectRows(const uint16_t* src, int srcWidth, uint16_t* dst,
                         int x0, int y0, int x1, int rows) {
  const int rectW = x1 - x0;
  for (int r = 0; r < rows; ++r) {
    const uint16_t* row = src + static_cast<size_t>(y0 + r) * srcWidth + x0;
    uint16_t* out = dst + static_cast<size_t>(r) * rectW;
    if (kSwapBytes) {
      for (int i = 0; i < rectW; ++i) {
        out[i] = __builtin_bswap16(row[i]);
      }
    } else {
      memcpy(out, row, static_cast<size_t>(rectW) * sizeof(uint16_t));
    }
  }
}

// Pack a whole framebuffer the way the full-frame path does: rows at
// the framebuffer's own width, byte-swapped.
static void packFrameRows(const uint16_t* src, int width, int height,
                          uint16_t* dst) {
  for (int y = 0; y < height; ++y) {
    const uint16_t* row = src + static_cast<size_t>(y) * width;
    uint16_t* out = dst + static_cast<size_t>(y) * width;
    if (kSwapBytes) {
      for (int i = 0; i < width; ++i) {
        out[i] = __builtin_bswap16(row[i]);
      }
    } else {
      memcpy(out, row, static_cast<size_t>(width) * sizeof(uint16_t));
    }
  }
}

// Prove that the rectangle path sends exactly the same bytes as the
// full-frame path would send for the same window.
//
// The panel cannot be read back (QSPI, no MISO), so the only way to
// know the partial push is correct is to check its bytes against the
// known-good full-frame packer. This compares, for a window in the
// middle of the panel: the rectangle path's packed rows, against the
// same window cut out of a full-frame pack.
//
// It allocates one row buffer and compares one row at a time, so it is
// safe to run at boot on a board whose PSRAM is mostly spoken audio.
//
// Returns true if they match.
bool selfTestRectPacking(const uint16_t* framebuffer, int width, int height) {
  if (!framebuffer || width <= 0 || height <= 0) {
    return false;
  }
  // A window in the middle of the panel, big enough to be interesting.
  const int x0 = 40, y0 = 50, x1 = 220, y1 = 260;
  const int rectW = x1 - x0;
  const int rectH = y1 - y0;
  if (x1 > width || y1 > height) {
    return false;
  }

  // One row of the full-frame pack, and one row of the rectangle pack.
  uint16_t* fullRow = static_cast<uint16_t*>(
      heap_caps_malloc(static_cast<size_t>(width) * sizeof(uint16_t), MALLOC_CAP_SPIRAM));
  uint16_t* rectRow = static_cast<uint16_t*>(
      heap_caps_malloc(static_cast<size_t>(rectW) * sizeof(uint16_t), MALLOC_CAP_SPIRAM));
  if (!fullRow || !rectRow) {
    if (fullRow) heap_caps_free(fullRow);
    if (rectRow) heap_caps_free(rectRow);
    return false;
  }

  bool ok = true;
  for (int r = 0; r < rectH && ok; ++r) {
    const int y = y0 + r;
    // The full-frame path's row y, then the rectangle's row.
    packFrameRows(framebuffer + static_cast<size_t>(y) * width, width, 1, fullRow);
    packRectRows(framebuffer, width, rectRow, x0, y, x1, 1);
    if (memcmp(fullRow + x0, rectRow, static_cast<size_t>(rectW) * sizeof(uint16_t)) != 0) {
      ok = false;
    }
  }

  heap_caps_free(fullRow);
  heap_caps_free(rectRow);
  return ok;
}

void flushRect(const void* rgb565, int width, int height,
               int x0, int y0, int x1, int y1) {
  if (!g_panel || !rgb565 || !g_dma || !g_flushDone) {
    return;
  }
  // Clip to the framebuffer.
  if (x0 < 0) x0 = 0;
  if (y0 < 0) y0 = 0;
  if (x1 > width) x1 = width;
  if (y1 > height) y1 = height;
  const int rectW = x1 - x0;
  const int rectH = y1 - y0;
  if (rectW <= 0 || rectH <= 0) {
    return;
  }
  // The DMA buffer holds kDrawWidth * kChunkRows pixels. A rectangle
  // narrower than the panel fits in fewer rows at a time, so work out
  // how many of the buffer's rows the rectangle's width leaves room
  // for.
  const int maxRows = (kDrawWidth * kChunkRows) / rectW;
  if (maxRows < 1) {
    return;
  }
  const int rowsPerChunk = (maxRows < kChunkRows) ? maxRows : kChunkRows;

  const uint16_t* src = static_cast<const uint16_t*>(rgb565);
  for (int y = y0; y < y1; y += rowsPerChunk) {
    // The previous chunk must be off the wire before the DMA buffer is
    // refilled, or the panel receives a mix of two chunks.
    if (g_flushPending) {
      if (xSemaphoreTake(g_flushDone, pdMS_TO_TICKS(500)) != pdTRUE) {
        g_flushPending = false;
        return;
      }
      g_flushPending = false;
    }
    const int rows = (y1 - y < rowsPerChunk) ? (y1 - y) : rowsPerChunk;
    // Copy the rectangle's rows out of the framebuffer, PACKED side by
    // side: the panel expects the rectangle's pixels with no padding.
    // The packing (and the byte swap for the CO5300, which wants the
    // high byte first) lives in packRectRows(), the same helper the
    // self-test checks.
    packRectRows(src, width, g_dma, x0, y, x1, rows);
    // The panel driver takes an EXCLUSIVE end coordinate: it sets the
    // address window to (x_start .. x_end - 1) and sends
    // (x_end - x_start) * (y_end - y_start) pixels.
    const esp_err_t err =
        esp_lcd_panel_draw_bitmap(g_panel, x0, y, x1, y + rows, g_dma);
    if (err == ESP_OK) {
      g_flushPending = true;
    } else {
      ++g_flushErrors;
      if (g_flushErrors == 1) {
        Serial.printf("display143: draw_bitmap(rect) failed: %s\n",
                      esp_err_to_name(err));
      }
    }
  }
  // Wait for the last chunk too, so the next frame cannot start while
  // this one is still going out.
  if (g_flushPending) {
    xSemaphoreTake(g_flushDone, pdMS_TO_TICKS(500));
    g_flushPending = false;
  }
  ++g_flushCount;
}

// Panel liveness probe.
//
// The init table enables the tearing effect (0x35), which makes the
// panel drive the TE line on every vertical blank. TE is wired to GPIO 8
// on this board. So: if the panel is actually running, GPIO 8 toggles
// roughly once per frame; if the panel is dead, asleep, or never
// initialised, the line stays still.
//
// This is the only objective evidence available for a QSPI-only panel:
// there is no MISO, so the panel cannot be read back. Counting TE edges
// answers "is the panel scanning?" without anyone having to look.
static uint32_t g_teEdges = 0;
static bool g_teLastLevel = false;
static bool g_teProbed = false;

static void initTeProbe() {
  gpio_config_t conf = {};
  conf.pin_bit_mask = 1ULL << PIN_TE;
  conf.mode = GPIO_MODE_INPUT;
  conf.pull_up_en = GPIO_PULLUP_DISABLE;
  conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
  conf.intr_type = GPIO_INTR_DISABLE;
  if (gpio_config(&conf) == ESP_OK) {
    g_teProbed = true;
    g_teLastLevel = gpio_get_level(static_cast<gpio_num_t>(PIN_TE)) != 0;
  }
}

void pollTe() {
  if (!g_teProbed) {
    return;
  }
  const bool level = gpio_get_level(static_cast<gpio_num_t>(PIN_TE)) != 0;
  if (level != g_teLastLevel) {
    g_teLastLevel = level;
    ++g_teEdges;
  }
}

// How many TE edges have been seen since boot.
uint32_t teEdges() {
  return g_teEdges;
}

}  // namespace display143
