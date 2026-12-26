/*
 * SPDX-FileCopyrightText: 2026 Anna Pet Project
 * SPDX-License-Identifier: Apache-2.0
 *
 * CO5300 AMOLED panel driver.
 *
 * The CO5300 is a Chipone AMOLED controller used on the Waveshare
 * ESP32-S3-Touch-AMOLED-1.43C (466x466 round panel). Espressif ships no
 * driver for it, so this is a small self-contained esp_lcd panel driver
 * modelled on the AXS15231B driver already in this project
 * (src/display349/axs15231b/), which has the same QSPI command framing.
 *
 * The command framing below is the interesting part. On the quad-SPI path
 * the panel expects the command byte to be sent as a 32-bit word:
 *
 *     [ LCD_OPCODE_WRITE_CMD:8 | cmd:8 | param:8 | param:8 ]  (shifted <<8)
 *
 * i.e. the SPI word is (opcode << 24) | (cmd << 8) | param_bytes. The
 * AXS15231B driver in this project uses the same framing, which is why
 * the two panels work with one QSPI code path.
 *
 * The init sequence and the x_gap of 8 come from Waveshare's own factory
 * firmware for this board
 * (examples/factory/components/esp32_s3_touch_amoled_1_43c/).
 */

#include <stdlib.h>
#include <sys/cdefs.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_lcd_panel_interface.h"
#include "esp_lcd_panel_dev.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_commands.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_check.h"

#include "esp_lcd_co5300.h"

#define LCD_OPCODE_WRITE_CMD                (0x02ULL)
#define LCD_OPCODE_READ_CMD                 (0x0BULL)
#define LCD_OPCODE_WRITE_COLOR              (0x32ULL)

static const char *TAG = "lcd_panel.co5300";

static esp_err_t panel_co5300_del(esp_lcd_panel_t *panel);
static esp_err_t panel_co5300_reset(esp_lcd_panel_t *panel);
static esp_err_t panel_co5300_init(esp_lcd_panel_t *panel);
static esp_err_t panel_co5300_draw_bitmap(esp_lcd_panel_t *panel, int x_start, int y_start, int x_end, int y_end, const void *color_data);
static esp_err_t panel_co5300_invert_color(esp_lcd_panel_t *panel, bool invert_color_data);
static esp_err_t panel_co5300_mirror(esp_lcd_panel_t *panel, bool mirror_x, bool mirror_y);
static esp_err_t panel_co5300_swap_xy(esp_lcd_panel_t *panel, bool swap_axes);
static esp_err_t panel_co5300_set_gap(esp_lcd_panel_t *panel, int x_gap, int y_gap);
static esp_err_t panel_co5300_disp_on_off(esp_lcd_panel_t *panel, bool on_off);

typedef struct {
    esp_lcd_panel_t base;
    esp_lcd_panel_io_handle_t io;
    int reset_gpio_num;
    int x_gap;
    int y_gap;
    uint8_t fb_bits_per_pixel;
    uint8_t madctl_val;
    uint8_t colmod_val;
    const co5300_lcd_init_cmd_t *init_cmds;
    uint16_t init_cmds_size;
    struct {
        unsigned int use_qspi_interface: 1;
        unsigned int reset_level: 1;
    } flags;
} co5300_panel_t;

// The factory firmware's table. Brightness is left at 0 so the panel
// stays dark until the first frame has actually been flushed.
// Waveshare's own table for this board
// (examples/arduino/examples/05_LVGL_Widgets/esp32_s3_touch_amoled_1_43c.cpp).
//
// The 0x2A / 0x2B entries set the panel's address window and are NOT
// optional: without them the panel has no valid region to write into
// and the display stays blank. 0x29 turns the panel on. 0x36 is the
// orientation (0xC0) and 0x3A the pixel format (RGB565).
//
// The window is columns 6..471 and rows 0..465, which is why the
// driver's set_gap(8, 0) shifts a 466-wide image into place.
static const co5300_lcd_init_cmd_t vendor_specific_init_default[] = {
    {0xFE, (uint8_t []){0x00}, 1, 0},
    {0xC4, (uint8_t []){0x80}, 1, 0},
    {0x3A, (uint8_t []){0x55}, 1, 0},
    {0x35, (uint8_t []){0x00}, 1, 10},
    {0x53, (uint8_t []){0x20}, 1, 10},
    {0x51, (uint8_t []){0xFF}, 1, 10},
    {0x36, (uint8_t []){0xC0}, 1, 0},
    {0x63, (uint8_t []){0xFF}, 1, 10},
    {0x2A, (uint8_t []){0x00, 0x06, 0x01, 0xD7}, 4, 0},
    {0x2B, (uint8_t []){0x00, 0x00, 0x01, 0xD1}, 4, 0},
    {0x11, NULL, 0, 100},
    {0x29, NULL, 0, 0},
};

esp_err_t esp_lcd_new_panel_co5300(const esp_lcd_panel_io_handle_t io,
                                   const esp_lcd_panel_dev_config_t *panel_dev_config,
                                   esp_lcd_panel_handle_t *ret_panel)
{
    esp_err_t ret = ESP_OK;
    co5300_panel_t *co5300 = NULL;
    ESP_GOTO_ON_FALSE(io && panel_dev_config && ret_panel, ESP_ERR_INVALID_ARG, err, TAG, "invalid argument");
    co5300 = calloc(1, sizeof(co5300_panel_t));
    ESP_GOTO_ON_FALSE(co5300, ESP_ERR_NO_MEM, err, TAG, "no mem for co5300 panel");

    if (panel_dev_config->reset_gpio_num >= 0) {
        gpio_config_t io_conf = {
            .mode = GPIO_MODE_OUTPUT,
            .pin_bit_mask = 1ULL << panel_dev_config->reset_gpio_num,
        };
        ESP_GOTO_ON_ERROR(gpio_config(&io_conf), err, TAG, "configure GPIO for RST line failed");
    }

    switch (panel_dev_config->color_space) {
    case LCD_RGB_ELEMENT_ORDER_RGB:
        co5300->madctl_val = 0;
        break;
    case LCD_RGB_ELEMENT_ORDER_BGR:
        co5300->madctl_val |= LCD_CMD_BGR_BIT;
        break;
    default:
        ESP_GOTO_ON_FALSE(false, ESP_ERR_NOT_SUPPORTED, err, TAG, "unsupported RGB element order");
        break;
    }

    uint8_t fb_bits_per_pixel = 0;
    switch (panel_dev_config->bits_per_pixel) {
    case 16: // RGB565
        co5300->colmod_val = 0x55;
        fb_bits_per_pixel = 16;
        break;
    case 18: // RGB666
        co5300->colmod_val = 0x66;
        fb_bits_per_pixel = 24;
        break;
    default:
        ESP_GOTO_ON_FALSE(false, ESP_ERR_NOT_SUPPORTED, err, TAG, "unsupported pixel width");
        break;
    }

    co5300->io = io;
    co5300->fb_bits_per_pixel = fb_bits_per_pixel;
    co5300->reset_gpio_num = panel_dev_config->reset_gpio_num;
    co5300->flags.reset_level = panel_dev_config->flags.reset_active_high;

    // NOTE: the vendor config may legitimately carry a NULL init_cmds
    // (that is how the caller asks for this driver's own default table).
    // The fallback therefore has to happen in panel_co5300_init(), not
    // here -- choosing the branch on vendor_config alone means a caller
    // that supplies a vendor_config with NULL init_cmds ends up sending
    // NO init commands at all, and the panel stays in its reset state.
    if (panel_dev_config->vendor_config) {
        co5300->init_cmds = ((co5300_vendor_config_t *)panel_dev_config->vendor_config)->init_cmds;
        co5300->init_cmds_size = ((co5300_vendor_config_t *)panel_dev_config->vendor_config)->init_cmds_size;
        co5300->flags.use_qspi_interface = ((co5300_vendor_config_t *)panel_dev_config->vendor_config)->flags.use_qspi_interface;
    }

    co5300->base.del = panel_co5300_del;
    co5300->base.reset = panel_co5300_reset;
    co5300->base.init = panel_co5300_init;
    co5300->base.draw_bitmap = panel_co5300_draw_bitmap;
    co5300->base.invert_color = panel_co5300_invert_color;
    co5300->base.set_gap = panel_co5300_set_gap;
    co5300->base.mirror = panel_co5300_mirror;
    co5300->base.swap_xy = panel_co5300_swap_xy;
    co5300->base.disp_on_off = panel_co5300_disp_on_off;
    *ret_panel = &(co5300->base);
    ESP_LOGD(TAG, "new co5300 panel @%p", co5300);

    return ESP_OK;

err:
    if (co5300) {
        if (panel_dev_config->reset_gpio_num >= 0) {
            gpio_reset_pin(panel_dev_config->reset_gpio_num);
        }
        free(co5300);
    }
    return ret;
}

static esp_err_t tx_param(co5300_panel_t *co5300, esp_lcd_panel_io_handle_t io, int lcd_cmd, const void *param, size_t param_size)
{
    if (co5300->flags.use_qspi_interface) {
        lcd_cmd &= 0xff;
        lcd_cmd <<= 8;
        lcd_cmd |= LCD_OPCODE_WRITE_CMD << 24;
    }
    return esp_lcd_panel_io_tx_param(io, lcd_cmd, param, param_size);
}

static esp_err_t tx_color(co5300_panel_t *co5300, esp_lcd_panel_io_handle_t io, int lcd_cmd, const void *param, size_t param_size)
{
    if (co5300->flags.use_qspi_interface) {
        lcd_cmd &= 0xff;
        lcd_cmd <<= 8;
        lcd_cmd |= LCD_OPCODE_WRITE_COLOR << 24;
    }
    return esp_lcd_panel_io_tx_color(io, lcd_cmd, param, param_size);
}

static esp_err_t panel_co5300_del(esp_lcd_panel_t *panel)
{
    co5300_panel_t *co5300 = __containerof(panel, co5300_panel_t, base);

    if (co5300->reset_gpio_num >= 0) {
        gpio_reset_pin(co5300->reset_gpio_num);
    }
    ESP_LOGD(TAG, "del co5300 panel @%p", co5300);
    free(co5300);
    return ESP_OK;
}

static esp_err_t panel_co5300_reset(esp_lcd_panel_t *panel)
{
    co5300_panel_t *co5300 = __containerof(panel, co5300_panel_t, base);
    esp_lcd_panel_io_handle_t io = co5300->io;

    // perform hardware reset
    if (co5300->reset_gpio_num >= 0) {
        gpio_set_level(co5300->reset_gpio_num, !co5300->flags.reset_level);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(co5300->reset_gpio_num, co5300->flags.reset_level);
        vTaskDelay(pdMS_TO_TICKS(10));
        gpio_set_level(co5300->reset_gpio_num, !co5300->flags.reset_level);
        vTaskDelay(pdMS_TO_TICKS(120));
    } else { // perform software reset
        ESP_RETURN_ON_ERROR(tx_param(co5300, io, LCD_CMD_SWRESET, NULL, 0), TAG, "send command failed");
        vTaskDelay(pdMS_TO_TICKS(80));
    }

    return ESP_OK;
}

static esp_err_t panel_co5300_init(esp_lcd_panel_t *panel)
{
    co5300_panel_t *co5300 = __containerof(panel, co5300_panel_t, base);
    esp_lcd_panel_io_handle_t io = co5300->io;
    const co5300_lcd_init_cmd_t *init_cmds = co5300->init_cmds;
    uint16_t init_cmds_size = co5300->init_cmds_size;
    bool is_cmd_overwritten = false;

    // The caller may pass a vendor config with NULL init_cmds to ask for
    // this driver's own default table. Fall back HERE, at the point of
    // use -- picking the table in the constructor (based only on whether
    // a vendor config was supplied) is what previously left the panel
    // blank, because the init loop then ran zero times.
    if (init_cmds == NULL) {
        init_cmds = vendor_specific_init_default;
        init_cmds_size = sizeof(vendor_specific_init_default) / sizeof(co5300_lcd_init_cmd_t);
    }

    // MADCTL and COLMOD go out first with the driver's current values;
    // if the init table carries 0x36 / 0x3A it overwrites them, which is
    // the same behaviour as the reference drivers.
    ESP_RETURN_ON_ERROR(tx_param(co5300, io, LCD_CMD_MADCTL, (uint8_t[]) {
        co5300->madctl_val,
    }, 1), TAG, "send command failed");
    ESP_RETURN_ON_ERROR(tx_param(co5300, io, LCD_CMD_COLMOD, (uint8_t[]) {
        co5300->colmod_val,
    }, 1), TAG, "send command failed");

    for (int i = 0; i < init_cmds_size; i++) {
        switch (init_cmds[i].cmd) {
        case LCD_CMD_MADCTL:
            is_cmd_overwritten = true;
            co5300->madctl_val = ((uint8_t *)init_cmds[i].data)[0];
            break;
        case LCD_CMD_COLMOD:
            is_cmd_overwritten = true;
            co5300->colmod_val = ((uint8_t *)init_cmds[i].data)[0];
            break;
        default:
            is_cmd_overwritten = false;
            break;
        }

        if (is_cmd_overwritten) {
            ESP_LOGW(TAG, "The %02Xh command has been used and will be overwritten by external initialization sequence", init_cmds[i].cmd);
        }

        ESP_RETURN_ON_ERROR(tx_param(co5300, io, init_cmds[i].cmd, init_cmds[i].data, init_cmds[i].data_bytes), TAG,
                            "send command failed");
        vTaskDelay(pdMS_TO_TICKS(init_cmds[i].delay_ms));
    }
    ESP_LOGD(TAG, "send init commands success");

    // Logged at INFO so the serial console shows exactly how many init
    // commands went out. A count of zero means the panel was never
    // initialised and the screen will stay black.
    ESP_LOGI(TAG, "co5300: sent %u init commands", (unsigned)init_cmds_size);

    return ESP_OK;
}

static esp_err_t panel_co5300_draw_bitmap(esp_lcd_panel_t *panel, int x_start, int y_start, int x_end, int y_end, const void *color_data)
{
    co5300_panel_t *co5300 = __containerof(panel, co5300_panel_t, base);
    assert((x_start < x_end) && (y_start < y_end) && "start position must be smaller than end position");
    esp_lcd_panel_io_handle_t io = co5300->io;

    x_start += co5300->x_gap;
    x_end += co5300->x_gap;
    y_start += co5300->y_gap;
    y_end += co5300->y_gap;

    // define an area of frame memory where MCU can access
    ESP_RETURN_ON_ERROR(tx_param(co5300, io, LCD_CMD_CASET, (uint8_t[]) {
        (x_start >> 8) & 0xFF,
        x_start & 0xFF,
        ((x_end - 1) >> 8) & 0xFF,
        (x_end - 1) & 0xFF,
    }, 4), TAG, "send command failed");
    ESP_RETURN_ON_ERROR(tx_param(co5300, io, LCD_CMD_RASET, (uint8_t[]) {
        (y_start >> 8) & 0xFF,
        y_start & 0xFF,
        ((y_end - 1) >> 8) & 0xFF,
        (y_end - 1) & 0xFF,
    }, 4), TAG, "send command failed");
    // transfer frame buffer
    size_t len = (x_end - x_start) * (y_end - y_start) * co5300->fb_bits_per_pixel / 8;
    tx_color(co5300, io, LCD_CMD_RAMWR, color_data, len);

    return ESP_OK;
}

static esp_err_t panel_co5300_invert_color(esp_lcd_panel_t *panel, bool invert_color_data)
{
    co5300_panel_t *co5300 = __containerof(panel, co5300_panel_t, base);
    esp_lcd_panel_io_handle_t io = co5300->io;
    int command = 0;
    if (invert_color_data) {
        command = LCD_CMD_INVON;
    } else {
        command = LCD_CMD_INVOFF;
    }
    ESP_RETURN_ON_ERROR(tx_param(co5300, io, command, NULL, 0), TAG, "send command failed");
    return ESP_OK;
}

static esp_err_t panel_co5300_mirror(esp_lcd_panel_t *panel, bool mirror_x, bool mirror_y)
{
    co5300_panel_t *co5300 = __containerof(panel, co5300_panel_t, base);
    esp_lcd_panel_io_handle_t io = co5300->io;
    ESP_RETURN_ON_ERROR(tx_param(co5300, io, LCD_CMD_MADCTL, (uint8_t[]) {
        co5300->madctl_val | (mirror_x ? BIT(6) : 0) | (mirror_y ? BIT(7) : 0),
    }, 1), TAG, "send command failed");
    co5300->madctl_val = co5300->madctl_val | (mirror_x ? BIT(6) : 0) | (mirror_y ? BIT(7) : 0);
    return ESP_OK;
}

static esp_err_t panel_co5300_swap_xy(esp_lcd_panel_t *panel, bool swap_axes)
{
    co5300_panel_t *co5300 = __containerof(panel, co5300_panel_t, base);
    esp_lcd_panel_io_handle_t io = co5300->io;
    if (swap_axes) {
        co5300->madctl_val |= BIT(5);
    } else {
        co5300->madctl_val &= ~BIT(5);
    }
    ESP_RETURN_ON_ERROR(tx_param(co5300, io, LCD_CMD_MADCTL, (uint8_t[]) {
        co5300->madctl_val,
    }, 1), TAG, "send command failed");
    return ESP_OK;
}

static esp_err_t panel_co5300_set_gap(esp_lcd_panel_t *panel, int x_gap, int y_gap)
{
    co5300_panel_t *co5300 = __containerof(panel, co5300_panel_t, base);
    co5300->x_gap = x_gap;
    co5300->y_gap = y_gap;
    return ESP_OK;
}

// The esp_lcd ops table calls this with `on_off` -- TRUE turns the
// display ON (see esp_lcd_panel_ops.c:
// esp_lcd_panel_disp_on_off(panel, on_off) -> panel->disp_on_off(panel, on_off)).
//
// The AXS15231B driver in this project names this parameter `off` and
// inverts it, which is wrong; it never showed because the 3.49" board
// never calls disp_on_off (its init table carries 0x29 instead). Do not
// copy that inversion here.
static esp_err_t panel_co5300_disp_on_off(esp_lcd_panel_t *panel, bool on_off)
{
    co5300_panel_t *co5300 = __containerof(panel, co5300_panel_t, base);
    esp_lcd_panel_io_handle_t io = co5300->io;
    const int command = on_off ? LCD_CMD_DISPON : LCD_CMD_DISPOFF;
    ESP_RETURN_ON_ERROR(tx_param(co5300, io, command, NULL, 0), TAG, "send command failed");
    return ESP_OK;
}

esp_err_t esp_lcd_panel_co5300_set_brightness(esp_lcd_panel_handle_t panel, uint8_t percent)
{
    co5300_panel_t *co5300 = __containerof(panel, co5300_panel_t, base);
    esp_lcd_panel_io_handle_t io = co5300->io;
    if (percent > 100) {
        percent = 100;
    }
    // The 0x51 register is 0..255, NOT 0..100. Waveshare's own driver
    // does `brightness = (uint8_t)(percent * 255 / 100)`, and M5GFX's
    // CO5300 table comments that the maximum is 0xff. Passing a
    // percentage straight through would leave the panel at a third of
    // full brightness, so scale it here.
    const uint8_t level = (uint8_t)(percent * 255 / 100);
    ESP_RETURN_ON_ERROR(tx_param(co5300, io, 0x51, (uint8_t[]) {
        level,
    }, 1), TAG, "send brightness command failed");
    return ESP_OK;
}
