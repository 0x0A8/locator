#pragma once

// ILI9163 TFT controller driver for the esp_lcd panel framework.
//
// Creates a standard esp_lcd_panel_handle_t, so the panel is driven with the
// generic esp_lcd_panel_*() calls (reset, init, draw_bitmap, mirror, swap_xy,
// set_gap, invert_color, disp_on_off, disp_sleep). Only RGB565 (16 bpp) is
// supported, which is what LVGL renders for this project.

#include <stdint.h>
#include "esp_err.h"
#include "esp_lcd_panel_dev.h"
#include "esp_lcd_panel_io.h"

#ifdef __cplusplus
extern "C" {
#endif

// One controller command with its parameter bytes, sent during init.
typedef struct {
    uint8_t cmd;
    const uint8_t *data;
    uint8_t data_len;
    uint16_t delay_ms;      // wait after the command
} ili9163_init_cmd_t;

// Optional vendor_config for esp_lcd_panel_dev_config_t: replaces the built-in
// init sequence (gamma, frame rate, power settings) with a panel-specific one.
// SLPOUT, COLMOD and MADCTL are always sent by the driver; don't repeat them.
typedef struct {
    const ili9163_init_cmd_t *init_cmds;
    uint16_t init_cmds_size;
} ili9163_vendor_config_t;

// Create an ILI9163 panel on an already-created panel IO (SPI, 8-bit cmd/param).
// Supported panel_dev_config fields: reset_gpio_num, flags.reset_active_high,
// rgb_ele_order, bits_per_pixel (must be 16), vendor_config.
esp_err_t esp_lcd_new_panel_ili9163(const esp_lcd_panel_io_handle_t io,
                                    const esp_lcd_panel_dev_config_t *panel_dev_config,
                                    esp_lcd_panel_handle_t *ret_panel);

#ifdef __cplusplus
}
#endif
