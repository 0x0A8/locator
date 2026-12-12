// ILI9163 TFT controller driver (esp_lcd panel implementation).
//
// The panel IO (SPI) layer handles the transport. This file implements the
// controller-specific parts: reset, the power-on init sequence, address window
// setup and the MADCTL orientation register.

#include <stdlib.h>
#include <sys/cdefs.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_lcd_panel_interface.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_commands.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_check.h"

#include "ili9163.h"

static const char *TAG = "ili9163";

// ILI9163-specific commands (the standard MIPI DCS ones come from esp_lcd_panel_commands.h)
#define ILI9163_CMD_NORON       0x13    // normal display mode on
#define ILI9163_CMD_FRMCTR1     0xB1    // frame rate control (normal mode)
#define ILI9163_CMD_DINVCTR     0xB4    // display inversion control
#define ILI9163_CMD_PWCTR1      0xC0    // power control 1 (GVDD, VCI1)
#define ILI9163_CMD_PWCTR2      0xC1    // power control 2 (AVDD, VCL, VGH, VGL)
#define ILI9163_CMD_VMCTR1      0xC5    // VCOM control 1
#define ILI9163_CMD_VMOFCTR     0xC7    // VCOM offset control
#define ILI9163_CMD_PGAMCTRL    0xE0    // positive gamma correction
#define ILI9163_CMD_NGAMCTRL    0xE1    // negative gamma correction
#define ILI9163_CMD_GAMRSEL     0xF2    // gamma adjustment enable

#define ILI9163_COLMOD_RGB565   0x05    // 16 bits/pixel on the MCU interface

static const uint8_t s_pgamma[] = { 0x3F, 0x25, 0x1C, 0x1E, 0x20, 0x12, 0x2A, 0x90,
                                    0x24, 0x11, 0x00, 0x00, 0x00, 0x00, 0x00 };
static const uint8_t s_ngamma[] = { 0x20, 0x20, 0x20, 0x20, 0x05, 0x00, 0x15, 0xA7,
                                    0x3D, 0x18, 0x25, 0x2A, 0x2B, 0x2B, 0x3A };

// Default init sequence: widely used ILI9163 settings (gamma curve 3 with
// custom correction, ~61 Hz frame rate, standard power/VCOM levels).
static const ili9163_init_cmd_t s_default_init_cmds[] = {
    { LCD_CMD_GAMSET,        (const uint8_t[]){ 0x04 },       1, 0 },
    { ILI9163_CMD_GAMRSEL,   (const uint8_t[]){ 0x01 },       1, 0 },
    { ILI9163_CMD_PGAMCTRL,  s_pgamma, sizeof(s_pgamma),         0 },
    { ILI9163_CMD_NGAMCTRL,  s_ngamma, sizeof(s_ngamma),         0 },
    { ILI9163_CMD_FRMCTR1,   (const uint8_t[]){ 0x08, 0x08 }, 2, 0 },
    { ILI9163_CMD_DINVCTR,   (const uint8_t[]){ 0x07 },       1, 0 },
    { ILI9163_CMD_PWCTR1,    (const uint8_t[]){ 0x0A, 0x02 }, 2, 0 },
    { ILI9163_CMD_PWCTR2,    (const uint8_t[]){ 0x02 },       1, 0 },
    { ILI9163_CMD_VMCTR1,    (const uint8_t[]){ 0x50, 0x5B }, 2, 0 },
    { ILI9163_CMD_VMOFCTR,   (const uint8_t[]){ 0x40 },       1, 0 },
    { ILI9163_CMD_NORON,     NULL,                            0, 10 },
};

typedef struct {
    esp_lcd_panel_t base;
    esp_lcd_panel_io_handle_t io;
    int reset_gpio_num;
    bool reset_level;
    int x_gap;
    int y_gap;
    uint8_t madctl_val;
    const ili9163_init_cmd_t *init_cmds;
    uint16_t init_cmds_size;
} ili9163_panel_t;

static esp_err_t panel_ili9163_del(esp_lcd_panel_t *panel);
static esp_err_t panel_ili9163_reset(esp_lcd_panel_t *panel);
static esp_err_t panel_ili9163_init(esp_lcd_panel_t *panel);
static esp_err_t panel_ili9163_draw_bitmap(esp_lcd_panel_t *panel, int x_start, int y_start,
                                           int x_end, int y_end, const void *color_data);
static esp_err_t panel_ili9163_invert_color(esp_lcd_panel_t *panel, bool invert_color_data);
static esp_err_t panel_ili9163_mirror(esp_lcd_panel_t *panel, bool mirror_x, bool mirror_y);
static esp_err_t panel_ili9163_swap_xy(esp_lcd_panel_t *panel, bool swap_axes);
static esp_err_t panel_ili9163_set_gap(esp_lcd_panel_t *panel, int x_gap, int y_gap);
static esp_err_t panel_ili9163_disp_on_off(esp_lcd_panel_t *panel, bool on_off);
static esp_err_t panel_ili9163_sleep(esp_lcd_panel_t *panel, bool sleep);

esp_err_t esp_lcd_new_panel_ili9163(const esp_lcd_panel_io_handle_t io,
                                    const esp_lcd_panel_dev_config_t *panel_dev_config,
                                    esp_lcd_panel_handle_t *ret_panel)
{
    ESP_RETURN_ON_FALSE(io && panel_dev_config && ret_panel, ESP_ERR_INVALID_ARG, TAG, "invalid argument");
    ESP_RETURN_ON_FALSE(panel_dev_config->bits_per_pixel == 16, ESP_ERR_NOT_SUPPORTED, TAG,
                        "only 16 bpp (RGB565) is supported");

    ili9163_panel_t *ili = calloc(1, sizeof(ili9163_panel_t));
    ESP_RETURN_ON_FALSE(ili, ESP_ERR_NO_MEM, TAG, "no mem for panel");

    if (panel_dev_config->reset_gpio_num >= 0) {
        gpio_config_t io_conf = {
            .mode = GPIO_MODE_OUTPUT,
            .pin_bit_mask = 1ULL << panel_dev_config->reset_gpio_num,
        };
        esp_err_t err = gpio_config(&io_conf);
        if (err != ESP_OK) {
            free(ili);
            ESP_LOGE(TAG, "reset GPIO config failed");
            return err;
        }
    }

    switch (panel_dev_config->rgb_ele_order) {
    case LCD_RGB_ELEMENT_ORDER_RGB:
        ili->madctl_val = 0;
        break;
    case LCD_RGB_ELEMENT_ORDER_BGR:
        ili->madctl_val = LCD_CMD_BGR_BIT;
        break;
    default:
        if (panel_dev_config->reset_gpio_num >= 0) {
            gpio_reset_pin(panel_dev_config->reset_gpio_num);
        }
        free(ili);
        ESP_LOGE(TAG, "unsupported RGB element order");
        return ESP_ERR_NOT_SUPPORTED;
    }

    const ili9163_vendor_config_t *vendor = panel_dev_config->vendor_config;
    if (vendor && vendor->init_cmds && vendor->init_cmds_size) {
        ili->init_cmds = vendor->init_cmds;
        ili->init_cmds_size = vendor->init_cmds_size;
    } else {
        ili->init_cmds = s_default_init_cmds;
        ili->init_cmds_size = sizeof(s_default_init_cmds) / sizeof(s_default_init_cmds[0]);
    }

    ili->io = io;
    ili->reset_gpio_num = panel_dev_config->reset_gpio_num;
    ili->reset_level = panel_dev_config->flags.reset_active_high;
    ili->base.del = panel_ili9163_del;
    ili->base.reset = panel_ili9163_reset;
    ili->base.init = panel_ili9163_init;
    ili->base.draw_bitmap = panel_ili9163_draw_bitmap;
    ili->base.invert_color = panel_ili9163_invert_color;
    ili->base.set_gap = panel_ili9163_set_gap;
    ili->base.mirror = panel_ili9163_mirror;
    ili->base.swap_xy = panel_ili9163_swap_xy;
    ili->base.disp_on_off = panel_ili9163_disp_on_off;
    ili->base.disp_sleep = panel_ili9163_sleep;
    *ret_panel = &ili->base;
    return ESP_OK;
}

static esp_err_t panel_ili9163_del(esp_lcd_panel_t *panel)
{
    ili9163_panel_t *ili = __containerof(panel, ili9163_panel_t, base);
    if (ili->reset_gpio_num >= 0) {
        gpio_reset_pin(ili->reset_gpio_num);
    }
    free(ili);
    return ESP_OK;
}

static esp_err_t panel_ili9163_reset(esp_lcd_panel_t *panel)
{
    ili9163_panel_t *ili = __containerof(panel, ili9163_panel_t, base);

    if (ili->reset_gpio_num >= 0) {
        // Hardware reset: >= 10 us low pulse, then up to 120 ms before SLPOUT
        gpio_set_level(ili->reset_gpio_num, ili->reset_level);
        vTaskDelay(pdMS_TO_TICKS(20));
        gpio_set_level(ili->reset_gpio_num, !ili->reset_level);
        vTaskDelay(pdMS_TO_TICKS(120));
    } else {
        ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(ili->io, LCD_CMD_SWRESET, NULL, 0), TAG, "SWRESET");
        vTaskDelay(pdMS_TO_TICKS(120));
    }
    return ESP_OK;
}

static esp_err_t panel_ili9163_init(esp_lcd_panel_t *panel)
{
    ili9163_panel_t *ili = __containerof(panel, ili9163_panel_t, base);
    esp_lcd_panel_io_handle_t io = ili->io;

    // The controller powers up in sleep mode with the display off
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, LCD_CMD_SLPOUT, NULL, 0), TAG, "SLPOUT");
    vTaskDelay(pdMS_TO_TICKS(120));

    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, LCD_CMD_COLMOD,
                                                  (uint8_t[]){ ILI9163_COLMOD_RGB565 }, 1), TAG, "COLMOD");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, LCD_CMD_MADCTL,
                                                  (uint8_t[]){ ili->madctl_val }, 1), TAG, "MADCTL");

    for (uint16_t i = 0; i < ili->init_cmds_size; i++) {
        const ili9163_init_cmd_t *c = &ili->init_cmds[i];
        ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, c->cmd, c->data, c->data_len), TAG,
                            "init cmd 0x%02X", c->cmd);
        if (c->delay_ms) {
            vTaskDelay(pdMS_TO_TICKS(c->delay_ms));
        }
    }
    return ESP_OK;
}

static esp_err_t panel_ili9163_draw_bitmap(esp_lcd_panel_t *panel, int x_start, int y_start,
                                           int x_end, int y_end, const void *color_data)
{
    ili9163_panel_t *ili = __containerof(panel, ili9163_panel_t, base);
    esp_lcd_panel_io_handle_t io = ili->io;

    ESP_RETURN_ON_FALSE(x_start < x_end && y_start < y_end, ESP_ERR_INVALID_ARG, TAG, "empty window");

    x_start += ili->x_gap;
    x_end += ili->x_gap;
    y_start += ili->y_gap;
    y_end += ili->y_gap;

    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, LCD_CMD_CASET, (uint8_t[]){
        (x_start >> 8) & 0xFF, x_start & 0xFF,
        ((x_end - 1) >> 8) & 0xFF, (x_end - 1) & 0xFF,
    }, 4), TAG, "CASET");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(io, LCD_CMD_RASET, (uint8_t[]){
        (y_start >> 8) & 0xFF, y_start & 0xFF,
        ((y_end - 1) >> 8) & 0xFF, (y_end - 1) & 0xFF,
    }, 4), TAG, "RASET");

    // Queued (asynchronous) transfer; completion is reported through the panel
    // IO's on_color_trans_done callback.
    size_t len = (size_t)(x_end - x_start) * (size_t)(y_end - y_start) * 2;
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_color(io, LCD_CMD_RAMWR, color_data, len), TAG, "RAMWR");
    return ESP_OK;
}

static esp_err_t panel_ili9163_invert_color(esp_lcd_panel_t *panel, bool invert_color_data)
{
    ili9163_panel_t *ili = __containerof(panel, ili9163_panel_t, base);
    int cmd = invert_color_data ? LCD_CMD_INVON : LCD_CMD_INVOFF;
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(ili->io, cmd, NULL, 0), TAG, "INVON/INVOFF");
    return ESP_OK;
}

static esp_err_t panel_ili9163_write_madctl(ili9163_panel_t *ili)
{
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(ili->io, LCD_CMD_MADCTL,
                                                  (uint8_t[]){ ili->madctl_val }, 1), TAG, "MADCTL");
    return ESP_OK;
}

static esp_err_t panel_ili9163_mirror(esp_lcd_panel_t *panel, bool mirror_x, bool mirror_y)
{
    ili9163_panel_t *ili = __containerof(panel, ili9163_panel_t, base);
    if (mirror_x) {
        ili->madctl_val |= LCD_CMD_MX_BIT;
    } else {
        ili->madctl_val &= ~LCD_CMD_MX_BIT;
    }
    if (mirror_y) {
        ili->madctl_val |= LCD_CMD_MY_BIT;
    } else {
        ili->madctl_val &= ~LCD_CMD_MY_BIT;
    }
    return panel_ili9163_write_madctl(ili);
}

static esp_err_t panel_ili9163_swap_xy(esp_lcd_panel_t *panel, bool swap_axes)
{
    ili9163_panel_t *ili = __containerof(panel, ili9163_panel_t, base);
    if (swap_axes) {
        ili->madctl_val |= LCD_CMD_MV_BIT;
    } else {
        ili->madctl_val &= ~LCD_CMD_MV_BIT;
    }
    return panel_ili9163_write_madctl(ili);
}

static esp_err_t panel_ili9163_set_gap(esp_lcd_panel_t *panel, int x_gap, int y_gap)
{
    ili9163_panel_t *ili = __containerof(panel, ili9163_panel_t, base);
    ili->x_gap = x_gap;
    ili->y_gap = y_gap;
    return ESP_OK;
}

static esp_err_t panel_ili9163_disp_on_off(esp_lcd_panel_t *panel, bool on_off)
{
    ili9163_panel_t *ili = __containerof(panel, ili9163_panel_t, base);
    int cmd = on_off ? LCD_CMD_DISPON : LCD_CMD_DISPOFF;
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(ili->io, cmd, NULL, 0), TAG, "DISPON/DISPOFF");
    return ESP_OK;
}

static esp_err_t panel_ili9163_sleep(esp_lcd_panel_t *panel, bool sleep)
{
    ili9163_panel_t *ili = __containerof(panel, ili9163_panel_t, base);
    int cmd = sleep ? LCD_CMD_SLPIN : LCD_CMD_SLPOUT;
    ESP_RETURN_ON_ERROR(esp_lcd_panel_io_tx_param(ili->io, cmd, NULL, 0), TAG, "SLPIN/SLPOUT");
    vTaskDelay(pdMS_TO_TICKS(120));
    return ESP_OK;
}
