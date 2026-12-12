// DT018BTFT display (ILI9163 controller, 128x160 RGB565 over 4-wire SPI) and
// the LVGL port: tick source, partial draw buffers, flush path and LVGL task.
//
// Flush path: LVGL renders into one of two DMA-capable buffers, flush_cb
// byte-swaps it (LVGL renders little-endian RGB565, the panel expects
// big-endian) and queues it to the panel. While that transfer runs, LVGL can
// render the next area into the other buffer. Before it reuses a buffer, LVGL
// calls flush_wait_cb, which blocks on a semaphore given by the SPI
// transfer-done ISR. That keeps LVGL code out of interrupt context, which
// matters because the SPI ISR can run with the flash cache disabled
// (e.g. during LittleFS writes).

#include "display.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_check.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "driver/spi_master.h"
#include "driver/gpio.h"
#include "esp_lcd_io_spi.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_ops.h"
#include "lvgl.h"

#include "ili9163.h"
#include "board_power.h"
#include "watchdog.h"

static const char *TAG = "display";

/* ---------- Hardware (Locator schematic rev v1) ---------- */

#define LCD_SPI_HOST        SPI2_HOST
#define LCD_PIN_SCLK        12      // LCD_SCL
#define LCD_PIN_MOSI        11      // LCD_SDIO (write-only, no MISO)
#define LCD_PIN_CS          10      // LCD_CS_N
#define LCD_PIN_DC          9       // LCD_DCX
#define LCD_PIN_RST         8       // LCD_RST_N

// ILI9163 write-cycle spec is ~15 MHz, but these panels commonly run at 26-40 MHz.
// Lower this if the image shows corruption.
#define LCD_PIXEL_CLOCK_HZ  (20 * 1000 * 1000)

/* ---------- Panel orientation / geometry ----------
 * Adjust these on first bring-up if needed:
 *  - Red and blue swapped           -> toggle LCD_BGR_ORDER
 *  - Colors look like a negative    -> toggle LCD_INVERT_COLORS
 *  - Image mirrored / upside down   -> toggle LCD_MIRROR_X / LCD_MIRROR_Y
 *  - Noise strip along one edge     -> set LCD_X_GAP / LCD_Y_GAP (often 2 / 1
 *    for panels behind a 132x162 GRAM)
 */
#define LCD_BGR_ORDER       1
#define LCD_INVERT_COLORS   0
#define LCD_MIRROR_X        1
#define LCD_MIRROR_Y        1
#define LCD_X_GAP           0
#define LCD_Y_GAP           0

/* ---------- LVGL port ---------- */

#define LVGL_BUF_LINES      40                      // 128 x 40 x 2 B = 10 KB per buffer
#define LVGL_BUF_PIXELS     (DISPLAY_H_RES * LVGL_BUF_LINES)
#define LVGL_BUF_BYTES      (LVGL_BUF_PIXELS * sizeof(uint16_t))

#define LVGL_TASK_STACK     (8 * 1024)
#define LVGL_TASK_PRIO      3
#define LVGL_TASK_CORE      1
#define LVGL_TASK_MAX_MS    33
#define LVGL_TASK_MIN_MS    5

static esp_lcd_panel_io_handle_t s_io;
static esp_lcd_panel_handle_t    s_panel;
static lv_display_t             *s_disp;
static SemaphoreHandle_t         s_lvgl_mutex;
static SemaphoreHandle_t         s_flush_done;

// Sleep
static TaskHandle_t              s_lvgl_task;
static volatile bool             s_lvgl_parked;     // read by the LVGL task under the lock
static volatile bool             s_asleep;
static bool                      s_backlight_before_sleep;

/* ---------- Flush path ---------- */

// Runs in the SPI ISR, so it must stay in IRAM and must not call LVGL.
static IRAM_ATTR bool on_color_trans_done(esp_lcd_panel_io_handle_t io,
                                          esp_lcd_panel_io_event_data_t *edata, void *user_ctx)
{
    BaseType_t woken = pdFALSE;
    xSemaphoreGiveFromISR(s_flush_done, &woken);
    return woken == pdTRUE;
}

static void lvgl_flush_cb(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map)
{
    uint32_t px = lv_area_get_size(area);
    lv_draw_sw_rgb565_swap(px_map, px);

    esp_err_t err = esp_lcd_panel_draw_bitmap(s_panel, area->x1, area->y1,
                                              area->x2 + 1, area->y2 + 1, px_map);
    if (err != ESP_OK) {
        // Nothing was queued, so no ISR will fire: release the waiter ourselves.
        ESP_LOGE(TAG, "draw_bitmap failed: %s", esp_err_to_name(err));
        xSemaphoreGive(s_flush_done);
    }
}

static void lvgl_flush_wait_cb(lv_display_t *disp)
{
    xSemaphoreTake(s_flush_done, portMAX_DELAY);
}

static uint32_t lvgl_tick_cb(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

/* ---------- LVGL task ---------- */

static void lvgl_task(void *arg)
{
    // A flush that never completes or a display lock that is never released
    // stops the check-ins, and the supervisor restarts the device
    watchdog_id_t wdt = watchdog_register("lvgl", 10000);
    for (;;) {
        watchdog_checkin(wdt);
        uint32_t next_ms = LVGL_TASK_MAX_MS;
        if (display_lock(-1)) {
            // Checked under the lock: once display_sleep_enter() has set the
            // flag (also under the lock), no further lv_timer_handler() runs
            if (!s_lvgl_parked) {
                next_ms = lv_timer_handler();
            }
            display_unlock();
        }
        if (s_lvgl_parked) {
            watchdog_set_idle(wdt, true);               // parked for the whole sleep
            while (s_lvgl_parked) {
                ulTaskNotifyTake(pdTRUE, portMAX_DELAY);    // display_sleep_exit() wakes us
            }
            watchdog_set_idle(wdt, false);
        }
        if (next_ms > LVGL_TASK_MAX_MS) {
            next_ms = LVGL_TASK_MAX_MS;
        } else if (next_ms < LVGL_TASK_MIN_MS) {
            next_ms = LVGL_TASK_MIN_MS;
        }
        TickType_t ticks = pdMS_TO_TICKS(next_ms);
        vTaskDelay(ticks > 0 ? ticks : 1);
    }
}

/* ---------- Bring-up ---------- */

// Clears the panel's GRAM so random power-on content never shows.
static esp_err_t panel_clear(uint16_t *buf)
{
    memset(buf, 0, LVGL_BUF_BYTES);     // black is 0x0000 in either byte order
    for (int y = 0; y < DISPLAY_V_RES; y += LVGL_BUF_LINES) {
        int y_end = y + LVGL_BUF_LINES;
        if (y_end > DISPLAY_V_RES) {
            y_end = DISPLAY_V_RES;
        }
        ESP_RETURN_ON_ERROR(esp_lcd_panel_draw_bitmap(s_panel, 0, y, DISPLAY_H_RES, y_end, buf),
                            TAG, "clear");
        xSemaphoreTake(s_flush_done, portMAX_DELAY);
    }
    return ESP_OK;
}

static esp_err_t panel_bringup(void)
{
    spi_bus_config_t bus_cfg = {
        .sclk_io_num = LCD_PIN_SCLK,
        .mosi_io_num = LCD_PIN_MOSI,
        .miso_io_num = -1,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = LVGL_BUF_BYTES,
    };
    ESP_RETURN_ON_ERROR(spi_bus_initialize(LCD_SPI_HOST, &bus_cfg, SPI_DMA_CH_AUTO), TAG, "spi bus");

    esp_lcd_panel_io_spi_config_t io_cfg = {
        .cs_gpio_num = LCD_PIN_CS,
        .dc_gpio_num = LCD_PIN_DC,
        .spi_mode = 0,
        .pclk_hz = LCD_PIXEL_CLOCK_HZ,
        .trans_queue_depth = 10,
        .on_color_trans_done = on_color_trans_done,
        .user_ctx = NULL,
        .lcd_cmd_bits = 8,
        .lcd_param_bits = 8,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)LCD_SPI_HOST, &io_cfg, &s_io),
                        TAG, "panel io");

    esp_lcd_panel_dev_config_t panel_cfg = {
        .reset_gpio_num = LCD_PIN_RST,
        .rgb_ele_order = LCD_BGR_ORDER ? LCD_RGB_ELEMENT_ORDER_BGR : LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_RETURN_ON_ERROR(esp_lcd_new_panel_ili9163(s_io, &panel_cfg, &s_panel), TAG, "panel");

    ESP_RETURN_ON_ERROR(esp_lcd_panel_reset(s_panel), TAG, "reset");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_init(s_panel), TAG, "init");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_invert_color(s_panel, LCD_INVERT_COLORS), TAG, "invert");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_mirror(s_panel, LCD_MIRROR_X, LCD_MIRROR_Y), TAG, "mirror");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_set_gap(s_panel, LCD_X_GAP, LCD_Y_GAP), TAG, "gap");

    // Keep reset released and CS inactive during light sleep. The sleep GPIO
    // isolation would otherwise float them; a floating RST can reset the panel.
    gpio_sleep_sel_dis(LCD_PIN_RST);
    gpio_sleep_sel_dis(LCD_PIN_CS);
    return ESP_OK;
}

esp_err_t display_init(void)
{
    s_lvgl_mutex = xSemaphoreCreateRecursiveMutex();
    s_flush_done = xSemaphoreCreateBinary();
    ESP_RETURN_ON_FALSE(s_lvgl_mutex && s_flush_done, ESP_ERR_NO_MEM, TAG, "semaphores");

    ESP_RETURN_ON_ERROR(panel_bringup(), TAG, "panel bring-up");

    // Draw buffers must be DMA-capable internal RAM (not PSRAM)
    uint16_t *buf1 = heap_caps_malloc(LVGL_BUF_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    uint16_t *buf2 = heap_caps_malloc(LVGL_BUF_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!buf1 || !buf2) {
        heap_caps_free(buf1);
        heap_caps_free(buf2);
        ESP_LOGE(TAG, "no DMA memory for draw buffers");
        return ESP_ERR_NO_MEM;
    }

    ESP_RETURN_ON_ERROR(panel_clear(buf1), TAG, "panel clear");
    ESP_RETURN_ON_ERROR(esp_lcd_panel_disp_on_off(s_panel, true), TAG, "display on");

    lv_init();
    lv_tick_set_cb(lvgl_tick_cb);

    s_disp = lv_display_create(DISPLAY_H_RES, DISPLAY_V_RES);
    ESP_RETURN_ON_FALSE(s_disp, ESP_ERR_NO_MEM, TAG, "lv_display_create");
    lv_display_set_color_format(s_disp, LV_COLOR_FORMAT_RGB565);
    lv_display_set_buffers(s_disp, buf1, buf2, LVGL_BUF_BYTES, LV_DISPLAY_RENDER_MODE_PARTIAL);
    lv_display_set_flush_cb(s_disp, lvgl_flush_cb);
    lv_display_set_flush_wait_cb(s_disp, lvgl_flush_wait_cb);

    BaseType_t ok = xTaskCreatePinnedToCore(lvgl_task, "lvgl", LVGL_TASK_STACK, NULL,
                                            LVGL_TASK_PRIO, &s_lvgl_task, LVGL_TASK_CORE);
    ESP_RETURN_ON_FALSE(ok == pdPASS, ESP_ERR_NO_MEM, TAG, "lvgl task");

    ESP_LOGI(TAG, "ILI9163 %dx%d up, SPI %d MHz", DISPLAY_H_RES, DISPLAY_V_RES,
             LCD_PIXEL_CLOCK_HZ / 1000000);
    return ESP_OK;
}

bool display_lock(int timeout_ms)
{
    if (s_lvgl_mutex == NULL) {
        return false;
    }
    TickType_t ticks = timeout_ms < 0 ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return xSemaphoreTakeRecursive(s_lvgl_mutex, ticks) == pdTRUE;
}

void display_unlock(void)
{
    if (s_lvgl_mutex) {
        xSemaphoreGiveRecursive(s_lvgl_mutex);
    }
}

void display_backlight_set(bool on)
{
    board_boost_set(on);
}

/* ---------- Sleep ---------- */

static esp_err_t first_error(esp_err_t a, esp_err_t b)
{
    return a != ESP_OK ? a : b;
}

esp_err_t display_sleep_enter(void)
{
    if (s_panel == NULL || s_lvgl_task == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_asleep) {
        return ESP_OK;
    }

    // 1. Stop LVGL. Taking the lock waits for a running lv_timer_handler();
    //    the task sees the flag on its next pass and blocks.
    display_lock(-1);
    s_lvgl_parked = true;
    display_unlock();

    // 2. Backlight off (remember it so wake restores the same state)
    s_backlight_before_sleep = board_boost_get();
    display_backlight_set(false);

    // 3. Panel off, then sleep. Panel commands wait for any queued pixel
    //    transfer first, so a frame in flight finishes before DISPOFF.
    esp_err_t err = esp_lcd_panel_disp_on_off(s_panel, false);
    err = first_error(err, esp_lcd_panel_disp_sleep(s_panel, true));    // SLPIN + 120 ms
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "panel sleep: %s", esp_err_to_name(err));
    }
    s_asleep = true;
    return err;
}

esp_err_t display_sleep_exit(void)
{
    if (!s_asleep) {
        return ESP_OK;
    }

    // 1-2. Panel out of sleep, then on (it shows its retained GRAM, dark
    //      until the backlight comes on)
    esp_err_t err = esp_lcd_panel_disp_sleep(s_panel, false);          // SLPOUT + 120 ms
    err = first_error(err, esp_lcd_panel_disp_on_off(s_panel, true));
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "panel wake: %s", esp_err_to_name(err));
    }

    // 3. Draw a fresh frame before the light comes on
    display_lock(-1);
    lv_obj_t *scr = lv_screen_active();
    if (scr != NULL) {
        lv_obj_invalidate(scr);
    }
    lv_refr_now(s_disp);
    display_unlock();

    // 4. Backlight back to what it was
    display_backlight_set(s_backlight_before_sleep);

    // 5. Restart LVGL timers
    s_asleep = false;
    s_lvgl_parked = false;
    xTaskNotifyGive(s_lvgl_task);
    return err;
}

bool display_is_asleep(void)
{
    return s_asleep;
}
