#pragma once

// DT018BTFT (ILI9163, 128x160) display + LVGL port.
//
// display_init() brings up the SPI bus, the ILI9163 panel and LVGL (tick,
// draw buffers, flush path) and starts the LVGL task. The backlight stays off
// until display_backlight_set(true), so the UI can draw its first frame first.
//
// Threading: LVGL is not thread-safe. Code running inside LVGL callbacks
// (timers, events) already holds the lock. Any other task must wrap LVGL calls
// in display_lock() / display_unlock().

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DISPLAY_H_RES   128
#define DISPLAY_V_RES   160

esp_err_t display_init(void);

// Take the LVGL lock. timeout_ms < 0 waits forever. Returns true if taken.
// Recursive: the same task may take it more than once.
bool display_lock(int timeout_ms);
void display_unlock(void);

// Backlight is powered from the AP3012 boost rail (BOOST_SHDN_N).
void display_backlight_set(bool on);

// Sleep (used by sleep_mode). Enter: stops LVGL (the LVGL task finishes any
// lv_timer_handler() in progress, then blocks; no LVGL timers run and nothing
// is rendered), switches the backlight off and puts the panel into DISPOFF +
// SLPIN. Exit: SLPOUT + DISPON, redraws the active screen, then restores the
// backlight and restarts LVGL, so the first frame is drawn before the light
// comes on. Both are no-ops when already in that state. Call them from one
// task, never while holding display_lock().
esp_err_t display_sleep_enter(void);
esp_err_t display_sleep_exit(void);
bool display_is_asleep(void);

#ifdef __cplusplus
}
#endif
