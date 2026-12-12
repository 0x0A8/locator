#pragma once

// Sleep mode: after SLEEP_TIMEOUT_MS without encoder input the screen goes dark
// and the device sleeps until the encoder moves.
//
// Entering: the encoder arms a GPIO wake (its pulse counter stops, so the
// chip can light-sleep), LVGL stops, the backlight and panel switch off, and
// the GNSS is told the screen is asleep (it parks after 5 s unless a journey
// is recording). Waking reverses this. The input that woke the device is
// swallowed (sleep_mode_drop_input), so a press or a spin does not act on the
// screen.
//
// Wake confirmation: any edge on an encoder pin wakes the chip, but the screen
// stays dark while the encoder runs for up to SLEEP_WAKE_WINDOW_MS. Only a
// press, or at least SLEEP_WAKE_COUNTS of net rotation (more than one detent,
// i.e. a 2+ detent flick), wakes the screen; otherwise the device goes back
// to sleep without touching the display or the GNSS. A one-detent jiggle or
// contact noise can never reach that count.
//
// No LVGL calls are made here: display_sleep_enter/exit own that.

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SLEEP_TIMEOUT_MS        60000   // no encoder input -> sleep
#define SLEEP_SWALLOW_QUIET_MS  300     // swallow ends after this long without input...
#define SLEEP_SWALLOW_MAX_MS    1000    // ...or at the latest this long after the wake
#define SLEEP_WAKE_WINDOW_MS    250     // watch the encoder this long after a pin wake...
// ...for this much net rotation (raw quadrature counts, 4 per detent). The edge
// that woke the chip is not counted, so one noisy detent gives at most 3-4.
#define SLEEP_WAKE_COUNTS       5

typedef enum {
    SLEEP_BLOCK_BOOT       = 1 << 0,    // boot animation running
    SLEEP_BLOCK_JOURNEY_IO = 1 << 1,    // journey worker saving, loading or deleting
    SLEEP_BLOCK_SHUTDOWN   = 1 << 2,    // low-battery shutdown in progress (power_off.c)
} sleep_block_t;

// Starts the sleep task. Call after ui_app_start(). SLEEP_BLOCK_BOOT starts set.
esp_err_t sleep_mode_init(void);

// Holds sleep off while any reason is set. The full timeout restarts once the
// last reason is cleared. Safe from any task, and before sleep_mode_init().
void sleep_mode_block(sleep_block_t reason, bool on);

bool sleep_mode_is_asleep(void);

// Low-battery shutdown: blocks sleep (SLEEP_BLOCK_SHUTDOWN), then has the sleep
// task switch the screen off (if it is on) and tell the GNSS the screen is
// off. From then on encoder wakes are ignored: the screen never comes back.
// Waits up to timeout_ms. Returns ESP_ERR_INVALID_STATE if the sleep task is
// not running (the caller must switch the display off itself).
esp_err_t sleep_mode_shutdown(uint32_t timeout_ms);

// True right after a wake, while the waking input should be discarded: until
// the button is released and there has been no encoder input for
// SLEEP_SWALLOW_QUIET_MS, or SLEEP_SWALLOW_MAX_MS after the wake, whichever
// comes first. Once false it stays false until the next wake.
bool sleep_mode_drop_input(void);

// Milliseconds since the last wake, or since boot if there has been none.
int64_t sleep_mode_ms_since_wake(void);

#ifdef __cplusplus
}
#endif
