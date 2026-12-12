#pragma once

// Low-battery shutdown.
//
// The board has no latch or load switch on its 3.3 V rail, so "off" is ESP32
// deep sleep with everything else in its lowest-power state: the active
// journey saved, the GNSS parked (a 3 s run per hour; it cannot be switched
// off without hanging until a power cycle, see gps_config.c), the panel in
// SLPIN, the backlight boost off and the BMP581 in deep standby. Only the
// encoder button wakes it (or a POWER_OFF_TIMER_WAKE_S timer if the button
// was held down or its wake could not be armed).
//
// After that wake, power_off_check_wake() keeps the device off until the
// battery shows at least BATTERY_RESUME_PCT, without touching the display or
// the parked GNSS. A cold power-on always boots: GNSS setup has to run to park
// the module, so the main loop's cutoff check shuts it down again if needed.

#include "battery.h"

#ifdef __cplusplus
extern "C" {
#endif

// Consecutive cutoff readings before the main loop shuts down, so one dip
// under load (backlight, GNSS search) does not do it
#define POWER_OFF_CUTOFF_READS      3
// Longest wait for the GNSS to reach PARKED (gps_power_park_now skips the
// usual debounce and nav-data save)
#define POWER_OFF_GPS_PARK_MS       10000
// Longest wait for the sleep task to switch the screen off
#define POWER_OFF_SCREEN_WAIT_MS    3000
// Longest wait for a journey save the UI already started
#define POWER_OFF_SAVE_WAIT_MS      30000
// Longest wait for the button to be released before arming its wake
#define POWER_OFF_RELEASE_WAIT_MS   2000
// Timer wake used instead of the button when it is held or cannot be armed
#define POWER_OFF_TIMER_WAKE_S      60

// Call right after battery_init(), before the barometer, GNSS and display
// start. Returns if the device should boot; otherwise goes back to deep sleep.
void power_off_check_wake(void);

// Saves the journey, parks everything and enters deep sleep. Never returns.
// Call from the main service loop (it blocks for several seconds).
void power_off_low_battery(const battery_status *batt) __attribute__((noreturn));

#ifdef __cplusplus
}
#endif
