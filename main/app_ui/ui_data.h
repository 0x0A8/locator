#pragma once

// Fills the SquareLine screens with live data: status bar (battery, time,
// recording ping), journey editor, journey viewer, journey graph viewer,
// position and elevation screens.
//
// Labels refresh twice a second and charts every 5 s, only on the screen being
// shown (and on a screen as soon as it starts sliding in).
//
// LVGL context only. The battery level arrives from another task through
// ui_app_set_battery() (ui_app.h).

#ifdef __cplusplus
extern "C" {
#endif

// Call after ui_init(), ui_journeys_init() and ui_controls_init()
void ui_data_init(void);

// Shows `text` (copied, up to 39 chars) in the red pop-up for a few seconds,
// on whatever screen is showing. Only "save failed" outranks it.
void ui_data_flash_popup(const char *text);

// Settings "calibrate altitude" button: calibrates the barometer from recent
// GPS fixes (nav_state_calibrate_now) and shows the result in the pop-up.
void ui_data_calibrate_altitude(void);

#ifdef __cplusplus
}
#endif
