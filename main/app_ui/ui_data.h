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

#ifdef __cplusplus
}
#endif
