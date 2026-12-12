#pragma once

// Application side of the SquareLine Studio UI (generated code lives in /ui).
//
// ui_app_start() schedules the UI build on the LVGL task and returns. There,
// every generated screen is built (the boot animation plays, and the generated
// boot screen switches to Position after it), live data is bound to the
// screens, the first frame is drawn, the backlight is turned on, and rotary
// encoder events start being consumed:
//   fast clockwise gesture         -> next screen (slide left)
//   fast counter-clockwise gesture -> previous screen (slide right)
//   slow rotation                  -> move the hover between the screen's
//                                     buttons/selectors/switches, or scroll
//                                     an open selector (ui_controls.h)
//   press                          -> press the hovered button / open or
//                                     close the hovered selector / flip the
//                                     hovered switch
// Fast vs slow is decided in the encoder task; see encoder_gesture.h.
//
// Files in main/app_ui:
//   ui_app        this glue: build, navigation, encoder routing
//   ui_controls   hover/press/selector handling
//   ui_data       live data bindings (labels, charts, status bar)
//   ui_journeys   journey list/selection, background flash worker
//   ui_charts     track and elevation chart drawing
//   ui_frame_anim looping frame animations
//
// Screen ring (s_screen_ring in ui_app.c): Journey Editor -> Elevation ->
//              Position -> Journey Viewer -> Journey Graph Viewer -> Settings
//              -> (wraps)
//
// Requires display_init() first. Uses the encoder queue if encoder_init()
// succeeded, otherwise the UI still runs without input.

#include "esp_err.h"
#include "battery.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t ui_app_start(void);

// Hands the latest battery reading to the UI. Safe to call from any task, at
// any time (also before ui_app_start()). The status bars update within 0.5 s.
void ui_app_set_battery(const battery_status *status);

#ifdef __cplusplus
}
#endif
