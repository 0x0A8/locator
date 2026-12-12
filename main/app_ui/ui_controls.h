#pragma once

// Encoder control of the on-screen buttons, journey selectors and settings
// switches.
//
// There is no touchscreen, so "hover" is the control the encoder has selected:
//   slow turn       moves the hover between the screen's controls (none is
//                   hovered at first; the first detent hovers one)
//   press           a button shows its pressed color while held and acts on
//                   release; a selector opens, then slow turns scroll the
//                   journeys and a second press closes it; a switch flips
//                   (with its knob animation) and its setting is saved
//   press, nothing  hovers the first control (no action)
//   hovered
// The hover clears after a few idle seconds, and on every screen change.
// Delete needs a second press within 3 s ("confirm delete?").
// The journey editor's pause button is hidden (and skipped by the hover)
// unless a journey is recording; it sits faint until hovered.
//
// Look: the colors are the UI_* defines at the top of ui_controls.c. Hover,
// pressed, open and armed are LVGL states (FOCUSED, PRESSED, EDITED, CHECKED)
// set on the control and on its text label, so they can also be styled in
// SquareLine.
//
// LVGL context only.

#include <stdbool.h>
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

// Call after ui_init() and ui_journeys_init()
void ui_controls_init(void);

// Slow detent on `screen` (dir +1 CW, -1 CCW). Returns false if the screen
// has no controls.
bool ui_controls_step(lv_obj_t *screen, int dir);

// Encoder button edge on `screen`
void ui_controls_press(lv_obj_t *screen, bool pressed);

// Drops hover, open selectors and pending confirmations (screen change)
void ui_controls_reset(void);

#ifdef __cplusplus
}
#endif
