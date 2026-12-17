#pragma once

// Position screen map: a 109x83 canvas at 1 px = 20/3 m (about 727 x 554 m),
// north-up, centered on the current position. Draws, bottom to top,
// background, 200 m UTM grid, contours, water, roads, trails (from
// map_store), the active journey's track and a position marker. Replaces the
// SquareLine track chart in the same spot. LVGL task only.

#include <stdbool.h>
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

// Creates the canvas on `screen` (x = -2, y = 23, centered, like the old chart).
void ui_map_init(lv_obj_t *screen);

// Redraws if the position moved at least 1 px (6.7 m), the track changed, or
// the map/position availability changed. have_pos false: background only,
// with a "NO FIX" note.
void ui_map_refresh(bool have_pos, double lat_deg, double lon_deg);

#ifdef __cplusplus
}
#endif
