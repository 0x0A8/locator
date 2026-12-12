#pragma once

// Plots journey data into the generated SquareLine charts.
//
// Each chart gets its own fixed point buffers (attached to the chart's first
// series as external arrays), so updating a chart never allocates.
//
// LVGL context only.

#include <stdint.h>
#include <stdbool.h>
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

// Most points drawn per chart. Longer data is thinned to evenly spaced points
// by the caller; the charts are only ~100 px wide anyway.
#define UI_CHART_MAX_POINTS     100

typedef struct {
    lv_obj_t *chart;
    lv_obj_t *y_scale;              // Y-axis scale to relabel, or NULL
    lv_chart_series_t *series;
    bool scatter;
    int32_t x[UI_CHART_MAX_POINTS]; // scatter charts only
    int32_t y[UI_CHART_MAX_POINTS];
} ui_chart_t;

// Takes over a generated chart (its first series; one is added if missing).
// The chart starts empty.
void ui_chart_bind(ui_chart_t *c, lv_obj_t *chart, lv_obj_t *y_scale);

// Removes all points.
void ui_chart_clear(ui_chart_t *c);

// Position track (scatter chart): n points of lat/lon in degrees, drawn as a
// line, north up, equal meters per pixel on both axes, centered and fitted to
// the chart with a small margin.
void ui_chart_show_track(ui_chart_t *c, const double *lat, const double *lon, int n);

// Elevation over time (line chart): n altitudes in meters (NAN = gap), drawn in
// the selected unit system (feet or meters, units.h). The Y range is rounded
// to even steps and the Y-axis scale relabeled.
void ui_chart_show_elevation(ui_chart_t *c, const float *alt_m, int n);

#ifdef __cplusplus
}
#endif
