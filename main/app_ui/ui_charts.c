// Journey charts (see ui_charts.h).

#include "ui_charts.h"

#include <math.h>

#include "units.h"

#define DEG_TO_RAD_D            (3.14159265358979323846 / 180.0)
#define M_PER_DEG_LAT           110574.0        // meters per degree of latitude
#define M_PER_DEG_LON_EQ        111320.0        // meters per degree of longitude at the equator

// Track charts work in decimeters, so short tracks still have resolution
#define TRACK_UNITS_PER_M       10.0
// Smallest area a track chart shows (meters across the chart's shorter side),
// so a standing-still track is a dot, not zoomed-in GPS noise
#define TRACK_MIN_SPAN_M        20.0
#define TRACK_MARGIN            1.15            // 15% border around the track

// The generated elevation scales label 3 major ticks: 2 intervals
#define ELEV_AXIS_INTERVALS     2

void ui_chart_bind(ui_chart_t *c, lv_obj_t *chart, lv_obj_t *y_scale)
{
    c->chart = chart;
    c->y_scale = y_scale;
    c->series = NULL;
    if (chart == NULL) {
        return;
    }
    c->scatter = lv_chart_get_type(chart) == LV_CHART_TYPE_SCATTER;
    c->series = lv_chart_get_series_next(chart, NULL);
    if (c->series == NULL) {
        c->series = lv_chart_add_series(chart, lv_color_white(), LV_CHART_AXIS_PRIMARY_Y);
    }

    for (int i = 0; i < UI_CHART_MAX_POINTS; i++) {
        c->x[i] = LV_CHART_POINT_NONE;
        c->y[i] = LV_CHART_POINT_NONE;
    }
    // Replace SquareLine's placeholder data with our buffers. Set them before
    // the point count grows past the placeholder arrays.
    lv_chart_set_series_ext_y_array(chart, c->series, c->y);
    if (c->scatter) {
        lv_chart_set_series_ext_x_array(chart, c->series, c->x);
    }
    ui_chart_clear(c);
}

void ui_chart_clear(ui_chart_t *c)
{
    if (c->chart == NULL) {
        return;
    }
    c->x[0] = LV_CHART_POINT_NONE;
    c->y[0] = LV_CHART_POINT_NONE;
    lv_chart_set_point_count(c->chart, 1);
    lv_chart_refresh(c->chart);
}

/* ---------- Position track ---------- */

void ui_chart_show_track(ui_chart_t *c, const double *lat, const double *lon, int n)
{
    if (c->chart == NULL) {
        return;
    }
    if (n > UI_CHART_MAX_POINTS) {
        n = UI_CHART_MAX_POINTS;
    }
    if (n <= 0) {
        ui_chart_clear(c);
        return;
    }

    double lat_min = lat[0], lat_max = lat[0], lon_min = lon[0], lon_max = lon[0];
    for (int i = 1; i < n; i++) {
        lat_min = fmin(lat_min, lat[i]);
        lat_max = fmax(lat_max, lat[i]);
        lon_min = fmin(lon_min, lon[i]);
        lon_max = fmax(lon_max, lon[i]);
    }
    const double lat_c = (lat_min + lat_max) / 2.0;
    const double lon_c = (lon_min + lon_max) / 2.0;

    // Local flat projection around the track's center, in chart units
    const double ky = M_PER_DEG_LAT * TRACK_UNITS_PER_M;
    const double kx = M_PER_DEG_LON_EQ * cos(lat_c * DEG_TO_RAD_D) * TRACK_UNITS_PER_M;
    for (int i = 0; i < n; i++) {
        c->x[i] = (int32_t)lround((lon[i] - lon_c) * kx);
        c->y[i] = (int32_t)lround((lat[i] - lat_c) * ky);
    }

    // Same units per pixel on both axes, so the track keeps its true shape
    lv_obj_update_layout(c->chart);
    double w = lv_obj_get_content_width(c->chart);
    double h = lv_obj_get_content_height(c->chart);
    if (w < 1) w = 1;
    if (h < 1) h = 1;
    double span_x = (lon_max - lon_min) * kx;
    double span_y = (lat_max - lat_min) * ky;
    double per_px = fmax(span_x / w, span_y / h);
    per_px = fmax(per_px, TRACK_MIN_SPAN_M * TRACK_UNITS_PER_M / fmin(w, h));
    per_px *= TRACK_MARGIN;

    int32_t half_x = (int32_t)ceil(per_px * w / 2.0);
    int32_t half_y = (int32_t)ceil(per_px * h / 2.0);
    lv_chart_set_axis_range(c->chart, LV_CHART_AXIS_PRIMARY_X, -half_x, half_x);
    lv_chart_set_axis_range(c->chart, LV_CHART_AXIS_PRIMARY_Y, -half_y, half_y);

    lv_chart_set_point_count(c->chart, (uint32_t)n);
    lv_chart_refresh(c->chart);
}

/* ---------- Elevation ---------- */

// Smallest "nice" range [lo, lo + intervals * step] that holds [min_v, max_v]
static void nice_range(float min_v, float max_v, int32_t *lo_out, int32_t *hi_out)
{
    static const int32_t steps[] = {
        5, 10, 20, 25, 50, 100, 200, 250, 500, 1000, 2000, 2500, 5000, 10000, 20000,
    };
    int32_t lo = 0, step = steps[0];
    for (size_t i = 0; i < sizeof(steps) / sizeof(steps[0]); i++) {
        step = steps[i];
        lo = (int32_t)floorf(min_v / (float)step) * step;
        if ((float)(lo + ELEV_AXIS_INTERVALS * step) >= max_v) {
            break;
        }
    }
    *lo_out = lo;
    *hi_out = lo + ELEV_AXIS_INTERVALS * step;
}

void ui_chart_show_elevation(ui_chart_t *c, const float *alt_m, int n)
{
    if (c->chart == NULL) {
        return;
    }
    if (n > UI_CHART_MAX_POINTS) {
        n = UI_CHART_MAX_POINTS;
    }

    // Drawn in the selected unit system (feet or meters)
    float min_v = INFINITY, max_v = -INFINITY;
    int valid = 0;
    for (int i = 0; i < n; i++) {
        if (isfinite(alt_m[i])) {
            float v = units_altitude(alt_m[i]);
            c->y[i] = (int32_t)lroundf(v);
            min_v = fminf(min_v, v);
            max_v = fmaxf(max_v, v);
            valid++;
        } else {
            c->y[i] = LV_CHART_POINT_NONE;
        }
    }
    if (valid == 0) {
        ui_chart_clear(c);
        return;
    }

    // A line needs two points: repeat a lone sample
    uint32_t count = (uint32_t)n;
    if (n == 1) {
        c->y[1] = c->y[0];
        count = 2;
    }

    int32_t lo, hi;
    nice_range(min_v, max_v, &lo, &hi);
    lv_chart_set_axis_range(c->chart, LV_CHART_AXIS_PRIMARY_Y, lo, hi);
    if (c->y_scale) {
        lv_scale_set_range(c->y_scale, lo, hi);
    }

    lv_chart_set_point_count(c->chart, count);
    lv_chart_refresh(c->chart);
}
