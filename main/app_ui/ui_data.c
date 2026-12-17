// Live data on the SquareLine screens (see ui_data.h).

#include "ui_data.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"

#include "ui.h"
#include "ui_app.h"
#include "ui_charts.h"
#include "ui_frame_anim.h"
#include "ui_journeys.h"
#include "ui_map.h"
#include "battery.h"
#include "journey_manager.h"
#include "nav_state.h"
#include "bmp581.h"
#include "gps_config.h"
#include "settings.h"
#include "sleep_mode.h"
#include "units.h"

static const char *TAG = "ui_data";

#define LABEL_REFRESH_MS    500
#define CHART_REFRESH_MS    5000
// GPS data counts as live (no "no gps connection" pop-up) while the last
// RMC+GGA pair is at most this old. Periodic mode delivers a fix every ~8 s
// (up to 15 s without a signal); a refresh window runs at 1 Hz.
#define GPS_STALE_PERIODIC_MS   20000
#define GPS_STALE_REFRESH_MS    5000
// After a wake the GNSS is unparking (~0.4 s) and needs a run stage for a
// fresh fix: show the last fix without the pop-up for this long
#define GPS_WAKE_GRACE_MS       20000
// Periodic mode starts every run stage with a no-fix pair and then sleeps:
// keep showing the last valid fix this long so the display does not flicker
// between "GPS FIX" and "NO FIX" every cycle (2 missed 8 s cycles, or one 15 s
// no-signal cycle)
#define GPS_FIX_HOLD_MS         20000
// No "no gps connection" pop-up this soon after boot (boot animation, first search)
#define GPS_POPUP_BOOT_DELAY_MS 6000
#define GPS_UERE_M          3.0f        // fix precision estimate = HDOP x this
#define PING_FRAME_MS       227         // 11 frames, one 2.5 s loop (as in SquareLine)
// The BMP581 counts as failed ("altimeter disabled" pop-up) when it initialized
// but its altitude has been missing (no good reading for NAV_BARO_STALE_MS)
// for this long
#define ALT_STALE_POPUP_MS  15000

// Error pop-up ("save failed", "no gps connection", "altimeter disabled")
#define SAVE_POPUP_TEXT     "save failed"
#define GPS_POPUP_TEXT      "no gps connection"
#define ALT_POPUP_TEXT      "altimeter disabled"
#define NOCAL_POPUP_TEXT    "not calibrated"
#define WEAKGPS_POPUP_TEXT  "gps signal too weak"
#define CALFAIL_POPUP_TEXT  "calibration failed"
#define FLASH_POPUP_MS      3000        // one-off messages (calibrate altitude result)
#define POPUP_Y             17          // px from the top: just under the status bar
#define POPUP_FADE_MS       150
#define POPUP_BG            0x101418
#define POPUP_BORDER        0xFF3B30

/* ---------- Battery icons ----------
 * The battery gauge is battery_empty.png (an outline) with a rectangle drawn
 * inside it, as wide as the charge: white, red below BATT_LOW_PCT. If the
 * empty icon is not in the SquareLine export, the level icons are used
 * instead (full / half / empty by charge). main/CMakeLists.txt defines
 * UI_HAS_BATTERY_<LEVEL>_ICON for each icon file that exists in ui/images;
 * missing ones fall back to battery_half.
 *
 * The MCP73831 charge-status pin does not work on this board, so charging is
 * not shown.
 */
#if UI_HAS_BATTERY_FULL_ICON
LV_IMAGE_DECLARE(ui_img_battery_full_png);
#define BATTERY_IMG_FULL        (&ui_img_battery_full_png)
#else
#define BATTERY_IMG_FULL        (&ui_img_battery_half_png)
#endif
#if UI_HAS_BATTERY_EMPTY_ICON
LV_IMAGE_DECLARE(ui_img_battery_empty_png);
#define BATTERY_IMG_EMPTY       (&ui_img_battery_empty_png)
#else
#define BATTERY_IMG_EMPTY       (&ui_img_battery_half_png)
#endif
#if UI_HAS_BATTERY_CHARGING_ICON
LV_IMAGE_DECLARE(ui_img_battery_charging_png);
#define BATTERY_IMG_CHARGING    (&ui_img_battery_charging_png)
#else
#define BATTERY_IMG_CHARGING    (&ui_img_battery_half_png)
#endif
#define BATTERY_IMG_HALF        (&ui_img_battery_half_png)

// Fill rectangle, in battery_empty.png pixels (23 x 10). The hollow inside the
// outline is x 2..18, y 1..8; the fill keeps a 1 px gap to it, like
// battery_full.png does.
#define BATT_FILL_X             3
#define BATT_FILL_Y             2
#define BATT_FILL_W             15
#define BATT_FILL_H             6
#define BATT_LOW_PCT            25          // red below this
#define BATT_FILL_COLOR         0xFFFFFF
#define BATT_LOW_COLOR          0xFF3B30

/* ---------- Battery hand-off from the main task ---------- */

static portMUX_TYPE s_batt_mux = portMUX_INITIALIZER_UNLOCKED;
static battery_status s_batt;
static bool s_batt_have;

void ui_app_set_battery(const battery_status *status)
{
    if (status == NULL) {
        return;
    }
    taskENTER_CRITICAL(&s_batt_mux);
    s_batt = *status;
    s_batt_have = true;
    taskEXIT_CRITICAL(&s_batt_mux);
}

/* ---------- Status bar (every screen but boot) ---------- */

typedef struct {
    lv_obj_t **screen;
    lv_obj_t **battery_icon;
    lv_obj_t **battery_pct;
    lv_obj_t **time;
    lv_obj_t **pingdot;
    // Set up at init
    ui_frame_anim_t *ping;
    lv_obj_t *fill;             // battery gauge fill (child of the icon), or NULL
    int32_t fill_w;             // last width / color applied (-1: none yet)
    bool fill_low;
} status_bar_t;

#define BAR(scr, icon, pct, tm, dot)    { &(scr), &(icon), &(pct), &(tm), &(dot), NULL, NULL, -1, false }
static status_bar_t s_bars[] = {
    BAR(ui_journeyeditor,        ui_battery_indicator4, ui_battery_percentage4, ui_time4, ui_pingdot4),
    BAR(ui_journeyviewer,        ui_battery_indicator3, ui_battery_percentage3, ui_time3, ui_pingdot3),
    BAR(ui_journeygraphviewer,   ui_battery_indicator1, ui_battery_percentage1, ui_time1, ui_pingdot1),
    BAR(ui_Position,             ui_battery_indicator2, ui_battery_percentage2, ui_time2, ui_pingdot2),
    BAR(ui_elevation_gain_chart, ui_battery_indicator,  ui_battery_percentage,  ui_time,  ui_pingdot),
    BAR(ui_settings,             ui_battery_indicator5, ui_battery_percentage5, ui_time5, ui_pingdot5),
};
#define BAR_COUNT   (int)(sizeof(s_bars) / sizeof(s_bars[0]))

static const lv_image_dsc_t *const s_ping_frames[] = {
    &ui_img_dot_1_png, &ui_img_dot_2_png, &ui_img_dot_3_png, &ui_img_dot_4_png,
    &ui_img_dot_5_png, &ui_img_dot_6_png, &ui_img_dot_7_png, &ui_img_dot_8_png,
    &ui_img_dot_9_png, &ui_img_dot_10_png, &ui_img_dot_11_png,
};

/* ---------- State ---------- */

static ui_chart_t s_track2_chart;       // Journey graph viewer: selected journey's track
static ui_chart_t s_elev_chart;         // Elevation screen
static ui_chart_t s_elev2_chart;        // Journey graph viewer: selected journey's elevation

// Scratch buffers for chart data (LVGL task only)
static double s_lat[UI_CHART_MAX_POINTS];
static double s_lon[UI_CHART_MAX_POINTS];
static float  s_alt[UI_CHART_MAX_POINTS];

static bool s_ping_running;
static uint32_t s_seen_gen;

// Last valid position, shown when the fix is lost
static bool s_have_fix;
static double s_fix_lat, s_fix_lon;

// Since when the barometric altitude has been missing (esp_timer us), -1 = it is not
static int64_t s_alt_missing_since_us = -1;

// Everything one refresh needs, read once
typedef struct {
    nav_snapshot_t nav;
    float alt_m;                // barometric altitude, NAN when stale (NAV_BARO_STALE_MS)
    bool alt_lost;              // alt_m missing for ALT_STALE_POPUP_MS or more
    bool gps_live;              // GPS data arriving (not stale)
    bool fix;                   // a valid fix to show: nav.last_fix (held, see GPS_FIX_HOLD_MS)
    bool batt_have;
    battery_status batt;
    bool recording;
    char time[8];
} ctx_t;

/* ---------- Helpers ---------- */

// Only touches the label (and redraws it) if the text changed
static void set_text(lv_obj_t *label, const char *text)
{
    if (label == NULL) {
        return;
    }
    const char *cur = lv_label_get_text(label);
    if (cur != NULL && strcmp(cur, text) == 0) {
        return;
    }
    lv_label_set_text(label, text);
}

static void fmt_hms(char *buf, size_t size, int64_t s)
{
    if (s < 0) {
        s = 0;
    }
    snprintf(buf, size, "%02d:%02d:%02d", (int)(s / 3600), (int)(s / 60 % 60), (int)(s % 60));
}

// Unsigned degrees minutes seconds: "42 20'35\""
static void fmt_dms(char *buf, size_t size, double deg)
{
    long total = lround(fabs(deg) * 3600.0);
    snprintf(buf, size, "%ld %02ld'%02ld\"", total / 3600, (total % 3600) / 60, total % 60);
}

static int even_index(int k, int n_out, int total)
{
    return n_out <= 1 ? 0 : (int)(((int64_t)k * (total - 1)) / (n_out - 1));
}

// Copies the live journey graph (current journey, or the last one until a new
// journey starts) into the scratch buffers, thinned to evenly spaced points.
static int copy_live_graph(bool track, bool alt)
{
    journey_lock();
    int total = journey_graph_count();
    const double *lats = journey_graph_lats();
    const double *lons = journey_graph_lons();
    const float *alts = journey_graph_altitudes();
    int n = total < UI_CHART_MAX_POINTS ? total : UI_CHART_MAX_POINTS;
    for (int k = 0; k < n; k++) {
        int i = even_index(k, n, total);
        if (track) {
            s_lat[k] = lats[i];
            s_lon[k] = lons[i];
        }
        if (alt) {
            s_alt[k] = alts[i];
        }
    }
    journey_unlock();
    return n;
}

static int count_finite(const float *v, int n)
{
    int k = 0;
    for (int i = 0; i < n; i++) {
        if (isfinite(v[i])) {
            k++;
        }
    }
    return k;
}

static int copy_view(const ui_journey_view_t *v)
{
    for (int k = 0; k < v->n; k++) {
        s_lat[k] = v->pts[k].latitude;
        s_lon[k] = v->pts[k].longitude;
        s_alt[k] = v->pts[k].altitude_m;
    }
    return v->n;
}

static bool gps_is_live(const nav_snapshot_t *nav, gps_power_state_t st, int64_t ms_since_wake)
{
    if (!nav->has_gps || nav->gps_age_ms < 0) {
        return false;
    }
    if (ms_since_wake < GPS_WAKE_GRACE_MS) {
        return true;
    }
    int64_t limit = (st == GPS_POWER_REFRESH) ? GPS_STALE_REFRESH_MS : GPS_STALE_PERIODIC_MS;
    return nav->gps_age_ms <= limit;
}

// A valid fix to show: the GPS is live and the last valid fix is recent, or,
// just after a wake, whatever fix there was before sleeping
static bool gps_fix_held(const nav_snapshot_t *nav, bool live, int64_t ms_since_wake)
{
    if (!live || nav->fix_age_ms < 0) {
        return false;
    }
    return nav->fix_age_ms <= GPS_FIX_HOLD_MS || ms_since_wake < GPS_WAKE_GRACE_MS;
}

static void build_ctx(ctx_t *c)
{
    nav_state_get(&c->nav);
    int64_t since_wake = sleep_mode_ms_since_wake();
    c->gps_live = gps_is_live(&c->nav, gps_power_get_state(), since_wake);
    c->fix = gps_fix_held(&c->nav, c->gps_live, since_wake);

    // baro_now keeps the last good reading forever; this getter goes NAN once
    // that reading is stale, so a BMP581 failing after boot shows up
    c->alt_m = nav_state_get_altitude_m();
    int64_t now_us = esp_timer_get_time();
    if (isfinite(c->alt_m)) {
        s_alt_missing_since_us = -1;
    } else if (s_alt_missing_since_us < 0) {
        s_alt_missing_since_us = now_us;
    }
    c->alt_lost = s_alt_missing_since_us >= 0
                  && now_us - s_alt_missing_since_us >= (int64_t)ALT_STALE_POPUP_MS * 1000;

    taskENTER_CRITICAL(&s_batt_mux);
    c->batt = s_batt;
    c->batt_have = s_batt_have;
    taskEXIT_CRITICAL(&s_batt_mux);

    c->recording = ui_journeys_recording();

    // Local time, 12- or 24-hour (settings). Once GPS has set the clock it
    // keeps running from the system timer, so the time carries on without a fix.
    if (c->nav.time_set) {
        time_t now = time(NULL);
        struct tm tm;
        localtime_r(&now, &tm);
        if (settings_time_24h()) {
            snprintf(c->time, sizeof(c->time), "%02d:%02d", tm.tm_hour, tm.tm_min);
        } else {
            int h12 = tm.tm_hour % 12 == 0 ? 12 : tm.tm_hour % 12;
            snprintf(c->time, sizeof(c->time), "%d:%02d", h12, tm.tm_min);
        }
    } else {
        strlcpy(c->time, "--:--", sizeof(c->time));
    }

    const gps_data_t *g = &c->nav.last_fix;
    if (c->fix) {
        s_have_fix = true;
        s_fix_lat = g->latitude;
        s_fix_lon = g->longitude;
    }
}

/* ---------- Status bar ---------- */

#if UI_HAS_BATTERY_EMPTY_ICON

// Puts the gauge fill inside `icon`, which is switched to the empty outline.
// The fill is placed where lv_image actually draws the picture in the object
// (its inner align, centered by default), so icons wider than the picture
// (the journey editor and settings ones are 28 px) line up too.
static lv_obj_t *battery_fill_create(lv_obj_t *icon)
{
    lv_image_set_src(icon, BATTERY_IMG_EMPTY);
    lv_obj_update_layout(icon);

    lv_area_t obj_area, img_area;
    lv_obj_get_coords(icon, &obj_area);
    lv_area_set(&img_area, 0, 0, lv_image_get_src_width(icon) - 1, lv_image_get_src_height(icon) - 1);
    lv_area_align(&obj_area, &img_area, (lv_align_t)lv_image_get_inner_align(icon),
                  lv_image_get_offset_x(icon), lv_image_get_offset_y(icon));
    // Child positions count from the parent's content area
    int32_t border = lv_obj_get_style_border_width(icon, LV_PART_MAIN);
    int32_t x0 = obj_area.x1 + border + lv_obj_get_style_pad_left(icon, LV_PART_MAIN);
    int32_t y0 = obj_area.y1 + border + lv_obj_get_style_pad_top(icon, LV_PART_MAIN);

    lv_obj_t *fill = lv_obj_create(icon);
    lv_obj_remove_style_all(fill);      // no theme background, border, radius or padding
    lv_obj_remove_flag(fill, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_bg_opa(fill, LV_OPA_COVER, LV_PART_MAIN);
    lv_obj_set_style_bg_color(fill, lv_color_hex(BATT_FILL_COLOR), LV_PART_MAIN);
    lv_obj_set_pos(fill, img_area.x1 - x0 + BATT_FILL_X, img_area.y1 - y0 + BATT_FILL_Y);
    lv_obj_set_size(fill, BATT_FILL_W, BATT_FILL_H);
    lv_obj_add_flag(fill, LV_OBJ_FLAG_HIDDEN);     // until there is a reading
    return fill;
}

// Fill as wide as the charge (b == NULL: no reading, empty outline)
static void battery_fill_set(status_bar_t *bar, const battery_status *b)
{
    if (bar->fill == NULL) {
        return;
    }
    int32_t w = 0;
    bool low = false;
    if (b != NULL) {
        int pct = b->percentage > 100 ? 100 : b->percentage;
        w = (pct * BATT_FILL_W + 50) / 100;
        if (pct > 0 && w < 1) {
            w = 1;                      // a sliver while there is any charge
        }
        low = pct < BATT_LOW_PCT;
    }
    if (w == bar->fill_w && low == bar->fill_low) {
        return;
    }
    if (w > 0) {
        lv_obj_set_width(bar->fill, w);
        lv_obj_set_style_bg_color(bar->fill, lv_color_hex(low ? BATT_LOW_COLOR : BATT_FILL_COLOR),
                                  LV_PART_MAIN);
    }
    lv_obj_set_flag(bar->fill, LV_OBJ_FLAG_HIDDEN, w == 0);
    bar->fill_w = w;
    bar->fill_low = low;
}

#else

// Level icon by charge (the charge-status pin does not work, so never "charging")
static const lv_image_dsc_t *battery_icon(const battery_status *b)
{
    if (b->percentage > 70) {
        return BATTERY_IMG_FULL;
    }
    return b->percentage > 30 ? BATTERY_IMG_HALF : BATTERY_IMG_EMPTY;
}

#endif

static void refresh_status(status_bar_t *bar, const ctx_t *c)
{
    bool have = c->batt_have && c->batt.valid;
    char pct[8] = "--%";
    if (have) {
        snprintf(pct, sizeof(pct), "%u%%", c->batt.percentage);
    }
#if UI_HAS_BATTERY_EMPTY_ICON
    battery_fill_set(bar, have ? &c->batt : NULL);
#else
    // Always set the icon: the SquareLine placeholders differ per screen, so
    // none may stay up while there is no reading.
    const lv_image_dsc_t *src = have ? battery_icon(&c->batt) : BATTERY_IMG_HALF;
    lv_obj_t *icon = *bar->battery_icon;
    if (icon && lv_image_get_src(icon) != src) {
        lv_image_set_src(icon, src);
    }
#endif
    set_text(*bar->battery_pct, pct);
    set_text(*bar->time, c->time);
}

// Ping dots play while recording and rest on their first frame otherwise
static void update_ping(bool recording)
{
    if (recording == s_ping_running) {
        return;
    }
    s_ping_running = recording;
    for (int i = 0; i < BAR_COUNT; i++) {
        if (s_bars[i].ping == NULL) {
            continue;
        }
        if (recording) {
            ui_frame_anim_resume(s_bars[i].ping);
        } else {
            ui_frame_anim_pause(s_bars[i].ping);
            ui_frame_anim_set_frame(s_bars[i].ping, 0);
        }
    }
}

/* ---------- Unit formatting (selected unit system, units.h) ---------- */

// "1234 ft" / "376 m" (space = false: "1234ft"); "-- ft" when m is not finite
static void fmt_altitude(char *buf, size_t size, float m, bool space)
{
    const char *sep = space ? " " : "";
    if (isfinite(m)) {
        snprintf(buf, size, "%ld%s%s", lroundf(units_altitude(m)), sep, units_altitude_unit());
    } else {
        snprintf(buf, size, "--%s%s", sep, units_altitude_unit());
    }
}

// Distance unit in capitals, as the journey viewer shows it
static const char *distance_unit_caps(void)
{
    return units_get_system() == UNITS_METRIC ? "KM" : "MI";
}

/* ---------- Screens: labels ---------- */

// Current journey's average speed in mph over its moving time (paused time
// left out); 0 before any time has passed
static float live_avg_mph(const journey_t *j, int64_t total_s)
{
    return total_s > 0 ? (float)(units_m_to_mi(j->total_distance_m) / ((double)total_s / 3600.0)) : 0.0f;
}

static void labels_journey_editor(const ctx_t *c)
{
    char buf[16];
    if (c->recording) {
        fmt_hms(buf, sizeof(buf), ui_journeys_elapsed_s());
    } else {
        strlcpy(buf, "--:--", sizeof(buf));
    }
    set_text(ui_TOTALTIME2, buf);

    const char *action;
    switch (ui_journeys_busy()) {
    case UI_JOURNEY_STARTING:   action = "starting...";  break;
    case UI_JOURNEY_STOPPING:   action = "saving...";    break;
    default:                    action = c->recording ? "end journey" : "begin journey"; break;
    }
    set_text(ui_beginendjourneytext, action);
}

static void labels_journey_viewer(const ctx_t *c)
{
    (void)c;
    const ui_journey_view_t *v;
    ui_journey_sel_t sel = ui_journeys_selection(&v);

    bool have = false;
    float ascent_m = 0;
    double dist_m = 0;
    float avg_mph = 0;
    int64_t total_s = 0;

    if (sel == UI_JOURNEY_SEL_CURRENT) {
        journey_t j = journey_get_active();
        total_s = ui_journeys_elapsed_s();
        ascent_m = j.total_ascent_m;
        dist_m = j.total_distance_m;
        avg_mph = live_avg_mph(&j, total_s);
        have = true;
    } else if (sel == UI_JOURNEY_SEL_SAVED && v != NULL && v->ok) {
        ascent_m = v->meta.total_ascent_m;
        dist_m = v->meta.total_distance_m;
        avg_mph = v->meta.avg_speed_mph;
        total_s = (int64_t)(v->meta.end_time - v->meta.start_time);
        have = true;
    }

    char buf[24];
    if (have) {
        fmt_altitude(buf, sizeof(buf), ascent_m, true);
        set_text(ui_ELEVATIONGAIN, buf);
        snprintf(buf, sizeof(buf), "%.2f %s", units_distance(dist_m), distance_unit_caps());
        set_text(ui_DISTANCETRAVELED, buf);
        snprintf(buf, sizeof(buf), "%.2f", units_speed(avg_mph));
        set_text(ui_AVERAGESPEED, buf);
        fmt_hms(buf, sizeof(buf), total_s);
        set_text(ui_TOTALTIME, buf);
    } else {
        fmt_altitude(buf, sizeof(buf), NAN, true);
        set_text(ui_ELEVATIONGAIN, buf);
        snprintf(buf, sizeof(buf), "-- %s", distance_unit_caps());
        set_text(ui_DISTANCETRAVELED, buf);
        set_text(ui_AVERAGESPEED, "--");
        set_text(ui_TOTALTIME, "--:--:--");
    }
    set_text(ui_MPH, units_speed_unit());
}

static void labels_journey_graph_viewer(const ctx_t *c)
{
    (void)c;
    const ui_journey_view_t *v;
    ui_journey_sel_t sel = ui_journeys_selection(&v);

    float peak_m = NAN;
    if (sel == UI_JOURNEY_SEL_CURRENT) {
        peak_m = journey_get_active().max_altitude_m;
    } else if (sel == UI_JOURNEY_SEL_SAVED && v != NULL && v->ok) {
        peak_m = v->meta.max_altitude_m;
    }

    char buf[16];
    fmt_altitude(buf, sizeof(buf), peak_m, false);
    set_text(ui_PEAKALTITUDE, buf);
}

static void labels_elevation(const ctx_t *c)
{
    char buf[16];
    fmt_altitude(buf, sizeof(buf), c->alt_m, true);
    set_text(ui_CURRENTELEV, buf);

    // Peak of the current journey, or since power-on when not recording. The
    // journey's peak only grows on GPS fixes: until it has one, the barometric
    // peak since power-on stands in.
    float peak_m = c->recording ? journey_get_active().max_altitude_m : NAN;
    if (!isfinite(peak_m)) {
        peak_m = nav_state_get_alt_peak();
    }
    fmt_altitude(buf, sizeof(buf), peak_m, true);
    set_text(ui_PEAKELEV, buf);

    // "C" once the barometer has a calibrated reference (GPS, by hand, or one
    // saved from an earlier boot), "NC" on the standard atmosphere
    set_text(ui_calibrationIcon, bmp581_get_cal_source() == BMP581_CAL_NONE ? "NC" : "C");
}

static void labels_position(const ctx_t *c)
{
    char buf[24];

    // Current journey's average speed ("--" when not recording)
    if (c->recording) {
        journey_t j = journey_get_active();
        snprintf(buf, sizeof(buf), "%.2f", units_speed(live_avg_mph(&j, ui_journeys_elapsed_s())));
        set_text(ui_AVERAGESPEED2, buf);
    } else {
        set_text(ui_AVERAGESPEED2, "--");
    }
    set_text(ui_MPH2, units_speed_unit());

    if (s_have_fix) {
        fmt_dms(buf, sizeof(buf), s_fix_lat);
        set_text(ui_LAT, buf);
        fmt_dms(buf, sizeof(buf), s_fix_lon);
        set_text(ui_LONG, buf);
        set_text(ui_Nsign, s_fix_lat >= 0 ? "N" : "S");
        set_text(ui_Wsign, s_fix_lon >= 0 ? "E" : "W");
    } else {
        set_text(ui_LAT, "--");
        set_text(ui_LONG, "--");
        set_text(ui_Nsign, "");         // no hemisphere yet (not SquareLine's "N" / "W")
        set_text(ui_Wsign, "");
    }

    if (!c->gps_live) {
        set_text(ui_SATCOUNT, "#SAT --");
        set_text(ui_GPS_FIX, "NO GPS");
        return;
    }
    // Held fix while there is one, so the count does not drop to the no-fix
    // pair at the start of every periodic run
    const gps_data_t *g = c->fix ? &c->nav.last_fix : &c->nav.gps;
    snprintf(buf, sizeof(buf), "#SAT %u", g->satellites_used);
    set_text(ui_SATCOUNT, buf);

    if (!c->fix) {
        set_text(ui_GPS_FIX, "NO FIX");
    } else if (g->hdop > 0.0f) {
        long est = lroundf(units_altitude(g->hdop * GPS_UERE_M));   // ft or m
        snprintf(buf, sizeof(buf), "GPS FIX +%ld%s", est < 1 ? 1 : est, units_altitude_unit());
        set_text(ui_GPS_FIX, buf);
    } else {
        set_text(ui_GPS_FIX, "GPS FIX");
    }
}

// Settings: estimated outside temperature (BMP581, BMP581_TEMP_OFFSET_C applied)
static void labels_settings(const ctx_t *c)
{
    (void)c;
    float t_c = nav_state_get_temperature_c();
    char buf[16];
    if (isfinite(t_c)) {
        snprintf(buf, sizeof(buf), "%ld\xC2\xB0 %s", lroundf(units_temperature(t_c)), units_temperature_unit());
    } else {
        snprintf(buf, sizeof(buf), "--\xC2\xB0 %s", units_temperature_unit());
    }
    set_text(ui_temperature, buf);
}

static void refresh_labels(lv_obj_t *scr, const ctx_t *c)
{
    for (int i = 0; i < BAR_COUNT; i++) {
        if (*s_bars[i].screen == scr) {
            refresh_status(&s_bars[i], c);
            break;
        }
    }
    if (scr == ui_journeyeditor) {
        labels_journey_editor(c);
    } else if (scr == ui_journeyviewer) {
        labels_journey_viewer(c);
    } else if (scr == ui_journeygraphviewer) {
        labels_journey_graph_viewer(c);
    } else if (scr == ui_elevation_gain_chart) {
        labels_elevation(c);
    } else if (scr == ui_Position) {
        labels_position(c);
    } else if (scr == ui_settings) {
        labels_settings(c);
    }
}

/* ---------- Screens: charts ---------- */

static void refresh_charts(lv_obj_t *scr, const ctx_t *c)
{
    if (scr == ui_Position) {
        // Map centered on the shown position (held through a lost fix), with
        // the active journey's track
        ui_map_refresh(s_have_fix, s_fix_lat, s_fix_lon);

    } else if (scr == ui_elevation_gain_chart) {
        // Current journey's elevation while recording. Its points come with GPS
        // fixes only, so until it has 2 altitudes the barometric history
        // (independent of GPS) is shown instead.
        int n = c->recording ? copy_live_graph(false, true) : 0;
        if (count_finite(s_alt, n) < 2) {
            n = nav_state_get_alt_history(s_alt, UI_CHART_MAX_POINTS);
        }
        ui_chart_show_elevation(&s_elev_chart, s_alt, n);

    } else if (scr == ui_journeygraphviewer) {
        const ui_journey_view_t *v;
        ui_journey_sel_t sel = ui_journeys_selection(&v);
        int n = 0;
        if (sel == UI_JOURNEY_SEL_CURRENT) {
            n = copy_live_graph(true, true);
        } else if (sel == UI_JOURNEY_SEL_SAVED && v != NULL && v->ok) {
            n = copy_view(v);
        }
        ui_chart_show_track(&s_track2_chart, s_lat, s_lon, n);
        ui_chart_show_elevation(&s_elev2_chart, s_alt, n);
    }
}

/* ---------- Error pop-up ----------
 * One box on LVGL's top layer, above every screen, that fades in with a
 * message for the screen being shown:
 *   "no gps connection"   no GPS fix, on the screens that rely on GPS for the
 *                         active journey: journey editor, position, and the
 *                         journey viewer / graph viewer while "current
 *                         journey" is selected
 *   "save failed"         a journey could not be saved (ui_journeys_save_failed),
 *                         on every screen, before anything else
 *   "altimeter disabled"  the BMP581 failed to initialize, or its altitude has
 *                         been missing for ALT_STALE_POPUP_MS, on the elevation
 *                         screen (which is barometric, so it needs no GPS)
 *   "not calibrated"      on the elevation screen while the barometer still
 *                         uses the standard atmosphere: never calibrated by
 *                         GPS or by hand, and no saved calibration
 * A one-off message (ui_data_flash_popup, e.g. the calibrate altitude result)
 * shows for FLASH_POPUP_MS on every screen, after "save failed" only.
 */

static lv_obj_t *s_popup;
static lv_obj_t *s_popup_label;
static const char *s_popup_msg;         // message showing, NULL = hidden
static uint32_t s_popup_flash_gen;      // s_flash_gen when the pop-up last changed

static char s_flash_text[40];
static int64_t s_flash_until_us;        // s_flash_text shows until then (esp_timer us)
static uint32_t s_flash_gen;            // bumped on each new one-off message

static bool has_fix(const ctx_t *c)
{
    return c->fix;
}

static bool screen_needs_fix(const lv_obj_t *scr)
{
    if (scr == NULL) {
        return false;
    }
    if (scr == ui_journeyeditor || scr == ui_Position) {
        return true;
    }
    if (scr == ui_journeyviewer || scr == ui_journeygraphviewer) {
        return ui_journeys_selection(NULL) == UI_JOURNEY_SEL_CURRENT;
    }
    return false;
}

// Message the pop-up should show on `scr`, or NULL
static const char *popup_message(const lv_obj_t *scr, const ctx_t *c)
{
    if (ui_journeys_save_failed()) {
        return SAVE_POPUP_TEXT;
    }
    if (esp_timer_get_time() < s_flash_until_us) {
        return s_flash_text;
    }
    if (scr == ui_elevation_gain_chart) {
        if (!bmp581_is_ready() || c->alt_lost) {
            return ALT_POPUP_TEXT;
        }
        return bmp581_get_cal_source() == BMP581_CAL_NONE ? NOCAL_POPUP_TEXT : NULL;
    }
    if (screen_needs_fix(scr) && !has_fix(c)
        && esp_timer_get_time() >= (int64_t)GPS_POPUP_BOOT_DELAY_MS * 1000) {
        return GPS_POPUP_TEXT;
    }
    return NULL;
}

static void update_popup(const lv_obj_t *scr, const ctx_t *c)
{
    if (s_popup == NULL) {
        return;
    }
    const char *msg = popup_message(scr, c);
    // Same pointer is still news when it is a new one-off message (same buffer)
    if (msg == s_popup_msg && (msg != s_flash_text || s_popup_flash_gen == s_flash_gen)) {
        return;
    }
    s_popup_flash_gen = s_flash_gen;
    if (msg != NULL) {
        lv_label_set_text_static(s_popup_label, msg);
        if (s_popup_msg == NULL) {
            lv_obj_fade_in(s_popup, POPUP_FADE_MS, 0);
        }
    } else {
        lv_obj_fade_out(s_popup, POPUP_FADE_MS, 0);     // keeps its text while fading
    }
    s_popup_msg = msg;
}

static void create_popup(void)
{
    lv_obj_t *box = lv_obj_create(lv_layer_top());
    lv_obj_remove_flag(box, LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_size(box, LV_SIZE_CONTENT, LV_SIZE_CONTENT);
    lv_obj_align(box, LV_ALIGN_TOP_MID, 0, POPUP_Y);
    lv_obj_set_style_bg_color(box, lv_color_hex(POPUP_BG), 0);
    lv_obj_set_style_bg_opa(box, LV_OPA_COVER, 0);
    lv_obj_set_style_border_color(box, lv_color_hex(POPUP_BORDER), 0);
    lv_obj_set_style_border_width(box, 1, 0);
    lv_obj_set_style_border_opa(box, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(box, 3, 0);
    lv_obj_set_style_shadow_width(box, 0, 0);
    lv_obj_set_style_pad_hor(box, 4, 0);
    lv_obj_set_style_pad_ver(box, 1, 0);
    lv_obj_set_style_opa(box, LV_OPA_TRANSP, 0);    // starts hidden; faded in/out

    lv_obj_t *label = lv_label_create(box);
    lv_label_set_text_static(label, GPS_POPUP_TEXT);
    lv_obj_set_style_text_font(label, &ui_font_cool10, 0);
    lv_obj_set_style_text_color(label, lv_color_white(), 0);

    s_popup = box;
    s_popup_label = label;
}

static void flash_popup(const char *text)
{
    strlcpy(s_flash_text, text, sizeof(s_flash_text));
    s_flash_until_us = esp_timer_get_time() + (int64_t)FLASH_POPUP_MS * 1000;
    s_flash_gen++;

    ctx_t c;
    build_ctx(&c);
    lv_obj_t *loading = lv_display_get_screen_loading(NULL);
    update_popup(loading ? loading : lv_screen_active(), &c);      // now, not on the next tick
}

void ui_data_flash_popup(const char *text)
{
    if (text != NULL) {
        flash_popup(text);
    }
}

/* ---------- Calibrate altitude (settings button) ---------- */

void ui_data_calibrate_altitude(void)
{
    float alt_m = NAN;
    int used = 0;
    char buf[sizeof(s_flash_text)];
    switch (nav_state_calibrate_now(&alt_m, &used)) {
    case NAV_CAL_OK:
        if (isfinite(alt_m)) {
            snprintf(buf, sizeof(buf), "calibrated: %ld %s",
                     lroundf(units_altitude(alt_m)), units_altitude_unit());
        } else {
            strlcpy(buf, "calibrated", sizeof(buf));
        }
        break;
    case NAV_CAL_NO_BARO:  strlcpy(buf, ALT_POPUP_TEXT, sizeof(buf));      break;
    case NAV_CAL_NO_FIX:   strlcpy(buf, GPS_POPUP_TEXT, sizeof(buf));      break;
    case NAV_CAL_WEAK_FIX: strlcpy(buf, WEAKGPS_POPUP_TEXT, sizeof(buf));  break;
    default:               strlcpy(buf, CALFAIL_POPUP_TEXT, sizeof(buf));  break;
    }
    ESP_LOGI(TAG, "calibrate altitude: %s", buf);
    flash_popup(buf);
}

/* ---------- Refresh scheduling ---------- */

typedef void (*screen_fn_t)(lv_obj_t *scr, const ctx_t *c);

// Runs fn on the screen being shown and on the one sliding in, if any
static void for_visible(screen_fn_t fn, const ctx_t *c)
{
    lv_obj_t *act = lv_screen_active();
    lv_obj_t *loading = lv_display_get_screen_loading(NULL);
    if (act) {
        fn(act, c);
    }
    if (loading && loading != act) {
        fn(loading, c);
    }
}

static void label_timer_cb(lv_timer_t *t)
{
    (void)t;
    ui_journeys_poll();

    ctx_t c;
    build_ctx(&c);
    update_ping(c.recording && !ui_journeys_paused());     // rests while paused
    for_visible(refresh_labels, &c);

    // The pop-up follows the screen that is (or is becoming) visible
    lv_obj_t *loading = lv_display_get_screen_loading(NULL);
    update_popup(loading ? loading : lv_screen_active(), &c);

    // New selection, loaded journey, recording started/stopped, or the unit
    // system changed (chart values and axes)
    static unit_system_t s_seen_units = UNITS_IMPERIAL;
    uint32_t gen = ui_journeys_generation();
    unit_system_t units = units_get_system();
    if (gen != s_seen_gen || units != s_seen_units) {
        s_seen_gen = gen;
        s_seen_units = units;
        for_visible(refresh_charts, &c);
    }
}

static void chart_timer_cb(lv_timer_t *t)
{
    (void)t;
    ctx_t c;
    build_ctx(&c);
    for_visible(refresh_charts, &c);
}

// A screen starts sliding in: fill it before it shows
static void screen_load_cb(lv_event_t *e)
{
    lv_obj_t *scr = lv_event_get_user_data(e);
    ctx_t c;
    build_ctx(&c);
    refresh_labels(scr, &c);
    refresh_charts(scr, &c);
    update_popup(scr, &c);
}

void ui_data_init(void)
{
    ui_map_init(ui_Position);          // replaces the old Position track chart
    ui_chart_bind(&s_track2_chart, ui_position_chart2, NULL);
    ui_chart_bind(&s_elev_chart,   ui_ELEVCHART,       ui_ELEVCHART_Yaxis1);
    ui_chart_bind(&s_elev2_chart,  ui_ELEVCHART2,      ui_ELEVCHART2_Yaxis1);

    s_ping_running = ui_journeys_recording();
    for (int i = 0; i < BAR_COUNT; i++) {
        status_bar_t *bar = &s_bars[i];
        if (*bar->screen == NULL) {
            continue;
        }
        if (*bar->pingdot) {
            bar->ping = ui_frame_anim_create(*bar->screen, *bar->pingdot, s_ping_frames,
                                             sizeof(s_ping_frames) / sizeof(s_ping_frames[0]),
                                             PING_FRAME_MS);
            if (bar->ping && !s_ping_running) {
                ui_frame_anim_pause(bar->ping);     // rests on frame 1
            }
        }
        lv_obj_add_event_cb(*bar->screen, screen_load_cb, LV_EVENT_SCREEN_LOAD_START, *bar->screen);
#if UI_HAS_BATTERY_EMPTY_ICON
        if (*bar->battery_icon) {
            bar->fill = battery_fill_create(*bar->battery_icon);
        }
#endif
    }

    create_popup();

    s_seen_gen = ui_journeys_generation();
    lv_timer_create(label_timer_cb, LABEL_REFRESH_MS, NULL);
    lv_timer_create(chart_timer_cb, CHART_REFRESH_MS, NULL);
    ESP_LOGI(TAG, "Data bindings ready");
}
