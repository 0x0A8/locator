// Position screen map (see ui_map.h and
// docs/superpowers/specs/2026-12-06-position-map-design.md).
//
// Lines are rasterized here, straight into the canvas's RGB565 buffer
// (integer Bresenham, Cohen-Sutherland clipping, no anti-aliasing): thousands
// of short segments per redraw are far cheaper this way than as LVGL draw
// tasks under the software renderer.

#include "ui_map.h"

#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "ui.h"
#include "geo_utm.h"
#include "journey_manager.h"
#include "map_store.h"

static const char *TAG = "ui_map";

/* ---------- View geometry ---------- */

#define MAP_W           109
#define MAP_H           83
#define MAP_X           (-2)            // LV_ALIGN_CENTER offsets of the old chart
#define MAP_Y           23
// Scale: 1 px = 20/3 m (1.5x zoom from the original 10 m). tools/mapgen
// simplifies to half of that (lmap/tiling.py SIMPLIFY_M) and its preview
// uses the same scale (lmap/preview.py M_PER_PX): keep all three in step.
#define M_PER_PX_NUM    20
#define M_PER_PX_DEN    3
#define CENTER_PX       54              // view center pixel (54, 41)
#define CENTER_PY       41
#define VIEW_W_M        ((MAP_W * M_PER_PX_NUM + M_PER_PX_DEN - 1) / M_PER_PX_DEN)    // 727
#define VIEW_H_M        ((MAP_H * M_PER_PX_NUM + M_PER_PX_DEN - 1) / M_PER_PX_DEN)    // 554
// Meters from the view's west / north edge to the center pixel's center
#define HALF_W_M        (((2 * CENTER_PX + 1) * M_PER_PX_NUM + M_PER_PX_DEN) / (2 * M_PER_PX_DEN))  // 363
#define HALF_H_M        (((2 * CENTER_PY + 1) * M_PER_PX_NUM + M_PER_PX_DEN) / (2 * M_PER_PX_DEN))  // 277
#define GRID_M          200
#define REDRAW_MOVE_M   ((double)M_PER_PX_NUM / M_PER_PX_DEN)   // 1 px
#define TRACK_MARGIN_M  ((M_PER_PX_NUM + M_PER_PX_DEN - 1) / M_PER_PX_DEN)  // 1 px, rounded up

/* ---------- Colors (spec Goals table 3) ---------- */

#define COL_BACKGROUND  0x5A5A5A
#define COL_GRID        0x4E6B52
#define COL_CONTOUR     0xC8C8C8
#define COL_CONTOUR_MAJ 0xFFFFFF
#define COL_WATER       0x3D7FD9
#define COL_ROAD        0x383838
#define COL_TRAIL       0x9C8B78
#define COL_TRACK       0x7CFC00
#define COL_MARKER      0xFFFFFF
#define COL_MARKER_EDGE 0x000000

typedef struct {
    uint32_t rgb;
    uint8_t width;
} layer_style_t;

// Index = layer id (1..7); drawn in ascending order
static const layer_style_t LAYER_STYLE[MAP_LAYER_COUNT + 1] = {
    [MAP_LAYER_CONTOUR_MINOR] = { COL_CONTOUR,     1 },
    [MAP_LAYER_CONTOUR_MAJOR] = { COL_CONTOUR_MAJ, 1 },
    [MAP_LAYER_WATER_LINE]    = { COL_WATER,       1 },
    [MAP_LAYER_WATER_AREA]    = { COL_WATER,       1 },
    [MAP_LAYER_ROAD_MINOR]    = { COL_ROAD,        1 },
    [MAP_LAYER_ROAD_MAJOR]    = { COL_ROAD,        2 },
    [MAP_LAYER_TRAIL]         = { COL_TRAIL,       1 },
};

/* ---------- State ---------- */

static lv_obj_t *s_canvas;
static lv_draw_buf_t *s_buf;
static lv_obj_t *s_nomap;               // corner label: "NO MAP" or "NO FIX"
static uint16_t s_layer_col[MAP_LAYER_COUNT + 1];
static uint16_t s_col_bg, s_col_grid, s_col_track, s_col_marker, s_col_marker_edge;

// What the canvas currently shows
static bool s_drawn;
static bool s_last_have_pos;
static bool s_last_avail;
static bool s_last_track_on;
static double s_last_e, s_last_n;
static uint32_t s_last_gen;
static int s_last_count;

// View of the redraw in progress: UTM meters of the canvas's west and north edges
static int32_t s_e0, s_n1;

// Map lines in view, in pixels, collected per redraw so layers can be drawn in
// order across all tiles. Kept between redraws (PSRAM, grows as needed).
typedef struct {
    uint32_t start;                     // first point in s_pts
    uint16_t npts;
    uint8_t layer;
} line_rec_t;

static int16_t *s_pts;                  // interleaved x, y
static uint32_t s_pts_len, s_pts_cap;   // in points
static line_rec_t *s_lines;
static uint32_t s_lines_len, s_lines_cap;

// Active journey track in UTM meters (PSRAM, grows as needed)
static int32_t *s_trk;                  // interleaved E, N
static int s_trk_len, s_trk_cap;
static uint32_t s_trk_gen;
static bool s_trk_valid;
static bool s_trk_pending;              // journey points not converted yet

// Converting a journey point to UTM is ~25 software double transcendental
// calls (no double FPU), a few ms each at 40 MHz. A long journey seen for the
// first time is therefore converted TRACK_BATCH points at a time, between
// LVGL frames, by s_catchup; the journey lock is held only to copy lat/lon.
#define TRACK_BATCH         50
#define CATCHUP_PERIOD_MS   100
static double s_stage[2 * TRACK_BATCH];
static lv_timer_t *s_catchup;

// Last ui_map_refresh arguments, for the catch-up redraw
static bool s_arg_have_pos;
static double s_arg_lat, s_arg_lon;

/* ---------- Helpers ---------- */

static void *psram_realloc(void *p, size_t size)
{
    void *q = heap_caps_realloc(p, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return q ? q : realloc(p, size);
}

static inline int32_t floor_div(int32_t a, int32_t b)
{
    int32_t q = a / b;
    return (a % b != 0 && ((a < 0) != (b < 0))) ? q - 1 : q;
}

// Meters from the view's west / north edge to a pixel column / row (floor)
static inline int32_t m_to_px(int64_t m)
{
    int64_t a = m * M_PER_PX_DEN;
    int64_t q = a / M_PER_PX_NUM;
    if (a % M_PER_PX_NUM != 0 && a < 0) {
        q--;
    }
    return (int32_t)q;
}

static inline void put_px(int32_t x, int32_t y, uint16_t c)
{
    if ((uint32_t)x >= MAP_W || (uint32_t)y >= MAP_H) {
        return;
    }
    uint16_t *row = (uint16_t *)(s_buf->data + (size_t)y * s_buf->header.stride);
    row[x] = c;
}

static void fill(uint16_t c)
{
    for (int y = 0; y < MAP_H; y++) {
        uint16_t *row = (uint16_t *)(s_buf->data + (size_t)y * s_buf->header.stride);
        for (int x = 0; x < MAP_W; x++) {
            row[x] = c;
        }
    }
}

/* ---------- Line rasterizer ---------- */

enum { OC_LEFT = 1, OC_RIGHT = 2, OC_TOP = 4, OC_BOTTOM = 8 };

static int outcode(int32_t x, int32_t y)
{
    int c = 0;
    if (x < 0) {
        c |= OC_LEFT;
    } else if (x >= MAP_W) {
        c |= OC_RIGHT;
    }
    if (y < 0) {
        c |= OC_TOP;
    } else if (y >= MAP_H) {
        c |= OC_BOTTOM;
    }
    return c;
}

// Cohen-Sutherland against [0, W-1] x [0, H-1]. false if nothing is visible.
static bool clip_line(int32_t *x0, int32_t *y0, int32_t *x1, int32_t *y1)
{
    int c0 = outcode(*x0, *y0), c1 = outcode(*x1, *y1);
    for (int guard = 0; guard < 8; guard++) {
        if (!(c0 | c1)) {
            return true;
        }
        if (c0 & c1) {
            return false;
        }
        int c = c0 ? c0 : c1;
        int64_t dx = (int64_t)*x1 - *x0, dy = (int64_t)*y1 - *y0;
        int32_t x, y;
        if (c & OC_BOTTOM) {
            y = MAP_H - 1;
            x = (int32_t)(*x0 + dx * (y - *y0) / dy);
        } else if (c & OC_TOP) {
            y = 0;
            x = (int32_t)(*x0 + dx * (y - *y0) / dy);
        } else if (c & OC_RIGHT) {
            x = MAP_W - 1;
            y = (int32_t)(*y0 + dy * (x - *x0) / dx);
        } else {
            x = 0;
            y = (int32_t)(*y0 + dy * (x - *x0) / dx);
        }
        if (c == c0) {
            *x0 = x;
            *y0 = y;
            c0 = outcode(x, y);
        } else {
            *x1 = x;
            *y1 = y;
            c1 = outcode(x, y);
        }
    }
    return !(c0 | c1);
}

// Pixel coordinates; width 1 or 2
static void draw_line(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint16_t color, int width)
{
    if (!clip_line(&x0, &y0, &x1, &y1)) {
        return;
    }
    int32_t dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int32_t dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    bool steep = -dy > dx;
    int32_t err = dx + dy;
    for (;;) {
        put_px(x0, y0, color);
        if (width > 1) {
            if (steep) {
                put_px(x0 + 1, y0, color);
            } else {
                put_px(x0, y0 + 1, color);
            }
        }
        if (x0 == x1 && y0 == y1) {
            break;
        }
        int32_t e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

/* ---------- Map lines ---------- */

typedef struct {
    int32_t ox;                         // tile west edge - view west edge (m)
    int32_t oy;                         // view north edge - tile south edge (m)
} tile_ctx_t;

static bool grow_lines(uint32_t add_pts)
{
    if (s_pts_len + add_pts > s_pts_cap) {
        uint32_t cap = s_pts_cap ? s_pts_cap : 4096;
        while (cap < s_pts_len + add_pts) {
            cap *= 2;
        }
        int16_t *p = psram_realloc(s_pts, (size_t)cap * 2 * sizeof(int16_t));
        if (p == NULL) {
            return false;
        }
        s_pts = p;
        s_pts_cap = cap;
    }
    if (s_lines_len + 1 > s_lines_cap) {
        uint32_t cap = s_lines_cap ? s_lines_cap * 2 : 512;
        line_rec_t *l = psram_realloc(s_lines, (size_t)cap * sizeof(line_rec_t));
        if (l == NULL) {
            return false;
        }
        s_lines = l;
        s_lines_cap = cap;
    }
    return true;
}

// map_tile_decode callback: keeps the polylines whose bounding box touches the view
static bool collect_cb(int layer, const int32_t *xy, int npts, void *user)
{
    const tile_ctx_t *t = user;
    if (layer < 1 || layer > MAP_LAYER_COUNT || npts < 2 || npts > UINT16_MAX) {
        return true;                    // unknown layer: skip
    }
    int32_t minx = INT32_MAX, maxx = INT32_MIN, miny = INT32_MAX, maxy = INT32_MIN;
    for (int i = 0; i < npts; i++) {
        int32_t x = t->ox + xy[2 * i];
        int32_t y = t->oy - xy[2 * i + 1];
        minx = x < minx ? x : minx;
        maxx = x > maxx ? x : maxx;
        miny = y < miny ? y : miny;
        maxy = y > maxy ? y : maxy;
    }
    if (maxx < 0 || minx >= VIEW_W_M || maxy < 0 || miny >= VIEW_H_M) {
        return true;                    // off view
    }
    if (!grow_lines((uint32_t)npts)) {
        return false;                   // out of memory: draw what we have
    }
    line_rec_t *rec = &s_lines[s_lines_len++];
    rec->start = s_pts_len;
    rec->npts = (uint16_t)npts;
    rec->layer = (uint8_t)layer;
    int16_t *out = &s_pts[(size_t)s_pts_len * 2];
    for (int i = 0; i < npts; i++) {
        // Tiles reach at most one tile (300 px) past the view: fits int16
        out[2 * i] = (int16_t)m_to_px(t->ox + xy[2 * i]);
        out[2 * i + 1] = (int16_t)m_to_px(t->oy - xy[2 * i + 1]);
    }
    s_pts_len += (uint32_t)npts;
    return true;
}

// Collects the view's map lines. Returns the number of view tiles that exist.
static int collect_map_lines(void)
{
    s_pts_len = 0;
    s_lines_len = 0;

    int32_t te0 = floor_div(s_e0, MAP_TILE_SIZE_M);
    int32_t te1 = floor_div(s_e0 + VIEW_W_M - 1, MAP_TILE_SIZE_M);
    int32_t tn0 = floor_div(s_n1 - VIEW_H_M, MAP_TILE_SIZE_M);
    int32_t tn1 = floor_div(s_n1 - 1, MAP_TILE_SIZE_M);
    int found = 0;
    for (int32_t tn = tn0; tn <= tn1; tn++) {
        for (int32_t te = te0; te <= te1; te++) {
            if (te < INT16_MIN || te > INT16_MAX || tn < INT16_MIN || tn > INT16_MAX) {
                continue;
            }
            size_t len = 0;
            const uint8_t *body = map_store_tile((int16_t)te, (int16_t)tn, &len);
            if (body == NULL) {
                continue;
            }
            found++;
            tile_ctx_t t = {
                .ox = te * MAP_TILE_SIZE_M - s_e0,
                .oy = s_n1 - tn * MAP_TILE_SIZE_M,
            };
            map_tile_decode(body, len, collect_cb, &t);
        }
    }
    return found;
}

static void draw_map_lines(void)
{
    for (int layer = 1; layer <= MAP_LAYER_COUNT; layer++) {
        uint16_t col = s_layer_col[layer];
        int width = LAYER_STYLE[layer].width;
        for (uint32_t i = 0; i < s_lines_len; i++) {
            const line_rec_t *rec = &s_lines[i];
            if (rec->layer != layer) {
                continue;
            }
            const int16_t *p = &s_pts[(size_t)rec->start * 2];
            for (int k = 1; k < rec->npts; k++) {
                draw_line(p[2 * k - 2], p[2 * k - 1], p[2 * k], p[2 * k + 1], col, width);
            }
        }
    }
}

/* ---------- Grid, track, marker ---------- */

static void draw_grid(void)
{
    int32_t g = floor_div(s_e0, GRID_M) * GRID_M;
    if (g < s_e0) {
        g += GRID_M;
    }
    for (; g < s_e0 + VIEW_W_M; g += GRID_M) {
        int32_t x = m_to_px(g - s_e0);
        draw_line(x, 0, x, MAP_H - 1, s_col_grid, 1);
    }
    g = floor_div(s_n1, GRID_M) * GRID_M;      // <= s_n1
    for (; g > s_n1 - VIEW_H_M; g -= GRID_M) {
        int32_t y = m_to_px(s_n1 - g);
        draw_line(0, y, MAP_W - 1, y, s_col_grid, 1);
    }
}

// Converts up to TRACK_BATCH journey points added since last time to UTM and
// sets s_trk_pending if more remain. false if the track can't be shown (memory).
static bool update_track_cache(uint32_t gen)
{
    if (!s_trk_valid || gen != s_trk_gen) {
        s_trk_len = 0;
        s_trk_gen = gen;
        s_trk_valid = true;
    }

    journey_lock();
    int total = journey_graph_count();
    if (total < s_trk_len) {
        s_trk_len = 0;                  // graph was reset under the same generation (defensive)
    }
    int n = total - s_trk_len;
    if (n > TRACK_BATCH) {
        n = TRACK_BATCH;
    }
    const double *lats = journey_graph_lats();
    const double *lons = journey_graph_lons();
    for (int i = 0; i < n; i++) {
        s_stage[2 * i] = lats[s_trk_len + i];
        s_stage[2 * i + 1] = lons[s_trk_len + i];
    }
    journey_unlock();

    if (s_trk_len + n > s_trk_cap) {
        int cap = s_trk_cap ? s_trk_cap : 256;
        while (cap < s_trk_len + n) {
            cap *= 2;
        }
        int32_t *p = psram_realloc(s_trk, (size_t)cap * 2 * sizeof(int32_t));
        if (p == NULL) {
            s_trk_pending = false;
            return false;
        }
        s_trk = p;
        s_trk_cap = cap;
    }
    for (int i = 0; i < n; i++) {
        double e, nn;
        geo_utm_from_latlon(s_stage[2 * i], s_stage[2 * i + 1], MAP_UTM_ZONE, &e, &nn);
        s_trk[2 * (s_trk_len + i)] = (int32_t)lround(e);
        s_trk[2 * (s_trk_len + i) + 1] = (int32_t)lround(nn);
    }
    s_trk_len += n;
    s_trk_pending = s_trk_len < total;
    return true;
}

static void draw_track(void)
{
    // View expanded by 1 px, in meters
    const int32_t xmin = s_e0 - TRACK_MARGIN_M, xmax = s_e0 + VIEW_W_M + TRACK_MARGIN_M;
    const int32_t ymin = s_n1 - VIEW_H_M - TRACK_MARGIN_M, ymax = s_n1 + TRACK_MARGIN_M;
    for (int i = 1; i < s_trk_len; i++) {
        int32_t ea = s_trk[2 * i - 2], na = s_trk[2 * i - 1];
        int32_t eb = s_trk[2 * i], nb = s_trk[2 * i + 1];
        if ((ea < xmin && eb < xmin) || (ea > xmax && eb > xmax)
                || (na < ymin && nb < ymin) || (na > ymax && nb > ymax)) {
            continue;                   // segment's bounding box misses the view
        }
        draw_line(m_to_px((int64_t)ea - s_e0), m_to_px((int64_t)s_n1 - na),
                  m_to_px((int64_t)eb - s_e0), m_to_px((int64_t)s_n1 - nb),
                  s_col_track, 2);
    }
}

// 7 px white dot with a 1 px black ring, centered on the position:
//   ..###..
//   .#ooo#.
//   #ooooo#
//   #ooooo#
//   #ooooo#
//   .#ooo#.
//   ..###..
#define MARKER_R          3
#define MARKER_OUTER_D2   10   // dx^2 + dy^2 <= 10: inside the ring
#define MARKER_FILL_D2    5    // dx^2 + dy^2 <= 5: white fill

static void draw_marker(void)
{
    for (int dy = -MARKER_R; dy <= MARKER_R; dy++) {
        for (int dx = -MARKER_R; dx <= MARKER_R; dx++) {
            int d2 = dx * dx + dy * dy;
            if (d2 > MARKER_OUTER_D2) {
                continue;
            }
            put_px(CENTER_PX + dx, CENTER_PY + dy,
                   d2 <= MARKER_FILL_D2 ? s_col_marker : s_col_marker_edge);
        }
    }
}

/* ---------- Public ---------- */

// Converts the rest of a long track a batch per tick while the Position
// screen shows, then redraws once with the whole track
static void catchup_cb(lv_timer_t *t)
{
    if (lv_screen_active() != lv_obj_get_screen(s_canvas) || !journey_is_active()) {
        lv_timer_pause(t);
        s_drawn = false;                // redraw on the next refresh
        return;
    }
    if (!update_track_cache(journey_graph_generation()) || !s_trk_pending) {
        lv_timer_pause(t);
        s_drawn = false;
        ui_map_refresh(s_arg_have_pos, s_arg_lat, s_arg_lon);
    }
}

static uint16_t rgb565(uint32_t rgb)
{
    return lv_color_to_u16(lv_color_hex(rgb));
}

void ui_map_init(lv_obj_t *screen)
{
    if (screen == NULL || s_canvas != NULL) {
        return;
    }
    s_buf = lv_draw_buf_create(MAP_W, MAP_H, LV_COLOR_FORMAT_RGB565, 0);
    if (s_buf == NULL) {
        ESP_LOGE(TAG, "no memory for the map canvas");
        return;
    }
    for (int l = 1; l <= MAP_LAYER_COUNT; l++) {
        s_layer_col[l] = rgb565(LAYER_STYLE[l].rgb);
    }
    s_col_bg = rgb565(COL_BACKGROUND);
    s_col_grid = rgb565(COL_GRID);
    s_col_track = rgb565(COL_TRACK);
    s_col_marker = rgb565(COL_MARKER);
    s_col_marker_edge = rgb565(COL_MARKER_EDGE);

    s_canvas = lv_canvas_create(screen);
    lv_canvas_set_draw_buf(s_canvas, s_buf);
    lv_obj_set_align(s_canvas, LV_ALIGN_CENTER);
    lv_obj_set_pos(s_canvas, MAP_X, MAP_Y);
    lv_obj_remove_flag(s_canvas, LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE);

    fill(s_col_bg);
    lv_draw_buf_flush_cache(s_buf, NULL);

    s_nomap = lv_label_create(s_canvas);
    lv_label_set_text_static(s_nomap, "NO MAP");
    lv_obj_set_style_text_font(s_nomap, &ui_font_cool10, LV_PART_MAIN);
    lv_obj_set_style_text_color(s_nomap, lv_color_hex(0xFFFFFF), LV_PART_MAIN);
    lv_obj_align(s_nomap, LV_ALIGN_TOP_LEFT, 2, 1);
    lv_obj_add_flag(s_nomap, LV_OBJ_FLAG_HIDDEN);

    s_catchup = lv_timer_create(catchup_cb, CATCHUP_PERIOD_MS, NULL);
    lv_timer_pause(s_catchup);
}

void ui_map_refresh(bool have_pos, double lat_deg, double lon_deg)
{
    if (s_canvas == NULL) {
        return;
    }
    s_arg_have_pos = have_pos;
    s_arg_lat = lat_deg;
    s_arg_lon = lon_deg;

    double e = 0.0, n = 0.0;
    if (have_pos) {
        geo_utm_from_latlon(lat_deg, lon_deg, MAP_UTM_ZONE, &e, &n);
    }
    bool avail = map_store_available();
    bool track_on = journey_is_active();
    uint32_t gen = journey_graph_generation();
    int count = 0;
    if (track_on) {
        journey_lock();
        count = journey_graph_count();
        journey_unlock();
    }

    if (s_drawn && have_pos == s_last_have_pos && avail == s_last_avail
            && track_on == s_last_track_on && gen == s_last_gen && count == s_last_count
            && (!have_pos || hypot(e - s_last_e, n - s_last_n) < REDRAW_MOVE_M)) {
        return;
    }
    s_drawn = true;
    s_last_have_pos = have_pos;
    s_last_avail = avail;
    s_last_track_on = track_on;
    s_last_gen = gen;
    s_last_count = count;
    s_last_e = e;
    s_last_n = n;

    int64_t t0 = esp_timer_get_time();
    fill(s_col_bg);
    const char *note = "NO FIX";        // corner label; no position ever: background only
    if (have_pos) {
        s_e0 = (int32_t)lround(e) - HALF_W_M;
        s_n1 = (int32_t)lround(n) + HALF_H_M;
        draw_grid();
        int tiles = 0;
        if (avail) {
            tiles = collect_map_lines();
        } else {
            s_lines_len = 0;            // nothing from a previous redraw
            s_pts_len = 0;
        }
        draw_map_lines();
        note = (!avail || tiles == 0) ? "NO MAP" : NULL;
        if (track_on && update_track_cache(gen)) {
            draw_track();               // what is converted so far
            if (s_trk_pending && s_catchup) {
                lv_timer_resume(s_catchup);
            }
        }
        draw_marker();
    }
    if (note != NULL) {
        if (lv_label_get_text(s_nomap) != note) {
            lv_label_set_text_static(s_nomap, note);
        }
        lv_obj_remove_flag(s_nomap, LV_OBJ_FLAG_HIDDEN);
    } else {
        lv_obj_add_flag(s_nomap, LV_OBJ_FLAG_HIDDEN);
    }
    lv_draw_buf_flush_cache(s_buf, NULL);
    lv_obj_invalidate(s_canvas);
    ESP_LOGD(TAG, "redraw %lld us (%lu lines)", (long long)(esp_timer_get_time() - t0),
             (unsigned long)s_lines_len);
}
