// Screen-aware frame animation (see ui_frame_anim.h).

#include "ui_frame_anim.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_log.h"

static const char *TAG = "frame_anim";

struct ui_frame_anim {
    lv_obj_t *img;
    lv_obj_t *screen;                       // NULL = always active
    const lv_image_dsc_t *const *frames;    // what is shown (the caller's, or baked)
    uint16_t count;
    uint16_t frame;                         // index of the frame on screen
    bool user_paused;                       // paused through ui_frame_anim_pause()
    bool screen_active;
    lv_timer_t *timer;

    // Pre-scaled copies of the frames (NULL if the image is not scaled)
    lv_image_dsc_t *baked;                  // count descriptors
    const lv_image_dsc_t **baked_ptrs;      // count pointers into baked[]
};

/* ---------- Pre-scaling ----------
 * A scaled image (lv_image_set_scale, e.g. set in SquareLine) makes LVGL
 * convert and resample every frame on every redraw, in each 40-line strip of
 * the display buffer. For indexed images that is slow and, on this display,
 * left the image blank between full-screen redraws. Instead, every frame is
 * resampled once here (bilinear, like LVGL's own anti-aliased scaling) into
 * ARGB8888 in PSRAM, and the image is drawn unscaled.
 */

typedef struct {
    const uint8_t *palette;     // indexed formats only
    const uint8_t *pixels;
    uint32_t stride;
    uint8_t bpp;
    bool indexed;
    int w, h;
} src_img_t;

static bool src_init(src_img_t *s, const lv_image_dsc_t *d)
{
    lv_color_format_t cf = (lv_color_format_t)d->header.cf;
    memset(s, 0, sizeof(*s));
    s->w = d->header.w;
    s->h = d->header.h;
    if (d->data == NULL || s->w <= 0 || s->h <= 0) {
        return false;
    }
    size_t need;
    if (LV_COLOR_FORMAT_IS_INDEXED(cf)) {
        s->indexed = true;
        s->bpp = lv_color_format_get_bpp(cf);
        size_t palette_size = (size_t)(1u << s->bpp) * 4;
        s->stride = d->header.stride ? d->header.stride : ((uint32_t)s->w * s->bpp + 7) / 8;
        s->palette = d->data;
        s->pixels = d->data + palette_size;
        need = palette_size + (size_t)s->stride * (size_t)s->h;
    } else if (cf == LV_COLOR_FORMAT_ARGB8888) {
        s->bpp = 32;
        s->stride = d->header.stride ? d->header.stride : (uint32_t)s->w * 4;
        s->pixels = d->data;
        need = (size_t)s->stride * (size_t)s->h;
    } else {
        return false;   // other formats: leave the scaling to LVGL
    }
    return d->data_size >= need;
}

// Pixel as B, G, R, A (LVGL's 32-bit byte order)
static inline const uint8_t *src_px(const src_img_t *s, int x, int y)
{
    const uint8_t *row = s->pixels + (size_t)y * s->stride;
    if (!s->indexed) {
        return row + (size_t)x * 4;
    }
    uint32_t idx;
    if (s->bpp == 8) {
        idx = row[x];
    } else {
        uint32_t bit = (uint32_t)x * s->bpp;
        uint32_t shift = 8 - s->bpp - (bit & 7);      // first pixel in the high bits
        idx = (row[bit >> 3] >> shift) & ((1u << s->bpp) - 1);
    }
    return s->palette + idx * 4;
}

// Bilinear resample of src into an ARGB8888 buffer of out_w x out_h
static void resample(const src_img_t *s, uint8_t *out, int out_w, int out_h)
{
    const float kx = (float)s->w / (float)out_w;
    const float ky = (float)s->h / (float)out_h;
    for (int oy = 0; oy < out_h; oy++) {
        float sy = ((float)oy + 0.5f) * ky - 0.5f;
        int y0 = (int)floorf(sy);
        float fy = sy - (float)y0;
        int y1 = y0 + 1;
        if (y0 < 0) y0 = 0;
        if (y1 > s->h - 1) y1 = s->h - 1;
        if (y0 > s->h - 1) y0 = s->h - 1;

        for (int ox = 0; ox < out_w; ox++) {
            float sx = ((float)ox + 0.5f) * kx - 0.5f;
            int x0 = (int)floorf(sx);
            float fx = sx - (float)x0;
            int x1 = x0 + 1;
            if (x0 < 0) x0 = 0;
            if (x1 > s->w - 1) x1 = s->w - 1;
            if (x0 > s->w - 1) x0 = s->w - 1;

            const uint8_t *p[4] = { src_px(s, x0, y0), src_px(s, x1, y0),
                                    src_px(s, x0, y1), src_px(s, x1, y1) };
            const float wt[4] = { (1 - fx) * (1 - fy), fx * (1 - fy), (1 - fx) * fy, fx * fy };

            // Weight colors by alpha so transparent pixels do not darken edges
            float a = 0, b = 0, g = 0, r = 0;
            for (int i = 0; i < 4; i++) {
                float wa = wt[i] * (float)p[i][3];
                b += wa * (float)p[i][0];
                g += wa * (float)p[i][1];
                r += wa * (float)p[i][2];
                a += wa;
            }
            uint8_t *o = out + ((size_t)oy * (size_t)out_w + (size_t)ox) * 4;
            if (a > 0.5f) {
                o[0] = (uint8_t)lroundf(b / a);
                o[1] = (uint8_t)lroundf(g / a);
                o[2] = (uint8_t)lroundf(r / a);
                o[3] = (uint8_t)lroundf(a > 255.0f ? 255.0f : a);
            } else {
                o[0] = o[1] = o[2] = o[3] = 0;
            }
        }
    }
}

static void free_baked(ui_frame_anim_t *a)
{
    if (a->baked) {
        for (uint16_t i = 0; i < a->count; i++) {
            heap_caps_free((void *)a->baked[i].data);
        }
        lv_free(a->baked);
        a->baked = NULL;
    }
    lv_free(a->baked_ptrs);
    a->baked_ptrs = NULL;
}

// Pre-scales every frame by the image's scale. Returns false (nothing baked)
// if the image is not scaled, a frame format is unsupported, or memory is short.
static bool bake_frames(ui_frame_anim_t *a, const lv_image_dsc_t *const *frames)
{
    int32_t sx = lv_image_get_scale_x(a->img);
    int32_t sy = lv_image_get_scale_y(a->img);
    if ((sx == LV_SCALE_NONE && sy == LV_SCALE_NONE) || sx <= 0 || sy <= 0 ||
        lv_image_get_rotation(a->img) != 0) {
        return false;
    }

    a->baked = lv_malloc_zeroed(sizeof(lv_image_dsc_t) * a->count);
    a->baked_ptrs = lv_malloc_zeroed(sizeof(lv_image_dsc_t *) * a->count);
    if (a->baked == NULL || a->baked_ptrs == NULL) {
        free_baked(a);
        return false;
    }

    size_t total = 0;
    for (uint16_t i = 0; i < a->count; i++) {
        src_img_t src;
        if (!src_init(&src, frames[i])) {
            ESP_LOGW(TAG, "Frame %u: format %d not pre-scaled, LVGL scales it",
                     i, (int)frames[i]->header.cf);
            free_baked(a);
            return false;
        }
        int out_w = (src.w * sx + LV_SCALE_NONE / 2) / LV_SCALE_NONE;
        int out_h = (src.h * sy + LV_SCALE_NONE / 2) / LV_SCALE_NONE;
        if (out_w < 1) out_w = 1;
        if (out_h < 1) out_h = 1;
        size_t size = (size_t)out_w * (size_t)out_h * 4;

        uint8_t *buf = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (buf == NULL) {
            buf = heap_caps_malloc(size, MALLOC_CAP_8BIT);
        }
        if (buf == NULL) {
            ESP_LOGW(TAG, "No memory to pre-scale frames (%u B each); LVGL scales them", (unsigned)size);
            free_baked(a);
            return false;
        }
        resample(&src, buf, out_w, out_h);
        total += size;

        lv_image_dsc_t *d = &a->baked[i];
        d->header.magic = LV_IMAGE_HEADER_MAGIC;
        d->header.cf = LV_COLOR_FORMAT_ARGB8888;
        d->header.w = (uint32_t)out_w;
        d->header.h = (uint32_t)out_h;
        d->header.stride = (uint32_t)out_w * 4;
        d->data_size = (uint32_t)size;
        d->data = buf;
        a->baked_ptrs[i] = d;
    }

    // The frames are already scaled: draw them 1:1 (the image stays centered
    // on the same point, since its size follows the larger frames)
    lv_image_set_scale(a->img, LV_SCALE_NONE);
    ESP_LOGI(TAG, "Pre-scaled %u frames to %ux%u (%u KB)", a->count,
             (unsigned)a->baked[0].header.w, (unsigned)a->baked[0].header.h, (unsigned)(total / 1024));
    return true;
}

/* ---------- Animation ---------- */

static void show_frame(ui_frame_anim_t *a, uint16_t frame)
{
    a->frame = frame;
    lv_image_set_src(a->img, a->frames[frame]);
}

// Runs the timer only when the screen is active and nobody paused it
static void update_run_state(ui_frame_anim_t *a)
{
    if (a->screen_active && !a->user_paused) {
        lv_timer_reset(a->timer);       // current frame gets its full duration
        lv_timer_resume(a->timer);
    } else {
        lv_timer_pause(a->timer);
    }
}

static void timer_cb(lv_timer_t *timer)
{
    ui_frame_anim_t *a = lv_timer_get_user_data(timer);
    show_frame(a, (uint16_t)((a->frame + 1) % a->count));
}

static void screen_event_cb(lv_event_t *e)
{
    ui_frame_anim_t *a = lv_event_get_user_data(e);
    switch (lv_event_get_code(e)) {
    case LV_EVENT_SCREEN_LOAD_START:        // slide-in begins
        a->screen_active = true;
        update_run_state(a);
        break;
    case LV_EVENT_SCREEN_UNLOADED:          // slide-out finished
        a->screen_active = false;
        update_run_state(a);
        break;
    default:
        break;
    }
}

static void img_delete_cb(lv_event_t *e)
{
    ui_frame_anim_t *a = lv_event_get_user_data(e);
    if (a->screen) {
        lv_obj_remove_event_cb_with_user_data(a->screen, screen_event_cb, a);
    }
    lv_timer_delete(a->timer);
    free_baked(a);
    lv_free(a);
}

ui_frame_anim_t *ui_frame_anim_create(lv_obj_t *screen, lv_obj_t *img,
                                      const lv_image_dsc_t *const *frames, uint16_t count,
                                      uint32_t frame_ms)
{
    if (img == NULL || frames == NULL || count == 0 || frame_ms == 0) {
        return NULL;
    }

    ui_frame_anim_t *a = lv_malloc_zeroed(sizeof(*a));
    if (a == NULL) {
        return NULL;
    }
    a->timer = lv_timer_create(timer_cb, frame_ms, a);
    if (a->timer == NULL) {
        lv_free(a);
        return NULL;
    }

    a->img = img;
    a->screen = screen;
    a->count = count;
    a->frames = bake_frames(a, frames) ? (const lv_image_dsc_t *const *)a->baked_ptrs : frames;
    a->screen_active = (screen == NULL) || (lv_screen_active() == screen);

    show_frame(a, 0);
    update_run_state(a);

    if (screen) {
        lv_obj_add_event_cb(screen, screen_event_cb, LV_EVENT_SCREEN_LOAD_START, a);
        lv_obj_add_event_cb(screen, screen_event_cb, LV_EVENT_SCREEN_UNLOADED, a);
    }
    lv_obj_add_event_cb(img, img_delete_cb, LV_EVENT_DELETE, a);
    return a;
}

void ui_frame_anim_pause(ui_frame_anim_t *anim)
{
    if (anim) {
        anim->user_paused = true;
        update_run_state(anim);
    }
}

void ui_frame_anim_resume(ui_frame_anim_t *anim)
{
    if (anim) {
        anim->user_paused = false;
        update_run_state(anim);
    }
}

void ui_frame_anim_set_frame(ui_frame_anim_t *anim, uint16_t frame)
{
    if (anim && frame < anim->count) {
        show_frame(anim, frame);
        lv_timer_reset(anim->timer);
    }
}
