#pragma once

// Frame-by-frame image animation that plays only while its screen is active.
//
// Replaces SquareLine's generated image-set animations, which play frames out
// of order (their frame arrays are sorted by file name: 1, 10, 11, ..., 2, ...),
// clip frames because of off-by-one value ranges, and drift on every loop.
//
// Each animation is an lv_timer that shows the next frame of an explicit,
// ordered frame list every frame_ms. It loops forever. It pauses when its
// screen is unloaded and resumes, on the frame where it stopped, when the
// screen starts loading again (so it keeps moving during slide transitions).
// While paused it uses no CPU.
//
// If the image widget has a scale set (lv_image_set_scale, e.g. from
// SquareLine), every frame is resampled once at creation into an ARGB8888
// copy in PSRAM and the widget's scale is reset to 1:1, so LVGL does not have
// to rescale indexed images on every redraw. Supports indexed (I1/I2/I4/I8)
// and ARGB8888 frames; other formats are left to LVGL's own scaling.
//
// LVGL context only: call from the LVGL task (UI callbacks, or with
// display_lock() held).

#include <stdint.h>
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct ui_frame_anim ui_frame_anim_t;

// Starts animating `img` through `frames` (count images, frame_ms each, looping).
// `frames` must stay valid for the animation's lifetime (use a static const array).
// `screen`: the animation runs only while this screen is active. Pass NULL to
// run all the time.
// The animation is freed automatically when `img` is deleted.
// Returns NULL on invalid arguments or out of memory.
ui_frame_anim_t *ui_frame_anim_create(lv_obj_t *screen, lv_obj_t *img,
                                      const lv_image_dsc_t *const *frames, uint16_t count,
                                      uint32_t frame_ms);

// Manual control, e.g. to freeze an animation while the screen is showing.
// While the animation's screen is not active, it stays paused regardless.
void ui_frame_anim_pause(ui_frame_anim_t *anim);
void ui_frame_anim_resume(ui_frame_anim_t *anim);

// Jumps to a frame (index into the frame list) without changing play state
void ui_frame_anim_set_frame(ui_frame_anim_t *anim, uint16_t frame);

#ifdef __cplusplus
}
#endif
