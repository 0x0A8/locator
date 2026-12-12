// Glue between the generated SquareLine Studio UI and the Locator hardware.
//
// Everything that touches LVGL here runs in the LVGL task, from an async call
// or an lv_timer callback, so the LVGL lock is already held. Other tasks never
// call LVGL directly.
//
// The generated files in /ui are never edited. Behavior changes go here so a
// fresh SquareLine export can be dropped in unchanged.

#include "ui_app.h"

#include <stddef.h>
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include "ui.h"
#include "display.h"
#include "encoder.h"
#include "sleep_mode.h"
#include "ui_controls.h"
#include "ui_data.h"
#include "ui_frame_anim.h"
#include "ui_journeys.h"

static const char *TAG = "ui";

#define ENCODER_POLL_MS         20
#define SCREEN_SLIDE_MS         200

typedef struct {
    lv_obj_t **screen;          // address of the generated screen variable
                                // (the object only exists after ui_init())
    const char *name;
} ui_screen_entry_t;

// Rotation order of the main screens
static const ui_screen_entry_t s_screen_ring[] = {
    { &ui_journeyeditor,        "Journey Editor"       },
    { &ui_elevation_gain_chart, "Elevation"            },
    { &ui_Position,             "Position"             },
    { &ui_journeyviewer,        "Journey Viewer"       },
    { &ui_journeygraphviewer,   "Journey Graph Viewer" },
    { &ui_settings,             "Settings"             },
};
#define SCREEN_COUNT    (int)(sizeof(s_screen_ring) / sizeof(s_screen_ring[0]))

/* ---------- Screen navigation ---------- */

static int screen_index(const lv_obj_t *scr)
{
    for (int i = 0; i < SCREEN_COUNT; i++) {
        if (scr != NULL && *s_screen_ring[i].screen == scr) {
            return i;
        }
    }
    return -1;
}

static bool booting(void)
{
    lv_obj_t *act = lv_screen_active();
    return act == ui_boot || act == ui____initial_actions0;
}

// Called before a new slide starts. Once a slide's first frame has run, LVGL
// has made the incoming screen active and keeps the outgoing one as the
// "previous" screen; a new lv_screen_load_anim() then drops that previous
// screen without ever sending it LV_EVENT_SCREEN_UNLOADED, so its frame
// animations (ui_frame_anim) would keep running off screen. Finish its slide-out
// here: stop its slide, put it back in place and send the event it would have
// had at the end. (Before the first frame there is no previous screen yet and
// LVGL itself loads the incoming screen with the full set of events.)
static void finish_slide_out(void)
{
    if (lv_display_get_screen_loading(NULL) == NULL) {
        return;                 // no slide running
    }
    lv_obj_t *prev = lv_display_get_screen_prev(NULL);
    if (prev == NULL) {
        return;
    }
    lv_anim_delete(prev, NULL);
    lv_obj_set_pos(prev, 0, 0);
    lv_obj_send_event(prev, LV_EVENT_SCREEN_UNLOADED, NULL);
}

// Move `step` screens around the ring (+1 = next, -1 = previous).
static void navigate(int step)
{
    if (booting()) {
        return;     // the boot screen hands over to Position by itself
    }

    // If a slide is still running, step from its target so quick turns of the
    // encoder are not lost. LVGL snaps the running slide to its end.
    lv_obj_t *from = lv_display_get_screen_loading(NULL);
    if (from == NULL) {
        from = lv_screen_active();
    }
    int idx = screen_index(from);
    if (idx < 0) {
        return;
    }

    int next = (idx + step + SCREEN_COUNT) % SCREEN_COUNT;
    lv_obj_t *target = *s_screen_ring[next].screen;
    if (target == NULL) {
        return;
    }
    ESP_LOGI(TAG, "Screen -> %s", s_screen_ring[next].name);
    ui_controls_reset();        // hover and open selectors stay with the old screen
    finish_slide_out();
    lv_screen_load_anim(target,
                        step > 0 ? LV_SCREEN_LOAD_ANIM_MOVE_LEFT : LV_SCREEN_LOAD_ANIM_MOVE_RIGHT,
                        SCREEN_SLIDE_MS, 0, false);
}

// Booting or mid-slide: the screen is not settled, so local input is ignored
static bool input_blocked(void)
{
    return booting() || lv_display_get_screen_loading(NULL) != NULL;
}

// Slow detent: move the hover / scroll an open selector (see ui_controls.h)
static void local_step(int dir)
{
    if (input_blocked()) {
        return;
    }
    ui_controls_step(lv_screen_active(), dir);   // screens without controls ignore it
}

static void button_edge(bool pressed)
{
    // A release always goes through, so a pressed look never sticks
    if (pressed && input_blocked()) {
        return;
    }
    ui_controls_press(lv_screen_active(), pressed);
}

/* ---------- Encoder input ---------- */

// Drains already-classified events. Velocity/gesture detection happens in the
// encoder task, so slow LVGL frames here cannot distort the timing.
static void encoder_timer_cb(lv_timer_t *timer)
{
    QueueHandle_t q = (QueueHandle_t)lv_timer_get_user_data(timer);
    encoder_event_t evt;

    // No sleep during the boot animation (the block starts set)
    static bool s_boot_blocked = true;
    bool boot = booting();
    if (boot != s_boot_blocked) {
        s_boot_blocked = boot;
        sleep_mode_block(SLEEP_BLOCK_BOOT, boot);
    }

    // Just woken: the turn or press that woke the device must not act
    if (sleep_mode_drop_input()) {
        while (xQueueReceive(q, &evt, 0) == pdTRUE) {
        }
        return;
    }

    while (xQueueReceive(q, &evt, 0) == pdTRUE) {
        switch (evt) {
        case ENCODER_EVT_NAV_NEXT:
            navigate(+1);
            break;
        case ENCODER_EVT_NAV_PREV:
            navigate(-1);
            break;
        case ENCODER_EVT_STEP_CW:
            local_step(+1);
            break;
        case ENCODER_EVT_STEP_CCW:
            local_step(-1);
            break;
        case ENCODER_EVT_PRESS:
            button_edge(true);
            break;
        case ENCODER_EVT_RELEASE:
            button_edge(false);
            break;
        default:
            break;
        }
    }
}

/* ---------- Screen animations ----------
 * Looping frame animations are driven by ui_frame_anim (main/ui_frame_anim.c),
 * not by SquareLine's generated *_Animation() functions. Those play frames out
 * of order (their frame arrays are sorted by file name), clip frames, and drift
 * on every loop. Frame lists are written out here in true numeric order.
 */

// Campfire, journey editor screen: 33 frames, one 5.5 s loop (as designed in SquareLine)
#define CAMPFIRE_FRAME_MS   167
static const lv_image_dsc_t *const s_campfire_frames[] = {
    &ui_img_campfire_1_png,
    &ui_img_campfire_2_png,
    &ui_img_campfire_3_png,
    &ui_img_campfire_4_png,
    &ui_img_campfire_5_png,
    &ui_img_campfire_6_png,
    &ui_img_campfire_7_png,
    &ui_img_campfire_8_png,
    &ui_img_campfire_9_png,
    &ui_img_campfire_10_png,
    &ui_img_campfire_11_png,
    &ui_img_campfire_12_png,
    &ui_img_campfire_13_png,
    &ui_img_campfire_14_png,
    &ui_img_campfire_15_png,
    &ui_img_campfire_16_png,
    &ui_img_campfire_17_png,
    &ui_img_campfire_18_png,
    &ui_img_campfire_19_png,
    &ui_img_campfire_20_png,
    &ui_img_campfire_21_png,
    &ui_img_campfire_22_png,
    &ui_img_campfire_23_png,
    &ui_img_campfire_24_png,
    &ui_img_campfire_25_png,
    &ui_img_campfire_26_png,
    &ui_img_campfire_27_png,
    &ui_img_campfire_28_png,
    &ui_img_campfire_29_png,
    &ui_img_campfire_30_png,
    &ui_img_campfire_31_png,
    &ui_img_campfire_32_png,
    &ui_img_campfire_33_png,
};

static void start_screen_animations(void)
{
    ui_frame_anim_create(ui_journeyeditor, ui_Image4, s_campfire_frames,
                         sizeof(s_campfire_frames) / sizeof(s_campfire_frames[0]),
                         CAMPFIRE_FRAME_MS);
}

/* ---------- Public API ---------- */

// Runs once in the LVGL task (larger stack than app_main), with the lock held.
static void ui_build_cb(void *arg)
{
    ui_init();      // builds all screens and loads the boot screen
    start_screen_animations();
    ui_journeys_init();     // journey list + background flash worker
    ui_controls_init();     // encoder hover/press on buttons and selectors
    ui_data_init();         // live data on every screen

    QueueHandle_t q = encoder_get_event_queue();
    if (q != NULL) {
        xQueueReset(q);     // drop anything turned before the UI existed
        lv_timer_create(encoder_timer_cb, ENCODER_POLL_MS, q);
    } else {
        ESP_LOGW(TAG, "Encoder unavailable: screens cannot be changed");
    }

    // Draw the first boot frame before the backlight comes on
    lv_refr_now(NULL);
    display_backlight_set(true);
    ESP_LOGI(TAG, "UI started (%d screens in rotation)", SCREEN_COUNT);
}

esp_err_t ui_app_start(void)
{
    if (!display_lock(-1)) {
        return ESP_ERR_INVALID_STATE;
    }
    lv_result_t res = lv_async_call(ui_build_cb, NULL);
    display_unlock();
    return res == LV_RESULT_OK ? ESP_OK : ESP_ERR_NO_MEM;
}
