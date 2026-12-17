// Encoder control of buttons and selectors (see ui_controls.h).

#include "ui_controls.h"

#include <string.h>
#include "esp_log.h"

#include "ui.h"
#include "ui_journeys.h"
#include "ui_data.h"
#include "settings.h"
#include "units.h"

static const char *TAG = "ui_controls";

/* ---------- Look and timing ---------- */

#define UI_HOVER_BG             0xFFFFFF    // hovered button fill
#define UI_HOVER_OPA            64          // (25%)
#define UI_PRESS_BG             0xFFFFFF    // pressed button fill (solid)
#define UI_PRESS_TEXT           0x000000

#define UI_DELETE_BG            0xFF3B30    // delete button: hover / pressed / armed fill
#define UI_DELETE_HOVER_OPA     72
#define UI_DELETE_ARMED_OPA     160
#define UI_DELETE_TEXT          0xFFFFFF    // text while pressed or armed

#define UI_SELECTOR_HOVER       0xFFFFFF    // hovered selector border
#define UI_SELECTOR_PRESS_OPA   64          // pressed selector fill (white)
#define UI_SELECTOR_ACCENT      0x65B874    // open selector border and text

#define UI_SWITCH_HOVER         0xFFFFFF    // hovered switch outline
#define UI_SWITCH_LABEL_HOVER   0x65B874    // hovered switch's label text

#define UI_DISABLED_OPA         LV_OPA_40

#define HOVER_TIMEOUT_MS        5000        // idle time before the hover clears
#define EDIT_TIMEOUT_MS         10000       // idle time before an open selector closes
#define CONFIRM_TIMEOUT_MS      3000        // time to confirm a delete
#define TICK_MS                 200

#define CONFIRM_TEXT            "confirm delete?"
#define PAUSE_TEXT              "pause journey"
#define UNPAUSE_TEXT            "unpause journey"

/* ---------- Control tables ---------- */

typedef enum { CTRL_BUTTON, CTRL_SELECTOR, CTRL_SWITCH } ctrl_kind_t;
typedef enum {
    ACT_NONE, ACT_TOGGLE_JOURNEY, ACT_TOGGLE_PAUSE, ACT_DELETE_JOURNEY,
    ACT_SET_METRIC,             // switch: metric units on/off
    ACT_SET_24H,                // switch: 24-hour clock on/off
    ACT_CALIBRATE_ALT,          // button: calibrate the barometer from GPS now
} ctrl_action_t;

typedef struct {
    lv_obj_t **obj;
    lv_obj_t **label;           // text drawn over a button (a sibling, not a child), or NULL
    ctrl_kind_t kind;
    ctrl_action_t action;
} ctrl_def_t;

typedef struct {
    lv_obj_t **screen;
    const ctrl_def_t *ctrls;    // in hover order (top to bottom)
    int count;
} screen_def_t;

static const ctrl_def_t s_editor_ctrls[] = {
    { &ui_pausejourney,    &ui_pausejourneytext,    CTRL_BUTTON, ACT_TOGGLE_PAUSE   },
    { &ui_beginendjourney, &ui_beginendjourneytext, CTRL_BUTTON, ACT_TOGGLE_JOURNEY },
};
static const ctrl_def_t s_viewer_ctrls[] = {
    { &ui_JOURNEYSELECTOR, NULL, CTRL_SELECTOR, ACT_NONE },
};
static const ctrl_def_t s_graph_ctrls[] = {
    { &ui_delete_journey, &ui_deletejourneytext, CTRL_BUTTON, ACT_DELETE_JOURNEY },
    { &ui_JOURNEYSELECTOR2, NULL, CTRL_SELECTOR, ACT_NONE },
};
static const ctrl_def_t s_settings_ctrls[] = {
    { &ui_metricunitswitch, &ui_metricunitlabel, CTRL_SWITCH, ACT_SET_METRIC },
    { &ui_timeswitch,       &ui_timelabel,       CTRL_SWITCH, ACT_SET_24H    },
    { &ui_calibrateAltitudeButton, &ui_calibrateAltitudeText, CTRL_BUTTON, ACT_CALIBRATE_ALT },
};

#define COUNT_OF(a) (int)(sizeof(a) / sizeof((a)[0]))
static const screen_def_t s_screens[] = {
    { &ui_journeyeditor,      s_editor_ctrls, COUNT_OF(s_editor_ctrls) },
    { &ui_journeyviewer,      s_viewer_ctrls, COUNT_OF(s_viewer_ctrls) },
    { &ui_journeygraphviewer, s_graph_ctrls,  COUNT_OF(s_graph_ctrls)  },
    { &ui_settings,           s_settings_ctrls, COUNT_OF(s_settings_ctrls) },
};

/* ---------- State ---------- */

static const screen_def_t *s_scr;   // screen the state below belongs to
static int s_hover = -1;
static int s_pressed = -1;
static bool s_editing;              // hovered selector is open
static bool s_armed;                // delete waiting for confirmation
static uint32_t s_armed_ms;
static uint32_t s_last_input_ms;
static char s_delete_text[32];      // delete label's own text, restored after "confirm"

static const screen_def_t *find_screen(const lv_obj_t *scr)
{
    for (int i = 0; i < COUNT_OF(s_screens); i++) {
        if (scr != NULL && *s_screens[i].screen == scr) {
            return &s_screens[i];
        }
    }
    return NULL;
}

static const ctrl_def_t *ctrl(int i)
{
    return &s_scr->ctrls[i];
}

// Sets a state on a control and its label, so both restyle together
static void set_state(const ctrl_def_t *c, lv_state_t state, bool on)
{
    if (*c->obj) {
        lv_obj_set_state(*c->obj, state, on);
    }
    if (c->label && *c->label) {
        lv_obj_set_state(*c->label, state, on);
    }
}

static bool enabled(int i)
{
    lv_obj_t *obj = *ctrl(i)->obj;
    return obj != NULL && !lv_obj_has_state(obj, LV_STATE_DISABLED) &&
           !lv_obj_has_flag(obj, LV_OBJ_FLAG_HIDDEN);
}

static void disarm(void)
{
    if (!s_armed) {
        return;
    }
    s_armed = false;
    for (int i = 0; i < COUNT_OF(s_graph_ctrls); i++) {
        const ctrl_def_t *c = &s_graph_ctrls[i];
        if (c->action == ACT_DELETE_JOURNEY) {
            set_state(c, LV_STATE_CHECKED, false);
            if (*c->label) {
                lv_label_set_text(*c->label, s_delete_text);
            }
        }
    }
}

static void arm(const ctrl_def_t *c)
{
    s_armed = true;
    s_armed_ms = lv_tick_get();
    set_state(c, LV_STATE_CHECKED, true);
    if (c->label && *c->label) {
        lv_label_set_text(*c->label, CONFIRM_TEXT);
    }
}

static void set_hover(int i)
{
    if (i == s_hover) {
        return;
    }
    disarm();
    if (s_hover >= 0) {
        set_state(ctrl(s_hover), LV_STATE_FOCUSED | LV_STATE_EDITED, false);
    }
    s_editing = false;
    s_hover = i;
    if (s_hover >= 0) {
        set_state(ctrl(s_hover), LV_STATE_FOCUSED, true);
    }
}

void ui_controls_reset(void)
{
    if (s_scr == NULL) {
        return;
    }
    if (s_pressed >= 0) {
        set_state(ctrl(s_pressed), LV_STATE_PRESSED, false);
        s_pressed = -1;
    }
    set_hover(-1);
    disarm();
    s_scr = NULL;
}

// Makes `def` the screen the state belongs to
static void adopt(const screen_def_t *def)
{
    if (def != s_scr) {
        ui_controls_reset();
        s_scr = def;
    }
    s_last_input_ms = lv_tick_get();
}

// Next enabled control from `from` in direction dir, or -1
static int next_enabled(int from, int dir)
{
    for (int i = from + dir; i >= 0 && i < s_scr->count; i += dir) {
        if (enabled(i)) {
            return i;
        }
    }
    return -1;
}

/* ---------- Pause button ---------- */

// Drops hover and press from control c if it has them (it is being hidden)
static void drop_ctrl(const ctrl_def_t *c)
{
    if (s_scr == NULL) {
        return;
    }
    if (s_pressed >= 0 && ctrl(s_pressed) == c) {
        set_state(c, LV_STATE_PRESSED, false);
        s_pressed = -1;
    }
    if (s_hover >= 0 && ctrl(s_hover) == c) {
        set_hover(-1);
    }
}

static void set_hidden(const ctrl_def_t *c, bool hidden)
{
    if (*c->obj) {
        lv_obj_set_flag(*c->obj, LV_OBJ_FLAG_HIDDEN, hidden);
    }
    if (c->label && *c->label) {
        lv_obj_set_flag(*c->label, LV_OBJ_FLAG_HIDDEN, hidden);
    }
}

// Shows the pause button only while a journey is recording (and not starting
// or stopping), labeled for what a press will do
static void sync_pause(void)
{
    bool show = ui_journeys_recording() && ui_journeys_busy() == UI_JOURNEY_IDLE;
    const char *text = ui_journeys_paused() ? UNPAUSE_TEXT : PAUSE_TEXT;

    for (int i = 0; i < COUNT_OF(s_editor_ctrls); i++) {
        const ctrl_def_t *c = &s_editor_ctrls[i];
        if (c->action != ACT_TOGGLE_PAUSE || *c->obj == NULL) {
            continue;
        }
        if (lv_obj_has_flag(*c->obj, LV_OBJ_FLAG_HIDDEN) == show) {
            if (!show) {
                drop_ctrl(c);
            }
            set_hidden(c, !show);
        }
        if (show && c->label && *c->label && strcmp(lv_label_get_text(*c->label), text) != 0) {
            lv_label_set_text(*c->label, text);
        }
    }
}

/* ---------- Settings switches ---------- */

// The setting a switch shows
static bool switch_setting(ctrl_action_t action)
{
    switch (action) {
    case ACT_SET_METRIC: return units_get_system() == UNITS_METRIC;
    case ACT_SET_24H:    return settings_time_24h();
    default:             return false;
    }
}

// Changes and saves the setting behind a switch
static void apply_switch_setting(ctrl_action_t action, bool on)
{
    switch (action) {
    case ACT_SET_METRIC:
        units_set_system(on ? UNITS_METRIC : UNITS_IMPERIAL);
        ESP_LOGI(TAG, "Units: %s", on ? "metric" : "imperial");
        break;
    case ACT_SET_24H:
        settings_set_time_24h(on);
        ui_journeys_relabel();      // journey selector labels show times too
        ESP_LOGI(TAG, "Clock: %s", on ? "24-hour" : "12-hour");
        break;
    default:
        break;
    }
}

// Switch positions from the saved settings (no animation)
static void sync_switches(void)
{
    for (int i = 0; i < COUNT_OF(s_settings_ctrls); i++) {
        const ctrl_def_t *c = &s_settings_ctrls[i];
        if (*c->obj) {
            lv_obj_set_state(*c->obj, LV_STATE_CHECKED, switch_setting(c->action));
        }
    }
}

// Flips a switch with its knob animation and applies the new setting
static void flip_switch(const ctrl_def_t *c)
{
    bool on = !lv_obj_has_state(*c->obj, LV_STATE_CHECKED);
    lv_obj_set_state(*c->obj, LV_STATE_CHECKED, on);
    lv_obj_send_event(*c->obj, LV_EVENT_VALUE_CHANGED, NULL);   // starts lv_switch's knob animation
    apply_switch_setting(c->action, on);
}

static void activate(int i)
{
    const ctrl_def_t *c = ctrl(i);
    if (c->kind == CTRL_SWITCH) {
        flip_switch(c);
        return;
    }
    if (c->kind == CTRL_SELECTOR) {
        s_editing = !s_editing;
        set_state(c, LV_STATE_EDITED, s_editing);
        return;
    }
    switch (c->action) {
    case ACT_TOGGLE_JOURNEY:
        ui_journeys_toggle_recording();
        break;
    case ACT_TOGGLE_PAUSE:
        ui_journeys_toggle_pause();
        sync_pause();               // relabel now, not on the next tick
        break;
    case ACT_DELETE_JOURNEY:
        if (s_armed && lv_tick_elaps(s_armed_ms) < CONFIRM_TIMEOUT_MS) {
            disarm();
            ui_journeys_delete_selected();
        } else {
            arm(c);
        }
        break;
    case ACT_CALIBRATE_ALT:
        ui_data_calibrate_altitude();
        break;
    default:
        break;
    }
}

bool ui_controls_step(lv_obj_t *screen, int dir)
{
    const screen_def_t *def = find_screen(screen);
    if (def == NULL) {
        return false;
    }
    adopt(def);

    if (s_editing) {
        ui_journeys_step(dir);      // scroll the open selector
        return true;
    }
    int next;
    if (s_hover < 0) {
        next = dir > 0 ? next_enabled(-1, +1) : next_enabled(s_scr->count, -1);
    } else {
        next = next_enabled(s_hover, dir);
        if (next < 0) {
            next = s_hover;         // at the end: stay
        }
    }
    set_hover(next);
    return true;
}

void ui_controls_press(lv_obj_t *screen, bool pressed)
{
    if (pressed) {
        const screen_def_t *def = find_screen(screen);
        if (def == NULL) {
            return;
        }
        adopt(def);
        if (s_hover < 0) {
            set_hover(next_enabled(-1, +1));    // first press only shows the hover
            return;
        }
        if (!enabled(s_hover)) {
            return;
        }
        s_pressed = s_hover;
        set_state(ctrl(s_pressed), LV_STATE_PRESSED, true);
        return;
    }

    // Release
    if (s_scr == NULL || s_pressed < 0) {
        return;
    }
    int i = s_pressed;
    s_pressed = -1;
    set_state(ctrl(i), LV_STATE_PRESSED, false);
    s_last_input_ms = lv_tick_get();
    if (i == s_hover && enabled(i)) {
        activate(i);
    }
}

/* ---------- Periodic housekeeping ---------- */

static void tick_cb(lv_timer_t *t)
{
    (void)t;

    sync_pause();

    // Delete is only possible with a saved journey selected and nothing busy
    bool can_delete = ui_journeys_can_delete();
    for (int i = 0; i < COUNT_OF(s_graph_ctrls); i++) {
        const ctrl_def_t *c = &s_graph_ctrls[i];
        if (c->action == ACT_DELETE_JOURNEY && *c->obj &&
            lv_obj_has_state(*c->obj, LV_STATE_DISABLED) == can_delete) {
            if (!can_delete) {
                disarm();
            }
            set_state(c, LV_STATE_DISABLED, !can_delete);
        }
    }

    if (s_armed && lv_tick_elaps(s_armed_ms) >= CONFIRM_TIMEOUT_MS) {
        disarm();
    }

    if (s_scr == NULL) {
        return;
    }
    if (lv_screen_active() != *s_scr->screen) {
        ui_controls_reset();        // the screen changed some other way
        return;
    }
    uint32_t idle = s_editing ? EDIT_TIMEOUT_MS : HOVER_TIMEOUT_MS;
    if (s_hover >= 0 && s_pressed < 0 && lv_tick_elaps(s_last_input_ms) >= idle) {
        set_hover(-1);
    }
}

/* ---------- Styles ---------- */

static void style_button(const ctrl_def_t *c)
{
    lv_obj_t *btn = *c->obj;
    bool del = (c->action == ACT_DELETE_JOURNEY);
    lv_color_t hover = lv_color_hex(del ? UI_DELETE_BG : UI_HOVER_BG);
    lv_color_t press = lv_color_hex(del ? UI_DELETE_BG : UI_PRESS_BG);

    lv_obj_set_style_bg_color(btn, hover, LV_PART_MAIN | LV_STATE_FOCUSED);
    lv_obj_set_style_bg_opa(btn, del ? UI_DELETE_HOVER_OPA : UI_HOVER_OPA, LV_PART_MAIN | LV_STATE_FOCUSED);

    lv_obj_set_style_bg_color(btn, press, LV_PART_MAIN | LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, LV_PART_MAIN | LV_STATE_PRESSED);
    lv_obj_set_style_recolor_opa(btn, LV_OPA_TRANSP, LV_PART_MAIN | LV_STATE_PRESSED);  // theme darkening

    lv_obj_set_style_outline_opa(btn, UI_DISABLED_OPA, LV_PART_MAIN | LV_STATE_DISABLED);
    lv_obj_set_style_bg_opa(btn, LV_OPA_TRANSP, LV_PART_MAIN | LV_STATE_DISABLED);

    if (c->action == ACT_TOGGLE_PAUSE) {
        // Faint at rest (SquareLine's opacity); fully visible while hovered or held
        lv_obj_set_style_outline_opa(btn, LV_OPA_COVER, LV_PART_MAIN | LV_STATE_FOCUSED);
        lv_obj_set_style_outline_opa(btn, LV_OPA_COVER, LV_PART_MAIN | LV_STATE_PRESSED);
        if (c->label && *c->label) {
            lv_obj_set_style_text_opa(*c->label, LV_OPA_COVER, LV_PART_MAIN | LV_STATE_FOCUSED);
            lv_obj_set_style_text_opa(*c->label, LV_OPA_COVER, LV_PART_MAIN | LV_STATE_PRESSED);
        }
    }

    if (del) {
        // Armed (CHECKED) only ever happens while hovered; CHECKED|FOCUSED
        // outranks plain FOCUSED, PRESSED outranks both.
        lv_obj_set_style_bg_color(btn, lv_color_hex(UI_DELETE_BG), LV_PART_MAIN | LV_STATE_CHECKED | LV_STATE_FOCUSED);
        lv_obj_set_style_bg_opa(btn, UI_DELETE_ARMED_OPA, LV_PART_MAIN | LV_STATE_CHECKED | LV_STATE_FOCUSED);
    }

    lv_obj_t *label = c->label ? *c->label : NULL;
    if (label) {
        lv_obj_set_style_text_color(label, lv_color_hex(del ? UI_DELETE_TEXT : UI_PRESS_TEXT),
                                    LV_PART_MAIN | LV_STATE_PRESSED);
        if (del) {
            lv_obj_set_style_text_color(label, lv_color_hex(UI_DELETE_TEXT),
                                        LV_PART_MAIN | LV_STATE_CHECKED | LV_STATE_FOCUSED);
        }
        lv_obj_set_style_text_opa(label, UI_DISABLED_OPA, LV_PART_MAIN | LV_STATE_DISABLED);
    }
}

// Hover: white outline around the switch, accent color on its label
static void style_switch(const ctrl_def_t *c)
{
    lv_obj_t *sw = *c->obj;
    lv_obj_set_style_outline_color(sw, lv_color_hex(UI_SWITCH_HOVER), LV_PART_MAIN | LV_STATE_FOCUSED);
    lv_obj_set_style_outline_width(sw, 1, LV_PART_MAIN | LV_STATE_FOCUSED);
    lv_obj_set_style_outline_pad(sw, 1, LV_PART_MAIN | LV_STATE_FOCUSED);
    lv_obj_set_style_outline_opa(sw, LV_OPA_COVER, LV_PART_MAIN | LV_STATE_FOCUSED);
    if (c->label && *c->label) {
        lv_obj_set_style_text_color(*c->label, lv_color_hex(UI_SWITCH_LABEL_HOVER),
                                    LV_PART_MAIN | LV_STATE_FOCUSED);
    }
}

static void style_selector(lv_obj_t *roller)
{
    lv_obj_set_style_border_color(roller, lv_color_hex(UI_SELECTOR_HOVER), LV_PART_MAIN | LV_STATE_FOCUSED);
    lv_obj_set_style_border_opa(roller, LV_OPA_COVER, LV_PART_MAIN | LV_STATE_FOCUSED);

    lv_obj_set_style_border_color(roller, lv_color_hex(UI_SELECTOR_ACCENT), LV_PART_MAIN | LV_STATE_EDITED);
    lv_obj_set_style_border_opa(roller, LV_OPA_COVER, LV_PART_MAIN | LV_STATE_EDITED);
    lv_obj_set_style_outline_width(roller, 0, LV_PART_MAIN | LV_STATE_EDITED);       // theme outline
    lv_obj_set_style_text_color(roller, lv_color_hex(UI_SELECTOR_ACCENT), LV_PART_SELECTED | LV_STATE_EDITED);

    lv_obj_set_style_bg_color(roller, lv_color_white(), LV_PART_MAIN | LV_STATE_PRESSED);
    lv_obj_set_style_bg_opa(roller, UI_SELECTOR_PRESS_OPA, LV_PART_MAIN | LV_STATE_PRESSED);
}

void ui_controls_init(void)
{
    for (int s = 0; s < COUNT_OF(s_screens); s++) {
        for (int i = 0; i < s_screens[s].count; i++) {
            const ctrl_def_t *c = &s_screens[s].ctrls[i];
            if (*c->obj == NULL) {
                continue;
            }
            if (c->kind == CTRL_SELECTOR) {
                style_selector(*c->obj);
            } else if (c->kind == CTRL_SWITCH) {
                style_switch(c);
            } else {
                style_button(c);
            }
            if (c->action == ACT_DELETE_JOURNEY && c->label && *c->label) {
                strlcpy(s_delete_text, lv_label_get_text(*c->label), sizeof(s_delete_text));
            }
        }
    }
    sync_pause();                   // hidden until a journey starts
    sync_switches();
    lv_timer_create(tick_cb, TICK_MS, NULL);
    ESP_LOGI(TAG, "Controls ready");
}
