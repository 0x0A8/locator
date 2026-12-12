// Journey list, selection and recording control (see ui_journeys.h).

#include "ui_journeys.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "lvgl.h"
#include "ui.h"
#include "display.h"
#include "gps_config.h"
#include "settings.h"
#include "sleep_mode.h"
#include "watchdog.h"

static const char *TAG = "ui_journeys";

#define WORKER_STACK            6144
#define WORKER_PRIO             2       // below LVGL (3), above the main monitor (1)
#define WORKER_QUEUE_LEN        8
#define LOAD_DEBOUNCE_MS        250     // wait for the selector to settle before loading
#define WORKER_WDT_MS           120000  // a long journey's save can take a while

#define CURRENT_LABEL           "current journey"
#define EMPTY_LABEL             "no journeys"

/* ---------- Worker task (no LVGL calls here except through post()) ---------- */

typedef enum {
    REQ_LIST,
    REQ_LOAD,
    REQ_START,
    REQ_STOP,
    REQ_DELETE,
} req_op_t;

typedef struct {
    req_op_t op;
    char file[UI_JOURNEY_FILE_MAX];
} req_t;

typedef struct {
    char **files;
    int count;
    bool select_newest;         // a journey was just saved: show it
} list_result_t;

// apply_op_done's argument: the op, plus this bit when it failed
#define OP_FAILED               0x100u
#define OP_RESULT(op, ok)       ((void *)(uintptr_t)((unsigned)(op) | ((ok) ? 0u : OP_FAILED)))

static QueueHandle_t s_req_q;

// Runs cb(arg) on the LVGL task. If that is impossible, cleanup(arg) is called.
static void post(lv_async_cb_t cb, void *arg, void (*cleanup)(void *))
{
    bool ok = false;
    if (display_lock(-1)) {
        ok = lv_async_call(cb, arg) == LV_RESULT_OK;
        display_unlock();
    }
    if (!ok && cleanup) {
        cleanup(arg);
    }
}

static void free_list_result(void *arg)
{
    list_result_t *res = arg;
    journey_free_list(res->files, res->count);
    free(res);
}

static void apply_list(void *arg);
static void apply_load(void *arg);
static void apply_op_done(void *arg);

static void worker_list(bool select_newest)
{
    list_result_t *res = calloc(1, sizeof(*res));
    if (res == NULL) {
        return;
    }
    res->count = journey_list_past(&res->files, UI_JOURNEY_LIST_MAX);
    res->select_newest = select_newest;
    post(apply_list, res, free_list_result);
}

static void worker_load(const char *file)
{
    ui_journey_view_t *v = calloc(1, sizeof(*v));
    if (v == NULL) {
        ESP_LOGE(TAG, "No memory to load %s", file);
        return;
    }
    strlcpy(v->file, file, sizeof(v->file));
    v->ok = journey_load_summary(file, &v->meta, v->pts, UI_CHART_MAX_POINTS, &v->n) == ESP_OK;
    if (!v->ok) {
        v->n = 0;
    }
    post(apply_load, v, free);
}

static void worker_task(void *arg)
{
    (void)arg;
    watchdog_id_t wdt = watchdog_register("ui_journeys", WORKER_WDT_MS);
    req_t r;
    for (;;) {
        // An empty queue can last forever: not a hang
        watchdog_set_idle(wdt, true);
        BaseType_t got = xQueueReceive(s_req_q, &r, portMAX_DELAY);
        watchdog_set_idle(wdt, false);
        if (got != pdTRUE) {
            continue;
        }
        // No sleep while journey files are being written or read
        sleep_mode_block(SLEEP_BLOCK_JOURNEY_IO, true);
        switch (r.op) {
        case REQ_LIST:
            worker_list(false);
            break;
        case REQ_LOAD:
            worker_load(r.file);
            break;
        case REQ_START: {
            // Does nothing while shutting down (journey_disable_start()); the
            // UI still gets its answer, so it does not stay "starting"
            journey_start(NULL);
            bool started = journey_is_active();
            if (started) {
                gps_power_set_journey(true);    // GNSS: periodic mode even with the screen asleep
            }
            post(apply_op_done, OP_RESULT(REQ_START, started), NULL);
            break;
        }
        case REQ_STOP: {
            gps_power_set_journey(false);
            esp_err_t err = journey_stop(); // saves the file
            if (err != ESP_OK) {
                // Not saved: the journey is still recording with all its data,
                // so the GNSS goes back to recording mode too
                ESP_LOGE(TAG, "Journey save failed: %s", esp_err_to_name(err));
                gps_power_set_journey(!journey_is_paused());
            }
            worker_list(err == ESP_OK);     // so the new journey appears
            post(apply_op_done, OP_RESULT(REQ_STOP, err == ESP_OK), NULL);
            break;
        }
        case REQ_DELETE: {
            esp_err_t err = journey_delete(r.file);
            if (err == ESP_OK) {
                ESP_LOGI(TAG, "Deleted %s", r.file);
            } else {
                ESP_LOGE(TAG, "Delete %s failed: %s", r.file, esp_err_to_name(err));
            }
            worker_list(false);
            post(apply_op_done, OP_RESULT(REQ_DELETE, err == ESP_OK), NULL);
            break;
        }
        }
        sleep_mode_block(SLEEP_BLOCK_JOURNEY_IO, false);
        watchdog_checkin(wdt);
    }
}

static bool request(req_op_t op, const char *file)
{
    if (s_req_q == NULL) {
        return false;
    }
    req_t r = { .op = op };
    if (file) {
        strlcpy(r.file, file, sizeof(r.file));
    }
    if (xQueueSend(s_req_q, &r, 0) != pdTRUE) {
        ESP_LOGW(TAG, "Request queue full (op %d)", (int)op);
        return false;
    }
    return true;
}

/* ---------- LVGL-side state ---------- */

static char **s_files;
static int s_file_count;
static bool s_has_current;              // list starts with "current journey"

static ui_journey_sel_t s_sel = UI_JOURNEY_SEL_NONE;
static char s_sel_file[UI_JOURNEY_FILE_MAX];
static int s_sel_index;
static ui_journey_view_t *s_view;       // loaded data for s_sel_file

static lv_timer_t *s_load_timer;
static ui_journey_busy_t s_busy = UI_JOURNEY_IDLE;
static int64_t s_rec_start_us;
static int64_t s_paused_us;             // finished pauses of the current journey
static int64_t s_pause_start_us;        // start of the current pause, 0 = not paused
static int64_t s_save_failed_until_us;  // esp_timer until which a failed save is reported
static uint32_t s_gen;

static lv_obj_t *const *const s_selectors[] = { &ui_JOURNEYSELECTOR, &ui_JOURNEYSELECTOR2 };
#define SELECTOR_COUNT  (sizeof(s_selectors) / sizeof(s_selectors[0]))

static int option_count(void)
{
    return (s_has_current ? 1 : 0) + s_file_count;
}

// "journey_20261105_150400[_name].bin" -> "11/05 3:04 PM", or "11/05 15:04"
// with the 24-hour clock setting
static void label_from_file(const char *file, char *out, size_t size)
{
    int y, mo, d, h, mi, s;
    if (sscanf(file, "journey_%4d%2d%2d_%2d%2d%2d", &y, &mo, &d, &h, &mi, &s) == 6) {
        if (settings_time_24h()) {
            snprintf(out, size, "%d/%02d %02d:%02d", mo, d, h, mi);
        } else {
            int h12 = h % 12 == 0 ? 12 : h % 12;
            snprintf(out, size, "%d/%02d %d:%02d %s", mo, d, h12, mi, h < 12 ? "AM" : "PM");
        }
        return;
    }
    // Unknown naming: show the name without ".bin"
    strlcpy(out, file, size);
    char *ext = strrchr(out, '.');
    if (ext && strcmp(ext, ".bin") == 0) {
        *ext = '\0';
    }
}

// Index of the current selection in the option list, -1 if it is gone
static int find_selection(void)
{
    switch (s_sel) {
    case UI_JOURNEY_SEL_CURRENT:
        return s_has_current ? 0 : -1;
    case UI_JOURNEY_SEL_SAVED:
        for (int i = 0; i < s_file_count; i++) {
            if (strcmp(s_files[i], s_sel_file) == 0) {
                return i + (s_has_current ? 1 : 0);
            }
        }
        return -1;
    default:
        return option_count() == 0 ? 0 : -1;
    }
}

static void drop_view(void)
{
    free(s_view);
    s_view = NULL;
}

// Selects option idx on both selectors; loads the journey if it changed
static void apply_selection(int idx, lv_anim_enable_t anim)
{
    int count = option_count();
    ui_journey_sel_t sel;
    const char *file = NULL;
    if (count == 0) {
        idx = 0;
        sel = UI_JOURNEY_SEL_NONE;
    } else {
        if (idx < 0) idx = 0;
        if (idx >= count) idx = count - 1;
        if (s_has_current && idx == 0) {
            sel = UI_JOURNEY_SEL_CURRENT;
        } else {
            sel = UI_JOURNEY_SEL_SAVED;
            file = s_files[idx - (s_has_current ? 1 : 0)];
        }
    }

    bool changed = sel != s_sel ||
                   (sel == UI_JOURNEY_SEL_SAVED && strcmp(file, s_sel_file) != 0);
    s_sel = sel;
    s_sel_index = idx;
    if (file) {
        strlcpy(s_sel_file, file, sizeof(s_sel_file));
    } else {
        s_sel_file[0] = '\0';
    }

    for (size_t i = 0; i < SELECTOR_COUNT; i++) {
        lv_obj_t *roller = *s_selectors[i];
        if (roller && (int)lv_roller_get_selected(roller) != idx) {
            lv_roller_set_selected(roller, (uint32_t)idx, anim);
        }
    }

    if (changed) {
        drop_view();
        s_gen++;
        if (sel == UI_JOURNEY_SEL_SAVED && s_load_timer) {
            // Load once the user stops scrolling
            lv_timer_reset(s_load_timer);
            lv_timer_resume(s_load_timer);
        }
    }
}

// Rebuilds both selectors' options, keeping the selection where possible
static void rebuild_options(void)
{
    s_has_current = journey_is_active();
    int count = option_count();

    size_t size = 32 + (size_t)count * 32;
    char *opts = malloc(size);
    if (opts == NULL) {
        return;
    }
    size_t len = 0;
    opts[0] = '\0';
    if (count == 0) {
        strlcpy(opts, EMPTY_LABEL, size);
    } else {
        if (s_has_current) {
            len += (size_t)snprintf(opts + len, size - len, "%s", CURRENT_LABEL);
        }
        for (int i = 0; i < s_file_count && len < size; i++) {
            char label[32];
            label_from_file(s_files[i], label, sizeof(label));
            len += (size_t)snprintf(opts + len, size - len, "%s%s", len ? "\n" : "", label);
        }
    }

    for (size_t i = 0; i < SELECTOR_COUNT; i++) {
        lv_obj_t *roller = *s_selectors[i];
        if (roller) {
            lv_roller_set_options(roller, opts, LV_ROLLER_MODE_NORMAL);
        }
    }
    free(opts);

    // Same journey if it still exists; otherwise the one now in its place
    // (after a delete, that is the next older journey)
    int idx = find_selection();
    if (idx < 0) {
        idx = s_sel_index;
    }
    apply_selection(idx, LV_ANIM_OFF);
}

/* ---------- Worker results (LVGL task) ---------- */

static void apply_list(void *arg)
{
    list_result_t *res = arg;
    journey_free_list(s_files, s_file_count);
    s_files = res->files;
    s_file_count = res->count;
    bool select_newest = res->select_newest;
    free(res);

    rebuild_options();
    if (select_newest && s_file_count > 0) {
        // Show the journey that was just saved
        apply_selection(s_has_current ? 1 : 0, LV_ANIM_ON);
    }
}

static void apply_load(void *arg)
{
    ui_journey_view_t *v = arg;
    if (s_sel == UI_JOURNEY_SEL_SAVED && strcmp(v->file, s_sel_file) == 0) {
        drop_view();
        s_view = v;
        s_gen++;
    } else {
        free(v);        // the selection moved on meanwhile
    }
}

static void apply_op_done(void *arg)
{
    uintptr_t v = (uintptr_t)arg;
    req_op_t op = (req_op_t)(v & ~(uintptr_t)OP_FAILED);
    bool ok = (v & OP_FAILED) == 0;
    s_busy = UI_JOURNEY_IDLE;
    if (op == REQ_START) {
        rebuild_options();
        if (ok) {
            apply_selection(0, LV_ANIM_ON);     // show the live journey
        }
    } else if (op == REQ_STOP && !ok) {
        // Still recording ("current journey" stays listed, see
        // ui_journeys_recording()); the user can free space and stop again
        s_save_failed_until_us = esp_timer_get_time() + (int64_t)UI_JOURNEY_SAVE_FAILED_MS * 1000;
        rebuild_options();
    }
    s_gen++;
}

static void load_timer_cb(lv_timer_t *t)
{
    lv_timer_pause(t);
    if (s_sel == UI_JOURNEY_SEL_SAVED && s_view == NULL) {
        request(REQ_LOAD, s_sel_file);
    }
}

/* ---------- Public API ---------- */

void ui_journeys_init(void)
{
    s_load_timer = lv_timer_create(load_timer_cb, LOAD_DEBOUNCE_MS, NULL);
    lv_timer_pause(s_load_timer);

    rebuild_options();      // "no journeys" (or "current journey") until the list arrives

    s_req_q = xQueueCreate(WORKER_QUEUE_LEN, sizeof(req_t));
    if (s_req_q == NULL ||
        xTaskCreate(worker_task, "ui_journeys", WORKER_STACK, NULL, WORKER_PRIO, NULL) != pdPASS) {
        ESP_LOGE(TAG, "Could not start the journey worker");
        return;
    }
    request(REQ_LIST, NULL);
}

void ui_journeys_poll(void)
{
    if (journey_is_active() != s_has_current) {
        rebuild_options();
        s_gen++;
    }
}

void ui_journeys_relabel(void)
{
    rebuild_options();
}

bool ui_journeys_recording(void)
{
    return s_has_current;
}

bool ui_journeys_save_failed(void)
{
    return s_save_failed_until_us != 0 && esp_timer_get_time() < s_save_failed_until_us;
}

ui_journey_busy_t ui_journeys_busy(void)
{
    return s_busy;
}

int64_t ui_journeys_elapsed_s(void)
{
    if (!s_has_current) {
        return 0;
    }
    if (s_rec_start_us == 0) {
        // Not started from this UI (should not happen): use the journey's clock
        journey_t j = journey_get_active();
        int64_t d = (int64_t)(time(NULL) - j.start_time);
        return d > 0 ? d : 0;
    }
    int64_t now = esp_timer_get_time();
    int64_t paused = s_paused_us + (s_pause_start_us != 0 ? now - s_pause_start_us : 0);
    int64_t d = (now - s_rec_start_us - paused) / 1000000;
    return d > 0 ? d : 0;
}

bool ui_journeys_paused(void)
{
    return journey_is_paused();
}

void ui_journeys_toggle_pause(void)
{
    if (s_busy != UI_JOURNEY_IDLE || !journey_is_active()) {
        return;
    }
    bool pause = !journey_is_paused();
    journey_set_paused(pause);
    gps_power_set_journey(!pause);      // nothing is recorded while paused
    int64_t now = esp_timer_get_time();
    if (pause) {
        s_pause_start_us = now;
    } else if (s_pause_start_us != 0) {
        s_paused_us += now - s_pause_start_us;
        s_pause_start_us = 0;
    }
}

ui_journey_sel_t ui_journeys_selection(const ui_journey_view_t **view)
{
    if (view) {
        *view = (s_sel == UI_JOURNEY_SEL_SAVED) ? s_view : NULL;
    }
    return s_sel;
}

uint32_t ui_journeys_generation(void)
{
    return s_gen;
}

void ui_journeys_step(int dir)
{
    int idx = s_sel_index + dir;
    int count = option_count();
    if (count == 0 || idx < 0 || idx >= count) {
        return;
    }
    apply_selection(idx, LV_ANIM_ON);
}

bool ui_journeys_can_delete(void)
{
    return s_busy == UI_JOURNEY_IDLE && s_sel == UI_JOURNEY_SEL_SAVED;
}

void ui_journeys_toggle_recording(void)
{
    if (s_busy != UI_JOURNEY_IDLE) {
        return;
    }
    if (journey_is_active()) {
        if (request(REQ_STOP, NULL)) {
            s_busy = UI_JOURNEY_STOPPING;
            s_save_failed_until_us = 0;     // a new attempt: forget the last failure
            ESP_LOGI(TAG, "Stopping journey");
        }
    } else {
        if (request(REQ_START, NULL)) {
            s_rec_start_us = esp_timer_get_time();  // elapsed time counts from the press
            s_paused_us = 0;
            s_pause_start_us = 0;
            s_busy = UI_JOURNEY_STARTING;
            ESP_LOGI(TAG, "Starting journey");
        }
    }
    s_gen++;
}

void ui_journeys_delete_selected(void)
{
    if (!ui_journeys_can_delete()) {
        return;
    }
    if (request(REQ_DELETE, s_sel_file)) {
        s_busy = UI_JOURNEY_DELETING;
        s_gen++;
    }
}
