#pragma once

// Journey list, selection and recording control for the UI.
//
// Flash work (start/stop + save, listing, loading, deleting) runs in a
// background task so the screen never stalls on LittleFS. Results come back
// to the LVGL task through lv_async_call. Everything declared here must be
// called from the LVGL task.
//
// The two journey selectors (journey viewer and journey graph viewer) share
// one selection. Entries: "current journey" first while recording, then the
// saved journeys, newest first, labeled with their start time ("11/05 3:04 PM").

#include <stdint.h>
#include <stdbool.h>
#include "journey_manager.h"
#include "ui_charts.h"

#ifdef __cplusplus
extern "C" {
#endif

#define UI_JOURNEY_FILE_MAX     80
#define UI_JOURNEY_LIST_MAX     50      // most saved journeys listed
#define UI_JOURNEY_SAVE_FAILED_MS 5000  // how long a failed save is reported

typedef enum {
    UI_JOURNEY_SEL_NONE,        // nothing to select (no journeys)
    UI_JOURNEY_SEL_CURRENT,     // the journey being recorded
    UI_JOURNEY_SEL_SAVED,       // a saved journey
} ui_journey_sel_t;

typedef enum {
    UI_JOURNEY_IDLE,
    UI_JOURNEY_STARTING,
    UI_JOURNEY_STOPPING,        // stopping and saving
    UI_JOURNEY_DELETING,
} ui_journey_busy_t;

// A saved journey's metrics plus up to UI_CHART_MAX_POINTS evenly spaced points
typedef struct {
    char file[UI_JOURNEY_FILE_MAX];
    bool ok;                    // false if the file could not be read
    journey_t meta;             // meta.points is NULL
    int n;
    gps_point_t pts[UI_CHART_MAX_POINTS];
} ui_journey_view_t;

// Starts the worker and requests the first journey list. Call after ui_init().
void ui_journeys_init(void);

// Call periodically: notices recording starting/stopping and updates the lists.
void ui_journeys_poll(void);

// Rebuilds the selector labels (after the 12/24-hour clock setting changed),
// keeping the selection
void ui_journeys_relabel(void);

// True while a journey is being recorded, including after a failed save
// (the journey then stays active)
bool ui_journeys_recording(void);
ui_journey_busy_t ui_journeys_busy(void);

// True for UI_JOURNEY_SAVE_FAILED_MS after a journey save failed. LVGL task only.
bool ui_journeys_save_failed(void);

// Seconds since the current journey started, paused time excluded (0 when
// not recording)
int64_t ui_journeys_elapsed_s(void);

// True while the current journey is paused
bool ui_journeys_paused(void);

// Pauses or resumes the current journey (no-op while starting or stopping)
void ui_journeys_toggle_pause(void);

// Current selection. For UI_JOURNEY_SEL_SAVED, *view is the loaded journey or
// NULL while it is still loading. The pointer is valid until the LVGL task
// returns to its loop.
ui_journey_sel_t ui_journeys_selection(const ui_journey_view_t **view);

// Changes whenever the selection or its loaded data changes
uint32_t ui_journeys_generation(void);

// Moves the selection by dir entries (no wrap-around), on both selectors
void ui_journeys_step(int dir);

// True when a saved journey is selected and nothing else is in progress
bool ui_journeys_can_delete(void);

// Starts a journey, or stops and saves the current one
void ui_journeys_toggle_recording(void);

// Deletes the selected saved journey (no confirmation: ui_controls asks first)
void ui_journeys_delete_selected(void);

#ifdef __cplusplus
}
#endif
