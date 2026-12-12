#ifndef JOURNEY_MANAGER_H
#define JOURNEY_MANAGER_H

#include <time.h>
#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "gps.h"

#ifdef __cplusplus
extern "C" {
#endif

#define JOURNEY_INITIAL_CAPACITY        64
#define JOURNEY_GRAPH_INITIAL_CAPACITY  64
#define JOURNEY_STORAGE_DIR             "/journeys"
#define JOURNEY_PARTITION_LABEL         "journeys"   // must match partitions.csv

// Journey file names carry the start time in local time (the TZ set in
// app_main, daylight saving included): journey_YYYYMMDD_HHMMSS[_name].bin

// Point buffers double until this many points, then grow by this many at a
// time (doubling a long journey's buffer would ask for far more than needed)
#define JOURNEY_GROW_CHUNK              2048

// Noise filters for trip statistics
#define JOURNEY_MIN_SEGMENT_M           3.0    // ignore GPS jitter smaller than this
#define JOURNEY_ASCENT_HYSTERESIS_M     1.0f   // ignore baro noise smaller than this

// Fix quality: fixes worse than this are not recorded at all. hdop <= 0 means
// the receiver did not report it; then the satellite count alone decides.
#define JOURNEY_MAX_HDOP                5.0f
#define JOURNEY_MIN_SATS                4
// A distance segment faster than this is a position jump, not movement: it
// is not counted, and its GPS speed does not count toward the max speed
#define JOURNEY_MAX_SPEED_MPS           50.0
// After this long without an accepted fix, distance restarts from the next
// fix instead of adding the straight line across the gap
#define JOURNEY_GAP_S                   30

// A fix is stored as a track point only if it moved, climbed or waited this
// much since the last stored point. Stats use every accepted fix regardless.
#define JOURNEY_MIN_MOVE_M              5.0
#define JOURNEY_MAX_POINT_INTERVAL_S    30
#define JOURNEY_MIN_ALT_CHANGE_M        3.0f

// Checkpoints: while recording, new points are appended to
// JOURNEY_STORAGE_DIR "/active.part" about this often (or after this many new
// points), so a crash or power loss loses at most that much. A .part found at
// boot is turned into a normal saved journey.
#define JOURNEY_CHECKPOINT_S            60
#define JOURNEY_CHECKPOINT_POINTS       60

// Free space kept beyond a journey file's own size before saving it
// (LittleFS needs some spare blocks for its own metadata)
#define JOURNEY_SAVE_MARGIN_BYTES       (16 * 1024)

#define JOURNEY_FILE_MAGIC              0x4A524E59u  // "JRNY"
#define JOURNEY_FILE_VERSION            1

typedef struct {
    double latitude;
    double longitude;
    float altitude_m;       // NAN if the barometer reading was invalid
    time_t timestamp;       // UTC
} gps_point_t;

typedef struct {
    char name[64];
    char user_name[64];
    time_t start_time;
    time_t end_time;
    bool is_active;

    // Metrics
    double total_distance_m;
    float max_speed_mph;
    float avg_speed_mph;
    float min_altitude_m;
    float max_altitude_m;
    float total_ascent_m;
    float total_descent_m;

    // Dynamic point buffer
    int point_capacity;
    int point_count;

    // Point data (dynamically allocated)
    gps_point_t *points;
} journey_t;

typedef struct {
    float *altitudes;
    float *speeds;
    double *lats;
    double *lons;
    time_t *timestamps;
    int count;
    int capacity;
} journey_graph_t;

// On-disk header, followed by point_count gps_point_t records
typedef struct {
    uint32_t magic;
    uint32_t version;
    char name[64];
    char user_name[64];
    time_t start_time;
    time_t end_time;
    double total_distance_m;
    float max_speed_mph;
    float avg_speed_mph;
    float min_altitude_m;
    float max_altitude_m;
    float total_ascent_m;
    float total_descent_m;
    int point_count;
} journey_header_t;

// Core journey management functions (thread-safe)
esp_err_t journey_manager_init(void);
// Does nothing (logs) while a journey is active or after
// journey_disable_start(). May recover a leftover checkpoint first (flash
// write), so call it from a background task.
void journey_start(const char *user_name);
// Saves the journey to flash before returning; that can take a while for a
// long journey, so call it from a background task (the UI does). The journey
// lock is not held while writing. Returns ESP_OK once saved, or when no
// journey was active. On failure (ESP_ERR_NO_MEM: storage full) the journey
// stays active with all its data and keeps recording, so the user can free
// space and stop again.
esp_err_t journey_stop(void);
void journey_update(gps_data_t data);
bool journey_is_active(void);

// True when no journey save or checkpoint write is in progress (waits up to
// timeout_ms for one to finish).
bool journey_wait_saved(uint32_t timeout_ms);
// After this, journey_start() does nothing (logs): the device is shutting down.
void journey_disable_start(void);
// True when the active journey's track stopped being stored because memory
// ran out (stats are still updated). Cleared when a journey starts.
bool journey_buffer_full(void);

// Pauses or resumes the active journey (no-op without one). While paused no
// points or stats are recorded; on resume, distance and ascent restart from
// the next fix, so ground covered while paused is not counted. Paused time is
// left out of the average speed. Starting or stopping a journey clears it.
void journey_set_paused(bool paused);
bool journey_is_paused(void);       // false when no journey is active

// Accessors
// Returns a copy of the active journey's metrics. `points` is always NULL in the
// copy (the live buffer can be reallocated by the GPS task at any time).
journey_t journey_get_active(void);

// Lists saved journey files (*.bin, so never an unfinished .tmp or a .part),
// the newest max_count, newest first. Free the result with journey_free_list().
int journey_list_past(char ***filenames, int max_count);
void journey_free_list(char **filenames, int count);

// Loads a saved journey by file name (e.g. "journey_20261105_120000.bin").
// On failure the returned journey has point_count == 0 and name[0] == '\0'.
journey_t journey_load(const char *filename);
void journey_free(journey_t *journey);

// Loads a saved journey's metrics plus at most max_points evenly spaced points
// (first and last included), for charts. Streams the file in small chunks, so
// it needs no memory beyond `points`, whatever the journey's length.
// meta->points is NULL; meta->point_count is the number of points in the file;
// *point_count is the number written to `points`.
esp_err_t journey_load_summary(const char *filename, journey_t *meta,
                               gps_point_t *points, int max_points, int *point_count);

esp_err_t journey_delete(const char *filename);

// LittleFS usage of the journeys partition
esp_err_t journey_storage_info(size_t *total_bytes, size_t *used_bytes);

// Graph data accessors for LVGL. These point into buffers that journey_update()
// may reallocate; hold journey_lock() while reading them.
void journey_lock(void);
void journey_unlock(void);
const float *journey_graph_altitudes(void);
const float *journey_graph_speeds(void);
const double *journey_graph_lats(void);
const double *journey_graph_lons(void);
int journey_graph_count(void);
// Changes whenever the graph is reset (a new journey starts); a plain 32-bit
// read, no lock needed. Lets the map tell a new journey from a longer one.
uint32_t journey_graph_generation(void);

// Distance between two lat/lon points in meters
double journey_haversine_m(double lat1, double lon1, double lat2, double lon2);

#ifdef __cplusplus
}
#endif

#endif // JOURNEY_MANAGER_H
