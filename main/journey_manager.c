#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <time.h>
#include <math.h>
#include <dirent.h>
#include <unistd.h>
#include <sys/types.h>
#include <sys/stat.h>
#include "esp_log.h"
#include "esp_littlefs.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "watchdog.h"
#include "journey_manager.h"

static const char *TAG = "journey";

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define DEG_TO_RAD (M_PI / 180.0)
#define MPS_TO_MPH 2.2369363

static SemaphoreHandle_t s_lock;            // recursive
static journey_t s_active_journey = {0};
static journey_graph_t s_journey_graph = {0};
static uint32_t s_graph_generation;     // bumped by every journey_graph_reset()
static bool s_littlefs_mounted = false;
static bool s_journey_active = false;
static time_t s_last_gps_time_utc = 0;     // time of the last valid fix (can be hours old)
static bool s_start_disabled;               // shutting down: journey_start() refused
static bool s_stopping;                     // journey_stop() is writing: recording frozen
static bool s_buffer_full;                  // a point could not be stored (out of memory)

// The system clock counts as set from this time on (2024-01-01): before GPS
// sets it, it starts at 1970 on every power-up
#define CLOCK_VALID_AFTER   ((time_t)1704067200)

// Active journey's duration runs on the monotonic timer: wall-clock times
// (last fix, a clock correction) cannot stretch or shrink it
static int64_t s_start_us;                  // esp_timer at journey_start()

// Noise-filter state for the active journey
static double s_dist_anchor_lat, s_dist_anchor_lon;
static time_t s_dist_anchor_t;              // fix time of the distance anchor
static bool s_dist_anchor_set;
static time_t s_last_accept_t;              // fix time of the last accepted fix, 0 = none yet
static int s_seg_rejects;                   // segments rejected in a row as too fast
static float s_alt_ref;                     // NAN until first valid altitude

// Several too-fast segments in a row mean the anchor itself was the bad fix
#define MAX_SEG_REJECTS     3

// Pause state for the active journey (monotonic timer)
static bool s_paused;
static int64_t s_pause_start_us;            // when the current pause began
static int64_t s_paused_total_us;           // finished pauses

// Checkpoints. The GPS task only decides when one is due and wakes the
// checkpoint task, which copies the new points out under the journey lock in
// small chunks and appends them to the .part without the lock: the GPS task
// and the UI never wait for the flash. Every journey file write (checkpoint,
// save, recovery) holds s_io_lock, so they never overlap; lock order is
// s_io_lock first, then the journey lock.
//
// The .part is a normal file header (name, user name, start time; the stats
// and point_count are not kept up to date) followed by the points written so
// far. Its point count is taken from the file size when it is recovered.
#define PART_PATH           JOURNEY_STORAGE_DIR "/active.part"
#define IO_CHUNK_POINTS     64              // 2 KB copy buffer
#define CKPT_MIN_GAP_US     (10LL * 1000000)    // retry spacing after a failed checkpoint
#define IO_TASK_STACK       6144            // LittleFS write + fsync path, as the UI worker
#define IO_TASK_PRIO        1               // below the GPS task and the UI
#define IO_WDT_MS           120000          // a long save can hold the io lock a while

static SemaphoreHandle_t s_io_lock;         // plain mutex (priority inheritance)
static TaskHandle_t s_ckpt_task;
static int s_ckpt_written;                  // points of the active journey already in the .part
static int64_t s_ckpt_last_us;              // last checkpoint request (esp_timer)
static gps_point_t s_io_chunk[IO_CHUNK_POINTS];     // only used with s_io_lock held

// Mutex is created lazily so a call before journey_manager_init() cannot crash.
static void lock_take(void)
{
    if (s_lock == NULL) {
        s_lock = xSemaphoreCreateRecursiveMutex();
        configASSERT(s_lock);
    }
    xSemaphoreTakeRecursive(s_lock, portMAX_DELAY);
}

#define LOCK()   lock_take()
#define UNLOCK() xSemaphoreGiveRecursive(s_lock)

static void io_lock_take(void)
{
    if (s_io_lock == NULL) {
        s_io_lock = xSemaphoreCreateMutex();
        configASSERT(s_io_lock);
    }
    xSemaphoreTake(s_io_lock, portMAX_DELAY);
}

#define IO_LOCK()   io_lock_take()
#define IO_UNLOCK() xSemaphoreGive(s_io_lock)

/* ---------- Helpers ---------- */

double journey_haversine_m(double lat1, double lon1, double lat2, double lon2)
{
    const double R = 6371000.0; // Earth radius in meters
    double dlat = (lat2 - lat1) * DEG_TO_RAD;
    double dlon = (lon2 - lon1) * DEG_TO_RAD;
    double a = sin(dlat / 2) * sin(dlat / 2) +
               cos(lat1 * DEG_TO_RAD) * cos(lat2 * DEG_TO_RAD) *
               sin(dlon / 2) * sin(dlon / 2);
    double c = 2 * atan2(sqrt(a), sqrt(1 - a));
    return R * c;
}

// Doubles while small, then grows by JOURNEY_GROW_CHUNK
static int next_capacity(int capacity, int needed, int initial)
{
    int c = capacity > 0 ? capacity : initial;
    while (c < needed) {
        c = c < JOURNEY_GROW_CHUNK ? c * 2 : c + JOURNEY_GROW_CHUNK;
    }
    return c;
}

static bool ensure_journey_capacity(journey_t *journey, int needed)
{
    if (journey->point_count + needed <= journey->point_capacity) {
        return true;
    }
    int new_capacity = next_capacity(journey->point_capacity, journey->point_count + needed,
                                     JOURNEY_INITIAL_CAPACITY);
    gps_point_t *p = realloc(journey->points, (size_t)new_capacity * sizeof(gps_point_t));
    if (p == NULL) {
        return false;       // the caller logs (once)
    }
    journey->points = p;
    journey->point_capacity = new_capacity;
    return true;
}

// Grow one array; on failure the original pointer stays valid.
#define GROW_ARRAY(ptr, type, cap)                                   \
    do {                                                             \
        type *tmp_ = realloc((ptr), (size_t)(cap) * sizeof(type));   \
        if (tmp_ == NULL) return false;                              \
        (ptr) = tmp_;                                                \
    } while (0)

static bool ensure_graph_capacity(journey_graph_t *graph, int needed)
{
    if (graph->count + needed <= graph->capacity) {
        return true;
    }
    int new_capacity = next_capacity(graph->capacity, graph->count + needed,
                                     JOURNEY_GRAPH_INITIAL_CAPACITY);
    // Each array is grown independently; arrays that already grew are simply
    // larger than `capacity`, which is harmless if a later one fails.
    GROW_ARRAY(graph->altitudes,  float,  new_capacity);
    GROW_ARRAY(graph->speeds,     float,  new_capacity);
    GROW_ARRAY(graph->lats,       double, new_capacity);
    GROW_ARRAY(graph->lons,       double, new_capacity);
    GROW_ARRAY(graph->timestamps, time_t, new_capacity);
    graph->capacity = new_capacity;
    return true;
}

// File name from the start time, in local time (the TZ set in app_main,
// daylight saving included)
static void generate_journey_name(char *buffer, size_t size, const char *user_name, time_t utc)
{
    struct tm tm_info;
    localtime_r(&utc, &tm_info);
    char timestamp[24];
    strftime(timestamp, sizeof(timestamp), "%Y%m%d_%H%M%S", &tm_info);

    // Sanitize + truncate the user name so the file name stays filesystem-safe
    // and within LittleFS's 64-char name limit (including ".bin"). At most 44
    // characters, which leaves room for a "_99" clash suffix and ".tmp".
    char safe[21] = {0};
    size_t j = 0;
    for (size_t i = 0; user_name && user_name[i] != '\0' && j < sizeof(safe) - 1; i++) {
        char c = user_name[i];
        safe[j++] = (isalnum((unsigned char)c) || c == '-' || c == '_') ? c : '_';
    }

    if (j > 0) {
        snprintf(buffer, size, "journey_%s_%s", timestamp, safe);
    } else {
        snprintf(buffer, size, "journey_%s", timestamp);
    }
}

static esp_err_t littlefs_init(void)
{
    if (s_littlefs_mounted) {
        return ESP_OK;
    }

    esp_vfs_littlefs_conf_t conf = {
        .base_path = JOURNEY_STORAGE_DIR,
        .partition_label = JOURNEY_PARTITION_LABEL,
        .format_if_mount_failed = true,
        .dont_mount = false,
    };

    esp_err_t ret = esp_vfs_littlefs_register(&conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mount LittleFS (%s)", esp_err_to_name(ret));
        return ret;
    }

    size_t total = 0, used = 0;
    if (esp_littlefs_info(JOURNEY_PARTITION_LABEL, &total, &used) == ESP_OK) {
        ESP_LOGI(TAG, "LittleFS mounted at %s: %u / %u bytes used",
                 JOURNEY_STORAGE_DIR, (unsigned)used, (unsigned)total);
    }

    s_littlefs_mounted = true;
    return ESP_OK;
}

// Size of a file in bytes, -1 if it does not exist
static int64_t file_size(const char *path)
{
    struct stat st;
    if (stat(path, &st) != 0) {
        return -1;
    }
    return (int64_t)st.st_size;
}

// Free bytes on the journeys partition; very large when unknown, so the write
// itself finds out
static int64_t storage_free_bytes(void)
{
    size_t total = 0, used = 0;
    if (esp_littlefs_info(JOURNEY_PARTITION_LABEL, &total, &used) != ESP_OK || used > total) {
        return INT64_MAX;
    }
    return (int64_t)(total - used);
}

static int64_t journey_file_bytes(int point_count)
{
    return (int64_t)sizeof(journey_header_t) + (int64_t)point_count * (int64_t)sizeof(gps_point_t);
}

// A header is only trusted if the file holds exactly the points it announces:
// a damaged or foreign file must not make a reader allocate or seek wildly
static bool header_valid(const journey_header_t *h, int64_t size)
{
    return h->magic == JOURNEY_FILE_MAGIC && h->version == JOURNEY_FILE_VERSION &&
           h->point_count >= 0 && journey_file_bytes(h->point_count) == size;
}

static void header_from_journey(journey_header_t *h, const journey_t *j)
{
    memset(h, 0, sizeof(*h));
    h->magic = JOURNEY_FILE_MAGIC;
    h->version = JOURNEY_FILE_VERSION;
    h->start_time = j->start_time;
    h->end_time = j->end_time;
    h->total_distance_m = j->total_distance_m;
    h->max_speed_mph = j->max_speed_mph;
    h->avg_speed_mph = j->avg_speed_mph;
    h->min_altitude_m = j->min_altitude_m;
    h->max_altitude_m = j->max_altitude_m;
    h->total_ascent_m = j->total_ascent_m;
    h->total_descent_m = j->total_descent_m;
    h->point_count = j->point_count;
    _Static_assert(sizeof(h->name) == sizeof(j->name), "name size");
    _Static_assert(sizeof(h->user_name) == sizeof(j->user_name), "user size");
    memcpy(h->name, j->name, sizeof(h->name));
    memcpy(h->user_name, j->user_name, sizeof(h->user_name));
}

// Altitude range and ascent/descent, ignoring baro noise below the
// hysteresis. *alt_ref is NAN until the first valid altitude.
static void stats_add_altitude(float alt, float *alt_ref, float *min_alt, float *max_alt,
                               float *ascent, float *descent)
{
    if (isnan(alt)) {
        return;     // invalid barometer reading
    }
    if (alt < *min_alt) {
        *min_alt = alt;
    }
    if (alt > *max_alt) {
        *max_alt = alt;
    }
    if (isnan(*alt_ref)) {
        *alt_ref = alt;
        return;
    }
    float diff = alt - *alt_ref;
    if (diff >= JOURNEY_ASCENT_HYSTERESIS_M) {
        *ascent += diff;
        *alt_ref = alt;
    } else if (diff <= -JOURNEY_ASCENT_HYSTERESIS_M) {
        *descent += -diff;
        *alt_ref = alt;
    }
}

// A segment is real movement only if covering it in that time is possible
static bool segment_speed_ok(double d_m, time_t dt_s)
{
    if (dt_s < 1) {
        dt_s = 1;   // fix times have one-second resolution
    }
    return d_m / (double)dt_s <= JOURNEY_MAX_SPEED_MPS;
}

static void journey_reset_active(void)
{
    free(s_active_journey.points);
    memset(&s_active_journey, 0, sizeof(journey_t));
    s_active_journey.min_altitude_m = INFINITY;
    s_active_journey.max_altitude_m = -INFINITY;
    s_active_journey.points = calloc(JOURNEY_INITIAL_CAPACITY, sizeof(gps_point_t));
    s_active_journey.point_capacity = s_active_journey.points ? JOURNEY_INITIAL_CAPACITY : 0;

    s_dist_anchor_set = false;
    s_last_accept_t = 0;
    s_seg_rejects = 0;
    s_alt_ref = NAN;
    s_buffer_full = false;
    s_stopping = false;

    s_paused = false;
    s_pause_start_us = 0;
    s_paused_total_us = 0;

    s_ckpt_written = 0;
    s_ckpt_last_us = esp_timer_get_time();
}

// Current UTC. The system clock once GPS has set it (nav_state; it keeps
// running through sleep). The last fix time is only a fallback: with the GNSS
// parked it can be hours or days old, and a journey started from it got a
// start time that far in the past ("295:32:24" total time).
static time_t now_utc(void)
{
    time_t t = time(NULL);
    if (t >= CLOCK_VALID_AFTER) {
        return t;
    }
    return (s_last_gps_time_utc != 0) ? s_last_gps_time_utc : t;
}

// Microseconds since journey_start(), paused time included or not
static int64_t journey_elapsed_us(bool include_pauses)
{
    int64_t now = esp_timer_get_time();
    int64_t d = now - s_start_us;
    if (!include_pauses) {
        d -= s_paused_total_us + (s_paused ? now - s_pause_start_us : 0);
    }
    return d > 0 ? d : 0;
}

static void journey_graph_reset(void)
{
    free(s_journey_graph.altitudes);
    free(s_journey_graph.speeds);
    free(s_journey_graph.lats);
    free(s_journey_graph.lons);
    free(s_journey_graph.timestamps);
    memset(&s_journey_graph, 0, sizeof(journey_graph_t));
    s_graph_generation++;
    // Buffers are allocated lazily by ensure_graph_capacity()
}

/* ---------- Journey files (all with s_io_lock held) ---------- */

// A .tmp is a save that never finished (power lost mid-write). The journey
// itself is still in the .part, or was already saved under its final name.
static void remove_stray_tmp(void)
{
    // Deleting while a directory is being read can skip entries, so find one,
    // close the directory, delete it, and look again
    for (int pass = 0; pass < 32; pass++) {
        DIR *dir = opendir(JOURNEY_STORAGE_DIR);
        if (!dir) {
            return;
        }
        char victim[64] = "";
        struct dirent *entry;
        while ((entry = readdir(dir)) != NULL) {
            const char *ext = strrchr(entry->d_name, '.');
            if (entry->d_type == DT_REG && ext && strcmp(ext, ".tmp") == 0 &&
                strlen(entry->d_name) < sizeof(victim)) {
                strlcpy(victim, entry->d_name, sizeof(victim));
                break;
            }
        }
        closedir(dir);
        if (victim[0] == '\0') {
            return;
        }
        char path[128];
        snprintf(path, sizeof(path), "%s/%s", JOURNEY_STORAGE_DIR, victim);
        ESP_LOGW(TAG, "Removing unfinished save %s", victim);
        if (unlink(path) != 0) {
            return;
        }
    }
}

// Writes a complete journey file the crash-safe way: everything goes to
// "<name>.tmp" first, which is renamed to "<name>.bin" only once it is fully
// written and closed, so a crash mid-save never leaves a half-written .bin.
// Points come from `points` (RAM), or when that is NULL are copied from `src`
// (an open .part, positioned at its first point). An existing journey of the
// same name is never overwritten: "_2", "_3"... is added instead, and
// hdr->name is set to the name used.
static esp_err_t save_journey_file(journey_header_t *hdr, const gps_point_t *points, FILE *src)
{
    int64_t need = journey_file_bytes(hdr->point_count) + JOURNEY_SAVE_MARGIN_BYTES;
    if (storage_free_bytes() < need) {
        ESP_LOGE(TAG, "Not enough space to save %s (%lld bytes needed)", hdr->name, (long long)need);
        return ESP_ERR_NO_MEM;
    }

    char base[64];
    char final_path[128];
    hdr->name[sizeof(hdr->name) - 1] = '\0';
    for (int n = 1; ; n++) {
        if (n == 1) {
            snprintf(base, sizeof(base), "%s", hdr->name);
        } else {
            snprintf(base, sizeof(base), "%.50s_%d", hdr->name, n);
        }
        snprintf(final_path, sizeof(final_path), "%s/%s.bin", JOURNEY_STORAGE_DIR, base);
        if (file_size(final_path) < 0) {
            break;
        }
        if (n >= 99) {
            ESP_LOGE(TAG, "Too many journeys named %s", hdr->name);
            return ESP_ERR_INVALID_STATE;
        }
    }
    strlcpy(hdr->name, base, sizeof(hdr->name));

    char tmp_path[128];
    snprintf(tmp_path, sizeof(tmp_path), "%s/%s.tmp", JOURNEY_STORAGE_DIR, base);
    FILE *fp = fopen(tmp_path, "wb");
    if (fp == NULL) {
        ESP_LOGE(TAG, "Failed to open file for writing: %s", tmp_path);
        return ESP_FAIL;
    }

    const size_t count = (size_t)hdr->point_count;
    bool ok = fwrite(hdr, sizeof(*hdr), 1, fp) == 1;
    if (points != NULL) {
        ok = ok && (count == 0 || fwrite(points, sizeof(gps_point_t), count, fp) == count);
    } else {
        size_t left = count;
        while (ok && left > 0) {
            size_t n = left < IO_CHUNK_POINTS ? left : IO_CHUNK_POINTS;
            ok = fread(s_io_chunk, sizeof(gps_point_t), n, src) == n &&
                 fwrite(s_io_chunk, sizeof(gps_point_t), n, fp) == n;
            left -= n;
        }
    }
    // LittleFS commits the file on close; a failed close means it is not all there
    if (fclose(fp) != 0) {
        ok = false;
    }
    if (!ok) {
        ESP_LOGE(TAG, "Failed to write journey file %s (disk full?)", tmp_path);
        unlink(tmp_path);
        return ESP_FAIL;
    }
    if (rename(tmp_path, final_path) != 0) {
        ESP_LOGE(TAG, "Failed to rename %s to %s", tmp_path, final_path);
        unlink(tmp_path);
        return ESP_FAIL;
    }
    ESP_LOGI(TAG, "Journey saved to %s (%d points, %.2f km)", final_path,
             hdr->point_count, hdr->total_distance_m / 1000.0);
    return ESP_OK;
}

// Turns a .part left by a crash, power loss or reset into a normal saved
// journey, its stats rebuilt from the points (approximate: stored points are
// sparser than live fixes and carry no GPS speed; pauses are unknown, so the
// average speed includes them). ESP_OK also when there was nothing to recover.
static esp_err_t recover_part(void)
{
    int64_t size = file_size(PART_PATH);
    if (size < 0) {
        return ESP_OK;
    }

    FILE *fp = fopen(PART_PATH, "rb");
    if (fp == NULL) {
        ESP_LOGE(TAG, "Cannot open %s", PART_PATH);
        return ESP_FAIL;
    }
    journey_header_t h;
    // A partial last record (cut off mid-append) is dropped
    int64_t n64 = (size - (int64_t)sizeof(h)) / (int64_t)sizeof(gps_point_t);
    if (size < (int64_t)sizeof(h) || fread(&h, sizeof(h), 1, fp) != 1 ||
        h.magic != JOURNEY_FILE_MAGIC || h.version != JOURNEY_FILE_VERSION || n64 <= 0 ||
        n64 > INT32_MAX) {
        fclose(fp);
        ESP_LOGW(TAG, "Discarding empty or unreadable %s", PART_PATH);
        unlink(PART_PATH);
        return ESP_OK;
    }
    const int n = (int)n64;
    ESP_LOGW(TAG, "Recovering unsaved journey (%d points)", n);

    // Pass 1: stats, with the same filters as live recording
    h.point_count = n;
    h.total_distance_m = 0;
    h.max_speed_mph = 0;
    h.avg_speed_mph = 0;
    h.min_altitude_m = INFINITY;
    h.max_altitude_m = -INFINITY;
    h.total_ascent_m = 0;
    h.total_descent_m = 0;
    float alt_ref = NAN;
    bool have_anchor = false;
    double a_lat = 0, a_lon = 0;
    time_t a_t = 0, prev_t = 0, first_t = 0, last_t = 0;
    int rejects = 0;
    // Max speed over windows of at least 10 s: speeds from one-second steps
    // between stored points are mostly position jitter
    double win_m = 0;
    time_t win_t = 0;

    bool ok = true;
    int left = n;
    while (ok && left > 0) {
        int c = left < IO_CHUNK_POINTS ? left : IO_CHUNK_POINTS;
        if (fread(s_io_chunk, sizeof(gps_point_t), (size_t)c, fp) != (size_t)c) {
            ok = false;
            break;
        }
        for (int i = 0; i < c; i++) {
            const gps_point_t *p = &s_io_chunk[i];
            if (first_t == 0) {
                first_t = p->timestamp;
            }
            last_t = p->timestamp;
            stats_add_altitude(p->altitude_m, &alt_ref, &h.min_altitude_m, &h.max_altitude_m,
                               &h.total_ascent_m, &h.total_descent_m);

            if (!have_anchor || p->timestamp - prev_t > JOURNEY_GAP_S) {
                have_anchor = true;
                a_lat = p->latitude;
                a_lon = p->longitude;
                a_t = p->timestamp;
                rejects = 0;
                win_m = 0;
                win_t = p->timestamp;
            } else {
                double d = journey_haversine_m(a_lat, a_lon, p->latitude, p->longitude);
                if (d >= JOURNEY_MIN_SEGMENT_M) {
                    bool good = segment_speed_ok(d, p->timestamp - a_t);
                    if (good) {
                        h.total_distance_m += d;
                        win_m += d;
                    }
                    if (good || ++rejects >= MAX_SEG_REJECTS) {
                        a_lat = p->latitude;
                        a_lon = p->longitude;
                        a_t = p->timestamp;
                        rejects = 0;
                    }
                }
                if (p->timestamp - win_t >= 10) {
                    float mph = (float)(win_m / (double)(p->timestamp - win_t) * MPS_TO_MPH);
                    if (mph > h.max_speed_mph) {
                        h.max_speed_mph = mph;
                    }
                    win_m = 0;
                    win_t = p->timestamp;
                }
            }
            prev_t = p->timestamp;
        }
        left -= c;
    }
    if (!ok) {
        fclose(fp);
        ESP_LOGE(TAG, "Read error in %s", PART_PATH);
        return ESP_FAIL;
    }

    // The start time in the .part may predate the clock being set; the first
    // point's time is then the best there is
    if (h.start_time < CLOCK_VALID_AFTER || h.start_time > first_t) {
        h.start_time = first_t;
    }
    h.end_time = last_t > h.start_time ? last_t : h.start_time;
    if (h.end_time > h.start_time) {
        h.avg_speed_mph = (float)((h.total_distance_m / 1609.344) /
                                  ((double)(h.end_time - h.start_time) / 3600.0));
    }
    h.user_name[sizeof(h.user_name) - 1] = '\0';
    generate_journey_name(h.name, sizeof(h.name), h.user_name, h.start_time);

    // Power lost between a normal save and the .part's removal: already saved
    char path[128];
    snprintf(path, sizeof(path), "%s/%s.bin", JOURNEY_STORAGE_DIR, h.name);
    if (file_size(path) >= journey_file_bytes(n)) {
        fclose(fp);
        ESP_LOGI(TAG, "%s is already saved; removing %s", path, PART_PATH);
        unlink(PART_PATH);
        return ESP_OK;
    }

    // Pass 2: copy the points into a normal journey file
    esp_err_t err = ESP_FAIL;
    if (fseek(fp, (long)sizeof(h), SEEK_SET) == 0) {
        err = save_journey_file(&h, NULL, fp);
    }
    fclose(fp);
    if (err == ESP_OK) {
        unlink(PART_PATH);
    }
    return err;
}

// Appends the active journey's new points to the .part and syncs it, so a
// crash or power loss loses at most one checkpoint interval. Runs on the
// checkpoint task. While it holds s_io_lock the journey cannot start, stop or
// be frozen; journey_update() only appends, so earlier points never change.
static void checkpoint_write(void)
{
    LOCK();
    if (!s_journey_active || s_stopping || !s_littlefs_mounted) {
        UNLOCK();
        return;
    }
    int written = s_ckpt_written;
    UNLOCK();

    if (written > 0) {
        int64_t expect = journey_file_bytes(written);
        int64_t size = file_size(PART_PATH);
        if (size > expect) {
            // A failed append left part of a chunk behind: cut it off
            if (truncate(PART_PATH, (off_t)expect) == 0) {
                size = expect;
            }
        }
        if (size != expect) {
            ESP_LOGW(TAG, "Checkpoint file unexpected; rewriting it");
            written = 0;    // missing or damaged: start it again
        }
    }

    FILE *fp;
    bool ok;
    if (written == 0) {
        journey_header_t h;
        LOCK();
        header_from_journey(&h, &s_active_journey);
        UNLOCK();
        h.point_count = 0;      // recover_part() counts the points from the file size
        fp = fopen(PART_PATH, "wb");
        ok = fp != NULL && fwrite(&h, sizeof(h), 1, fp) == 1;
    } else {
        fp = fopen(PART_PATH, "ab");
        ok = fp != NULL;
    }

    int total = written;
    while (ok) {
        LOCK();
        int n = s_active_journey.point_count - total;
        if (n > IO_CHUNK_POINTS) {
            n = IO_CHUNK_POINTS;
        }
        if (n > 0) {
            memcpy(s_io_chunk, &s_active_journey.points[total], (size_t)n * sizeof(gps_point_t));
        }
        UNLOCK();
        if (n <= 0) {
            break;
        }
        ok = fwrite(s_io_chunk, sizeof(gps_point_t), (size_t)n, fp) == (size_t)n;
        if (ok) {
            total += n;
        }
    }
    if (fp != NULL) {
        if (ok && (fflush(fp) != 0 || fsync(fileno(fp)) != 0)) {
            ok = false;
        }
        if (fclose(fp) != 0) {
            ok = false;
        }
    }

    LOCK();
    // On failure only what was there before counts; the next checkpoint cuts
    // off anything written after it
    s_ckpt_written = ok ? total : written;
    UNLOCK();
    if (ok) {
        ESP_LOGD(TAG, "Checkpoint: %d points in %s", total, PART_PATH);
    } else {
        ESP_LOGE(TAG, "Checkpoint to %s failed (disk full?)", PART_PATH);
    }
}

static void checkpoint_task(void *arg)
{
    (void)arg;
    watchdog_id_t wdt = watchdog_register("journey_ckpt", IO_WDT_MS);
    for (;;) {
        watchdog_set_idle(wdt, true);
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        watchdog_set_idle(wdt, false);
        IO_LOCK();
        checkpoint_write();
        IO_UNLOCK();
        watchdog_checkin(wdt);
    }
}

// Journey lock held. Wakes the checkpoint task when one is due.
static void maybe_request_checkpoint(void)
{
    int pending = s_active_journey.point_count - s_ckpt_written;
    if (pending <= 0 || s_ckpt_task == NULL) {
        return;
    }
    int64_t now = esp_timer_get_time();
    int64_t since = now - s_ckpt_last_us;
    if (since >= (int64_t)JOURNEY_CHECKPOINT_S * 1000000 ||
        (pending >= JOURNEY_CHECKPOINT_POINTS && since >= CKPT_MIN_GAP_US)) {
        s_ckpt_last_us = now;
        xTaskNotifyGive(s_ckpt_task);
    }
}

/* ---------- Public API ---------- */

esp_err_t journey_manager_init(void)
{
    ESP_LOGI(TAG, "Initializing journey manager");
    IO_LOCK();
    LOCK();
    esp_err_t err = littlefs_init();
    journey_reset_active();
    journey_graph_reset();
    s_journey_active = false;
    UNLOCK();
    if (err == ESP_OK) {
        remove_stray_tmp();
        if (recover_part() != ESP_OK) {
            ESP_LOGE(TAG, "Unsaved journey could not be recovered yet (kept for a retry)");
        }
    }
    IO_UNLOCK();

    if (s_ckpt_task == NULL &&
        xTaskCreate(checkpoint_task, "journey_ckpt", IO_TASK_STACK, NULL, IO_TASK_PRIO,
                    &s_ckpt_task) != pdPASS) {
        s_ckpt_task = NULL;
        ESP_LOGE(TAG, "Could not start the checkpoint task: journeys are saved only on stop");
    }
    return err;
}

void journey_start(const char *user_name)
{
    IO_LOCK();
    LOCK();
    if (s_start_disabled) {
        ESP_LOGW(TAG, "Shutting down: journey not started");
        UNLOCK();
        IO_UNLOCK();
        return;
    }
    if (s_journey_active) {
        // The UI never asks for this; saving here would hold the lock across a flash write
        ESP_LOGW(TAG, "Journey already active: start ignored");
        UNLOCK();
        IO_UNLOCK();
        return;
    }
    bool mounted = s_littlefs_mounted;
    UNLOCK();

    // A .part still here could not be recovered at boot (storage full?).
    // The new journey's checkpoints would overwrite it, so try once more.
    if (mounted && file_size(PART_PATH) >= 0 && recover_part() != ESP_OK) {
        ESP_LOGE(TAG, "Unsaved journey in %s could not be recovered: discarded", PART_PATH);
        unlink(PART_PATH);
    }

    LOCK();
    if (s_start_disabled || s_journey_active) {
        UNLOCK();
        IO_UNLOCK();
        return;
    }
    journey_reset_active();
    journey_graph_reset();

    s_active_journey.start_time = now_utc();
    s_start_us = esp_timer_get_time();

    generate_journey_name(s_active_journey.name, sizeof(s_active_journey.name), user_name,
                          s_active_journey.start_time);
    if (user_name) {
        strncpy(s_active_journey.user_name, user_name, sizeof(s_active_journey.user_name) - 1);
        s_active_journey.user_name[sizeof(s_active_journey.user_name) - 1] = '\0';
    }
    s_active_journey.is_active = true;
    s_journey_active = true;

    ESP_LOGI(TAG, "Journey started: %s", s_active_journey.name);
    UNLOCK();
    IO_UNLOCK();
}

esp_err_t journey_stop(void)
{
    IO_LOCK();      // waits for a checkpoint in progress
    LOCK();
    if (!s_journey_active) {
        ESP_LOGW(TAG, "No active journey to stop");
        UNLOCK();
        IO_UNLOCK();
        return ESP_OK;
    }
    if (!s_littlefs_mounted) {
        ESP_LOGE(TAG, "LittleFS not mounted, cannot save journey (kept active)");
        UNLOCK();
        IO_UNLOCK();
        return ESP_ERR_INVALID_STATE;
    }

    // Freeze recording while the file is written: journey_update() then leaves
    // the point buffer alone, so it can be written without holding the lock
    // (a long journey takes a while to save, and the GPS task and UI must not
    // wait for the flash meanwhile). The journey only ends once it is saved.
    s_stopping = true;

    // End = start + the real elapsed time, so the saved total time (end -
    // start) is right whatever the wall clock did meanwhile
    int64_t total_us = journey_elapsed_us(true);
    double moving_s = (double)journey_elapsed_us(false) / 1e6;

    journey_header_t hdr;
    header_from_journey(&hdr, &s_active_journey);
    hdr.end_time = hdr.start_time + (time_t)(total_us / 1000000);
    // Moving time only: paused time is left out of the average
    if (hdr.point_count > 1 && moving_s > 0) {
        hdr.avg_speed_mph = (float)((hdr.total_distance_m / 1609.344) / (moving_s / 3600.0));
    }
    // The start time may have been fixed up after the start (no clock yet
    // then): name the file from the final one
    generate_journey_name(hdr.name, sizeof(hdr.name), s_active_journey.user_name, hdr.start_time);
    const gps_point_t *points = s_active_journey.points;
    UNLOCK();

    ESP_LOGI(TAG, "Stopping journey: %s (%lld s)", hdr.name, (long long)(total_us / 1000000));

    // Room for the file while the .part still exists? If not, but there would
    // be without it, drop the .part: the journey is safe in RAM, and if the
    // save fails the next checkpoint writes the .part again from the start.
    esp_err_t err = ESP_OK;
    int64_t need = journey_file_bytes(hdr.point_count) + JOURNEY_SAVE_MARGIN_BYTES;
    if (storage_free_bytes() < need) {
        int64_t part = file_size(PART_PATH);
        if (part > 0 && storage_free_bytes() + part >= need) {
            ESP_LOGW(TAG, "Low on space: removing the checkpoint to make room for the save");
            if (unlink(PART_PATH) == 0) {
                LOCK();
                s_ckpt_written = 0;
                UNLOCK();
            }
        }
        if (storage_free_bytes() < need) {
            ESP_LOGE(TAG, "Not enough space to save %s (%lld bytes needed)",
                     hdr.name, (long long)need);
            err = ESP_ERR_NO_MEM;
        }
    }
    if (err == ESP_OK) {
        err = save_journey_file(&hdr, points, NULL);
    }

    LOCK();
    s_stopping = false;
    if (err == ESP_OK) {
        s_active_journey.end_time = hdr.end_time;
        s_active_journey.avg_speed_mph = hdr.avg_speed_mph;
        memcpy(s_active_journey.name, hdr.name, sizeof(s_active_journey.name));
        s_active_journey.is_active = false;
        s_journey_active = false;
        s_paused = false;
        free(s_active_journey.points);
        s_active_journey.points = NULL;
        s_active_journey.point_count = 0;
        s_active_journey.point_capacity = 0;
        s_ckpt_written = 0;
        // Graph data is kept for display until a new journey starts
    }
    UNLOCK();

    if (err == ESP_OK) {
        unlink(PART_PATH);      // saved for good: the checkpoint is no longer needed
    } else {
        ESP_LOGE(TAG, "Journey not saved (%s): still recording", esp_err_to_name(err));
    }
    IO_UNLOCK();
    return err;
}

bool journey_wait_saved(uint32_t timeout_ms)
{
    if (s_io_lock == NULL) {
        return true;    // nothing was ever written
    }
    // Every journey file write holds the io lock from start to end
    if (xSemaphoreTake(s_io_lock, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return false;
    }
    xSemaphoreGive(s_io_lock);
    return true;
}

void journey_disable_start(void)
{
    LOCK();
    s_start_disabled = true;
    UNLOCK();
    ESP_LOGI(TAG, "Journey starts disabled (shutting down)");
}

bool journey_buffer_full(void)
{
    LOCK();
    bool full = s_journey_active && s_buffer_full;
    UNLOCK();
    return full;
}

// Journey lock held. Worth a track point: moved, climbed or waited enough
// since the last stored one.
static bool point_worth_storing(const gps_data_t *d, time_t t)
{
    int n = s_active_journey.point_count;
    if (n == 0) {
        return true;
    }
    const gps_point_t *last = &s_active_journey.points[n - 1];
    if (t - last->timestamp >= JOURNEY_MAX_POINT_INTERVAL_S) {
        return true;
    }
    if (!isnan(d->altitude_m) && !isnan(last->altitude_m) &&
        fabsf(d->altitude_m - last->altitude_m) >= JOURNEY_MIN_ALT_CHANGE_M) {
        return true;
    }
    return journey_haversine_m(last->latitude, last->longitude,
                               d->latitude, d->longitude) >= JOURNEY_MIN_MOVE_M;
}

// Journey lock held. Appends a track point and its graph entry (both or
// neither, so they stay in step).
static void store_point(const gps_data_t *d, time_t t)
{
    if (!ensure_journey_capacity(&s_active_journey, 1) ||
        !ensure_graph_capacity(&s_journey_graph, 1)) {
        if (!s_buffer_full) {
            s_buffer_full = true;
            ESP_LOGE(TAG, "Out of memory at %d points: track points dropped, stats continue",
                     s_active_journey.point_count);
        }
        return;
    }

    gps_point_t *pt = &s_active_journey.points[s_active_journey.point_count];
    pt->latitude = d->latitude;
    pt->longitude = d->longitude;
    pt->altitude_m = d->altitude_m;
    pt->timestamp = t;

    int g = s_journey_graph.count;
    s_journey_graph.altitudes[g] = d->altitude_m;
    s_journey_graph.speeds[g] = d->speed_mph;
    s_journey_graph.lats[g] = d->latitude;
    s_journey_graph.lons[g] = d->longitude;
    s_journey_graph.timestamps[g] = t;

    s_active_journey.point_count++;
    s_journey_graph.count++;
}

void journey_update(gps_data_t data)
{
    LOCK();

    // Keep track of GPS time even when not recording (clock fallback, see now_utc)
    time_t t = 0;
    if (data.fix_valid) {
        t = gps_utc_to_time_t(data.utc_time, data.utc_date);
        if (t != 0) {
            s_last_gps_time_utc = t;
            // Started before the clock was known: back-date the start from
            // the first real time and the elapsed time
            if (s_journey_active && s_active_journey.start_time < CLOCK_VALID_AFTER) {
                s_active_journey.start_time = t - (time_t)(journey_elapsed_us(true) / 1000000);
            }
        }
    }

    if (!s_journey_active || s_paused || s_stopping || !data.fix_valid ||
        data.fix_quality == 0 || t == 0) {
        UNLOCK();
        return;
    }

    // Poor geometry: such fixes can be tens of meters off. hdop <= 0 means
    // it was not reported; then the satellite count alone decides.
    if (data.satellites_used < JOURNEY_MIN_SATS ||
        (data.hdop > 0 && data.hdop > JOURNEY_MAX_HDOP)) {
        UNLOCK();
        return;
    }

    // Distance, measured from the last point that moved at least
    // JOURNEY_MIN_SEGMENT_M, skipping position jumps. nav_state's outlier
    // filter (nav_filter.h) has already flagged most of them: a rejected
    // position counts for nothing but the altitude stats.
    bool jump = data.pos_rejected;
    bool gap = s_last_accept_t != 0 && t - s_last_accept_t > JOURNEY_GAP_S;
    if (jump) {
        // Held position: no distance. s_last_accept_t stays put, so after a
        // long run of rejected fixes the next good one restarts the distance
    } else if (!s_dist_anchor_set || gap || data.pos_relocated) {
        // First fix, the first after a long gap (signal lost), or a confirmed
        // jump: the straight line from the old anchor is not the way taken,
        // so restart from here
        s_dist_anchor_lat = data.latitude;
        s_dist_anchor_lon = data.longitude;
        s_dist_anchor_t = t;
        s_dist_anchor_set = true;
        s_seg_rejects = 0;
    } else {
        double d = journey_haversine_m(s_dist_anchor_lat, s_dist_anchor_lon,
                                       data.latitude, data.longitude);
        if (d >= JOURNEY_MIN_SEGMENT_M) {
            if (segment_speed_ok(d, t - s_dist_anchor_t)) {
                s_active_journey.total_distance_m += d;
                s_dist_anchor_lat = data.latitude;
                s_dist_anchor_lon = data.longitude;
                s_dist_anchor_t = t;
                s_seg_rejects = 0;
            } else if (++s_seg_rejects >= MAX_SEG_REJECTS) {
                // Too fast several times in a row: the anchor was the bad
                // fix. Move it here without counting the jump.
                s_dist_anchor_lat = data.latitude;
                s_dist_anchor_lon = data.longitude;
                s_dist_anchor_t = t;
                s_seg_rejects = 0;
            } else {
                jump = true;    // one wild fix: skipped
            }
        }
    }
    if (!data.pos_rejected) {
        s_last_accept_t = t;
    }

    // Altitude stats (barometer, so valid even for a jumpy GPS fix)
    stats_add_altitude(data.altitude_m, &s_alt_ref,
                       &s_active_journey.min_altitude_m, &s_active_journey.max_altitude_m,
                       &s_active_journey.total_ascent_m, &s_active_journey.total_descent_m);

    if (!jump && data.speed_mph <= (float)(JOURNEY_MAX_SPEED_MPS * MPS_TO_MPH) &&
        data.speed_mph > s_active_journey.max_speed_mph) {
        s_active_journey.max_speed_mph = data.speed_mph;
    }

    // A jump would draw a spike on the track: not stored
    if (!jump && point_worth_storing(&data, t)) {
        store_point(&data, t);
    }
    maybe_request_checkpoint();

    UNLOCK();
}

bool journey_is_active(void)
{
    LOCK();
    bool active = s_journey_active;
    UNLOCK();
    return active;
}

void journey_set_paused(bool paused)
{
    LOCK();
    if (!s_journey_active || paused == s_paused) {
        UNLOCK();
        return;
    }
    if (paused) {
        s_pause_start_us = esp_timer_get_time();
        ESP_LOGI(TAG, "Journey paused: %s", s_active_journey.name);
    } else {
        int64_t d = esp_timer_get_time() - s_pause_start_us;
        if (d > 0) {
            s_paused_total_us += d;
        }
        // Restart distance and ascent from the next fix, so the gap is not counted
        s_dist_anchor_set = false;
        s_alt_ref = NAN;
        ESP_LOGI(TAG, "Journey resumed: %s", s_active_journey.name);
    }
    s_paused = paused;
    UNLOCK();
}

bool journey_is_paused(void)
{
    LOCK();
    bool paused = s_journey_active && s_paused;
    UNLOCK();
    return paused;
}

journey_t journey_get_active(void)
{
    LOCK();
    journey_t copy = s_active_journey;
    UNLOCK();
    copy.points = NULL;
    copy.point_capacity = 0;
    return copy;
}

// Saved journeys only: an unfinished save (.tmp) or the checkpoint (.part)
// never shows up in the list
static bool is_journey_file(const struct dirent *entry)
{
    if (entry->d_type != DT_REG) {
        return false;
    }
    const char *ext = strrchr(entry->d_name, '.');
    return ext && strcmp(ext, ".bin") == 0;
}

static int cmp_name_desc(const void *a, const void *b)
{
    return strcmp(*(const char *const *)b, *(const char *const *)a);
}

int journey_list_past(char ***filenames, int max_count)
{
    *filenames = NULL;
    if (max_count <= 0) {
        return 0;
    }

    LOCK();
    if (littlefs_init() != ESP_OK) {
        UNLOCK();
        return 0;
    }

    DIR *dir = opendir(JOURNEY_STORAGE_DIR);
    if (!dir) {
        ESP_LOGE(TAG, "Failed to open journeys directory");
        UNLOCK();
        return 0;
    }

    // All names first: the directory is not in date order, so capping while
    // reading could leave out the newest journeys
    char **list = NULL;
    int idx = 0, cap = 0;
    struct dirent *entry;
    while ((entry = readdir(dir)) != NULL) {
        if (!is_journey_file(entry)) {
            continue;
        }
        if (idx == cap) {
            int new_cap = cap > 0 ? cap * 2 : 32;
            char **grown = realloc(list, (size_t)new_cap * sizeof(char *));
            if (grown == NULL) {
                ESP_LOGE(TAG, "Out of memory listing journeys (%d so far)", idx);
                break;
            }
            list = grown;
            cap = new_cap;
        }
        list[idx] = strdup(entry->d_name);
        if (list[idx]) {
            idx++;
        }
    }
    closedir(dir);
    UNLOCK();

    // File names embed the start time (journey_YYYYMMDD_HHMMSS...), so a
    // reverse string sort lists the newest journey first.
    if (idx > 0) {
        qsort(list, (size_t)idx, sizeof(char *), cmp_name_desc);
    }
    for (int i = max_count; i < idx; i++) {
        free(list[i]);
    }
    if (idx > max_count) {
        idx = max_count;
    }
    if (idx == 0) {
        free(list);
        list = NULL;
    }

    *filenames = list;
    return idx;
}

void journey_free_list(char **filenames, int count)
{
    if (!filenames) {
        return;
    }
    for (int i = 0; i < count; i++) {
        free(filenames[i]);
    }
    free(filenames);
}

journey_t journey_load(const char *filename)
{
    journey_t journey = {0};
    journey.min_altitude_m = INFINITY;
    journey.max_altitude_m = -INFINITY;

    if (filename == NULL) {
        return journey;
    }

    LOCK();
    if (littlefs_init() != ESP_OK) {
        UNLOCK();
        return journey;
    }

    char filepath[128];
    snprintf(filepath, sizeof(filepath), "%s/%s", JOURNEY_STORAGE_DIR, filename);

    int64_t size = file_size(filepath);
    FILE *fp = size >= 0 ? fopen(filepath, "rb") : NULL;
    if (!fp) {
        ESP_LOGE(TAG, "Failed to open file for reading: %s", filepath);
        UNLOCK();
        return journey;
    }

    journey_header_t header;
    if (fread(&header, sizeof(header), 1, fp) != 1 || !header_valid(&header, size)) {
        ESP_LOGE(TAG, "Invalid, unsupported or truncated journey file: %s", filepath);
        fclose(fp);
        UNLOCK();
        return journey;
    }

    memcpy(journey.name, header.name, sizeof(journey.name));
    journey.name[sizeof(journey.name) - 1] = '\0';
    memcpy(journey.user_name, header.user_name, sizeof(journey.user_name));
    journey.user_name[sizeof(journey.user_name) - 1] = '\0';
    journey.start_time = header.start_time;
    journey.end_time = header.end_time;
    journey.total_distance_m = header.total_distance_m;
    journey.max_speed_mph = header.max_speed_mph;
    journey.avg_speed_mph = header.avg_speed_mph;
    journey.min_altitude_m = header.min_altitude_m;
    journey.max_altitude_m = header.max_altitude_m;
    journey.total_ascent_m = header.total_ascent_m;
    journey.total_descent_m = header.total_descent_m;
    journey.is_active = false;

    if (header.point_count > 0) {
        journey.points = malloc((size_t)header.point_count * sizeof(gps_point_t));
        if (!journey.points) {
            ESP_LOGE(TAG, "Failed to allocate memory for %d points", header.point_count);
        } else if (fread(journey.points, sizeof(gps_point_t), (size_t)header.point_count, fp)
                   != (size_t)header.point_count) {
            ESP_LOGE(TAG, "Truncated journey file: %s", filepath);
            free(journey.points);
            journey.points = NULL;
        } else {
            journey.point_count = header.point_count;
            journey.point_capacity = header.point_count;
        }
    }

    fclose(fp);
    UNLOCK();
    return journey;
}

void journey_free(journey_t *journey)
{
    if (journey && journey->points) {
        free(journey->points);
        journey->points = NULL;
        journey->point_count = 0;
        journey->point_capacity = 0;
    }
}

#define SUMMARY_CHUNK_POINTS    16      // points read per fread (512 B of stack)

esp_err_t journey_load_summary(const char *filename, journey_t *meta,
                               gps_point_t *points, int max_points, int *point_count)
{
    if (filename == NULL || meta == NULL || points == NULL || point_count == NULL ||
        max_points <= 0 || strchr(filename, '/') != NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(meta, 0, sizeof(*meta));
    *point_count = 0;

    // The lock only covers the mount check: the file itself is read without
    // it so the GPS task is never held up by a long read.
    LOCK();
    esp_err_t err = littlefs_init();
    UNLOCK();
    if (err != ESP_OK) {
        return err;
    }

    char filepath[128];
    snprintf(filepath, sizeof(filepath), "%s/%s", JOURNEY_STORAGE_DIR, filename);
    int64_t size = file_size(filepath);
    FILE *fp = size >= 0 ? fopen(filepath, "rb") : NULL;
    if (!fp) {
        ESP_LOGE(TAG, "Failed to open file for reading: %s", filepath);
        return ESP_ERR_NOT_FOUND;
    }

    journey_header_t header;
    if (fread(&header, sizeof(header), 1, fp) != 1 || !header_valid(&header, size)) {
        ESP_LOGE(TAG, "Invalid, unsupported or truncated journey file: %s", filepath);
        fclose(fp);
        return ESP_ERR_INVALID_VERSION;
    }

    memcpy(meta->name, header.name, sizeof(meta->name));
    meta->name[sizeof(meta->name) - 1] = '\0';
    memcpy(meta->user_name, header.user_name, sizeof(meta->user_name));
    meta->user_name[sizeof(meta->user_name) - 1] = '\0';
    meta->start_time = header.start_time;
    meta->end_time = header.end_time;
    meta->total_distance_m = header.total_distance_m;
    meta->max_speed_mph = header.max_speed_mph;
    meta->avg_speed_mph = header.avg_speed_mph;
    meta->min_altitude_m = header.min_altitude_m;
    meta->max_altitude_m = header.max_altitude_m;
    meta->total_ascent_m = header.total_ascent_m;
    meta->total_descent_m = header.total_descent_m;
    meta->point_count = header.point_count;
    meta->is_active = false;

    // Keep n_out evenly spaced points, always including the first and last.
    // Point k of the output is record (k * (total - 1)) / (n_out - 1).
    const int total = header.point_count;
    const int n_out = total < max_points ? total : max_points;
    gps_point_t chunk[SUMMARY_CHUNK_POINTS];
    int chunk_base = 0, chunk_len = 0;      // records [chunk_base, chunk_base + chunk_len) are in chunk[]
    int k = 0;

    while (k < n_out) {
        int idx = (n_out == 1) ? 0 : (int)(((int64_t)k * (total - 1)) / (n_out - 1));
        if (idx < chunk_base || idx >= chunk_base + chunk_len) {
            // Load a new chunk starting at idx (seeking skips the records in between)
            long offset = (long)sizeof(header) + (long)idx * (long)sizeof(gps_point_t);
            if (fseek(fp, offset, SEEK_SET) != 0) {
                break;
            }
            int want = total - idx < SUMMARY_CHUNK_POINTS ? total - idx : SUMMARY_CHUNK_POINTS;
            size_t got = fread(chunk, sizeof(gps_point_t), (size_t)want, fp);
            if (got == 0) {
                break;      // truncated file: keep what was read
            }
            chunk_base = idx;
            chunk_len = (int)got;
        }
        points[k++] = chunk[idx - chunk_base];
    }
    fclose(fp);

    if (k < n_out) {
        ESP_LOGW(TAG, "Truncated journey file: %s (%d of %d points)", filepath, k, n_out);
    }
    *point_count = k;
    return ESP_OK;
}

esp_err_t journey_delete(const char *filename)
{
    if (filename == NULL || strchr(filename, '/') != NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    char filepath[128];
    snprintf(filepath, sizeof(filepath), "%s/%s", JOURNEY_STORAGE_DIR, filename);
    LOCK();
    int rc = unlink(filepath);
    UNLOCK();
    return rc == 0 ? ESP_OK : ESP_ERR_NOT_FOUND;
}

esp_err_t journey_storage_info(size_t *total_bytes, size_t *used_bytes)
{
    if (!s_littlefs_mounted) {
        return ESP_ERR_INVALID_STATE;
    }
    return esp_littlefs_info(JOURNEY_PARTITION_LABEL, total_bytes, used_bytes);
}

void journey_lock(void)   { LOCK(); }
void journey_unlock(void) { UNLOCK(); }

const float *journey_graph_altitudes(void) { return s_journey_graph.altitudes; }
const float *journey_graph_speeds(void)    { return s_journey_graph.speeds; }
const double *journey_graph_lats(void)     { return s_journey_graph.lats; }
const double *journey_graph_lons(void)     { return s_journey_graph.lons; }
int journey_graph_count(void)              { return s_journey_graph.count; }
uint32_t journey_graph_generation(void)    { return s_graph_generation; }
