#pragma once

// Outlier filters for the navigation data (no FreeRTOS, no I/O: pure state
// machines). nav_state runs every GPS fix and barometer reading through them,
// so the live screens, the altitude history and journey recording all see the
// same cleaned values.
//
// Each filter holds the last accepted value. A new value too far from it to
// be real (more than max rate x time + margin) is an outlier: the held value
// is reported instead. If outliers keep coming and agree with each other for
// long enough, the value really changed: the filter steps to it.
//
// Times are esp_timer microseconds (monotonic, runs through light sleep).

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- Thresholds ---------- */

// Position. A fix may be at most
//   max(speed, NAV_POS_MIN_SPEED_MPS) x dt x NAV_POS_SPEED_FACTOR + NAV_POS_MARGIN_M
// from the last accepted position, speed being the (filtered) GPS Doppler
// speed, capped at NAV_POS_MAX_SPEED_MPS. Standing or walking, a 50 m jump
// within a second or two is rejected; driving, the gate opens with speed.
#define NAV_POS_MIN_SPEED_MPS       1.5f
#define NAV_POS_MAX_SPEED_MPS       50.0f
#define NAV_POS_SPEED_FACTOR        1.5f
#define NAV_POS_MARGIN_M            15.0f
// Rejected fixes that agree with each other (same gate, fix to fix) for this
// many fixes, first to last at least this long, mean the position really
// moved: accepted, flagged as a relocation (the distance to it is not counted)
#define NAV_POS_RELOCK_FIXES        8
#define NAV_POS_RELOCK_S            7
// At startup, and after this long without an accepted fix, nothing is
// accepted until NAV_POS_LOCK_FIXES consecutive fixes agree (the first fixes
// after acquiring a signal are often wild)
#define NAV_POS_GAP_S               30
#define NAV_POS_LOCK_FIXES          3

// GPS speed: change of at most NAV_SPEED_MAX_ACCEL_MPS2 x dt + NAV_SPEED_MARGIN_MPS
#define NAV_SPEED_MAX_ACCEL_MPS2    4.0f
#define NAV_SPEED_MARGIN_MPS        2.0f
#define NAV_SPEED_CONFIRM_N         3
#define NAV_SPEED_CONFIRM_S         3.0f

// Barometer pressure (altitude, ascent, peak and history all derive from it).
// Filtered as pressure, not altitude, so a calibration step is not a spike.
// Vertical rate converted at the sea-level 12 Pa/m (looser up high: fine).
#define NAV_BARO_MAX_RATE_MPS       5.0f
#define NAV_BARO_MARGIN_M           0.5f
#define NAV_BARO_PA_PER_M           12.0f
#define NAV_BARO_CONFIRM_N          3
#define NAV_BARO_CONFIRM_S          5.0f

// Barometer temperature
#define NAV_TEMP_MAX_RATE_CPS       0.5f
#define NAV_TEMP_MARGIN_C           1.5f
#define NAV_TEMP_CONFIRM_N          3
#define NAV_TEMP_CONFIRM_S          10.0f

/* ---------- 1-D spike gate (speed, pressure, temperature) ---------- */

typedef struct {
    // Settings
    float   max_rate;       // largest real change per second
    float   margin;         // plus this, for noise
    int     confirm_n;      // agreeing outliers needed to accept a real step...
    float   confirm_s;      // ...spanning at least this long
    // State
    bool    have;
    float   value;          // last accepted value
    int64_t t_us;           // when it was accepted
    float   cand;           // latest outlier
    int64_t cand_t_us;
    int64_t cand_t0_us;     // first outlier of the current agreeing run
    int     cand_n;         // outliers in that run
} nav_gate1_t;

void nav_gate1_init(nav_gate1_t *g, float max_rate, float margin, int confirm_n, float confirm_s);

// Forgets the held value: the next value is accepted as is
void nav_gate1_reset(nav_gate1_t *g);

// Feeds one value; *out is the filtered value (x, or the held value).
// Returns false if x was rejected as an outlier.
bool nav_gate1_feed(nav_gate1_t *g, float x, int64_t t_us, float *out);

/* ---------- Position gate ---------- */

typedef enum {
    NAV_POS_ACCEPT = 0,     // good fix
    NAV_POS_REJECT,         // outlier (or still locking on): use the held position
    NAV_POS_RELOCATE,       // accepted, but after a confirmed jump or a (re)lock:
                            // the way from the previous position is unknown
} nav_pos_result_t;

typedef struct {
    bool    locked;         // lat/lon hold an accepted position
    double  lat, lon;
    int64_t t_us;
    double  cand_lat, cand_lon;
    int64_t cand_t_us;
    int64_t cand_t0_us;
    int     cand_n;
} nav_pos_gate_t;

void nav_pos_gate_init(nav_pos_gate_t *g);

// Feeds one valid fix. speed_mps: the fix's (filtered) ground speed.
// On NAV_POS_REJECT with g->locked, g->lat/lon is the position to show.
nav_pos_result_t nav_pos_gate_feed(nav_pos_gate_t *g, double lat, double lon,
                                   float speed_mps, int64_t t_us);

// Ground distance in meters (equirectangular: exact enough for the short
// distances compared here)
double nav_filter_dist_m(double lat1, double lon1, double lat2, double lon2);

#ifdef __cplusplus
}
#endif
