#pragma once

// Velocity-sensitive rotary encoder gesture detection.
//
// Classifies a stream of timestamped detents into:
//   - local steps (slow rotation): one STEP event per detent, for adjusting
//     values or moving a selection on the current screen
//   - navigation (fast rotation): one NAV event per fast gesture, to change screen
//
// Algorithm
//   velocity  : instantaneous detents/s from the interval between consecutive
//               detents, smoothed with an EMA:
//               smoothed = alpha * current + (1 - alpha) * previous
//               (the first interval of a gesture seeds the average)
//   fast entry: smoothed >= fast_enter_dps AND >= min_fast_detents consecutive
//               detents in the same direction. Fires one NAV (unless inside the
//               navigation cooldown) and discards the buffered detents that
//               belonged to the gesture.
//   hysteresis: a fast gesture stays fast (later detents are swallowed) until
//               no detent arrives for gesture_timeout_ms, the direction
//               reverses, or smoothed drops below fast_exit_dps. Re-entering
//               fast needs a fresh run of min_fast_detents.
//   buffering : slow detents are held for up to local_buffer_ms before being
//               released as STEP events, so the start of a fast gesture never
//               edits local settings. Keep
//               local_buffer_ms >= (min_fast_detents - 1) / fast_enter_dps * 1000
//               (100 ms with the defaults), or the first detents of a gesture
//               can leak out as local steps before it is recognized as fast.
//   cooldown  : after a NAV, no further NAV fires for nav_cooldown_ms and
//               detents in that window are ignored, so leftover spin does not
//               edit anything on the newly loaded screen.
//
// This module is pure logic: no FreeRTOS, no hardware, no internal locking.
// Call it from a single task (the encoder poll task).

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- Default tuning (edit here, or override at runtime) ----------
 * Tuned for a 24-detent-per-revolution encoder (15 degrees per detent):
 *  - Deliberate adjusting is roughly 1-12 detents/s, and a relaxed continuous
 *    turn about 1 rev/s (24 det/s). Fast mode starts above that, at 30 det/s:
 *    a quick flick of a quarter turn or more.
 *  - 4 detents (60 degrees) in one direction are needed, so a brisk two- or
 *    three-click adjustment never changes screen.
 *  - Fast mode is kept until the speed falls below 15 det/s, half the entry
 *    speed. That wide band means the slowing tail of a flick is never read as
 *    local steps.
 *  - The local buffer (110 ms) only just covers the 100 ms a minimal fast
 *    gesture takes, so slow adjustments still feel immediate.
 *  - The navigation cooldown (300 ms) is longer than the 200 ms slide, so one
 *    flick can only ever move one screen.
 */
#define ENCODER_GESTURE_FAST_ENTER_DPS      30.0f   // detents/s to enter fast mode
#define ENCODER_GESTURE_FAST_EXIT_DPS       15.0f   // detents/s to leave it (hysteresis)
#define ENCODER_GESTURE_EMA_ALPHA           0.4f    // weight of the newest sample
#define ENCODER_GESTURE_MIN_FAST_DETENTS    4       // same-direction detents for a fast gesture
#define ENCODER_GESTURE_TIMEOUT_MS          150     // idle time that ends a gesture
#define ENCODER_GESTURE_NAV_COOLDOWN_MS     300     // minimum time between screen changes
#define ENCODER_GESTURE_LOCAL_BUFFER_MS     110     // max delay before a slow detent is applied

#define ENCODER_GESTURE_PENDING_MAX         16      // buffered local detents (oldest released on overflow)

typedef struct {
    float    fast_enter_dps;
    float    fast_exit_dps;
    float    ema_alpha;             // 0 < alpha <= 1
    uint8_t  min_fast_detents;      // >= 1
    uint32_t gesture_timeout_ms;
    uint32_t nav_cooldown_ms;
    uint32_t local_buffer_ms;
} encoder_gesture_config_t;

#define ENCODER_GESTURE_CONFIG_DEFAULT() {                      \
    .fast_enter_dps     = ENCODER_GESTURE_FAST_ENTER_DPS,       \
    .fast_exit_dps      = ENCODER_GESTURE_FAST_EXIT_DPS,        \
    .ema_alpha          = ENCODER_GESTURE_EMA_ALPHA,            \
    .min_fast_detents   = ENCODER_GESTURE_MIN_FAST_DETENTS,     \
    .gesture_timeout_ms = ENCODER_GESTURE_TIMEOUT_MS,           \
    .nav_cooldown_ms    = ENCODER_GESTURE_NAV_COOLDOWN_MS,      \
    .local_buffer_ms    = ENCODER_GESTURE_LOCAL_BUFFER_MS,      \
}

/* ---------- Output ---------- */

typedef enum {
    ENCODER_GESTURE_STEP_CW,    // slow detent clockwise: local action
    ENCODER_GESTURE_STEP_CCW,   // slow detent counter-clockwise: local action
    ENCODER_GESTURE_NAV_NEXT,   // fast clockwise gesture: next screen
    ENCODER_GESTURE_NAV_PREV,   // fast counter-clockwise gesture: previous screen
} encoder_gesture_out_t;

typedef void (*encoder_gesture_emit_cb_t)(encoder_gesture_out_t out, void *ctx);

/* ---------- State (treat as opaque) ---------- */

typedef struct {
    encoder_gesture_config_t cfg;
    encoder_gesture_emit_cb_t emit;
    void *emit_ctx;

    // Velocity
    bool    have_last;              // a detent belongs to the current gesture
    int64_t last_detent_us;
    bool    have_velocity;
    float   smoothed_dps;

    // Same-direction run
    int8_t   run_dir;               // +1 CW, -1 CCW, 0 none
    uint16_t run_count;

    // Mode
    bool    fast;                   // current gesture classified as fast
    int64_t cooldown_until_us;

    // Buffered local detents (all in pending_dir; a reversal releases them first)
    int8_t  pending_dir;
    uint8_t pending_count;
    int64_t pending_t[ENCODER_GESTURE_PENDING_MAX];
} encoder_gesture_t;

/* ---------- API ---------- */

// cfg may be NULL for the defaults. emit is called synchronously from the
// detent/poll/flush calls below.
void encoder_gesture_init(encoder_gesture_t *g, const encoder_gesture_config_t *cfg,
                          encoder_gesture_emit_cb_t emit, void *ctx);

// Replaces the tuning. Invalid values are clamped to safe ranges.
void encoder_gesture_set_config(encoder_gesture_t *g, const encoder_gesture_config_t *cfg);

// One detent. dir: +1 = clockwise, -1 = counter-clockwise. Timestamps must not
// go backwards.
void encoder_gesture_detent(encoder_gesture_t *g, int dir, int64_t t_us);

// Call periodically (every encoder poll, a few ms). Releases buffered local
// detents once they age out, and ends idle gestures.
void encoder_gesture_poll(encoder_gesture_t *g, int64_t now_us);

// Releases every buffered detent as a local step right away (e.g. before a
// button event, so ordering is preserved).
void encoder_gesture_flush(encoder_gesture_t *g);

// Diagnostics
float encoder_gesture_velocity_dps(const encoder_gesture_t *g);
bool  encoder_gesture_is_fast(const encoder_gesture_t *g);

#ifdef __cplusplus
}
#endif
