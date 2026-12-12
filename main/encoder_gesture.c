// Velocity-sensitive rotary encoder gesture detection. See encoder_gesture.h
// for the algorithm and the meaning of each tuning value.

#include "encoder_gesture.h"

#include <string.h>
#include "esp_log.h"

static const char *TAG = "enc_gesture";

#define US_PER_MS           1000LL
#define MIN_INTERVAL_US     1000LL      // clamp: avoids divide-by-zero / absurd spikes

/* ---------- Helpers ---------- */

static void emit_step(encoder_gesture_t *g, int dir)
{
    g->emit(dir > 0 ? ENCODER_GESTURE_STEP_CW : ENCODER_GESTURE_STEP_CCW, g->emit_ctx);
}

static void pending_pop_front(encoder_gesture_t *g)
{
    memmove(&g->pending_t[0], &g->pending_t[1], (g->pending_count - 1) * sizeof(g->pending_t[0]));
    g->pending_count--;
}

// Release every buffered detent as a local step, oldest first
static void pending_release_all(encoder_gesture_t *g)
{
    while (g->pending_count) {
        emit_step(g, g->pending_dir);
        pending_pop_front(g);
    }
}

static void pending_drop_all(encoder_gesture_t *g)
{
    g->pending_count = 0;
}

static void pending_push(encoder_gesture_t *g, int dir, int64_t t_us)
{
    if (g->pending_count && g->pending_dir != dir) {
        pending_release_all(g);     // keep order across a reversal
    }
    if (g->pending_count == ENCODER_GESTURE_PENDING_MAX) {
        emit_step(g, g->pending_dir);
        pending_pop_front(g);
    }
    g->pending_dir = (int8_t)dir;
    g->pending_t[g->pending_count++] = t_us;
}

static void end_fast(encoder_gesture_t *g, const char *why)
{
    if (g->fast) {
        ESP_LOGD(TAG, "fast gesture end (%s), %.1f det/s", why, g->smoothed_dps);
    }
    g->fast = false;
    g->run_count = 0;   // re-entering fast needs a fresh run
}

static void start_new_gesture(encoder_gesture_t *g)
{
    end_fast(g, "new gesture");
    g->have_velocity = false;
    g->smoothed_dps = 0.0f;
    g->run_dir = 0;
    g->run_count = 0;
}

/* ---------- API ---------- */

void encoder_gesture_set_config(encoder_gesture_t *g, const encoder_gesture_config_t *cfg)
{
    encoder_gesture_config_t c = *cfg;

    if (!(c.ema_alpha > 0.0f) || c.ema_alpha > 1.0f) {
        c.ema_alpha = ENCODER_GESTURE_EMA_ALPHA;
    }
    if (c.min_fast_detents < 1) {
        c.min_fast_detents = 1;
    }
    if (!(c.fast_enter_dps > 0.0f)) {
        c.fast_enter_dps = ENCODER_GESTURE_FAST_ENTER_DPS;
    }
    if (c.fast_exit_dps < 0.0f || c.fast_exit_dps > c.fast_enter_dps) {
        c.fast_exit_dps = c.fast_enter_dps;     // no hysteresis rather than inverted hysteresis
    }
    if (c.gesture_timeout_ms < 1) {
        c.gesture_timeout_ms = 1;
    }
    g->cfg = c;
}

void encoder_gesture_init(encoder_gesture_t *g, const encoder_gesture_config_t *cfg,
                          encoder_gesture_emit_cb_t emit, void *ctx)
{
    memset(g, 0, sizeof(*g));
    g->emit = emit;
    g->emit_ctx = ctx;

    encoder_gesture_config_t def = ENCODER_GESTURE_CONFIG_DEFAULT();
    encoder_gesture_set_config(g, cfg ? cfg : &def);
}

void encoder_gesture_detent(encoder_gesture_t *g, int dir, int64_t t_us)
{
    dir = dir > 0 ? 1 : -1;
    const encoder_gesture_config_t *c = &g->cfg;

    /* 1. Gesture boundary and velocity */
    int64_t dt_us = t_us - g->last_detent_us;
    if (!g->have_last || dt_us > (int64_t)c->gesture_timeout_ms * US_PER_MS) {
        start_new_gesture(g);
    } else {
        if (dt_us < MIN_INTERVAL_US) {
            dt_us = MIN_INTERVAL_US;
        }
        float inst_dps = 1e6f / (float)dt_us;
        g->smoothed_dps = g->have_velocity
                          ? c->ema_alpha * inst_dps + (1.0f - c->ema_alpha) * g->smoothed_dps
                          : inst_dps;
        g->have_velocity = true;
    }
    g->have_last = true;
    g->last_detent_us = t_us;

    /* 2. Same-direction run; a reversal ends a fast gesture */
    if (dir != g->run_dir) {
        end_fast(g, "reversal");
        g->run_dir = (int8_t)dir;
        g->run_count = 0;
    }
    if (g->run_count < UINT16_MAX) {
        g->run_count++;
    }

    /* 3. Already fast: swallow, unless clearly slowed down (hysteresis exit) */
    if (g->fast) {
        if (g->have_velocity && g->smoothed_dps < c->fast_exit_dps) {
            end_fast(g, "slowed");
            g->run_count = 1;   // this detent starts the new run
        } else {
            return;
        }
    }

    /* 4. Fast entry: one navigation per gesture */
    if (g->have_velocity && g->smoothed_dps >= c->fast_enter_dps &&
        g->run_count >= c->min_fast_detents) {
        g->fast = true;
        pending_drop_all(g);    // these detents were the start of the gesture
        if (t_us >= g->cooldown_until_us) {
            ESP_LOGD(TAG, "fast gesture %s, %.1f det/s after %u detents",
                     dir > 0 ? "CW" : "CCW", g->smoothed_dps, g->run_count);
            g->emit(dir > 0 ? ENCODER_GESTURE_NAV_NEXT : ENCODER_GESTURE_NAV_PREV, g->emit_ctx);
            g->cooldown_until_us = t_us + (int64_t)c->nav_cooldown_ms * US_PER_MS;
        } else {
            ESP_LOGD(TAG, "fast gesture inside nav cooldown: ignored");
        }
        return;
    }

    /* 5. Residual rotation right after a screen change is ignored */
    if (t_us < g->cooldown_until_us) {
        return;
    }

    /* 6. Candidate local step: buffer it until we know it is not a fast gesture */
    pending_push(g, dir, t_us);
}

void encoder_gesture_poll(encoder_gesture_t *g, int64_t now_us)
{
    const int64_t buffer_us = (int64_t)g->cfg.local_buffer_ms * US_PER_MS;

    // Release buffered detents that have aged out
    while (g->pending_count && now_us - g->pending_t[0] >= buffer_us) {
        emit_step(g, g->pending_dir);
        pending_pop_front(g);
    }

    // End an idle gesture. Whatever is still buffered can no longer become part
    // of a fast gesture, so it is a local action.
    if (g->have_last && now_us - g->last_detent_us > (int64_t)g->cfg.gesture_timeout_ms * US_PER_MS) {
        pending_release_all(g);
        end_fast(g, "timeout");
        g->have_last = false;
    }
}

void encoder_gesture_flush(encoder_gesture_t *g)
{
    pending_release_all(g);
}

float encoder_gesture_velocity_dps(const encoder_gesture_t *g)
{
    return g->have_velocity ? g->smoothed_dps : 0.0f;
}

bool encoder_gesture_is_fast(const encoder_gesture_t *g)
{
    return g->fast;
}
