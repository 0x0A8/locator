#include "nav_filter.h"

#include <math.h>
#include <string.h>

#define EARTH_RADIUS_M  6371000.0
#define DEG_TO_RAD      (3.14159265358979323846 / 180.0)

// Seconds between two times, at least 1 (GPS fixes and barometer reads come
// about once a second; two reads a few ms apart must not shrink the gate to
// the bare margin)
static float dt_s(int64_t from_us, int64_t to_us)
{
    float d = (float)(to_us - from_us) / 1e6f;
    return d < 1.0f ? 1.0f : d;
}

double nav_filter_dist_m(double lat1, double lon1, double lat2, double lon2)
{
    double dlon = lon2 - lon1;
    if (dlon > 180.0) {
        dlon -= 360.0;
    } else if (dlon < -180.0) {
        dlon += 360.0;
    }
    double x = dlon * DEG_TO_RAD * cos((lat1 + lat2) * 0.5 * DEG_TO_RAD);
    double y = (lat2 - lat1) * DEG_TO_RAD;
    return EARTH_RADIUS_M * sqrt(x * x + y * y);
}

/* ---------- 1-D spike gate ---------- */

void nav_gate1_init(nav_gate1_t *g, float max_rate, float margin, int confirm_n, float confirm_s)
{
    memset(g, 0, sizeof(*g));
    g->max_rate  = max_rate;
    g->margin    = margin;
    g->confirm_n = confirm_n;
    g->confirm_s = confirm_s;
}

void nav_gate1_reset(nav_gate1_t *g)
{
    g->have = false;
    g->cand_n = 0;
}

static void gate1_accept(nav_gate1_t *g, float x, int64_t t_us)
{
    g->have = true;
    g->value = x;
    g->t_us = t_us;
    g->cand_n = 0;
}

bool nav_gate1_feed(nav_gate1_t *g, float x, int64_t t_us, float *out)
{
    if (!isfinite(x)) {
        *out = g->have ? g->value : x;
        return false;
    }
    if (!g->have || fabsf(x - g->value) <= g->max_rate * dt_s(g->t_us, t_us) + g->margin) {
        gate1_accept(g, x, t_us);
        *out = x;
        return true;
    }

    // Outlier. A run of outliers that agree with each other (same gate, value
    // to value) for long enough is a real step, not a spike.
    if (g->cand_n > 0 &&
        fabsf(x - g->cand) <= g->max_rate * dt_s(g->cand_t_us, t_us) + g->margin) {
        g->cand_n++;
    } else {
        g->cand_n = 1;
        g->cand_t0_us = t_us;
    }
    g->cand = x;
    g->cand_t_us = t_us;
    if (g->cand_n >= g->confirm_n && (float)(t_us - g->cand_t0_us) / 1e6f >= g->confirm_s) {
        gate1_accept(g, x, t_us);
        *out = x;
        return true;
    }
    *out = g->value;
    return false;
}

/* ---------- Position gate ---------- */

void nav_pos_gate_init(nav_pos_gate_t *g)
{
    memset(g, 0, sizeof(*g));
}

// Farthest a real fix can be from one dt seconds earlier
static float pos_allowed_m(float speed_mps, float dt)
{
    if (!(speed_mps >= NAV_POS_MIN_SPEED_MPS)) {     // also catches NAN
        speed_mps = NAV_POS_MIN_SPEED_MPS;
    } else if (speed_mps > NAV_POS_MAX_SPEED_MPS) {
        speed_mps = NAV_POS_MAX_SPEED_MPS;
    }
    return speed_mps * dt * NAV_POS_SPEED_FACTOR + NAV_POS_MARGIN_M;
}

nav_pos_result_t nav_pos_gate_feed(nav_pos_gate_t *g, double lat, double lon,
                                   float speed_mps, int64_t t_us)
{
    const int64_t gap_us = (int64_t)NAV_POS_GAP_S * 1000000;

    // Too long without an accepted fix: the held position says nothing about
    // where the next one may be. Lock on afresh.
    if (g->locked && t_us - g->t_us > gap_us) {
        g->locked = false;
        g->cand_n = 0;
    }

    if (g->locked &&
        nav_filter_dist_m(g->lat, g->lon, lat, lon) <= pos_allowed_m(speed_mps, dt_s(g->t_us, t_us))) {
        g->lat = lat;
        g->lon = lon;
        g->t_us = t_us;
        g->cand_n = 0;
        return NAV_POS_ACCEPT;
    }

    // An outlier, or not locked on yet: follow the run of fixes that agree
    // with each other. Long enough, and it is where we really are.
    bool agrees = g->cand_n > 0 && t_us - g->cand_t_us <= gap_us &&
                  nav_filter_dist_m(g->cand_lat, g->cand_lon, lat, lon) <=
                      pos_allowed_m(speed_mps, dt_s(g->cand_t_us, t_us));
    if (agrees) {
        g->cand_n++;
    } else {
        g->cand_n = 1;
        g->cand_t0_us = t_us;
    }
    g->cand_lat = lat;
    g->cand_lon = lon;
    g->cand_t_us = t_us;

    int need_n = g->locked ? NAV_POS_RELOCK_FIXES : NAV_POS_LOCK_FIXES;
    int64_t need_us = g->locked ? (int64_t)NAV_POS_RELOCK_S * 1000000 : 0;
    if (g->cand_n >= need_n && t_us - g->cand_t0_us >= need_us) {
        g->locked = true;
        g->lat = lat;
        g->lon = lon;
        g->t_us = t_us;
        g->cand_n = 0;
        return NAV_POS_RELOCATE;
    }
    return NAV_POS_REJECT;
}
