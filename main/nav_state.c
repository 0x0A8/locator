#include "nav_state.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <sys/time.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "journey_manager.h"
#include "nav_filter.h"
#include "units.h"

static const char *TAG = "nav";

// The system clock is set from the first fix, then corrected whenever it is
// this far off the GPS time (light sleep runs it from the less exact RTC clock)
#define CLOCK_RESYNC_S      2

static SemaphoreHandle_t s_lock;
static gps_data_t        s_gps;
static bmp581_reading_t  s_baro;
static bool              s_has_gps;
static int64_t           s_gps_time_us;
static gps_data_t        s_last_fix;
static int64_t           s_last_fix_us = -1;    // -1: no valid fix since boot
static bool              s_time_set;
static bmp581_reading_t  s_baro_now;
static int64_t           s_baro_now_us;         // when s_baro_now was taken

// Altitude history (see nav_state.h)
static float    s_alt_hist[NAV_ALT_HISTORY_LEN];
static int      s_alt_hist_head;            // next slot to write
static int      s_alt_hist_count;
static float    s_alt_acc_sum;              // current period being averaged
static int      s_alt_acc_n;
static int64_t  s_alt_period_start_us;
static float    s_alt_peak = NAN;
static float    s_hist_slp_pa;              // sea-level reference the history uses (0: none yet)

// Outlier filters (nav_filter.h). Barometer readings come from the GPS task
// and the main loop, so all of these are used with s_lock held.
static nav_gate1_t    s_press_gate;
static nav_gate1_t    s_temp_gate;
static nav_gate1_t    s_speed_gate;
static nav_pos_gate_t s_pos_gate;

// GPS auto-calibration (see nav_state.h). GPS task only: no lock.
static float    s_cal_alt_sum;              // GPS MSL altitude, m
static float    s_cal_pa_sum;               // barometer pressure taken with each fix, Pa
static float    s_cal_off_sum;              // GPS altitude minus barometer altitude, m (spike check)
static int      s_cal_n;
static int      s_cal_rejects;              // spikes rejected in a row
// Last GPS calibration this boot (-1: none), automatic or on demand. s_lock:
// written by the GPS task and by nav_state_calibrate_now (LVGL task).
static int64_t  s_cal_last_us = -1;

// Recent good fixes for nav_state_calibrate_now (NAV_CAL_NOW_KEEP). s_lock.
typedef struct {
    float   gps_alt_m;                      // GPS MSL altitude
    float   pressure_pa;                    // barometer pressure taken with it
    int64_t t_us;
} cal_pair_t;
static cal_pair_t s_cal_pairs[NAV_CAL_NOW_KEEP];
static int        s_cal_pairs_head;         // next slot to write
static int        s_cal_pairs_count;

// Caller holds s_lock; b is a valid reading. When the sea-level reference
// changed (GPS or manual calibration), shifts the altitude history, the
// period being averaged and the peak by the same step, so the chart does not
// jump. The step is taken at the current pressure; over a few hundred meters
// of history it is the same to within centimeters.
static void follow_calibration_locked(const bmp581_reading_t *b)
{
    if (s_hist_slp_pa > 0.0f && b->sea_level_pa != s_hist_slp_pa) {
        float delta = b->altitude_m - bmp581_altitude_from_pressure(b->pressure_pa, s_hist_slp_pa);
        for (int i = 0; i < NAV_ALT_HISTORY_LEN; i++) {
            s_alt_hist[i] += delta;         // unused slots are never read
        }
        s_alt_acc_sum += delta * (float)s_alt_acc_n;
        if (!isnan(s_alt_peak)) {
            s_alt_peak += delta;
        }
    }
    s_hist_slp_pa = b->sea_level_pa;
}

// Caller holds s_lock; b is a valid reading. Replaces a pressure or
// temperature spike with the last good value, and recomputes the altitude
// from the filtered pressure.
static void baro_filter_locked(bmp581_reading_t *b, int64_t now_us)
{
    float pa, tc;
    bool p_ok = nav_gate1_feed(&s_press_gate, b->pressure_pa, now_us, &pa);
    bool t_ok = nav_gate1_feed(&s_temp_gate, b->temperature_c, now_us, &tc);
    if (!p_ok) {
        ESP_LOGD(TAG, "pressure spike skipped (%.0f Pa off)", b->pressure_pa - pa);
        b->pressure_pa = pa;
        b->altitude_m  = bmp581_altitude_from_pressure(pa, b->sea_level_pa);
        b->altitude_ft = units_m_to_ft(b->altitude_m);
    }
    if (!t_ok) {
        ESP_LOGD(TAG, "temperature spike skipped (%.1f C off)", b->temperature_c - tc);
        b->temperature_c = tc;
        b->temperature_f = units_c_to_f(tc);
    }
}

// Caller holds s_lock; d is a valid fix. Filters the speed, then checks the
// position against the last accepted one and sets d->pos_rejected /
// d->pos_relocated. A rejected fix carries the held position, if any.
static void gps_filter_locked(gps_data_t *d, int64_t now_us)
{
    float mps;
    nav_gate1_feed(&s_speed_gate, units_mph_to_mps(d->speed_mph), now_us, &mps);
    d->speed_mph = units_mps_to_mph(mps);

    nav_pos_result_t r = nav_pos_gate_feed(&s_pos_gate, d->latitude, d->longitude, mps, now_us);
    d->pos_rejected  = r == NAV_POS_REJECT;
    d->pos_relocated = r == NAV_POS_RELOCATE;
    if (r == NAV_POS_REJECT && s_pos_gate.locked) {
        ESP_LOGD(TAG, "GPS jump skipped (%.0f m)",
                 nav_filter_dist_m(s_pos_gate.lat, s_pos_gate.lon, d->latitude, d->longitude));
        d->latitude  = s_pos_gate.lat;
        d->longitude = s_pos_gate.lon;
    } else if (r == NAV_POS_RELOCATE) {
        ESP_LOGI(TAG, "GPS position locked on");
    }
}

static void set_baro_now_locked(const bmp581_reading_t *b, int64_t now_us)
{
    follow_calibration_locked(b);
    s_baro_now = *b;
    s_baro_now_us = now_us;
}

static bool gps_cal_good_fix(const gps_data_t *g)
{
    return g->fix_valid && g->fix_quality > 0 && !g->pos_rejected
        && g->satellites_used >= NAV_GPS_CAL_MIN_SATS
        && g->hdop > 0.0f && g->hdop <= NAV_GPS_CAL_MAX_HDOP
        && isfinite(g->gps_alt_msl_m);
}

static void gps_cal_reset(void)
{
    s_cal_alt_sum = 0.0f;
    s_cal_pa_sum  = 0.0f;
    s_cal_off_sum = 0.0f;
    s_cal_n       = 0;
    s_cal_rejects = 0;
}

// One GPS + barometer pair. While a calibration is due, averages the GPS
// altitude (and the pressure taken with it) over NAV_GPS_CAL_SAMPLES good
// fixes, then sets the sea-level reference from the averages.
static void gps_cal_feed(const gps_data_t *g, const bmp581_reading_t *b, int64_t now_us)
{
    bmp581_cal_source_t src = bmp581_get_cal_source();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    int64_t last_us = s_cal_last_us;
    xSemaphoreGive(s_lock);
    bool due = src != BMP581_CAL_MANUAL
            && (src != BMP581_CAL_GPS || last_us < 0
                || now_us - last_us >= (int64_t)NAV_GPS_CAL_PERIOD_S * 1000000);
    if (!due || journey_is_active()) {
        gps_cal_reset();            // start over once it is due / the journey ends
        return;
    }
    if (!b->valid || !gps_cal_good_fix(g)) {
        return;
    }

    // Spike check on GPS altitude minus barometer altitude (against a fixed
    // reference), so walking uphill between fixes does not look like a spike
    float off = g->gps_alt_msl_m - bmp581_altitude_from_pressure(b->pressure_pa, NAV_GPS_CAL_OFF_REF_PA);
    if (s_cal_n > 0 && fabsf(off - s_cal_off_sum / s_cal_n) > NAV_GPS_CAL_SPIKE_M) {
        if (++s_cal_rejects < NAV_GPS_CAL_MAX_REJECTS) {
            ESP_LOGD(TAG, "GPS calibration: fix %.0f m off the average, skipped",
                     off - s_cal_off_sum / s_cal_n);
            return;
        }
        // Several in a row agree with each other, not with the average: the
        // earlier fixes were the bad ones
        ESP_LOGI(TAG, "GPS calibration: altitude moved, starting over");
        gps_cal_reset();
    }
    s_cal_rejects = 0;

    if (s_cal_n == 0) {
        ESP_LOGI(TAG, "barometer calibration from GPS: averaging %d fixes", NAV_GPS_CAL_SAMPLES);
    }
    s_cal_alt_sum += g->gps_alt_msl_m;
    s_cal_pa_sum  += b->pressure_pa;
    s_cal_off_sum += off;
    if (++s_cal_n < NAV_GPS_CAL_SAMPLES) {
        return;
    }

    float gps_alt_m = s_cal_alt_sum / s_cal_n;
    float slp = bmp581_sea_level_from_altitude(s_cal_pa_sum / s_cal_n, gps_alt_m);
    gps_cal_reset();

    float before_m = b->altitude_m;
    // Anything but INVALID_ARG means it was applied (a failed NVS save only
    // means the next boot starts from the older value)
    if (bmp581_set_sea_level_pa(slp, BMP581_CAL_GPS) != ESP_ERR_INVALID_ARG) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_cal_last_us = now_us;
        xSemaphoreGive(s_lock);
        float after_m = bmp581_altitude_from_pressure(b->pressure_pa, slp);
        ESP_LOGI(TAG, "barometer calibrated from GPS (avg %ld ft): %ld ft (was %ld ft)",
                 lroundf(units_m_to_ft(gps_alt_m)),
                 lroundf(units_m_to_ft(after_m)), lroundf(units_m_to_ft(before_m)));
    } else {
        ESP_LOGW(TAG, "GPS calibration rejected (%.1f hPa out of range)", units_pa_to_hpa(slp));
    }
}

static void set_clock_from_gps(const gps_data_t *g)
{
    time_t t = gps_utc_to_time_t(g->utc_time, g->utc_date);
    if (t == 0) {
        return;
    }
    if (s_time_set) {
        long long off = (long long)(time(NULL) - t);
        if (off > -CLOCK_RESYNC_S && off < CLOCK_RESYNC_S) {
            return;
        }
        ESP_LOGI(TAG, "System clock corrected from GPS by %lld s", -off);
    }
    struct timeval tv = { .tv_sec = t, .tv_usec = 0 };
    if (settimeofday(&tv, NULL) == 0) {
        if (s_time_set) {
            return;
        }
        s_time_set = true;
        struct tm tm_utc;
        gmtime_r(&t, &tm_utc);
        char buf[32];
        strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &tm_utc);
        ESP_LOGI(TAG, "System clock set from GPS: %s UTC", buf);
    }
}

esp_err_t nav_state_init(void)
{
    nav_gate1_init(&s_press_gate, NAV_BARO_MAX_RATE_MPS * NAV_BARO_PA_PER_M,
                   NAV_BARO_MARGIN_M * NAV_BARO_PA_PER_M, NAV_BARO_CONFIRM_N, NAV_BARO_CONFIRM_S);
    nav_gate1_init(&s_temp_gate, NAV_TEMP_MAX_RATE_CPS, NAV_TEMP_MARGIN_C,
                   NAV_TEMP_CONFIRM_N, NAV_TEMP_CONFIRM_S);
    nav_gate1_init(&s_speed_gate, NAV_SPEED_MAX_ACCEL_MPS2, NAV_SPEED_MARGIN_MPS,
                   NAV_SPEED_CONFIRM_N, NAV_SPEED_CONFIRM_S);
    nav_pos_gate_init(&s_pos_gate);
    s_lock = xSemaphoreCreateMutex();
    return s_lock ? ESP_OK : ESP_ERR_NO_MEM;
}

void nav_state_on_gps(gps_data_t data)
{
    if (s_lock == NULL) {
        return;
    }
    bmp581_reading_t baro = bmp581_get_reading();
    bool fix = data.fix_valid && data.fix_quality > 0;
    data.pos_rejected = false;
    data.pos_relocated = false;

    bool set_clock = false;
    int64_t now = esp_timer_get_time();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (baro.valid) {
        baro_filter_locked(&baro, now);
        set_baro_now_locked(&baro, now);
    }
    data.altitude_m = baro.valid ? baro.altitude_m : NAN;
    if (fix) {
        gps_filter_locked(&data, now);
    }
    s_gps = data;
    s_baro = baro;
    s_has_gps = true;
    s_gps_time_us = now;
    // Only positions that passed the filter are shown as the current fix
    if (fix && !data.pos_rejected) {
        s_last_fix = data;
        s_last_fix_us = s_gps_time_us;
    }
    if (baro.valid && gps_cal_good_fix(&data)) {
        s_cal_pairs[s_cal_pairs_head] = (cal_pair_t){
            .gps_alt_m = data.gps_alt_msl_m, .pressure_pa = baro.pressure_pa, .t_us = now,
        };
        s_cal_pairs_head = (s_cal_pairs_head + 1) % NAV_CAL_NOW_KEEP;
        if (s_cal_pairs_count < NAV_CAL_NOW_KEEP) {
            s_cal_pairs_count++;
        }
    }
    set_clock = data.fix_valid && data.utc_date != 0;   // first set, then drift corrections
    xSemaphoreGive(s_lock);

    if (set_clock) {
        set_clock_from_gps(&data);
    }

    journey_update(data);

    // Outside the lock: a calibration saves to NVS
    gps_cal_feed(&data, &baro, now);
}

void nav_state_get(nav_snapshot_t *out)
{
    if (s_lock == NULL) {
        memset(out, 0, sizeof(*out));
        out->gps_age_ms = -1;
        out->fix_age_ms = -1;
        return;
    }
    int64_t now = esp_timer_get_time();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    out->gps = s_gps;
    out->has_gps = s_has_gps;
    out->gps_age_ms = s_has_gps ? (now - s_gps_time_us) / 1000 : -1;
    out->last_fix = s_last_fix;
    out->fix_age_ms = s_last_fix_us >= 0 ? (now - s_last_fix_us) / 1000 : -1;
    out->baro = s_baro;
    out->baro_now = s_baro_now;
    out->time_set = s_time_set;
    xSemaphoreGive(s_lock);
}

void nav_state_sample_baro(void)
{
    if (s_lock == NULL) {
        return;
    }
    bmp581_reading_t baro = bmp581_get_reading();
    int64_t now = esp_timer_get_time();

    xSemaphoreTake(s_lock, portMAX_DELAY);
    if (baro.valid) {
        baro_filter_locked(&baro, now);
        set_baro_now_locked(&baro, now);
        if (isnan(s_alt_peak) || baro.altitude_m > s_alt_peak) {
            s_alt_peak = baro.altitude_m;
        }
        if (s_alt_acc_n == 0) {
            s_alt_period_start_us = now;
        }
        s_alt_acc_sum += baro.altitude_m;
        s_alt_acc_n++;
    }
    // Close the period: store its average as one history sample
    if (s_alt_acc_n > 0 &&
        now - s_alt_period_start_us >= (int64_t)NAV_ALT_HISTORY_PERIOD_S * 1000000) {
        s_alt_hist[s_alt_hist_head] = s_alt_acc_sum / (float)s_alt_acc_n;
        s_alt_hist_head = (s_alt_hist_head + 1) % NAV_ALT_HISTORY_LEN;
        if (s_alt_hist_count < NAV_ALT_HISTORY_LEN) {
            s_alt_hist_count++;
        }
        s_alt_acc_sum = 0.0f;
        s_alt_acc_n = 0;
    }
    xSemaphoreGive(s_lock);
}

int nav_state_get_alt_history(float *out, int max)
{
    if (s_lock == NULL || out == NULL || max <= 0) {
        return 0;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    // Keep one slot for the period still being averaged, if any
    int partial = s_alt_acc_n > 0 ? 1 : 0;
    int stored = s_alt_hist_count;
    if (stored + partial > max) {
        stored = max - partial;     // drop the oldest
    }
    int start = (s_alt_hist_head - stored + NAV_ALT_HISTORY_LEN) % NAV_ALT_HISTORY_LEN;
    int n = 0;
    for (int i = 0; i < stored; i++) {
        out[n++] = s_alt_hist[(start + i) % NAV_ALT_HISTORY_LEN];
    }
    if (partial) {
        out[n++] = s_alt_acc_sum / (float)s_alt_acc_n;
    }
    xSemaphoreGive(s_lock);
    return n;
}

float nav_state_get_alt_peak(void)
{
    if (s_lock == NULL) {
        return NAN;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    float peak = s_alt_peak;
    xSemaphoreGive(s_lock);
    return peak;
}

// Latest barometer reading if it is fresh (see NAV_BARO_STALE_MS)
static bool baro_now_fresh(bmp581_reading_t *out)
{
    if (s_lock == NULL) {
        return false;
    }
    int64_t now = esp_timer_get_time();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    *out = s_baro_now;
    int64_t at = s_baro_now_us;
    xSemaphoreGive(s_lock);
    return out->valid && now - at <= (int64_t)NAV_BARO_STALE_MS * 1000;
}

float nav_state_get_altitude_m(void)
{
    bmp581_reading_t b = {0};
    return baro_now_fresh(&b) ? b.altitude_m : NAN;
}

float nav_state_get_altitude_ft(void)
{
    bmp581_reading_t b = {0};
    return baro_now_fresh(&b) ? b.altitude_ft : NAN;
}

float nav_state_get_temperature_c(void)
{
    bmp581_reading_t b = {0};
    return baro_now_fresh(&b) ? b.temperature_c : NAN;
}

float nav_state_get_temperature_f(void)
{
    bmp581_reading_t b = {0};
    return baro_now_fresh(&b) ? b.temperature_f : NAN;
}

float nav_state_get_pressure_pa(void)
{
    bmp581_reading_t b = {0};
    return baro_now_fresh(&b) ? b.pressure_pa : NAN;
}

/* ---------- On-demand calibration (see NAV_CAL_NOW_KEEP) ---------- */

// Lower median: always one of the values, so at least that pair survives the
// spike check
static float median_of(const float *v, int n)
{
    float s[NAV_CAL_NOW_KEEP];
    for (int i = 0; i < n; i++) {               // insertion sort, n <= 8
        float x = v[i];
        int j = i;
        for (; j > 0 && s[j - 1] > x; j--) {
            s[j] = s[j - 1];
        }
        s[j] = x;
    }
    return s[(n - 1) / 2];
}

nav_cal_result_t nav_state_calibrate_now(float *alt_m, int *fixes_used)
{
    if (alt_m) {
        *alt_m = NAN;
    }
    if (fixes_used) {
        *fixes_used = 0;
    }
    if (s_lock == NULL || !bmp581_is_ready()) {
        return NAV_CAL_NO_BARO;
    }

    // Recent pairs, newest first
    const int64_t window_us = (int64_t)NAV_CAL_NOW_WINDOW_S * 1000000;
    cal_pair_t pairs[NAV_CAL_NOW_KEEP];
    int n = 0;
    int64_t now = esp_timer_get_time();
    xSemaphoreTake(s_lock, portMAX_DELAY);
    for (int k = 0; k < s_cal_pairs_count; k++) {
        const cal_pair_t *p = &s_cal_pairs[(s_cal_pairs_head - 1 - k + NAV_CAL_NOW_KEEP) % NAV_CAL_NOW_KEEP];
        if (now - p->t_us <= window_us) {
            pairs[n++] = *p;
        }
    }
    bool recent_fix = s_last_fix_us >= 0 && now - s_last_fix_us <= window_us;
    bmp581_reading_t baro_now = s_baro_now;
    bool baro_fresh = s_baro_now.valid && now - s_baro_now_us <= (int64_t)NAV_BARO_STALE_MS * 1000;
    xSemaphoreGive(s_lock);

    if (n == 0) {
        ESP_LOGI(TAG, "calibrate now: no good fix in the last %d s (%s)", NAV_CAL_NOW_WINDOW_S,
                 recent_fix ? "weak fixes only" : "no fix");
        return recent_fix ? NAV_CAL_WEAK_FIX : NAV_CAL_NO_FIX;
    }

    // Drop multipath spikes: GPS-minus-barometer offset (against a fixed
    // reference, so movement between fixes cancels) far from the median
    float off[NAV_CAL_NOW_KEEP];
    for (int i = 0; i < n; i++) {
        off[i] = pairs[i].gps_alt_m - bmp581_altitude_from_pressure(pairs[i].pressure_pa, NAV_GPS_CAL_OFF_REF_PA);
    }
    float med = median_of(off, n);
    float alt_sum = 0.0f, pa_sum = 0.0f;
    int used = 0;
    for (int i = 0; i < n && used < NAV_GPS_CAL_SAMPLES; i++) {
        if (fabsf(off[i] - med) <= NAV_GPS_CAL_SPIKE_M) {
            alt_sum += pairs[i].gps_alt_m;
            pa_sum += pairs[i].pressure_pa;
            used++;
        }
    }
    if (used == 0) {
        return NAV_CAL_WEAK_FIX;                // defensive: the median's own pair always passes
    }
    float gps_alt_m = alt_sum / used;
    float slp = bmp581_sea_level_from_altitude(pa_sum / used, gps_alt_m);
    float before_m = baro_fresh ? baro_now.altitude_m : NAN;
    if (bmp581_set_sea_level_pa(slp, BMP581_CAL_GPS) == ESP_ERR_INVALID_ARG) {
        ESP_LOGW(TAG, "calibrate now rejected (%.1f hPa out of range)", units_pa_to_hpa(slp));
        return NAV_CAL_REJECTED;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    s_cal_last_us = now;                        // the periodic auto-calibration restarts from here
    xSemaphoreGive(s_lock);

    float after_m = baro_fresh ? bmp581_altitude_from_pressure(baro_now.pressure_pa, slp) : NAN;
    ESP_LOGI(TAG, "calibrated now from %d GPS fix(es) (avg %ld ft): %ld ft (was %ld ft)%s",
             used, lroundf(units_m_to_ft(gps_alt_m)),
             isfinite(after_m) ? lroundf(units_m_to_ft(after_m)) : 0L,
             isfinite(before_m) ? lroundf(units_m_to_ft(before_m)) : 0L,
             journey_is_active() ? ", during a journey" : "");
    if (alt_m) {
        *alt_m = after_m;
    }
    if (fixes_used) {
        *fixes_used = used;
    }
    return NAV_CAL_OK;
}
