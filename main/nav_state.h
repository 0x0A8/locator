#pragma once

// Navigation data layer: sits between the hardware drivers (GPS, BMP581) and
// the consumers (trip recording, LVGL screens). Holds the latest merged
// GPS + barometer snapshot and a short altitude history behind a mutex.

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "gps.h"
#include "bmp581.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    gps_data_t gps;             // latest RMC+GGA pair; gps.altitude_m = baro altitude or NAN
    bool       has_gps;         // at least one RMC+GGA pair received since boot
    int64_t    gps_age_ms;      // time since that pair arrived (-1 if never)
    gps_data_t last_fix;        // latest pair with a valid fix (fix_valid, quality > 0);
                                // periodic mode starts each run with a no-fix pair
    int64_t    fix_age_ms;      // time since last_fix arrived (-1 if never)
    bmp581_reading_t baro;      // barometer reading taken with that GPS pair
    bmp581_reading_t baro_now;  // most recent barometer reading (GPS or nav_state_sample_baro)
    bool       time_set;        // system clock was set from GPS
} nav_snapshot_t;

// Altitude history kept since power-on, independent of journeys: one averaged
// sample every NAV_ALT_HISTORY_PERIOD_S, the last NAV_ALT_HISTORY_LEN of them
// (96 x 20 s = 32 minutes).
#define NAV_ALT_HISTORY_LEN         96
#define NAV_ALT_HISTORY_PERIOD_S    20

// The nav_state_get_altitude/temperature getters return NAN once the last good
// barometer reading is older than this (sleep mode samples every 5 s)
#define NAV_BARO_STALE_MS           15000

// Barometer auto-calibration from GPS altitude. The GPS altitude and the
// barometer pressure are averaged over NAV_GPS_CAL_SAMPLES good fixes (at least
// NAV_GPS_CAL_MIN_SATS satellites, HDOP at most NAV_GPS_CAL_MAX_HDOP); the
// sea-level reference that makes the average pressure read as the average GPS
// altitude becomes the new reference. A fix whose GPS-minus-barometer altitude
// is more than NAV_GPS_CAL_SPIKE_M off the running average is skipped (a
// multipath spike); NAV_GPS_CAL_MAX_REJECTS of those in a row start the average
// over from the new fix. Runs at the first good fixes after boot, then every
// NAV_GPS_CAL_PERIOD_S to follow the weather. Never while a journey is
// recording (the step would count as climb), never after a manual calibration
// this boot. The altitude history and peak shift along with each calibration.
#define NAV_GPS_CAL_SAMPLES         5
#define NAV_GPS_CAL_MIN_SATS        5
#define NAV_GPS_CAL_MAX_HDOP        2.5f
#define NAV_GPS_CAL_SPIKE_M         30.0f
#define NAV_GPS_CAL_MAX_REJECTS     3
#define NAV_GPS_CAL_OFF_REF_PA      101325.0f   // any fixed reference works for the spike check
#define NAV_GPS_CAL_PERIOD_S        1800

esp_err_t nav_state_init(void);

// GPS driver callback: merges altitude, stores the snapshot, feeds the journey manager.
void nav_state_on_gps(gps_data_t data);

void nav_state_get(nav_snapshot_t *out);

// Reads the barometer and updates baro_now and the altitude history. Call
// about once a second (the main loop does), so altitude stays live without GPS.
void nav_state_sample_baro(void);

// Copies the altitude history, oldest first, in meters, into out (at most
// max entries). The newest entry is the average of the current, still filling
// period. Returns the number of entries.
int nav_state_get_alt_history(float *out, int max);

// Highest barometric altitude seen since power-on, in meters (NAN if none).
float nav_state_get_alt_peak(void);

// Latest barometer values (NAN if no reading in the last NAV_BARO_STALE_MS).
// For the selected unit system, pass the native value through units.h:
// units_altitude(nav_state_get_altitude_m()), units_temperature(nav_state_get_temperature_c()).
float nav_state_get_altitude_m(void);
float nav_state_get_altitude_ft(void);
float nav_state_get_temperature_c(void);
float nav_state_get_temperature_f(void);
float nav_state_get_pressure_pa(void);

#ifdef __cplusplus
}
#endif
