#pragma once

// LC86G configuration and power policy, layered on the gps.c transport.
//
// At boot it makes sure the module searches GPS + Galileo + QZSS only, outputs
// only RMC and GGA, has EASY orbit prediction on and uses the fitness
// navigation mode (walking speeds), and saves those settings
// to the module's flash ($PAIR513): V_BCKP is on the switched 3.3 V rail, so
// the module's RTC RAM is lost at every power-off.
//
// Power policy: two inputs decide the GNSS mode.
//   ACQUIRING first fix of a power-on: continuous 1 Hz while a journey is
//             recording or the screen is awake, until the first valid fix
//             (then REFRESH) or 600 s of searching (then PERIODIC). The
//             module's RAM is lost at power-off, so short periodic runs may
//             never collect enough ephemeris for a first fix.
//             Boot hold: for the first 420 s of uptime, until the first fix,
//             ACQUIRING whatever the inputs say (the device may still sleep;
//             only the GNSS keeps running). A fix found in the hold gets one
//             full REFRESH window even if neither input is set, then parks.
//             No fix by 420 s: the inputs decide again (PARKED if neither is
//             set). The hold counts toward the 600 s budget.
//             Outages: after 300 s with no valid fix while an input is set
//             (parked time does not count), a new search with a fresh 600 s
//             budget starts. Searches start at most once per 30 min, so an
//             endless outage costs at most 600 s of continuous run per 30 min.
//   PERIODIC  a journey is recording or the screen is awake. The module's own
//             periodic mode ($PAIR690): 5 s run + 5 s sleep with a signal,
//             10 s + 5 s without one.
//   REFRESH   overrides PERIODIC for 60 s after the first valid fix of a
//             power-on and then every 30 min: continuous 1 Hz so the module can
//             download ephemeris, then a $PAIR511 navigation-data save.
//   PARKED    neither input is set (for at least 5 s). Periodic mode with a
//             3 s run per hour; woken on demand with $PAIR690,0 (~0.4 s).
// $PAIR003 standby is never used: on this module it can leave the GNSS deaf
// until a power cycle (bench results in the power-saving design doc).
//
// Recovery: a running mode with no NMEA for 30 s, or 3 failed mode changes in
// a row, goes to NO_RESPONSE, which tries to wake the module. Failed wakes and
// mode changes are retried after 5 s, doubling up to 5 min; a mode change that
// works resets that. No wake is tried while neither input is set.

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    GPS_POWER_STARTING = 0,     // boot configuration in progress
    GPS_POWER_PERIODIC,         // periodic mode, fix every ~8 s
    GPS_POWER_REFRESH,          // continuous 1 Hz for the ephemeris refresh window
    GPS_POWER_ACQUIRING,        // continuous 1 Hz until the first fix of a power-on or outage
    GPS_POWER_PARKED,           // periodic mode with a long sleep, woken on demand
    GPS_POWER_TRANSITIONING,    // changing mode
    GPS_POWER_NO_RESPONSE,      // module did not answer; retrying
} gps_power_state_t;

typedef struct {
    gps_power_state_t state;
    bool     config_done;           // boot configuration finished (successfully or not)
    bool     constellations_known;  // last $PAIR067 query succeeded
    bool     constellations_match;  // exactly GPS + Galileo + QZSS
    uint8_t  constellations[5];     // GPS, GLONASS, Galileo, BDS, QZSS (1 = searching)
    bool     easy_known;            // last $PAIR491 query succeeded
    bool     easy_enabled;
    int8_t   easy_days;             // EASY extension finished: 0..3 days, -1 unknown
    uint32_t nav_saves;             // successful $PAIR511 saves since boot
    uint32_t nav_save_failures;
    int64_t  last_save_age_s;       // seconds since the last save, -1 if none this boot
    bool     refresh_done;          // at least one ephemeris refresh finished this boot
    int64_t  last_refresh_age_s;    // seconds since it finished, -1 if none
} gps_config_status_t;

// Starts the configuration/power task. Call after gps_init().
esp_err_t gps_config_start(void);

// Policy inputs. Both return at once; the gps_config task carries out the
// change. Safe from any task, any number of times, and before
// gps_config_start() (the value is kept and applied once the task runs).
void gps_power_set_journey(bool recording);     // journey active and not paused
void gps_power_set_screen_awake(bool awake);    // true at boot

// Parks the GNSS now for a shutdown: skips the 5 s debounce and the nav-data
// save. Blocks until PARKED or timeout_ms. Returns ESP_OK if parked,
// ESP_ERR_TIMEOUT otherwise, ESP_ERR_INVALID_STATE if the config task is not
// running. Once called, the GNSS stays parked whatever the journey/screen
// inputs say (the device is shutting down). Call from any task except gps_cfg.
// While boot configuration is still running the request waits for it.
esp_err_t gps_power_park_now(uint32_t timeout_ms);

gps_power_state_t gps_power_get_state(void);
const char *gps_power_state_name(gps_power_state_t state);
void gps_config_get_status(gps_config_status_t *out);

#ifdef __cplusplus
}
#endif
