#pragma once

// BMP581 barometer: pressure, temperature and barometric altitude.
//
// Altitude comes from pressure and a sea-level pressure reference (QNH). The
// standard atmosphere (1013.25 hPa) is only right on an average day: each hPa
// the weather is off is ~27 ft of altitude error. The reference is calibrated
// automatically from GPS altitude (see nav_state.c) or by hand with the
// functions below, and saved in NVS so the next boot starts close to right.
// Relative changes (ascent, the elevation chart) are good either way.

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Where the current sea-level pressure reference came from
typedef enum {
    BMP581_CAL_NONE   = 0,  // standard atmosphere, 1013.25 hPa
    BMP581_CAL_SAVED  = 1,  // loaded from NVS at boot (may be hours/days old)
    BMP581_CAL_GPS    = 2,  // GPS auto-calibration this boot
    BMP581_CAL_MANUAL = 3,  // set by hand this boot; GPS auto-calibration holds off
} bmp581_cal_source_t;

typedef struct {
    bool  valid;          /* false if the read failed; ignore other fields */
    float altitude_m;     /* altitude above sea level, meters (calibrated reference) */
    float altitude_ft;    /* same, feet */
    float temperature_c;  /* degrees Celsius, BMP581_TEMP_OFFSET_C applied */
    float temperature_f;  /* same, degrees Fahrenheit */
    float pressure_pa;    /* raw barometric pressure, Pa */
    float sea_level_pa;   /* sea-level reference used for altitude_m, Pa */
} bmp581_reading_t;

/* Sets up the I2C bus and the sensor and loads the saved calibration. Pins,
 * address and temperature offset are #defines at the top of bmp581.c. Call
 * after nvs_flash_init(). */
esp_err_t bmp581_init(void);

/* True once bmp581_init() has succeeded (false again after bmp581_power_down) */
bool bmp581_is_ready(void);

/* Puts the sensor into deep standby for a shutdown. Readings are invalid
 * afterwards; only bmp581_init() (i.e. a reboot) brings it back. */
esp_err_t bmp581_power_down(void);

/* Returns the latest measurement. Check .valid before using it. Thread-safe. */
bmp581_reading_t bmp581_get_reading(void);

/* ---------- Calibration ----------
 * All are thread-safe and save the new reference to NVS. A calibration while a
 * journey is recording shows up in it as a climb or drop: do it beforehand.
 */

/* You are at this altitude now (e.g. a summit marker or a map): sets the
 * sea-level reference from the current pressure. Source becomes MANUAL. */
esp_err_t bmp581_calibrate_to_altitude_m(float altitude_m);
esp_err_t bmp581_calibrate_to_altitude_ft(float altitude_ft);

/* Local sea-level pressure (QNH, "altimeter setting") from a weather report.
 * Source becomes MANUAL. US reports give inHg: convert with units_inhg_to_hpa(). */
esp_err_t bmp581_set_sea_level_hpa(float hpa);

/* Sets the reference directly, with its source (used by GPS auto-calibration) */
esp_err_t bmp581_set_sea_level_pa(float pa, bmp581_cal_source_t source);

/* Back to the standard atmosphere, forgets the saved value. Source becomes
 * NONE, so GPS auto-calibration starts again. */
esp_err_t bmp581_clear_calibration(void);

float               bmp581_get_sea_level_hpa(void);
bmp581_cal_source_t bmp581_get_cal_source(void);
const char         *bmp581_cal_source_name(bmp581_cal_source_t source);   /* "none", "saved", "gps", "manual" */

/* ---------- Math (no sensor access) ---------- */

/* Altitude in meters for a pressure and a sea-level reference, both in Pa */
float bmp581_altitude_from_pressure(float pressure_pa, float sea_level_pa);

/* Sea-level reference in Pa that makes pressure_pa read as altitude_m */
float bmp581_sea_level_from_altitude(float pressure_pa, float altitude_m);

#ifdef __cplusplus
}
#endif
