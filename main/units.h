#pragma once

// Unit conversions and the user's unit system (imperial / metric).
//
// Everything inside the firmware stays in its native unit: meters for altitude
// and distance (journey files too), mph for speed (GPS driver and journeys),
// degrees Celsius for temperature, Pa for pressure. Convert only at the edges
// (UI labels, logs).
//
// Two kinds of helpers:
//   units_<a>_to_<b>()        fixed conversions, always the same result
//   units_<quantity>()        native value -> the selected unit system, with a
//   units_<quantity>_unit()   matching unit label ("ft" / "m", ...)
//
// The selected system is saved in NVS (namespace "settings", key "units") so a
// settings page only has to call units_set_system().

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    UNITS_IMPERIAL = 0,     // ft, mi, mph, F, inHg (default)
    UNITS_METRIC   = 1,     // m, km, km/h, C, hPa
} unit_system_t;

/* ---------- Conversion factors ---------- */

#define UNITS_FT_PER_M          3.28084f
#define UNITS_M_PER_MI          1609.344
#define UNITS_M_PER_KM          1000.0
#define UNITS_KMH_PER_MPH       1.609344f
#define UNITS_MPH_PER_KNOT      1.15078f
#define UNITS_MPH_PER_MPS       2.23694f
#define UNITS_PA_PER_HPA        100.0f
#define UNITS_HPA_PER_INHG      33.8639f

/* ---------- Length: altitude (float) ---------- */

static inline float units_m_to_ft(float m)  { return m * UNITS_FT_PER_M; }
static inline float units_ft_to_m(float ft) { return ft / UNITS_FT_PER_M; }

/* ---------- Length: distance (double, journeys can be long) ---------- */

static inline double units_m_to_mi(double m)   { return m / UNITS_M_PER_MI; }
static inline double units_mi_to_m(double mi)  { return mi * UNITS_M_PER_MI; }
static inline double units_m_to_km(double m)   { return m / UNITS_M_PER_KM; }
static inline double units_km_to_m(double km)  { return km * UNITS_M_PER_KM; }
static inline double units_mi_to_km(double mi) { return mi * (UNITS_M_PER_MI / UNITS_M_PER_KM); }
static inline double units_km_to_mi(double km) { return km * (UNITS_M_PER_KM / UNITS_M_PER_MI); }

/* ---------- Speed ---------- */

static inline float units_mph_to_kmh(float mph)  { return mph * UNITS_KMH_PER_MPH; }
static inline float units_kmh_to_mph(float kmh)  { return kmh / UNITS_KMH_PER_MPH; }
static inline float units_mps_to_mph(float mps)  { return mps * UNITS_MPH_PER_MPS; }
static inline float units_mph_to_mps(float mph)  { return mph / UNITS_MPH_PER_MPS; }
static inline float units_knots_to_mph(float kn) { return kn * UNITS_MPH_PER_KNOT; }
static inline float units_mph_to_knots(float mph){ return mph / UNITS_MPH_PER_KNOT; }

/* ---------- Temperature ---------- */

static inline float units_c_to_f(float c) { return c * 9.0f / 5.0f + 32.0f; }
static inline float units_f_to_c(float f) { return (f - 32.0f) * 5.0f / 9.0f; }

/* ---------- Pressure ---------- */

static inline float units_pa_to_hpa(float pa)     { return pa / UNITS_PA_PER_HPA; }
static inline float units_hpa_to_pa(float hpa)    { return hpa * UNITS_PA_PER_HPA; }
static inline float units_hpa_to_inhg(float hpa)  { return hpa / UNITS_HPA_PER_INHG; }
static inline float units_inhg_to_hpa(float inhg) { return inhg * UNITS_HPA_PER_INHG; }

/* ---------- Selected unit system ---------- */

// Loads the saved unit system (imperial if none). Call after nvs_flash_init().
// Works without it too: the system then starts as imperial.
esp_err_t units_init(void);

unit_system_t units_get_system(void);

// Selects and saves the unit system
esp_err_t units_set_system(unit_system_t system);

/* ---------- Native value -> selected system ----------
 * NAN passes through as NAN. Unit labels are plain ASCII (no degree sign), so
 * they render with the SquareLine subset fonts; check a font has the glyphs
 * ("k", "/", ...) before using a label in it.
 */

float       units_altitude(float m);            // ft  | m
const char *units_altitude_unit(void);          // "ft" | "m"

double      units_distance(double m);           // mi  | km
const char *units_distance_unit(void);          // "mi" | "km"

float       units_speed(float mph);             // mph | km/h
const char *units_speed_unit(void);             // "mph" | "km/h"

float       units_temperature(float c);         // F   | C
const char *units_temperature_unit(void);       // "F" | "C"

float       units_pressure(float pa);           // inHg | hPa
const char *units_pressure_unit(void);          // "inHg" | "hPa"

#ifdef __cplusplus
}
#endif
