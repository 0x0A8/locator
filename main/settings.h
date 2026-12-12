#pragma once

// User settings that are not units (those live in units.h), saved in NVS
// (namespace "settings", shared with units.c).
//
// Getters are cheap and safe from any task; setters save to NVS right away.

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// Loads the saved settings (defaults if none). Call after nvs_flash_init().
esp_err_t settings_init(void);

// Clock format: true = 24-hour ("21:05"), false = 12-hour ("9:05", default)
bool      settings_time_24h(void);
esp_err_t settings_set_time_24h(bool on);

#ifdef __cplusplus
}
#endif
