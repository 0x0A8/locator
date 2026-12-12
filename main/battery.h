#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BATTERY_EMPTY,
    BATTERY_HALF,
    BATTERY_FULL,
    BATTERY_CHARGING
} battery_level;

// Low-battery cutoff. The device shuts down (see power_off.h) at
// BATTERY_CUTOFF_PCT of the measured discharge curve (about 2.83 V), so the
// percentage shown is rescaled to read 0% there: shown = (curve - 2) * 100 / 98.
#define BATTERY_CUTOFF_PCT      2
// After a low-battery shutdown, the device stays off when woken until the
// shown percentage is at least this (the voltage recovers a little at rest,
// so a lower bar would boot, sag and shut down again)
#define BATTERY_RESUME_PCT      5

typedef struct {
    bool valid;             // false if the ADC read failed
    uint8_t percentage;     // 0..100, rescaled so the cutoff reads 0
    int vbat_mv;            // battery voltage (after the /2 divider is undone)
    bool charging;          // MCP73831 STAT pulled low
    bool cutoff;            // valid and at or below BATTERY_CUTOFF_PCT: shut down
    battery_level level;
} battery_status;

esp_err_t battery_init(void);

// Blocks ~100 ms (50 averaged ADC samples).
battery_status battery_read_percent(void);

#ifdef __cplusplus
}
#endif
