#pragma once

#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

// AP3012 boost converter (+8.8 V display backlight rail), BOOST_SHDN_N = GPIO18.
// Initialized with the boost OFF (SHDN_N low) until the display is brought up.
esp_err_t board_power_init(void);
void board_boost_set(bool on);
bool board_boost_get(void);

// Boost off and BOOST_SHDN_N held low through deep sleep (power_off.c)
void board_power_hold_for_deep_sleep(void);

#ifdef __cplusplus
}
#endif
