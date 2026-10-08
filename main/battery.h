#include <stdint.h>
#include "esp_err.h"

typedef enum {
    BATTERY_EMPTY,
    BATTERY_HALF,
    BATTERY_FULL,
    BATTERY_CHARGING
} battery_level;

typedef struct {
    uint8_t percentage;
    battery_level level;
} battery_status;

esp_err_t battery_init(void);
battery_status battery_read_percent(void);