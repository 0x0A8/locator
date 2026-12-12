// Divider: VBAT -> 100k -> BAT_SENSE -> 100k -> GND  (V_ADC = V_BAT / 2)
 
#include <stdint.h>
#include <stdbool.h>
#include "esp_log.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "battery.h"
 
static const char *TAG = "battery";
 
#define ADC_UNIT        ADC_UNIT_1
#define ADC_PIN         ADC_CHANNEL_4          // ADC1_CH4 = GPIO5 (BAT_SENSE)
#define BATTERY_STAT_GPIO GPIO_NUM_17          // MCP73831 STAT
#define ADC_ATTEN       ADC_ATTEN_DB_12
#define ADC_BITWIDTH    ADC_BITWIDTH_12
#define NUM_SAMPLES     50
#define SAMPLE_DELAY_MS 2
#define DIVIDER_RATIO   2                      // (100k + 100k) / 100k
 
// Charging detection from the MCP73831 STAT pin. Disabled: on this board STAT
// reads low with USB unplugged (STAT is clamped to the charger's unpowered
// VDD), so it reported "charging" when it was not. With 0, charging is always
// false and the level comes from the battery voltage only. Set to 1 once the
// hardware is fixed (e.g. STAT pulled up from VBUS, or a VBUS sense added).
#define BATTERY_USE_STAT_PIN    0

// STAT must read low in at least this share of the samples to count as
// charging, so a flickering STAT (e.g. no battery present) is not "charging"
#define STAT_CHARGING_MIN_PCT   80

// Used only if factory calibration isn't available
#define ADC_FULLSCALE_MV 2450
 
static adc_oneshot_unit_handle_t adc_handle;
static adc_cali_handle_t         cali_handle;
static bool                      cali_ok = false;
 
// Measured light-load discharge curve, sorted high -> low
// (9.89 h to cutoff, 3563 samples, start 4038 mV, cutoff 2387 mV)
typedef struct { int mv; int pct; } curve_pt_t;
static const curve_pt_t CURVE[] = {
    {4029, 100}, {3978, 95}, {3932, 90}, {3885, 85},
    {3827,  80}, {3781, 75}, {3748, 70}, {3706, 65},
    {3665,  60}, {3610, 55}, {3573, 50}, {3538, 45},
    {3508,  40}, {3488, 35}, {3464, 30}, {3440, 25},
    {3397,  20}, {3353, 15}, {3293, 10}, {3182,  5},
    {2597,   0},
};
#define CURVE_LEN (sizeof(CURVE) / sizeof(CURVE[0]))
 
// Battery millivolts -> tenths of a percent of the curve (piecewise-linear
// interpolation), 0..1000
static int vbat_mv_to_curve_x10(int vbat_mv)
{
    if (vbat_mv >= CURVE[0].mv) return 1000;
    if (vbat_mv <= CURVE[CURVE_LEN - 1].mv) return 0;

    for (size_t i = 0; i < CURVE_LEN - 1; i++) {
        if (vbat_mv <= CURVE[i].mv && vbat_mv > CURVE[i + 1].mv) {
            int dv = CURVE[i].mv  - CURVE[i + 1].mv;
            int dp = (CURVE[i].pct - CURVE[i + 1].pct) * 10;
            int num = (vbat_mv - CURVE[i + 1].mv) * dp;
            return CURVE[i + 1].pct * 10 + (num + dv / 2) / dv;   // rounded
        }
    }
    return 0;
}

// Curve tenths -> percent shown: BATTERY_CUTOFF_PCT reads 0, 100 stays 100
static int curve_x10_to_shown_percent(int x10)
{
    const int cut = BATTERY_CUTOFF_PCT * 10;
    if (x10 <= cut) return 0;
    int span = 1000 - cut;
    int pct = ((x10 - cut) * 100 + span / 2) / span;     // rounded
    return pct > 100 ? 100 : pct;
}

esp_err_t battery_init(void)
{
    esp_err_t err;
#if BATTERY_USE_STAT_PIN
    gpio_config_t stat_conf = {
        .pin_bit_mask = (1ULL << BATTERY_STAT_GPIO),
        .mode = GPIO_MODE_INPUT,             // Set as input mode
        .pull_up_en = GPIO_PULLUP_ENABLE,      // STAT is tri-state; pull-up keeps Hi-Z (no charger) reading as "not charging"
        .pull_down_en = GPIO_PULLDOWN_DISABLE,// Disable internal pull-down resistor
        .intr_type = GPIO_INTR_DISABLE        // Disable interrupts
    };
    err = gpio_config(&stat_conf);
    if (err != ESP_OK) return err;
#endif

    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT,
    };
    err = adc_oneshot_new_unit(&unit_cfg, &adc_handle);
    if (err != ESP_OK) return err;
 
    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH,
    };
    err = adc_oneshot_config_channel(adc_handle, ADC_PIN, &chan_cfg);
    if (err != ESP_OK) return err;
 
    // Optional: factory eFuse calibration (much more accurate than a linear guess)
    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id  = ADC_UNIT,
        .chan     = ADC_PIN,
        .atten    = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH,
    };
    if (adc_cali_create_scheme_curve_fitting(&cali_cfg, &cali_handle) == ESP_OK) {
        cali_ok = true;
        ESP_LOGI(TAG, "Using eFuse ADC calibration");
    } else {
        ESP_LOGW(TAG, "No calibration data, using linear approximation");
    }
    return ESP_OK;
}
 
// Averages NUM_SAMPLES raw readings. Returns raw average, or -1 on failure.
// Also samples STAT alongside: *stat_low = number of samples where it was low.
static int battery_read_raw_avg(int *stat_low)
{
    int32_t sum = 0;
    int good = 0;
    *stat_low = 0;
 
    for (int i = 0; i < NUM_SAMPLES; i++) {
        int adc_value = 0;
        if (adc_oneshot_read(adc_handle, ADC_PIN, &adc_value) == ESP_OK) {
            sum += adc_value;
            good++;
        }
#if BATTERY_USE_STAT_PIN
        if (gpio_get_level(BATTERY_STAT_GPIO) == 0) {
            (*stat_low)++;
        }
#endif
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_DELAY_MS));
    }
    if (good == 0) return -1;
    return (int)((sum + good / 2) / good);   // rounded average
}

// Returns battery state; .valid is false if the ADC read failed.
battery_status battery_read_percent(void)
{
    int stat_low = 0;
    int raw = battery_read_raw_avg(&stat_low);
    if (raw < 0) {
        return (battery_status){ .valid = false, .percentage = 0, .vbat_mv = 0,
                                 .charging = false, .level = BATTERY_EMPTY };
    }
 
    int pin_mv;
    if (cali_ok && adc_cali_raw_to_voltage(cali_handle, raw, &pin_mv) == ESP_OK) {
        // calibrated
    } else {
        pin_mv = (raw * ADC_FULLSCALE_MV) / 4095;
    }
 
    int vbat_mv = pin_mv * DIVIDER_RATIO;

    battery_status output = {0};
    output.valid      = true;
    output.vbat_mv    = vbat_mv;
    int curve_x10     = vbat_mv_to_curve_x10(vbat_mv);
    output.percentage = (uint8_t)curve_x10_to_shown_percent(curve_x10);
    output.cutoff     = curve_x10 <= BATTERY_CUTOFF_PCT * 10;
    if (output.percentage > 70)      { output.level = BATTERY_FULL; }
    else if (output.percentage > 30) { output.level = BATTERY_HALF; }
    else                             { output.level = BATTERY_EMPTY; }

    // MCP73831 STAT: low = charging, high = charge complete, Hi-Z = no input
    // power (USB unplugged) or no battery. The pull-up makes Hi-Z read high.
    output.charging = BATTERY_USE_STAT_PIN &&
                      stat_low * 100 >= NUM_SAMPLES * STAT_CHARGING_MIN_PCT;
    if (output.charging) {
        output.level = BATTERY_CHARGING;
    }

    return output;
}