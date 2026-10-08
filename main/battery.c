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
#define ADC_PIN         ADC_CHANNEL_4
#define ADC_ATTEN       ADC_ATTEN_DB_12
#define ADC_BITWIDTH    ADC_BITWIDTH_12
#define NUM_SAMPLES     50
#define SAMPLE_DELAY_MS 2
#define DIVIDER_RATIO   2                      // (100k + 100k) / 100k
 
// Used only if factory calibration isn't available
#define ADC_FULLSCALE_MV 2450
 
static adc_oneshot_unit_handle_t adc_handle;
static adc_cali_handle_t         cali_handle;
static bool                      cali_ok = false;
 
// Typical light-load LiPo discharge curve, sorted high -> low
typedef struct { int mv; int pct; } curve_pt_t;
static const curve_pt_t CURVE[] = {
    {4200, 100}, {4110, 90}, {4020, 80}, {3950, 70},
    {3870,  60}, {3840, 50}, {3800, 40}, {3770, 30},
    {3730,  20}, {3690, 10}, {3610,  5}, {3300,  0},
};
#define CURVE_LEN (sizeof(CURVE) / sizeof(CURVE[0]))
 
// Battery millivolts -> percent (piecewise-linear interpolation)
static int vbat_mv_to_percent(int vbat_mv)
{
    if (vbat_mv >= CURVE[0].mv) return 100;
    if (vbat_mv <= CURVE[CURVE_LEN - 1].mv) return 0;
 
    for (size_t i = 0; i < CURVE_LEN - 1; i++) {
        if (vbat_mv <= CURVE[i].mv && vbat_mv > CURVE[i + 1].mv) {
            int dv = CURVE[i].mv  - CURVE[i + 1].mv;
            int dp = CURVE[i].pct - CURVE[i + 1].pct;
            int num = (vbat_mv - CURVE[i + 1].mv) * dp;
            return CURVE[i + 1].pct + (num + dv / 2) / dv;   // rounded
        }
    }
    return 0;
}

esp_err_t battery_init(void)
{
    gpio_config_t stat_conf = {
        .pin_bit_mask = (1ULL << GPIO_NUM_17),
        .mode = GPIO_MODE_INPUT,             // Set as input mode
        .pull_up_en = GPIO_PULLUP_DISABLE,     // Disable internal pull-up resistor
        .pull_down_en = GPIO_PULLDOWN_DISABLE,// Disable internal pull-down resistor
        .intr_type = GPIO_INTR_DISABLE        // Disable interrupts
    };
    ESP_ERROR_CHECK(gpio_config(&stat_conf));

    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id = ADC_UNIT,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &adc_handle));
 
    adc_oneshot_chan_cfg_t chan_cfg = {
        .atten    = ADC_ATTEN,
        .bitwidth = ADC_BITWIDTH,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(adc_handle, ADC_PIN, &chan_cfg));
 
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
static int battery_read_raw_avg(void)
{
    int32_t sum = 0;
    int good = 0;
 
    for (int i = 0; i < NUM_SAMPLES; i++) {
        int adc_value = 0;
        if (adc_oneshot_read(adc_handle, ADC_PIN, &adc_value) == ESP_OK) {
            sum += adc_value;
            good++;
        }
        vTaskDelay(pdMS_TO_TICKS(SAMPLE_DELAY_MS));
    }
    if (good == 0) return -1;
    return (int)((sum + good / 2) / good);   // rounded average
}

// Returns battery percent 0..100, or -1 on error.
// Optionally outputs the averaged raw count and battery voltage in mV.
battery_status battery_read_percent(void)
{
    int raw = battery_read_raw_avg();
    if (raw < 0) return (battery_status){.percentage = 0, .level = BATTERY_EMPTY};
 
    int pin_mv;
    if (cali_ok && adc_cali_raw_to_voltage(cali_handle, raw, &pin_mv) == ESP_OK) {
        // calibrated
    } else {
        pin_mv = (raw * ADC_FULLSCALE_MV) / 4095;
    }
 
    int vbat_mv = pin_mv * DIVIDER_RATIO;

    battery_status output;
    output.percentage = vbat_mv_to_percent(vbat_mv);
    if (output.percentage > 75){output.level = BATTERY_FULL;}
    else if (output.percentage > 35) {output.level = BATTERY_HALF;}
    else if (output.percentage <= 35) {output.level = BATTERY_EMPTY;}
    else {output.level = BATTERY_CHARGING;}

    if (gpio_get_level(GPIO_NUM_17) == 0) {
        output.level = BATTERY_CHARGING;
    }

    return output;
}