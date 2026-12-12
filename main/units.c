// Unit system setting (see units.h)

#include "units.h"

#include "esp_log.h"
#include "nvs.h"

static const char *TAG = "units";

#define NVS_NAMESPACE   "settings"
#define NVS_KEY_SYSTEM  "units"

// A plain enum read/written whole is atomic on the ESP32-S3: no lock needed
static volatile unit_system_t s_system = UNITS_IMPERIAL;

esp_err_t units_init(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;                  // nothing saved yet: imperial
    }
    if (err != ESP_OK) {
        return err;
    }
    uint8_t v;
    err = nvs_get_u8(h, NVS_KEY_SYSTEM, &v);
    nvs_close(h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;
    }
    if (err != ESP_OK) {
        return err;
    }
    s_system = (v == UNITS_METRIC) ? UNITS_METRIC : UNITS_IMPERIAL;
    ESP_LOGI(TAG, "unit system: %s", s_system == UNITS_METRIC ? "metric" : "imperial");
    return ESP_OK;
}

unit_system_t units_get_system(void)
{
    return s_system;
}

esp_err_t units_set_system(unit_system_t system)
{
    if (system != UNITS_IMPERIAL && system != UNITS_METRIC) {
        return ESP_ERR_INVALID_ARG;
    }
    s_system = system;

    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_u8(h, NVS_KEY_SYSTEM, (uint8_t)system);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "saving unit system failed: %s", esp_err_to_name(err));
    }
    return err;
}

static inline bool metric(void)
{
    return s_system == UNITS_METRIC;
}

float units_altitude(float m)           { return metric() ? m : units_m_to_ft(m); }
const char *units_altitude_unit(void)   { return metric() ? "m" : "ft"; }

double units_distance(double m)         { return metric() ? units_m_to_km(m) : units_m_to_mi(m); }
const char *units_distance_unit(void)   { return metric() ? "km" : "mi"; }

float units_speed(float mph)            { return metric() ? units_mph_to_kmh(mph) : mph; }
const char *units_speed_unit(void)      { return metric() ? "km/h" : "mph"; }

float units_temperature(float c)        { return metric() ? c : units_c_to_f(c); }
const char *units_temperature_unit(void){ return metric() ? "C" : "F"; }

float units_pressure(float pa)
{
    float hpa = units_pa_to_hpa(pa);
    return metric() ? hpa : units_hpa_to_inhg(hpa);
}
const char *units_pressure_unit(void)   { return metric() ? "hPa" : "inHg"; }
