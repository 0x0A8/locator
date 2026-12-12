// User settings (see settings.h)

#include "settings.h"

#include "esp_log.h"
#include "nvs.h"

static const char *TAG = "settings";

#define NVS_NAMESPACE   "settings"
#define NVS_KEY_TIME24  "time24"

// Plain bools read/written whole: no lock needed
static volatile bool s_time_24h;

static esp_err_t load_bool(nvs_handle_t h, const char *key, volatile bool *out)
{
    uint8_t v;
    esp_err_t err = nvs_get_u8(h, key, &v);
    if (err == ESP_OK) {
        *out = v != 0;
    }
    return err == ESP_ERR_NVS_NOT_FOUND ? ESP_OK : err;
}

static esp_err_t save_bool(const char *key, bool value)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_u8(h, key, value ? 1 : 0);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "saving %s failed: %s", key, esp_err_to_name(err));
    }
    return err;
}

esp_err_t settings_init(void)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE, NVS_READONLY, &h);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        return ESP_OK;                  // nothing saved yet: defaults
    }
    if (err != ESP_OK) {
        return err;
    }
    err = load_bool(h, NVS_KEY_TIME24, &s_time_24h);
    nvs_close(h);
    ESP_LOGI(TAG, "clock: %s", s_time_24h ? "24-hour" : "12-hour");
    return err;
}

bool settings_time_24h(void)
{
    return s_time_24h;
}

esp_err_t settings_set_time_24h(bool on)
{
    s_time_24h = on;
    return save_bool(NVS_KEY_TIME24, on);
}
