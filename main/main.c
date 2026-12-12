// SYNCC Locator: firmware entry point.
//
// Brings up every hardware driver and service, then the display and the
// SquareLine/LVGL UI. A module that fails to initialize is reported and
// skipped so the rest of the device keeps working. app_main then stays alive
// as a low-priority service loop: it samples the barometer every second (so
// altitude is live without GPS), reads the battery for the UI (and shuts the
// device down when it is empty, see power_off.h), and logs a one-line health
// summary.
//
// Task overview (all created by the modules themselves):
//   gps      prio 5  UART NMEA reader -> nav_state -> journey_manager
//   gps_cfg  prio 2  LC86G setup, sleep/wake requests, nav-data saves
//   encoder  prio 4  PCNT/button poll -> event queue -> UI
//   lvgl     prio 3  LVGL timers, rendering, UI input (core 1)
//   ui_journeys prio 2  journey save/load/list/delete for the UI (flash work)
//   main     prio 1  this service loop

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <time.h>
#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "esp_pm.h"

#include "board_power.h"
#include "battery.h"
#include "power_off.h"
#include "watchdog.h"
#include "bmp581.h"
#include "units.h"
#include "settings.h"
#include "journey_manager.h"
#include "map_store.h"
#include "encoder.h"
#include "nav_state.h"
#include "gps.h"
#include "gps_config.h"
#include "display.h"
#include "sleep_mode.h"
#include "ui_app.h"

static const char *TAG = "main";

// Local time zone for the clock on screen (POSIX TZ format). The GPS gives
// UTC; this one handles daylight saving automatically.
// US Eastern. Examples: "CST6CDT,M3.2.0,M11.1.0" (Central),
// "MST7MDT,M3.2.0,M11.1.0" (Mountain), "PST8PDT,M3.2.0,M11.1.0" (Pacific),
// "UTC0".
#define LOCAL_TIMEZONE          "EST5EDT,M3.2.0,M11.1.0"

// Service loop cadence: awake / sleep mode
#define SERVICE_PERIOD_MS       1000    // barometer sample
#define SERVICE_PERIOD_ASLEEP_MS 5000   // altitude history bins are 20 s, so it still fills
#define BATTERY_PERIOD_S        5       // battery reading for the UI
#define BATTERY_PERIOD_ASLEEP_S 60
#define LOG_PERIOD_S            10      // health summary
#define LOG_PERIOD_ASLEEP_S     60
#define GPS_STALE_PERIODIC_MS   20000   // periodic mode: a fix every ~8 s; warn after 2 missed cycles

static int s_init_failures;

static bool report(const char *module, esp_err_t err)
{
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "INIT OK   %s", module);
        return true;
    }
    ESP_LOGE(TAG, "INIT FAIL %s: %s", module, esp_err_to_name(err));
    s_init_failures++;
    return false;
}

static esp_err_t init_nvs(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    return err;
}

// One line on the LC86G itself: power state, constellations (G GPS, R GLONASS,
// E Galileo, B BDS, Q QZSS; '-' off, '?' unknown), EASY progress and saves.
// DFS between 160 and 40 MHz plus automatic light sleep whenever no driver or
// task holds a PM lock. With a computer on the USB port, the
// CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION lock keeps the chip out of light sleep.
static void start_power_management(void)
{
#if CONFIG_PM_ENABLE
    const esp_pm_config_t pm = {
        .max_freq_mhz = 160,
        .min_freq_mhz = 40,
        .light_sleep_enable = true,
    };
    esp_err_t err = esp_pm_configure(&pm);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "pm: DFS 160/40 MHz, auto light sleep on");
    } else {
        ESP_LOGE(TAG, "pm: esp_pm_configure failed: %s", esp_err_to_name(err));
    }
#else
    ESP_LOGW(TAG, "pm: CONFIG_PM_ENABLE is off, running at full speed");
#endif
}

static void log_gnss_status(void)
{
    gps_config_status_t c;
    gps_config_get_status(&c);

    char sys[6] = "?????";
    if (c.constellations_known) {
        const char letters[] = "GREBQ";
        for (int i = 0; i < 5; i++) {
            sys[i] = c.constellations[i] ? letters[i] : '-';
        }
    }

    char easy[12] = "?";
    if (c.easy_known) {
        if (c.easy_enabled) {
            snprintf(easy, sizeof(easy), "on %dd", c.easy_days < 0 ? 0 : c.easy_days);
        } else {
            snprintf(easy, sizeof(easy), "off");
        }
    }

    char saved[32] = "never";
    if (c.last_save_age_s >= 0) {
        snprintf(saved, sizeof(saved), "%lld s ago", (long long)c.last_save_age_s);
    }

    char refresh[32] = "never";
    if (c.last_refresh_age_s >= 0) {
        snprintf(refresh, sizeof(refresh), "%lld s ago", (long long)c.last_refresh_age_s);
    }

    ESP_LOGI(TAG, "gnss %s | sys %s | easy %s | nav saves %lu (%lu failed), last %s | ref %s",
             gps_power_state_name(c.state), sys, easy, (unsigned long)c.nav_saves,
             (unsigned long)c.nav_save_failures, saved, refresh);
}

// One line on the barometer: altitude, where its calibration came from, the
// sea-level reference, and the temperature. Works without GPS.
static void log_baro_status(void)
{
    if (!bmp581_is_ready()) {
        ESP_LOGI(TAG, "baro n/a");
        return;
    }
    float alt_ft = nav_state_get_altitude_ft();
    float temp_c = nav_state_get_temperature_c();
    if (isnan(alt_ft)) {
        ESP_LOGI(TAG, "baro no reading");
        return;
    }
    ESP_LOGI(TAG, "baro %ld ft (cal %s, %.2f hPa) | %.1f hPa | %.1f C / %.1f F",
             lroundf(alt_ft), bmp581_cal_source_name(bmp581_get_cal_source()),
             bmp581_get_sea_level_hpa(), units_pa_to_hpa(nav_state_get_pressure_pa()),
             temp_c, units_c_to_f(temp_c));
}

static void log_status(bool battery_ok, const battery_status *b)
{
    log_gnss_status();
    log_baro_status();

    nav_snapshot_t nav;
    nav_state_get(&nav);
    gps_stats_t gs = gps_get_stats();

    char batt[48] = "n/a";
    if (battery_ok) {
        if (b->valid) {
            snprintf(batt, sizeof(batt), "%u%% %d mV%s", b->percentage, b->vbat_mv,
                     b->charging ? " (charging)" : "");
        } else {
            snprintf(batt, sizeof(batt), "read failed");
        }
    }

    if (!nav.has_gps) {
        ESP_LOGI(TAG, "batt %s | GPS: no data yet (rx %lu B, %lu ok, %lu bad) | trip %s",
                 batt, (unsigned long)gs.bytes_rx, (unsigned long)gs.sentences_ok,
                 (unsigned long)gs.sentences_bad_checksum,
                 journey_is_active() ? "REC" : "idle");
        return;
    }

    const gps_data_t *g = &nav.gps;
    // Barometer altitude taken with the fix, and the GPS's own (calibration input)
    char alt[40] = "n/a";
    if (!isnan(g->altitude_m)) {
        int len = snprintf(alt, sizeof(alt), "%ld ft", lroundf(units_m_to_ft(g->altitude_m)));
        if (!isnan(g->gps_alt_msl_m) && len > 0 && len < (int)sizeof(alt)) {
            snprintf(alt + len, sizeof(alt) - len, " (gps %ld ft)",
                     lroundf(units_m_to_ft(g->gps_alt_msl_m)));
        }
    }

    // Data older than a periodic cycle is not a current fix, whatever it says
    bool stale = nav.gps_age_ms > GPS_STALE_PERIODIC_MS;
    ESP_LOGI(TAG, "batt %s | fix %s q%u sats %u hdop %.1f | %.6f, %.6f | alt %s | %.1f mph | trip %s",
             batt, stale ? "stale" : (g->fix_valid ? "OK" : "--"), g->fix_quality, g->satellites_used, g->hdop,
             g->latitude, g->longitude, alt, g->speed_mph,
             journey_is_active() ? "REC" : "idle");

    // Old data is expected while the GNSS is parked or changing mode
    if (nav.gps_age_ms > GPS_STALE_PERIODIC_MS && gps_power_get_state() == GPS_POWER_PERIODIC) {
        ESP_LOGW(TAG, "GPS data is stale (%lld ms old)", (long long)nav.gps_age_ms);
    }
}

void app_main(void)
{
    start_power_management();
    ESP_LOGI(TAG, "SYNCC Locator starting");

    // Local time for the UI clock (the system clock itself runs in UTC)
    setenv("TZ", LOCAL_TIMEZONE, 1);
    tzset();

    // Core services and sensors
    report("nvs",         init_nvs());
    report("units",       units_init());                              // imperial / metric setting
    report("settings",    settings_init());                           // 12/24-hour clock
    bool power_ok   = report("board_power", board_power_init());     // backlight boost off
    bool battery_ok = report("battery",     battery_init());
    if (battery_ok) {
        power_off_check_wake();         // stays in deep sleep if still empty
    }
    report("bmp581",      bmp581_init());                             // also loads its saved calibration
    report("journey",     journey_manager_init());                   // mounts LittleFS "journeys"
    report("map_store",   map_store_init());                         // raw "maps" partition (never fails)
    report("encoder",     encoder_init());

    // nav_state must exist before the GPS task starts delivering fixes
    if (report("nav_state", nav_state_init())) {
        if (report("gps", gps_init(nav_state_on_gps))) {
            // Constellations, NMEA output, EASY, power modes, nav-data saves
            report("gps_config", gps_config_start());
        }
    }

    // Display + UI (the backlight needs the boost GPIO configured first)
    if (!power_ok) {
        ESP_LOGW(TAG, "board_power failed: the backlight may not turn on");
    }
    if (report("display", display_init())) {
        if (report("ui", ui_app_start())) {
            // Screen off after a minute without encoder input; encoder wakes it
            report("sleep_mode", sleep_mode_init());
        }
    }

    if (s_init_failures) {
        ESP_LOGW(TAG, "%d module(s) failed to initialize; see log above", s_init_failures);
    }
    ESP_LOGI(TAG, "Free heap: internal %u B, PSRAM %u B",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    // Task supervisor: from here the main loop must pass at least every
    // WATCHDOG_HW_TIMEOUT_MS, and every registered task must keep checking in
    report("watchdog", watchdog_start());

    // Service loop
    vTaskPrioritySet(NULL, 1);
    // Jobs run on elapsed time, so the cadence can change with sleep mode.
    // Half a pass of slack keeps tick jitter from pushing a job a pass late.
    battery_status batt = { 0 };
    bool was_asleep = false;
    int64_t last_batt_us = 0;
    bool batt_read = false;
    int cutoff_reads = 0;
    int64_t last_log_us = esp_timer_get_time();
    TickType_t last_wake = xTaskGetTickCount();
    for (;;) {
        bool asleep = sleep_mode_is_asleep();
        if (asleep != was_asleep) {
            was_asleep = asleep;
            last_wake = xTaskGetTickCount();    // new cadence starts now, no catch-up
        }
        int64_t pass_ms = asleep ? SERVICE_PERIOD_ASLEEP_MS : SERVICE_PERIOD_MS;
        int64_t slack_us = pass_ms * 1000 / 2;
        int64_t now = esp_timer_get_time();

        watchdog_service();                     // restarts if a task has hung
        nav_state_sample_baro();

        int64_t batt_period_us = (asleep ? BATTERY_PERIOD_ASLEEP_S : BATTERY_PERIOD_S) * 1000000LL;
        if (battery_ok && (!batt_read || now - last_batt_us >= batt_period_us - slack_us)) {
            batt = battery_read_percent();      // ~100 ms
            ui_app_set_battery(&batt);
            last_batt_us = now;
            batt_read = true;
            // Charging never counts (STAT is disabled for now: see battery.c)
            cutoff_reads = (batt.cutoff && !batt.charging) ? cutoff_reads + 1 : 0;
            if (cutoff_reads >= POWER_OFF_CUTOFF_READS) {
                power_off_low_battery(&batt);   // does not return
            }
        }
        int64_t log_period_us = (asleep ? LOG_PERIOD_ASLEEP_S : LOG_PERIOD_S) * 1000000LL;
        if (now - last_log_us >= log_period_us - slack_us) {
            log_status(battery_ok, &batt);
            last_log_us = now;
        }
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(pass_ms));
    }
}
