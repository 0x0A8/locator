#include "watchdog.h"

#include <string.h>
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_task_wdt.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "watchdog";

typedef struct {
    const char *name;
    uint32_t    max_ms;
    int64_t     last_us;        // last check-in (esp_timer: keeps counting in light sleep)
    bool        idle;
    bool        used;
} slot_t;

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static slot_t       s_slots[WATCHDOG_MAX_TASKS];
static bool         s_started;

// Survives a software restart (not a power cycle): which task the supervisor
// restarted for, logged at the next boot
#define RTC_MAGIC           0x57444F47u     // "WDOG"
#define RTC_NAME_LEN        16
static RTC_NOINIT_ATTR uint32_t s_rtc_magic;
static RTC_NOINIT_ATTR char     s_rtc_name[RTC_NAME_LEN];

watchdog_id_t watchdog_register(const char *name, uint32_t max_silence_ms)
{
    watchdog_id_t id = WATCHDOG_ID_NONE;
    taskENTER_CRITICAL(&s_mux);
    for (int i = 0; i < WATCHDOG_MAX_TASKS; i++) {
        if (!s_slots[i].used) {
            s_slots[i] = (slot_t){
                .name = name, .max_ms = max_silence_ms,
                .last_us = esp_timer_get_time(), .idle = false, .used = true,
            };
            id = i;
            break;
        }
    }
    taskEXIT_CRITICAL(&s_mux);
    if (id == WATCHDOG_ID_NONE) {
        ESP_LOGE(TAG, "no free slot for %s (WATCHDOG_MAX_TASKS)", name);
    } else {
        ESP_LOGI(TAG, "watching %s (%lu ms)", name, (unsigned long)max_silence_ms);
    }
    return id;
}

static bool valid(watchdog_id_t id)
{
    return id >= 0 && id < WATCHDOG_MAX_TASKS;
}

void watchdog_checkin(watchdog_id_t id)
{
    if (!valid(id)) {
        return;
    }
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_mux);
    s_slots[id].last_us = now;
    taskEXIT_CRITICAL(&s_mux);
}

void watchdog_set_idle(watchdog_id_t id, bool idle)
{
    if (!valid(id)) {
        return;
    }
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_mux);
    s_slots[id].idle = idle;
    s_slots[id].last_us = now;
    taskEXIT_CRITICAL(&s_mux);
}

static const char *reset_reason_name(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:   return "power-on";
    case ESP_RST_EXT:       return "external pin";
    case ESP_RST_SW:        return "software restart";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "interrupt watchdog";
    case ESP_RST_TASK_WDT:  return "task watchdog";
    case ESP_RST_WDT:       return "other watchdog";
    case ESP_RST_DEEPSLEEP: return "deep sleep wake";
    case ESP_RST_BROWNOUT:  return "brownout";
    case ESP_RST_USB:       return "USB";
    default:                return "other";
    }
}

esp_err_t watchdog_start(void)
{
    esp_reset_reason_t r = esp_reset_reason();
    bool hung_restart = (r == ESP_RST_SW && s_rtc_magic == RTC_MAGIC);
    if (hung_restart) {
        s_rtc_name[RTC_NAME_LEN - 1] = '\0';
        ESP_LOGW(TAG, "last reset: supervisor restart, task '%s' stopped responding", s_rtc_name);
    } else if (r == ESP_RST_PANIC || r == ESP_RST_INT_WDT || r == ESP_RST_TASK_WDT
               || r == ESP_RST_WDT || r == ESP_RST_BROWNOUT) {
        ESP_LOGW(TAG, "last reset: %s", reset_reason_name(r));
    } else {
        ESP_LOGI(TAG, "last reset: %s", reset_reason_name(r));
    }
    s_rtc_magic = 0;

    const esp_task_wdt_config_t cfg = {
        .timeout_ms     = WATCHDOG_HW_TIMEOUT_MS,
        .idle_core_mask = (1u << portNUM_PROCESSORS) - 1,   // still catch CPU starvation
        .trigger_panic  = true,                              // reset, not just a log line
    };
    esp_err_t err = esp_task_wdt_reconfigure(&cfg);
    if (err == ESP_ERR_INVALID_STATE) {         // TWDT not initialized at startup
        err = esp_task_wdt_init(&cfg);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "TWDT configuration failed: %s", esp_err_to_name(err));
        return err;
    }
    err = esp_task_wdt_add(NULL);
    if (err != ESP_OK && err != ESP_ERR_INVALID_ARG) {      // INVALID_ARG: already subscribed
        ESP_LOGE(TAG, "TWDT subscribe failed: %s", esp_err_to_name(err));
        return err;
    }
    // Deadlines start now: tasks registered early in boot may have waited on
    // module init (e.g. the display lock) without that being a hang
    int64_t now = esp_timer_get_time();
    taskENTER_CRITICAL(&s_mux);
    for (int i = 0; i < WATCHDOG_MAX_TASKS; i++) {
        s_slots[i].last_us = now;
    }
    s_started = true;
    taskEXIT_CRITICAL(&s_mux);
    ESP_LOGI(TAG, "started: TWDT %d ms, panic on timeout", WATCHDOG_HW_TIMEOUT_MS);
    return ESP_OK;
}

void watchdog_service(void)
{
    if (!s_started) {
        return;
    }
    int64_t now = esp_timer_get_time();
    const char *hung = NULL;
    int64_t silent_ms = 0;
    taskENTER_CRITICAL(&s_mux);
    for (int i = 0; i < WATCHDOG_MAX_TASKS; i++) {
        const slot_t *s = &s_slots[i];
        if (!s->used || s->idle) {
            continue;
        }
        int64_t ms = (now - s->last_us) / 1000;
        if (ms > (int64_t)s->max_ms) {
            hung = s->name;
            silent_ms = ms;
            break;
        }
    }
    taskEXIT_CRITICAL(&s_mux);

    if (hung == NULL) {
        esp_task_wdt_reset();
        return;
    }
    // Not fed from here on: if the restart below somehow stalls, the TWDT fires
    ESP_LOGE(TAG, "task '%s' silent for %lld ms: restarting", hung, (long long)silent_ms);
    strncpy(s_rtc_name, hung, RTC_NAME_LEN - 1);
    s_rtc_name[RTC_NAME_LEN - 1] = '\0';
    s_rtc_magic = RTC_MAGIC;
    vTaskDelay(pdMS_TO_TICKS(100));             // let the log drain
    esp_restart();
}
