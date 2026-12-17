// LC86G configuration, power policy and navigation-data saves.
// See gps_config.h for the overview.
//
// All $PAIR traffic goes through this module's task: commands are sent with
// gps_send_command() and the replies come back through the gps.c PAIR callback
// into s_resp_q. Command semantics follow the Quectel LC26G(AB)/LC76G/LC86G
// GNSS Protocol Specification V1.1, section 2.3:
//   $PAIR001,<id>,<result>   ACK: 0 ok, 1 processing, 2 send failed,
//                            3 unsupported, 4 parameter error, 5 busy
//   $PAIR002                 GNSS subsystem power on (last-resort wake only)
//   $PAIR062 / $PAIR063      set / get NMEA output rate per sentence type
//   $PAIR066 / $PAIR067      set (module reboots) / get constellation search mode
//   $PAIR080 / $PAIR081      set / get navigation mode (1 = fitness)
//   $PAIR382,1               lock out CPU sleep, so the module keeps listening
//                            in periodic sleep stages. Not saved: resend after
//                            every module reboot.
//   $PAIR490 / $PAIR491      EASY enable / status (days of prediction done)
//   $PAIR511                 save navigation data, RTC RAM -> flash
//   $PAIR513                 save settings, RTC RAM -> flash
//   $PAIR690                 periodic power saving mode (0 = off)
// $PAIR003 (GNSS power off) is deliberately never sent: after periodic mode it
// left this module deaf until a power cycle (bench round 1, phase F).
// The spec says to resend LC86G commands until $PAIR001 comes back.
//
// The fix rate stays at 1 Hz. Above 1 Hz the spec requires the GNSS to be
// off around $PAIR511/$PAIR513, which this module never does.

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#if CONFIG_PM_ENABLE
#include "esp_pm.h"
#endif
#include "gps.h"
#include "gps_config.h"
#include "watchdog.h"

static const char *TAG = "gps_cfg";

#define GPS_CFG_TASK_STACK          4096
#define GPS_CFG_TASK_PRIO           2

#define GPS_CFG_BOOT_QUIET_MS       3000    // no NMEA this long at boot: module parked (or asleep)
#define GPS_CFG_OUTPUT_WAIT_MS      6000    // wait for NMEA after a reboot or wake
#define GPS_CFG_REBOOT_SETTLE_MS    1500    // let the module go down after $PAIR066
#define GPS_CFG_ACK_TIMEOUT_MS      1000    // per attempt
#define GPS_CFG_BUSY_TIMEOUT_MS     3000    // after a "being processed" ACK (result 1)
#define GPS_CFG_CMD_RETRIES         5
#define GPS_CFG_PERIODIC_CMD_RETRIES 10     // $PAIR690: more than one full 15 s no-signal cycle
#define GPS_CFG_RETRY_PERIOD_MS     5000    // first retry of a failed mode change or wake
#define GPS_CFG_RETRY_MAX_MS        300000  // each further failure doubles the wait, up to this
#define GPS_CFG_MODE_FAIL_MAX       3       // failed mode changes in a row before NO_RESPONSE
#define GPS_CFG_SILENT_S            30      // no NMEA this long in a running mode: NO_RESPONSE
                                            // (more than two 5 s run + 5 s sleep cycles)
#define GPS_CFG_TICK_MS             1000
// pair_cmd checks in on every attempt, so the longest silence is one attempt
// or one NMEA wait (a few seconds); boot configuration alone can take over a minute
#define GPS_CFG_WATCHDOG_MS         60000

// Constellations: GPS + Galileo + QZSS (supported combination on the LC86G (LA))
#define GPS_CFG_CONSTELLATION_CMD   "PAIR066,1,0,1,0,1,0"

// Periodic mode ($PAIR690,<mode>,<run>,<sleep>,<no-signal run>,<no-signal sleep>).
// Run + sleep must stay <= 10 s with a signal (a fix at least every 10 s).
#define GPS_CFG_PERIODIC_MODE       2       // strict
// A 5 s run (not 3) records the settled fixes after each wake, not just the
// first ones, which are the least accurate.
#define GPS_CFG_RUN_S               5
#define GPS_CFG_SLEEP_S             5
#define GPS_CFG_NOSIG_RUN_S         10
#define GPS_CFG_NOSIG_SLEEP_S       5
// Parked: the same mode with a 3 s run per hour, woken on demand with $PAIR690,0
#define GPS_CFG_PARK_RUN_S          3
#define GPS_CFG_PARK_SLEEP_S        3600
// 1: keep $PAIR382,1 in effect in periodic mode (proven on the bench: the
// module answers commands in sleep stages). 0 would send $PAIR382,0 first.
#define GPS_CFG_PERIODIC_SLEEP_LOCK 1

// Ephemeris refresh: continuous 1 Hz for a window, then a $PAIR511 save.
// Every 30 min: periodic runs are too short to decode ephemeris, so this is
// how rising satellites become usable, and it keeps the saved navigation data
// (the next power-on's head start) recent.
#define GPS_CFG_REFRESH_WINDOW_S    60
#define GPS_CFG_REFRESH_PERIOD_S    1800
#define GPS_CFG_FRESH_FIX_MS        2000    // a valid fix this recent starts a due refresh
#define GPS_CFG_PARK_DEBOUNCE_MS    5000    // inputs must want PARKED this long first

// First fix of a power-on: search continuously for up to this long in total
// (time spent parked does not count), then fall back to periodic mode
#define GPS_CFG_ACQUIRE_MAX_S       600
// Boot hold: for this long after boot, until the first fix, ACQUIRING whatever
// the journey/screen inputs say (the device may sleep; the GNSS keeps
// searching). Counts toward ACQUIRE_MAX_S. Must stay below it.
#define GPS_CFG_BOOT_SEARCH_S       420
// A first fix found during the boot hold gets one REFRESH window even if
// nothing wants the GNSS, then parks. Slack covers retries of the mode change.
#define GPS_CFG_BOOT_REFRESH_SLACK_S 30
_Static_assert(GPS_CFG_BOOT_SEARCH_S < GPS_CFG_ACQUIRE_MAX_S,
               "boot hold must end inside the acquire budget");
// Outage: no valid fix for this long while an input wants the GNSS (parked
// time does not count) starts a new search with a fresh ACQUIRE_MAX_S budget,
// at most one search start per REACQUIRE_GAP_S
#define GPS_CFG_REACQUIRE_AFTER_S   300
#define GPS_CFG_REACQUIRE_GAP_S     1800

// Navigation mode ($PAIR080 / $PAIR081): 1 = fitness, tuned for walking and
// running speeds (< 5 m/s)
#define GPS_CFG_NAV_MODE            1

// Navigation data saves ($PAIR511). Each one writes the module's flash, so
// keep these well apart.
#define GPS_CFG_RUN_SAVE_PERIOD_S   1800    // while running: at most this often
#define GPS_CFG_PARK_SAVE_MIN_S     900     // when parking: skip if the last save is newer
#define GPS_CFG_EASY_POLL_S         300     // check EASY progress this often while running

#define PAIR_LINE_MAX               96

static TaskHandle_t  s_task;
static QueueHandle_t s_resp_q;
#if CONFIG_PM_ENABLE
static esp_pm_lock_handle_t s_cmd_lock;     // no light sleep while talking to the module
#endif

// Policy inputs (written by any task, read by the gps_config task)
static volatile bool s_in_journey;
static volatile bool s_in_screen_awake = true;
static volatile bool s_park_now;            // shutdown: park and stay parked
static volatile bool s_park_now_seen;       // the task has acted on s_park_now

static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;
static gps_config_status_t s_status = {
    .state = GPS_POWER_STARTING,
    .easy_days = -1,
    .last_save_age_s = -1,
    .last_refresh_age_s = -1,
};
static int64_t s_last_save_ms = -1;         // -1: no save this boot
static int64_t s_last_refresh_ms = -1;      // -1: no refresh finished this boot

// Task-private bookkeeping
typedef enum {
    MOD_CONTINUOUS,                         // module default: 1 Hz, no periodic mode
    MOD_PERIODIC,
    MOD_PARKED,
} module_mode_t;

static module_mode_t s_mod = MOD_CONTINUOUS;
static uint32_t s_fixes_at_save;            // gps fixes_valid count at the last save
static uint32_t s_fixes_seen;
static int64_t  s_last_valid_fix_ms = -1;
static int64_t  s_refresh_start_ms;
static int64_t  s_park_wanted_since_ms = -1;
static int64_t  s_last_easy_poll_ms;
static bool     s_easy_unsupported;
static bool     s_easy_advanced;            // EASY gained a day since the last save
static int64_t  s_next_attempt_ms;
static uint32_t s_retry_delay_ms = GPS_CFG_RETRY_PERIOD_MS;
static uint32_t s_mode_failures;            // failed mode changes in a row
static uint32_t s_wake_failures;
static bool     s_refresh_saved;            // this refresh window's $PAIR511 is done
static bool     s_park_now_tried;           // the one park attempt from NO_RESPONSE
static int64_t  s_acquire_entered_ms;       // last entry into ACQUIRING
static int64_t  s_acquire_used_ms;          // finished ACQUIRING time this search
static bool     s_acquire_search = true;    // a search is open: no fix since it began
static int64_t  s_acquire_search_ms;        // when it began (0: the power-on search)
static int64_t  s_outage_ms;                // time wanted with no valid fix
static int64_t  s_boot_refresh_until_ms;    // boot-hold fix: refresh even if unwanted until then
static bool     s_boot_hold_end_logged;
static int64_t  s_last_pass_ms;
static uint32_t s_nmea_seen;                // NMEA count at the last change
static int64_t  s_last_nmea_ms;             // when that count last moved (running modes)
static watchdog_id_t s_wd = WATCHDOG_ID_NONE;

/* ---------- Small helpers ---------- */

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

static void set_state(gps_power_state_t st)
{
    portENTER_CRITICAL(&s_lock);
    s_status.state = st;
    portEXIT_CRITICAL(&s_lock);
}

static gps_power_state_t get_state(void)
{
    portENTER_CRITICAL(&s_lock);
    gps_power_state_t st = s_status.state;
    portEXIT_CRITICAL(&s_lock);
    return st;
}

// Real NMEA only: $PAIR replies come even from a module whose GNSS is not
// running, so they don't count as output
static uint32_t valid_sentences(void)
{
    gps_stats_t s = gps_get_stats();
    return s.sentences_ok + s.sentences_unknown;
}

static bool is_running(gps_power_state_t st)
{
    return st == GPS_POWER_PERIODIC || st == GPS_POWER_REFRESH || st == GPS_POWER_ACQUIRING;
}

// Exponential backoff for failed mode changes and wakes
static void retry_later(void)
{
    s_next_attempt_ms = now_ms() + s_retry_delay_ms;
    s_retry_delay_ms = s_retry_delay_ms >= GPS_CFG_RETRY_MAX_MS / 2 ? GPS_CFG_RETRY_MAX_MS
                                                                   : s_retry_delay_ms * 2;
}

static void retry_reset(void)
{
    s_next_attempt_ms = 0;
    s_retry_delay_ms = GPS_CFG_RETRY_PERIOD_MS;
}

// Keeps the chip out of light sleep while a $PAIR exchange or an NMEA wait is
// in progress: a UART wakeup loses the first characters, which could be the
// ACK. Recursive (esp_pm locks count), so nested holds are fine.
static void cmd_lock_take(void)
{
#if CONFIG_PM_ENABLE
    if (s_cmd_lock != NULL) {
        esp_pm_lock_acquire(s_cmd_lock);
    }
#endif
}

static void cmd_lock_give(void)
{
#if CONFIG_PM_ENABLE
    if (s_cmd_lock != NULL) {
        esp_pm_lock_release(s_cmd_lock);
    }
#endif
}

// True once checksum-valid NMEA arrives within timeout_ms.
static bool wait_for_nmea(int timeout_ms)
{
    uint32_t start = valid_sentences();
    for (int waited = 0; waited < timeout_ms; waited += 100) {
        vTaskDelay(pdMS_TO_TICKS(100));
        if (valid_sentences() != start) {
            return true;
        }
    }
    return false;
}

// Runs in the GPS task: copy the line out and get back to reading the UART.
static void on_pair_line(const char *line)
{
    char buf[PAIR_LINE_MAX];
    snprintf(buf, sizeof(buf), "%s", line);
    xQueueSend(s_resp_q, buf, 0);
}

/* ---------- Command transport ---------- */

// Sends body (e.g. "PAIR382,1") and waits for its $PAIR001 ACK. If reply_tag is
// given (e.g. "PAIR067"), also waits for that query result and copies its
// fields (text after the tag, without checksum) into reply.
static esp_err_t pair_cmd_unlocked(const char *body, int tries, const char *reply_tag,
                                   char *reply, size_t reply_len)
{
    const int id = atoi(body + 4);              // "PAIRnnn..."
    const size_t tag_len = reply_tag ? strlen(reply_tag) : 0;
    char line[PAIR_LINE_MAX];

    for (int attempt = 0; attempt < tries; attempt++) {
        watchdog_checkin(s_wd);                 // retry runs (boot config) add up past a minute
        xQueueReset(s_resp_q);
        esp_err_t err = gps_send_command(body);
        if (err != ESP_OK) {
            return err;
        }

        int64_t deadline = now_ms() + GPS_CFG_ACK_TIMEOUT_MS;
        bool retry = false;
        while (!retry) {
            int64_t left = deadline - now_ms();
            if (left <= 0 || xQueueReceive(s_resp_q, line, pdMS_TO_TICKS(left)) != pdTRUE) {
                break;                          // timed out: send again
            }
            char *star = strchr(line, '*');
            if (star) {
                *star = '\0';
            }
            const char *b = line + 1;           // skip '$'

            int ack_id = -1, result = -1;
            if (sscanf(b, "PAIR001,%d,%d", &ack_id, &result) == 2) {
                if (ack_id != id) {
                    continue;
                }
                switch (result) {
                case 0:
                    if (reply_tag == NULL) {
                        return ESP_OK;
                    }
                    deadline = now_ms() + GPS_CFG_ACK_TIMEOUT_MS;   // query result follows
                    break;
                case 1:
                    deadline = now_ms() + GPS_CFG_BUSY_TIMEOUT_MS;
                    break;
                case 2:                         // send failed
                case 5:                         // MNL service busy
                    vTaskDelay(pdMS_TO_TICKS(200));
                    retry = true;
                    break;
                case 3:
                    ESP_LOGW(TAG, "$%s: not supported by this module", body);
                    return ESP_ERR_NOT_SUPPORTED;
                case 4:
                    ESP_LOGW(TAG, "$%s: parameter error", body);
                    return ESP_ERR_INVALID_ARG;
                default:
                    ESP_LOGW(TAG, "$%s: unexpected result %d", body, result);
                    return ESP_FAIL;
                }
                continue;
            }

            if (reply_tag && strncmp(b, reply_tag, tag_len) == 0) {
                const char *fields = b + tag_len;
                if (*fields == ',') {
                    fields++;
                }
                if (reply) {
                    snprintf(reply, reply_len, "%s", fields);
                }
                return ESP_OK;                  // the result implies the ACK
            }
        }
    }
    ESP_LOGW(TAG, "$%s: no answer after %d tries", body, tries);
    return ESP_ERR_TIMEOUT;
}

static esp_err_t pair_cmd(const char *body, int tries, const char *reply_tag,
                          char *reply, size_t reply_len)
{
    cmd_lock_take();
    esp_err_t err = pair_cmd_unlocked(body, tries, reply_tag, reply, reply_len);
    cmd_lock_give();
    return err;
}

static esp_err_t send_sleep_lock(void)
{
    return pair_cmd("PAIR382,1", GPS_CFG_CMD_RETRIES, NULL, NULL, 0);
}

static esp_err_t periodic_off(void)
{
    return pair_cmd("PAIR690,0", GPS_CFG_PERIODIC_CMD_RETRIES, NULL, NULL, 0);
}

// Sets periodic mode with the given run/sleep times (seconds)
static esp_err_t periodic_set(int run_s, int sleep_s, int nosig_run_s, int nosig_sleep_s)
{
    esp_err_t err = GPS_CFG_PERIODIC_SLEEP_LOCK ? send_sleep_lock()
                                                : pair_cmd("PAIR382,0", GPS_CFG_CMD_RETRIES,
                                                           NULL, NULL, 0);
    if (err != ESP_OK) {
        return err;
    }
    char body[80];
    snprintf(body, sizeof(body), "PAIR690,%d,%d,%d,%d,%d", GPS_CFG_PERIODIC_MODE,
             run_s, sleep_s, nosig_run_s, nosig_sleep_s);
    return pair_cmd(body, GPS_CFG_PERIODIC_CMD_RETRIES, NULL, NULL, 0);
}

/* ---------- Boot configuration ---------- */

static esp_err_t query_constellations(void)
{
    char r[48];
    esp_err_t err = pair_cmd("PAIR067", GPS_CFG_CMD_RETRIES, "PAIR067", r, sizeof(r));
    int v[5] = {0};
    if (err == ESP_OK && sscanf(r, "%d,%d,%d,%d,%d", &v[0], &v[1], &v[2], &v[3], &v[4]) != 5) {
        ESP_LOGW(TAG, "can't parse $PAIR067 reply \"%s\"", r);
        err = ESP_ERR_INVALID_RESPONSE;
    }

    portENTER_CRITICAL(&s_lock);
    s_status.constellations_known = (err == ESP_OK);
    if (err == ESP_OK) {
        for (int i = 0; i < 5; i++) {
            s_status.constellations[i] = v[i] != 0;     // QZSS may report any non-zero value
        }
        // Target: GPS + Galileo + QZSS, GLONASS and BDS off
        s_status.constellations_match = v[0] != 0 && v[1] == 0 && v[2] != 0
                                        && v[3] == 0 && v[4] != 0;
    }
    portEXIT_CRITICAL(&s_lock);

    if (err == ESP_OK) {
        ESP_LOGI(TAG, "constellations: GPS %d GLONASS %d Galileo %d BDS %d QZSS %d",
                 v[0] != 0, v[1] != 0, v[2] != 0, v[3] != 0, v[4] != 0);
    }
    return err;
}

static void configure_constellations(bool *settings_dirty)
{
    if (query_constellations() != ESP_OK || s_status.constellations_match) {
        return;
    }

    ESP_LOGI(TAG, "setting GPS + Galileo + QZSS (module will reboot)");
    // One try only: the module reboots on this command and may do so before
    // the ACK gets out. Resending would just reboot it again.
    esp_err_t err = pair_cmd(GPS_CFG_CONSTELLATION_CMD, 1, NULL, NULL, 0);
    if (err == ESP_ERR_NOT_SUPPORTED || err == ESP_ERR_INVALID_ARG) {
        return;
    }

    vTaskDelay(pdMS_TO_TICKS(GPS_CFG_REBOOT_SETTLE_MS));
    if (!wait_for_nmea(GPS_CFG_OUTPUT_WAIT_MS)) {
        ESP_LOGW(TAG, "no NMEA after the $PAIR066 reboot");
    }
    send_sleep_lock();                          // lost on reboot
    *settings_dirty = true;

    if (query_constellations() == ESP_OK && !s_status.constellations_match) {
        ESP_LOGW(TAG, "module did not accept the GPS + Galileo + QZSS setting");
    }
}

// Only RMC (type 4) and GGA (type 0) are decoded; everything else just keeps
// the UART (and the ESP) busy.
static void configure_nmea_output(bool *settings_dirty)
{
    static const int off_types[] = { 1, 2, 3, 5, 6, 7, 8, 9 };  // GLL GSA GSV VTG ZDA GRS GST GNS
    static const int on_types[]  = { 0, 4 };                    // GGA RMC
    char q[32], r[16], body[40];
    int changed = 0;

    for (int pass = 0; pass < 2; pass++) {
        const int *types = pass == 0 ? off_types : on_types;
        int count = pass == 0 ? (int)(sizeof(off_types) / sizeof(off_types[0]))
                              : (int)(sizeof(on_types) / sizeof(on_types[0]));
        int want = pass == 0 ? 0 : 1;
        for (int i = 0; i < count; i++) {
            snprintf(q, sizeof(q), "PAIR063,%d", types[i]);
            int type = -1, rate = -1;
            if (pair_cmd(q, GPS_CFG_CMD_RETRIES, "PAIR063", r, sizeof(r)) != ESP_OK
                || sscanf(r, "%d,%d", &type, &rate) != 2) {
                continue;                       // unsupported type or no answer: leave it
            }
            if (rate == want) {
                continue;
            }
            snprintf(body, sizeof(body), "PAIR062,%d,%d", types[i], want);
            if (pair_cmd(body, GPS_CFG_CMD_RETRIES, NULL, NULL, 0) == ESP_OK) {
                changed++;
            }
        }
    }
    if (changed) {
        ESP_LOGI(TAG, "NMEA output set to RMC + GGA only (%d change(s))", changed);
        *settings_dirty = true;
    }
}

static esp_err_t query_easy(int *days_out)
{
    char r[16];
    esp_err_t err = pair_cmd("PAIR491", GPS_CFG_CMD_RETRIES, "PAIR491", r, sizeof(r));
    if (err == ESP_ERR_NOT_SUPPORTED) {
        s_easy_unsupported = true;              // don't ask again
    }
    int enabled = 0, days = -1;
    // "<Enabled>,<Status>", or just "0" when EASY is disabled
    if (err == ESP_OK && sscanf(r, "%d,%d", &enabled, &days) < 1) {
        ESP_LOGW(TAG, "can't parse $PAIR491 reply \"%s\"", r);
        err = ESP_ERR_INVALID_RESPONSE;
    }
    if (!enabled) {
        days = -1;
    }

    portENTER_CRITICAL(&s_lock);
    s_status.easy_known = (err == ESP_OK);
    if (err == ESP_OK) {
        s_status.easy_enabled = enabled != 0;
        s_status.easy_days = (int8_t)days;
    }
    portEXIT_CRITICAL(&s_lock);

    if (days_out) {
        *days_out = (err == ESP_OK) ? days : -1;
    }
    return err;
}

static void configure_easy(bool *settings_dirty)
{
    if (query_easy(NULL) != ESP_OK) {
        return;
    }
    if (s_status.easy_enabled) {
        ESP_LOGI(TAG, "EASY on, %d day(s) of prediction ready", s_status.easy_days);
        return;
    }

    ESP_LOGI(TAG, "enabling EASY");
    if (pair_cmd("PAIR490,1", GPS_CFG_CMD_RETRIES, NULL, NULL, 0) == ESP_OK) {
        *settings_dirty = true;
    }
    if (query_easy(NULL) == ESP_OK && !s_status.easy_enabled) {
        ESP_LOGW(TAG, "module did not accept EASY enable");
    }
}

static void configure_nav_mode(bool *settings_dirty)
{
    char r[16], body[24];
    int mode = -1;
    bool known = pair_cmd("PAIR081", GPS_CFG_CMD_RETRIES, "PAIR081", r, sizeof(r)) == ESP_OK
                 && sscanf(r, "%d", &mode) == 1;
    if (known && mode == GPS_CFG_NAV_MODE) {
        ESP_LOGI(TAG, "navigation mode %d", mode);
        return;
    }

    snprintf(body, sizeof(body), "PAIR080,%d", GPS_CFG_NAV_MODE);
    if (pair_cmd(body, GPS_CFG_CMD_RETRIES, NULL, NULL, 0) != ESP_OK) {
        return;                                 // already logged; keep the module default
    }
    ESP_LOGI(TAG, "navigation mode set to %d (was %d)", GPS_CFG_NAV_MODE, mode);
    // Save only when the query can confirm it next boot. Otherwise the set is
    // simply resent every boot, rather than writing the module's flash each time.
    if (known) {
        *settings_dirty = true;
    }
}

static void configure_module(void)
{
    // Periodic/parked settings survive an ESP restart (the module stays
    // powered): start from the module's continuous mode.
    if (periodic_off() == ESP_OK) {
        s_mod = MOD_CONTINUOUS;
    }
    if (send_sleep_lock() != ESP_OK) {
        ESP_LOGW(TAG, "$PAIR382 not acknowledged");
    }

    bool dirty = false;
    configure_constellations(&dirty);
    configure_nmea_output(&dirty);
    configure_easy(&dirty);
    configure_nav_mode(&dirty);

    // V_BCKP is on the switched rail: without this the settings above last
    // only until the next power-off.
    if (dirty) {
        if (pair_cmd("PAIR513", GPS_CFG_CMD_RETRIES, NULL, NULL, 0) == ESP_OK) {
            ESP_LOGI(TAG, "settings saved to module flash");
        } else {
            ESP_LOGW(TAG, "settings save ($PAIR513) failed; they will be lost at power-off");
        }
    }

    portENTER_CRITICAL(&s_lock);
    s_status.config_done = true;
    portEXIT_CRITICAL(&s_lock);
}

/* ---------- Navigation data saves ---------- */

static bool has_unsaved_fix(void)
{
    return gps_get_stats().fixes_valid != s_fixes_at_save;
}

static esp_err_t save_nav_data(const char *reason)
{
    uint32_t fixes = gps_get_stats().fixes_valid;
    esp_err_t err = pair_cmd("PAIR511", GPS_CFG_CMD_RETRIES, NULL, NULL, 0);

    portENTER_CRITICAL(&s_lock);
    if (err == ESP_OK) {
        s_status.nav_saves++;
        s_last_save_ms = now_ms();
    } else {
        s_status.nav_save_failures++;
    }
    portEXIT_CRITICAL(&s_lock);

    if (err == ESP_OK) {
        s_fixes_at_save = fixes;
        s_easy_advanced = false;
        ESP_LOGI(TAG, "navigation data saved to module flash (%s)", reason);
    } else {
        ESP_LOGW(TAG, "navigation data save failed (%s): %s", reason, esp_err_to_name(err));
    }
    return err;
}

static int64_t since_last_save_s(int64_t now)
{
    return s_last_save_ms < 0 ? -1 : (now - s_last_save_ms) / 1000;
}

// While the GNSS runs (PERIODIC or REFRESH): EASY progress and a periodic save.
static void run_housekeeping(int64_t now)
{
    if (!s_easy_unsupported && now - s_last_easy_poll_ms >= GPS_CFG_EASY_POLL_S * 1000LL) {
        s_last_easy_poll_ms = now;
        int8_t before = s_status.easy_days;
        int days;
        if (query_easy(&days) == ESP_OK && days > before && before >= 0) {
            ESP_LOGI(TAG, "EASY prediction now covers %d day(s)", days);
            s_easy_advanced = true;
        }
    }

    if (s_last_save_ms < 0 || !has_unsaved_fix()) {
        return;                                 // the first save comes from a refresh
    }
    int64_t age = since_last_save_s(now);
    if (age >= GPS_CFG_RUN_SAVE_PERIOD_S) {
        save_nav_data("periodic");
    } else if (s_easy_advanced) {
        save_nav_data("EASY progress");
    }
}

/* ---------- Mode changes ---------- */

// Wakes a module that sends nothing: parked (or in a periodic sleep stage), or
// as a last resort, powered off by an older firmware's $PAIR003.
static esp_err_t do_wake_unlocked(void)
{
    set_state(GPS_POWER_TRANSITIONING);

    esp_err_t err = periodic_off();
    bool nmea = (err == ESP_OK) && wait_for_nmea(GPS_CFG_OUTPUT_WAIT_MS);
    if (!nmea) {
        err = pair_cmd("PAIR002", GPS_CFG_CMD_RETRIES, NULL, NULL, 0);
        nmea = (err == ESP_OK) && wait_for_nmea(GPS_CFG_OUTPUT_WAIT_MS);
    }
    if (!nmea) {
        s_wake_failures++;
        if (s_wake_failures % 6 == 1) {
            ESP_LOGE(TAG, "GNSS not answering (%lu tries). If it stays silent, power-cycle "
                     "the device.", (unsigned long)s_wake_failures);
        }
        set_state(GPS_POWER_NO_RESPONSE);
        return err == ESP_OK ? ESP_ERR_TIMEOUT : err;
    }
    s_wake_failures = 0;
    s_mod = MOD_CONTINUOUS;
    ESP_LOGI(TAG, "GNSS awake");
    send_sleep_lock();                          // may not survive a module restart
    if (!s_status.config_done) {
        configure_module();
    }
    return ESP_OK;
}

static esp_err_t do_wake(void)
{
    cmd_lock_take();
    esp_err_t err = do_wake_unlocked();
    cmd_lock_give();
    return err;
}

// Pure policy: which mode the inputs ask for right now.
static gps_power_state_t desired_mode(gps_power_state_t cur, bool journey, bool screen,
                                      bool acquiring, bool boot_hold, bool boot_refresh,
                                      bool refresh_due, bool have_fresh_fix,
                                      int64_t refresh_elapsed_ms, int64_t park_wanted_ms)
{
    if (boot_hold && acquiring) {
        return GPS_POWER_ACQUIRING;             // first minutes of a power-on: search regardless
    }
    if (journey || screen) {
        if (acquiring) {
            return GPS_POWER_ACQUIRING;         // first fix of a power-on, or an outage
        }
        if (cur == GPS_POWER_REFRESH && refresh_elapsed_ms < GPS_CFG_REFRESH_WINDOW_S * 1000LL) {
            return GPS_POWER_REFRESH;           // finish the window
        }
        if (refresh_due && have_fresh_fix && cur != GPS_POWER_REFRESH) {
            return GPS_POWER_REFRESH;
        }
        return GPS_POWER_PERIODIC;
    }
    if (boot_refresh
        && (cur != GPS_POWER_REFRESH || refresh_elapsed_ms < GPS_CFG_REFRESH_WINDOW_S * 1000LL)) {
        // The boot hold found a fix with nothing else wanting the GNSS: one
        // full refresh window for ephemeris, then park (with its save)
        return GPS_POWER_REFRESH;
    }
    if (park_wanted_ms >= GPS_CFG_PARK_DEBOUNCE_MS) {
        return GPS_POWER_PARKED;
    }
    // Inside the debounce: stay put (a running refresh keeps running)
    return cur == GPS_POWER_TRANSITIONING ? GPS_POWER_PERIODIC : cur;
}

// Carries out cur -> want. Returns ESP_OK once the module is in `want`.
static esp_err_t apply_mode_unlocked(gps_power_state_t cur, gps_power_state_t want, int64_t now)
{
    esp_err_t err = ESP_OK;
    set_state(GPS_POWER_TRANSITIONING);

    switch (want) {
    case GPS_POWER_PERIODIC:
        if (cur == GPS_POWER_REFRESH && !s_refresh_saved) {
            // Window finished (an abandoned window never gets here: it parks).
            // Once per window: a retry after a failed change must not write
            // the module's flash again.
            s_refresh_saved = true;
            save_nav_data("refresh");
            s_last_refresh_ms = now_ms();
        }
        if (s_mod == MOD_PARKED) {
            err = periodic_off();
            if (err == ESP_OK && !wait_for_nmea(GPS_CFG_OUTPUT_WAIT_MS)) {
                err = ESP_ERR_TIMEOUT;
            }
            if (err != ESP_OK) {
                break;
            }
            s_mod = MOD_CONTINUOUS;
        }
        err = periodic_set(GPS_CFG_RUN_S, GPS_CFG_SLEEP_S,
                           GPS_CFG_NOSIG_RUN_S, GPS_CFG_NOSIG_SLEEP_S);
        if (err == ESP_OK) {
            s_mod = MOD_PERIODIC;
        }
        break;

    case GPS_POWER_REFRESH:
        err = periodic_off();
        if (err == ESP_OK) {
            s_mod = MOD_CONTINUOUS;
            s_refresh_start_ms = now;
            s_refresh_saved = false;
        }
        break;

    case GPS_POWER_ACQUIRING:
        err = periodic_off();
        if (err == ESP_OK && s_mod == MOD_PARKED && !wait_for_nmea(GPS_CFG_OUTPUT_WAIT_MS)) {
            err = ESP_ERR_TIMEOUT;              // unparking: output must come back
        }
        if (err == ESP_OK) {
            s_mod = MOD_CONTINUOUS;
            s_acquire_entered_ms = now_ms();
        }
        break;

    case GPS_POWER_PARKED:
        if (cur == GPS_POWER_REFRESH) {
            if (now - s_refresh_start_ms >= GPS_CFG_REFRESH_WINDOW_S * 1000LL) {
                // Finished window (the boot-hold refresh parks straight after
                // it). Once per window, and no flash write in a shutdown.
                if (!s_refresh_saved && !s_park_now) {
                    s_refresh_saved = true;
                    save_nav_data("refresh");
                    s_last_refresh_ms = now_ms();
                }
            } else {
                ESP_LOGI(TAG, "refresh window abandoned (screen asleep, no journey)");
            }
        }
        err = periodic_set(GPS_CFG_PARK_RUN_S, GPS_CFG_PARK_SLEEP_S,
                           GPS_CFG_PARK_RUN_S, GPS_CFG_PARK_SLEEP_S);
        if (err == ESP_OK) {
            s_mod = MOD_PARKED;
            int64_t age = since_last_save_s(now_ms());
            if (!s_park_now && has_unsaved_fix()    // shutdown: no time for a flash write
                && (age < 0 || age >= GPS_CFG_PARK_SAVE_MIN_S || s_easy_advanced)) {
                save_nav_data("parking");
            }
        }
        break;

    default:
        err = ESP_ERR_INVALID_ARG;
        break;
    }

    if (err == ESP_OK) {
        if (cur == GPS_POWER_REFRESH) {
            s_boot_refresh_until_ms = 0;        // the boot-hold refresh is over, done or not
        }
        if (cur == GPS_POWER_ACQUIRING) {
            s_acquire_used_ms += now_ms() - s_acquire_entered_ms;
            if (want == GPS_POWER_PERIODIC && s_acquire_search) {
                ESP_LOGW(TAG, "no fix after %d s of continuous search; periodic mode until a "
                         "fix or the next search", GPS_CFG_ACQUIRE_MAX_S);
            }
        }
        set_state(want);
        ESP_LOGI(TAG, "mode %s -> %s (journey=%d screen=%d)", gps_power_state_name(cur),
                 gps_power_state_name(want), s_in_journey, s_in_screen_awake);
    } else {
        ESP_LOGW(TAG, "mode %s -> %s failed: %s", gps_power_state_name(cur),
                 gps_power_state_name(want), esp_err_to_name(err));
        set_state(cur);
    }
    return err;
}

// Held across the whole change, including the NMEA wait when unparking
static esp_err_t apply_mode(gps_power_state_t cur, gps_power_state_t want, int64_t now)
{
    cmd_lock_take();
    esp_err_t err = apply_mode_unlocked(cur, want, now);
    cmd_lock_give();
    return err;
}

// Hands a module that stopped answering or outputting to the wake/recovery path
static void go_no_response(gps_power_state_t cur)
{
    if (cur == GPS_POWER_ACQUIRING) {
        s_acquire_used_ms += now_ms() - s_acquire_entered_ms;   // keep the budget honest
    }
    s_mode_failures = 0;                        // a fresh run of tries after the next wake
    set_state(GPS_POWER_NO_RESPONSE);
}

/* ---------- Task ---------- */

static void gps_config_task(void *arg)
{
    gps_power_state_t cur;
    s_wd = watchdog_register("gps_cfg", GPS_CFG_WATCHDOG_MS);
    cmd_lock_take();                            // boot listen + configuration
    if (wait_for_nmea(GPS_CFG_BOOT_QUIET_MS)) {
        configure_module();
        cur = GPS_POWER_TRANSITIONING;          // continuous: the loop picks the mode
    } else {
        // Most likely the ESP restarted while the GNSS was parked
        ESP_LOGW(TAG, "no NMEA from the module at boot; trying to wake it");
        cur = GPS_POWER_NO_RESPONSE;
    }
    cmd_lock_give();
    set_state(cur);
    s_fixes_seen = gps_get_stats().fixes_valid;
    s_last_easy_poll_ms = now_ms();
    s_last_pass_ms = now_ms();

    for (;;) {
        watchdog_checkin(s_wd);
        bool kicked = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(GPS_CFG_TICK_MS)) > 0;
        int64_t now = now_ms();
        cur = get_state();

        // Shutdown park overrides everything: no debounce, no save, no backoff
        if (s_park_now) {
            s_park_now_seen = true;
            if (cur == GPS_POWER_NO_RESPONSE) {
                if (!s_park_now_tried) {        // it may still hear commands: try once
                    s_park_now_tried = true;
                    apply_mode(cur, GPS_POWER_PARKED, now);
                }
            } else if (cur != GPS_POWER_PARKED) {
                apply_mode(cur, GPS_POWER_PARKED, now);
            }
            continue;
        }

        bool journey = s_in_journey;
        bool screen = s_in_screen_awake;
        bool wanted = journey || screen;

        uint32_t fixes = gps_get_stats().fixes_valid;
        if (fixes != s_fixes_seen) {
            if (s_acquire_search && now < GPS_CFG_BOOT_SEARCH_S * 1000LL) {
                ESP_LOGI(TAG, "first fix after %lld s of boot search", (long long)(now / 1000));
                s_boot_refresh_until_ms = now + (GPS_CFG_REFRESH_WINDOW_S
                                                 + GPS_CFG_BOOT_REFRESH_SLACK_S) * 1000LL;
            }
            s_boot_hold_end_logged = true;      // a later outage search is not the boot hold
            s_fixes_seen = fixes;
            s_last_valid_fix_ms = now;
            s_acquire_search = false;
            s_outage_ms = 0;
        } else if (wanted) {
            s_outage_ms += now - s_last_pass_ms;
        }
        s_last_pass_ms = now;

        // Boot hold: no fix yet and still inside the first BOOT_SEARCH_S of
        // uptime. Only the power-on search can be open this early: a new
        // search needs REACQUIRE_GAP_S since the last one began.
        bool boot_hold = s_acquire_search && now < GPS_CFG_BOOT_SEARCH_S * 1000LL;
        if (s_acquire_search && !boot_hold && !s_boot_hold_end_logged) {
            s_boot_hold_end_logged = true;
            ESP_LOGW(TAG, "no fix in first %d s; normal power policy", GPS_CFG_BOOT_SEARCH_S);
        }
        bool boot_refresh = now < s_boot_refresh_until_ms;
        bool gnss_wanted = wanted || boot_hold || boot_refresh;

        // Silence clock: runs only in a running mode
        uint32_t nmea = valid_sentences();
        if (nmea != s_nmea_seen || !is_running(cur)) {
            s_nmea_seen = nmea;
            s_last_nmea_ms = now;
        }

        if (cur == GPS_POWER_NO_RESPONSE) {
            // Nothing needs the GNSS while neither input is set (and no boot
            // hold or boot refresh): an input change kicks the task and the
            // wake runs then
            if (gnss_wanted && (kicked || now >= s_next_attempt_ms)) {
                if (do_wake() == ESP_OK) {
                    set_state(GPS_POWER_TRANSITIONING);
                    // Mode change right away; the backoff delay itself only
                    // resets once a mode change works
                    s_next_attempt_ms = 0;
                } else {
                    retry_later();
                }
            }
            continue;
        }

        if (is_running(cur) && now - s_last_nmea_ms >= GPS_CFG_SILENT_S * 1000LL) {
            ESP_LOGW(TAG, "no NMEA for %d s in %s; module silent", GPS_CFG_SILENT_S,
                     gps_power_state_name(cur));
            go_no_response(cur);
            s_next_attempt_ms = 0;
            continue;
        }

        if (wanted) {
            s_park_wanted_since_ms = -1;
        } else if (s_park_wanted_since_ms < 0) {
            s_park_wanted_since_ms = now;
        }

        bool refresh_due = s_last_refresh_ms < 0
                           || now - s_last_refresh_ms >= GPS_CFG_REFRESH_PERIOD_S * 1000LL;
        bool fresh_fix = s_last_valid_fix_ms >= 0
                         && now - s_last_valid_fix_ms <= GPS_CFG_FRESH_FIX_MS;
        int64_t park_wanted = s_park_wanted_since_ms < 0 ? 0 : now - s_park_wanted_since_ms;
        int64_t acquire_ms = s_acquire_used_ms
                             + (cur == GPS_POWER_ACQUIRING ? now - s_acquire_entered_ms : 0);
        bool acquiring = s_acquire_search && acquire_ms < GPS_CFG_ACQUIRE_MAX_S * 1000LL;
        if (!acquiring && wanted && cur != GPS_POWER_ACQUIRING
            && s_outage_ms >= GPS_CFG_REACQUIRE_AFTER_S * 1000LL
            && now - s_acquire_search_ms >= GPS_CFG_REACQUIRE_GAP_S * 1000LL) {
            ESP_LOGW(TAG, "no fix for %lld s; continuous search again (up to %d s)",
                     (long long)(s_outage_ms / 1000), GPS_CFG_ACQUIRE_MAX_S);
            s_acquire_search = true;
            s_acquire_search_ms = now;
            s_acquire_used_ms = 0;
            acquiring = true;
        }

        gps_power_state_t want = desired_mode(cur, journey, screen, acquiring, boot_hold,
                                              boot_refresh, refresh_due, fresh_fix,
                                              now - s_refresh_start_ms, park_wanted);
        if (want != cur) {
            if (kicked || now >= s_next_attempt_ms) {
                if (apply_mode(cur, want, now) == ESP_OK) {
                    retry_reset();
                    s_mode_failures = 0;
                } else {
                    retry_later();
                    if (++s_mode_failures >= GPS_CFG_MODE_FAIL_MAX) {
                        ESP_LOGW(TAG, "%d mode changes failed in a row; recovering the module",
                                 GPS_CFG_MODE_FAIL_MAX);
                        go_no_response(cur);
                    }
                }
                s_last_nmea_ms = now_ms();      // the silence clock starts after the change
            }
            continue;
        }
        if (cur == GPS_POWER_PERIODIC || cur == GPS_POWER_REFRESH) {
            run_housekeeping(now);
        }
    }
}

/* ---------- Public API ---------- */

esp_err_t gps_config_start(void)
{
    if (s_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    s_resp_q = xQueueCreate(8, PAIR_LINE_MAX);
    if (s_resp_q == NULL) {
        return ESP_ERR_NO_MEM;
    }
    gps_set_pair_callback(on_pair_line);
#if CONFIG_PM_ENABLE
    if (s_cmd_lock == NULL
        && esp_pm_lock_create(ESP_PM_NO_LIGHT_SLEEP, 0, "gps_cmd", &s_cmd_lock) != ESP_OK) {
        ESP_LOGW(TAG, "gps_cmd PM lock unavailable; $PAIR replies may be cut by light sleep");
        s_cmd_lock = NULL;
    }
#endif

    if (xTaskCreate(gps_config_task, "gps_cfg", GPS_CFG_TASK_STACK, NULL,
                    GPS_CFG_TASK_PRIO, &s_task) != pdPASS) {
        gps_set_pair_callback(NULL);
        vQueueDelete(s_resp_q);
        s_resp_q = NULL;
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

static void kick_task(void)
{
    TaskHandle_t t = s_task;
    if (t != NULL) {
        xTaskNotifyGive(t);
    }
}

void gps_power_set_journey(bool recording)
{
    s_in_journey = recording;
    kick_task();
}

void gps_power_set_screen_awake(bool awake)
{
    s_in_screen_awake = awake;
    kick_task();
}

esp_err_t gps_power_park_now(uint32_t timeout_ms)
{
    TaskHandle_t t = s_task;
    if (t == NULL || xTaskGetCurrentTaskHandle() == t) {
        return ESP_ERR_INVALID_STATE;           // the task would wait on itself
    }
    s_park_now = true;
    kick_task();

    // PARKED only counts once the task has seen the request: a change it
    // started before (e.g. unparking) must not be mistaken for the park
    int64_t deadline = now_ms() + timeout_ms;
    while (!s_park_now_seen || get_state() != GPS_POWER_PARKED) {
        if (now_ms() >= deadline) {
            return ESP_ERR_TIMEOUT;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return ESP_OK;
}

gps_power_state_t gps_power_get_state(void)
{
    return get_state();
}

const char *gps_power_state_name(gps_power_state_t state)
{
    switch (state) {
    case GPS_POWER_STARTING:      return "STARTING";
    case GPS_POWER_PERIODIC:      return "PERIODIC";
    case GPS_POWER_REFRESH:       return "REFRESH";
    case GPS_POWER_ACQUIRING:     return "ACQUIRING";
    case GPS_POWER_PARKED:        return "PARKED";
    case GPS_POWER_TRANSITIONING: return "TRANSITION";
    case GPS_POWER_NO_RESPONSE:   return "NO RESPONSE";
    default:                      return "?";
    }
}

void gps_config_get_status(gps_config_status_t *out)
{
    if (out == NULL) {
        return;
    }
    int64_t now = now_ms();
    portENTER_CRITICAL(&s_lock);
    *out = s_status;
    out->last_save_age_s = s_last_save_ms < 0 ? -1 : (now - s_last_save_ms) / 1000;
    out->refresh_done = s_last_refresh_ms >= 0;
    out->last_refresh_age_s = s_last_refresh_ms < 0 ? -1 : (now - s_last_refresh_ms) / 1000;
    portEXIT_CRITICAL(&s_lock);
}
