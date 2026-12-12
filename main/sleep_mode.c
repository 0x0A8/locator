// Sleep mode state machine (AWAKE <-> ASLEEP), see sleep_mode.h.
//
// The task checks once a second whether the inactivity timeout has passed.
// The encoder's wake callback notifies the task, which confirms the wake
// (confirm_wake) and does the whole wake sequence in task context.

#include "sleep_mode.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "encoder.h"
#include "display.h"
#include "gps_config.h"
#include "watchdog.h"

static const char *TAG = "sleep";

// The wake path renders a full LVGL frame on this task (display_sleep_exit ->
// lv_refr_now): same stack as the LVGL task
#define SLEEP_TASK_STACK    8192
#define SLEEP_TASK_PRIO     3
#define SLEEP_TICK_MS       1000
// After an encoder failure other than "a pin moved", wait a full timeout
// before trying again rather than retrying every second
#define SLEEP_RETRY_BACKOFF_US  ((int64_t)SLEEP_TIMEOUT_MS * 1000)
// Encoder sampling period while confirming a wake
#define SLEEP_WAKE_POLL_MS      5

// Shared state: set from other tasks (blocks), read by the LVGL timers
// (drop_input, ms_since_wake). All of it is static, so it is valid before
// sleep_mode_init().
static portMUX_TYPE  s_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t      s_blocks = SLEEP_BLOCK_BOOT;
static int64_t       s_unblocked_us;            // when the last block was cleared
static int64_t       s_wake_us = -1;            // last wake, -1 = none yet
static bool          s_swallow_done = true;     // nothing to swallow before the first wake
static volatile bool s_asleep;

static TaskHandle_t  s_task;
static int64_t       s_retry_after_us;          // task only

// Low-battery shutdown (sleep_mode_shutdown): requested by the caller, done by
// this task so the display is only ever driven from one task
static volatile bool s_shutdown_req;
static volatile bool s_shutdown_done;

/* ---------- Public state API (any task, any time) ---------- */

void sleep_mode_block(sleep_block_t reason, bool on)
{
    int64_t now = esp_timer_get_time();
    portENTER_CRITICAL(&s_mux);
    uint32_t before = s_blocks;
    if (on) {
        s_blocks |= (uint32_t)reason;
    } else {
        s_blocks &= ~(uint32_t)reason;
    }
    if (before != 0 && s_blocks == 0) {
        s_unblocked_us = now;                   // a full timeout from here
    }
    portEXIT_CRITICAL(&s_mux);
}

bool sleep_mode_is_asleep(void)
{
    return s_asleep;
}

bool sleep_mode_drop_input(void)
{
    portENTER_CRITICAL(&s_mux);
    int64_t wake = s_wake_us;
    bool done = s_swallow_done;
    portEXIT_CRITICAL(&s_mux);
    if (done || wake < 0) {
        return false;
    }

    int64_t now = esp_timer_get_time();
    bool drop;
    if (now - wake >= (int64_t)SLEEP_SWALLOW_MAX_MS * 1000) {
        drop = false;
    } else if (encoder_btn_pressed()) {
        drop = true;                            // a held wake press never becomes a click
    } else {
        drop = now - encoder_last_activity_us() < (int64_t)SLEEP_SWALLOW_QUIET_MS * 1000;
    }

    if (!drop) {
        portENTER_CRITICAL(&s_mux);
        if (s_wake_us == wake) {                // not superseded by a newer wake
            s_swallow_done = true;
        }
        portEXIT_CRITICAL(&s_mux);
    }
    return drop;
}

int64_t sleep_mode_ms_since_wake(void)
{
    portENTER_CRITICAL(&s_mux);
    int64_t wake = s_wake_us;
    portEXIT_CRITICAL(&s_mux);
    int64_t now = esp_timer_get_time();
    return (wake < 0 ? now : now - wake) / 1000;
}

/* ---------- Task ---------- */

// Encoder task context: just hand over to the sleep task
static void on_encoder_wake(void)
{
    TaskHandle_t t = s_task;
    if (t != NULL) {
        xTaskNotifyGive(t);
    }
}

static watchdog_id_t s_wdt = WATCHDOG_ID_NONE;  // task only

static bool sleep_due(int64_t now)
{
    if (now < s_retry_after_us) {
        return false;
    }
    portENTER_CRITICAL(&s_mux);
    uint32_t blocks = s_blocks;
    int64_t unblocked = s_unblocked_us;
    portEXIT_CRITICAL(&s_mux);
    if (blocks != 0 || encoder_btn_pressed()) {
        return false;
    }
    int64_t idle_since = encoder_last_activity_us();
    if (unblocked > idle_since) {
        idle_since = unblocked;
    }
    return now - idle_since >= (int64_t)SLEEP_TIMEOUT_MS * 1000;
}

static void enter_sleep(void)
{
    // Encoder first: if a pin is mid-change the attempt is abandoned before
    // the screen has gone dark, so an aborted try is invisible
    esp_err_t err = encoder_sleep_enter();
    if (err == ESP_ERR_NOT_FINISHED) {
        return;                                 // a pin moved; retry next tick
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "encoder cannot arm a wake (%s); staying awake", esp_err_to_name(err));
        s_retry_after_us = esp_timer_get_time() + SLEEP_RETRY_BACKOFF_US;
        return;
    }

    display_sleep_enter();                      // logs its own errors; carry on regardless
    gps_power_set_screen_awake(false);
    s_asleep = true;
    ESP_LOGI(TAG, "enter");
}

// Screen and GNSS on. The encoder is already running (confirm_wake).
// t0: when the wake started, for the log.
static void wake_up(int64_t t0)
{
    portENTER_CRITICAL(&s_mux);
    s_wake_us = esp_timer_get_time();           // starts the swallow window
    s_swallow_done = false;
    portEXIT_CRITICAL(&s_mux);

    display_sleep_exit();                       // first frame, then backlight
    gps_power_set_screen_awake(true);
    s_asleep = false;
    ESP_LOGI(TAG, "wake (%lld ms)", (long long)((esp_timer_get_time() - t0) / 1000));
}

static int count_moved(int base)
{
    int moved = encoder_get_count() - base;
    return moved < 0 ? -moved : moved;
}

static bool wake_confirmed(int base_count, uint32_t base_presses)
{
    return count_moved(base_count) >= SLEEP_WAKE_COUNTS
           || encoder_btn_pressed()
           || encoder_btn_press_count() != base_presses;
}

// An encoder pin woke the chip. Run the encoder with the screen still dark and
// wake fully only on a deliberate turn or a press (see sleep_mode.h);
// otherwise re-arm the encoder wake and stay asleep.
static void confirm_wake(void)
{
    const int64_t t0 = esp_timer_get_time();
    const TickType_t poll = pdMS_TO_TICKS(SLEEP_WAKE_POLL_MS) > 0
                            ? pdMS_TO_TICKS(SLEEP_WAKE_POLL_MS) : 1;

    for (;;) {
        watchdog_checkin(s_wdt);
        if (encoder_sleep_exit() != ESP_OK) {
            wake_up(t0);                        // can't watch the encoder: just wake
            return;
        }
        int base = encoder_get_count();
        uint32_t presses = encoder_btn_press_count();
        int64_t deadline = esp_timer_get_time() + (int64_t)SLEEP_WAKE_WINDOW_MS * 1000;

        bool confirmed = false;
        for (;;) {
            confirmed = wake_confirmed(base, presses);
            if (confirmed || esp_timer_get_time() >= deadline) {
                break;
            }
            vTaskDelay(poll);
        }
        if (confirmed) {
            wake_up(t0);
            return;
        }

        // Noise: back to sleep. The display and GNSS were never touched.
        int moved = count_moved(base);
        QueueHandle_t q = encoder_get_event_queue();
        if (q != NULL) {
            xQueueReset(q);                     // the UI is stopped: drop the noise steps
        }
        esp_err_t err = encoder_sleep_enter();
        if (err == ESP_OK) {
            ESP_LOGI(TAG, "wake ignored (%d count(s) in %d ms)", moved, SLEEP_WAKE_WINDOW_MS);
            return;
        }
        if (err != ESP_ERR_NOT_FINISHED) {
            // No wake source: staying dark could strand the device
            ESP_LOGW(TAG, "encoder cannot re-arm a wake (%s); waking", esp_err_to_name(err));
            wake_up(t0);
            return;
        }
        // A pin moved while re-arming: watch it again
    }
}

// Shutdown, on this task: screen dark and GNSS told the screen is off, and
// never woken again. If the device was asleep the encoder wake stays armed;
// power_off clears every wake source before deep sleep.
static void shutdown_display(void)
{
    if (!s_asleep) {
        display_sleep_enter();                  // logs its own errors
        s_asleep = true;
    }
    gps_power_set_screen_awake(false);
    ESP_LOGI(TAG, "shutdown: screen off");
    s_shutdown_done = true;
}

static void sleep_task(void *arg)
{
    (void)arg;
    s_wdt = watchdog_register("sleep", 30000);
    for (;;) {
        bool notified = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(SLEEP_TICK_MS)) > 0;
        watchdog_checkin(s_wdt);
        if (s_shutdown_req) {
            if (!s_shutdown_done) {
                shutdown_display();
            }
            continue;                           // wakes are ignored from now on
        }
        if (s_asleep) {
            if (notified) {
                confirm_wake();
            }
        } else if (sleep_due(esp_timer_get_time())) {
            enter_sleep();
        }
    }
}

esp_err_t sleep_mode_shutdown(uint32_t timeout_ms)
{
    sleep_mode_block(SLEEP_BLOCK_SHUTDOWN, true);
    s_shutdown_req = true;
    TaskHandle_t t = s_task;
    if (t == NULL) {
        return ESP_ERR_INVALID_STATE;           // no sleep task: caller handles the display
    }
    xTaskNotifyGive(t);
    int64_t deadline = esp_timer_get_time() + (int64_t)timeout_ms * 1000;
    while (!s_shutdown_done && esp_timer_get_time() < deadline) {
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return s_shutdown_done ? ESP_OK : ESP_ERR_TIMEOUT;
}

esp_err_t sleep_mode_init(void)
{
    if (s_task != NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    encoder_set_wake_callback(on_encoder_wake);
    if (xTaskCreate(sleep_task, "sleep", SLEEP_TASK_STACK, NULL, SLEEP_TASK_PRIO,
                    &s_task) != pdPASS) {
        encoder_set_wake_callback(NULL);
        return ESP_ERR_NO_MEM;
    }
    ESP_LOGI(TAG, "sleep after %d s without encoder input", SLEEP_TIMEOUT_MS / 1000);
    return ESP_OK;
}
