// Rotary encoder: hardware quadrature decoding with the PCNT peripheral plus a
// debounced push switch. A 2 ms poll task timestamps each detent, runs it
// through the velocity gesture detector (encoder_gesture.c) and posts the
// classified encoder_event_t events for the UI. All of this runs in the
// encoder task: it never blocks and does not depend on LVGL rendering.

#include "encoder.h"

#include "esp_log.h"
#include "esp_check.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/pulse_cnt.h"
#include "driver/gpio.h"
#include "esp_sleep.h"
#include "watchdog.h"

static const char *TAG = "encoder";

#define ENC_A_GPIO          47
#define ENC_B_GPIO          48
#define ENC_SW_GPIO         13

#define PCNT_HIGH_LIMIT     1000
#define PCNT_LOW_LIMIT      (-1000)
#define GLITCH_FILTER_NS    1000

// 2 ms polling keeps detent timestamps within ~6% at the 30 det/s fast
// threshold (needs CONFIG_FREERTOS_HZ=1000; at 100 Hz the delay rounds up to 10 ms).
#define POLL_PERIOD_MS      2
#define DEBOUNCE_MS         30          // stable time before a button change is accepted
#define DEBOUNCE_SAMPLES    ((DEBOUNCE_MS + POLL_PERIOD_MS - 1) / POLL_PERIOD_MS)
#define EVENT_QUEUE_LEN     16
#define PARK_TIMEOUT_MS     100         // the poll task parks within one poll period

// Task notification bits while parked
#define NOTIFY_WAKE         (1u << 0)   // a GPIO wake interrupt fired
#define NOTIFY_RESUME       (1u << 1)   // encoder_sleep_exit(): go back to polling

static const gpio_num_t s_pins[] = { ENC_A_GPIO, ENC_B_GPIO, ENC_SW_GPIO };
#define PIN_COUNT           (sizeof(s_pins) / sizeof(s_pins[0]))

static pcnt_unit_handle_t s_unit;
static QueueHandle_t      s_events;
static volatile bool      s_btn_pressed;
static volatile uint32_t  s_btn_presses;
static int                s_detent_offset;  // subtracted on encoder_reset()

// Gesture detector (owned by the poll task) and its pending tuning
static encoder_gesture_t        s_gesture;
static encoder_gesture_config_t s_cfg = ENCODER_GESTURE_CONFIG_DEFAULT();
static bool                     s_cfg_dirty;
static portMUX_TYPE             s_cfg_lock = portMUX_INITIALIZER_UNLOCKED;
static volatile float           s_velocity_dps;

// Sleep support
static TaskHandle_t       s_task;
static SemaphoreHandle_t  s_parked_sem;     // given by the poll task once parked
static SemaphoreHandle_t  s_sleep_mutex;    // serializes enter/exit
static volatile bool      s_park_req;
static volatile bool      s_rebaseline;     // poll task resyncs its detent baseline
static volatile bool      s_wake_armed;     // wake callback allowed
static volatile bool      s_wake_fired;     // ISR ran since arming started
static bool               s_asleep;         // enter succeeded, exit not yet called
static void (*volatile    s_wake_cb)(void);
static int64_t            s_last_activity_us;
static portMUX_TYPE       s_act_lock = portMUX_INITIALIZER_UNLOCKED;

static void note_activity(int64_t now_us)
{
    portENTER_CRITICAL(&s_act_lock);
    s_last_activity_us = now_us;
    portEXIT_CRITICAL(&s_act_lock);
}

// Keep a pin's normal configuration (pull-ups) in light sleep. With
// CONFIG_ESP_SLEEP_GPIO_RESET_WORKAROUND / PM_SLP_DISABLE_GPIO every pin is
// otherwise isolated (floating) while the chip sleeps; gpio_wakeup_disable()
// turns that switch back on, so this is re-applied after every wake.
static void keep_pins_in_sleep(void)
{
    for (size_t i = 0; i < PIN_COUNT; i++) {
        gpio_sleep_sel_dis(s_pins[i]);
    }
}

static int floor_div(int a, int b)
{
    int q = a / b;
    if ((a % b != 0) && ((a < 0) != (b < 0))) {
        q--;
    }
    return q;
}

static int raw_detents(void)
{
    return floor_div(encoder_get_count(), ENCODER_COUNTS_PER_DETENT);
}

static void post_event(encoder_event_t evt)
{
    xQueueSend(s_events, &evt, 0);      // drop if nobody is consuming
}

static void on_gesture(encoder_gesture_out_t out, void *ctx)
{
    switch (out) {
    case ENCODER_GESTURE_STEP_CW:  post_event(ENCODER_EVT_STEP_CW);  break;
    case ENCODER_GESTURE_STEP_CCW: post_event(ENCODER_EVT_STEP_CCW); break;
    case ENCODER_GESTURE_NAV_NEXT: post_event(ENCODER_EVT_NAV_NEXT); break;
    case ENCODER_GESTURE_NAV_PREV: post_event(ENCODER_EVT_NAV_PREV); break;
    }
}

static void apply_pending_config(void)
{
    encoder_gesture_config_t cfg;
    bool dirty;
    portENTER_CRITICAL(&s_cfg_lock);
    dirty = s_cfg_dirty;
    cfg = s_cfg;
    s_cfg_dirty = false;
    portEXIT_CRITICAL(&s_cfg_lock);
    if (dirty) {
        encoder_gesture_set_config(&s_gesture, &cfg);
        ESP_LOGI(TAG, "gesture config: fast >= %.1f / exit < %.1f det/s, %u detents, "
                 "timeout %lu ms, cooldown %lu ms, buffer %lu ms, alpha %.2f",
                 cfg.fast_enter_dps, cfg.fast_exit_dps, cfg.min_fast_detents,
                 (unsigned long)cfg.gesture_timeout_ms, (unsigned long)cfg.nav_cooldown_ms,
                 (unsigned long)cfg.local_buffer_ms, cfg.ema_alpha);
    }
}

// Blocks the poll task until encoder_sleep_exit(). Wake interrupts arrive here
// as notifications and are passed on to the wake callback.
static watchdog_id_t s_wdt = WATCHDOG_ID_NONE;   // poll task only

static void park(void)
{
    watchdog_set_idle(s_wdt, true);             // parked for as long as the device sleeps
    xSemaphoreGive(s_parked_sem);
    for (;;) {
        uint32_t bits = 0;
        xTaskNotifyWait(0, NOTIFY_WAKE | NOTIFY_RESUME, &bits, portMAX_DELAY);
        if ((bits & NOTIFY_WAKE) && s_wake_armed) {
            s_wake_armed = false;               // one callback per sleep
            void (*cb)(void) = s_wake_cb;
            if (cb) {
                cb();
            }
        }
        if ((bits & NOTIFY_RESUME) && !s_park_req) {
            break;
        }
    }
    watchdog_set_idle(s_wdt, false);
}

static void encoder_poll_task(void *arg)
{
    int last_detents = raw_detents();
    int64_t last_poll_us = esp_timer_get_time();
    bool stable_state = false;
    bool candidate = false;
    int same_count = 0;
    s_wdt = watchdog_register("encoder", 10000);

    for (;;) {
        watchdog_checkin(s_wdt);
        if (s_park_req) {
            park();
        }
        if (s_rebaseline) {
            // Turns made while asleep (PCNT stopped or not) are not detents
            s_rebaseline = false;
            last_detents = raw_detents();
            last_poll_us = esp_timer_get_time();
        }

        apply_pending_config();
        int64_t now_us = esp_timer_get_time();

        // Rotation. Detents can only have happened since the previous poll, so
        // when several arrive in one poll they are spread evenly across that
        // window; a single detent is stamped with the poll time.
        int delta = raw_detents() - last_detents;
        if (delta != 0) {
            int dir = delta > 0 ? 1 : -1;
            int n = delta > 0 ? delta : -delta;
            int64_t window_us = now_us - last_poll_us;
            for (int i = 1; i <= n; i++) {
                encoder_gesture_detent(&s_gesture, dir, last_poll_us + window_us * i / n);
            }
            last_detents += delta;
            note_activity(now_us);
        }
        encoder_gesture_poll(&s_gesture, now_us);
        s_velocity_dps = encoder_gesture_velocity_dps(&s_gesture);
        last_poll_us = now_us;

        // Button (active low)
        bool raw = gpio_get_level(ENC_SW_GPIO) == 0;
        if (raw == candidate) {
            if (same_count < DEBOUNCE_SAMPLES) {
                same_count++;
            }
        } else {
            candidate = raw;
            same_count = 1;
        }
        if (same_count >= DEBOUNCE_SAMPLES && candidate != stable_state) {
            stable_state = candidate;
            s_btn_pressed = stable_state;
            encoder_gesture_flush(&s_gesture);  // buffered steps happened before this edge
            note_activity(now_us);
            if (stable_state) {
                s_btn_presses++;
                post_event(ENCODER_EVT_PRESS);
            } else {
                post_event(ENCODER_EVT_RELEASE);
            }
        }

        TickType_t ticks = pdMS_TO_TICKS(POLL_PERIOD_MS);
        vTaskDelay(ticks > 0 ? ticks : 1);
    }
}

esp_err_t encoder_init(void)
{
    s_events = xQueueCreate(EVENT_QUEUE_LEN, sizeof(encoder_event_t));
    ESP_RETURN_ON_FALSE(s_events, ESP_ERR_NO_MEM, TAG, "event queue");
    s_parked_sem = xSemaphoreCreateBinary();
    s_sleep_mutex = xSemaphoreCreateMutex();
    ESP_RETURN_ON_FALSE(s_parked_sem && s_sleep_mutex, ESP_ERR_NO_MEM, TAG, "sleep semaphores");
    note_activity(esp_timer_get_time());

    pcnt_unit_config_t unit_cfg = {
        .low_limit = PCNT_LOW_LIMIT,
        .high_limit = PCNT_HIGH_LIMIT,
        .flags.accum_count = 1,         // keep counting past the limits
    };
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&unit_cfg, &s_unit), TAG, "pcnt_new_unit");

    pcnt_glitch_filter_config_t filter_cfg = { .max_glitch_ns = GLITCH_FILTER_NS };
    ESP_RETURN_ON_ERROR(pcnt_unit_set_glitch_filter(s_unit, &filter_cfg), TAG, "glitch filter");

    pcnt_chan_config_t chan_a_cfg = { .edge_gpio_num = ENC_A_GPIO, .level_gpio_num = ENC_B_GPIO };
    pcnt_chan_config_t chan_b_cfg = { .edge_gpio_num = ENC_B_GPIO, .level_gpio_num = ENC_A_GPIO };
    pcnt_channel_handle_t chan_a, chan_b;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(s_unit, &chan_a_cfg, &chan_a), TAG, "chan A");
    ESP_RETURN_ON_ERROR(pcnt_new_channel(s_unit, &chan_b_cfg, &chan_b), TAG, "chan B");

    // Standard x4 quadrature decoding
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(chan_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_INCREASE), TAG, "A edge");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(chan_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                      PCNT_CHANNEL_LEVEL_ACTION_INVERSE), TAG, "A level");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(chan_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                     PCNT_CHANNEL_EDGE_ACTION_DECREASE), TAG, "B edge");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(chan_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                      PCNT_CHANNEL_LEVEL_ACTION_INVERSE), TAG, "B level");

    // accum_count needs watch points at the limits to extend the count in software
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(s_unit, PCNT_HIGH_LIMIT), TAG, "watch high");
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(s_unit, PCNT_LOW_LIMIT), TAG, "watch low");

    // Encoder contacts switch to GND; use internal pull-ups (harmless if external ones exist)
    gpio_set_pull_mode(ENC_A_GPIO, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode(ENC_B_GPIO, GPIO_PULLUP_ONLY);

    ESP_RETURN_ON_ERROR(pcnt_unit_enable(s_unit), TAG, "enable");
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(s_unit), TAG, "clear");
    ESP_RETURN_ON_ERROR(pcnt_unit_start(s_unit), TAG, "start");

    gpio_config_t sw_cfg = {
        .pin_bit_mask = 1ULL << ENC_SW_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_RETURN_ON_ERROR(gpio_config(&sw_cfg), TAG, "switch gpio");
    keep_pins_in_sleep();

    // Wake interrupts use the shared GPIO ISR service (gps.c may have
    // installed it already)
    esp_err_t isr_err = gpio_install_isr_service(0);
    if (isr_err != ESP_OK && isr_err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "GPIO ISR service unavailable (%s): no encoder wake from sleep",
                 esp_err_to_name(isr_err));
    }

    portENTER_CRITICAL(&s_cfg_lock);
    encoder_gesture_config_t cfg = s_cfg;
    s_cfg_dirty = false;
    portEXIT_CRITICAL(&s_cfg_lock);
    encoder_gesture_init(&s_gesture, &cfg, on_gesture, NULL);

    if (xTaskCreate(encoder_poll_task, "encoder", 4096, NULL, 4, &s_task) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "A=%d B=%d SW=%d", ENC_A_GPIO, ENC_B_GPIO, ENC_SW_GPIO);
    return ESP_OK;
}

int encoder_get_count(void)
{
    int value = 0;
    if (s_unit) {
        pcnt_unit_get_count(s_unit, &value);
    }
    return value;
}

int encoder_get_detents(void)
{
    return raw_detents() - s_detent_offset;
}

void encoder_reset(void)
{
    // Clearing the hardware count would make the poll task see a jump and emit
    // spurious events, so reset logically via an offset instead.
    s_detent_offset = raw_detents();
}

bool encoder_btn_pressed(void)
{
    return s_btn_pressed;
}

uint32_t encoder_btn_press_count(void)
{
    return s_btn_presses;
}

QueueHandle_t encoder_get_event_queue(void)
{
    return s_events;
}

void encoder_set_gesture_config(const encoder_gesture_config_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    portENTER_CRITICAL(&s_cfg_lock);
    s_cfg = *cfg;
    s_cfg_dirty = true;
    portEXIT_CRITICAL(&s_cfg_lock);
}

encoder_gesture_config_t encoder_get_gesture_config(void)
{
    portENTER_CRITICAL(&s_cfg_lock);
    encoder_gesture_config_t cfg = s_cfg;
    portEXIT_CRITICAL(&s_cfg_lock);
    return cfg;
}

float encoder_get_velocity_dps(void)
{
    return s_velocity_dps;
}

/* ---------- Sleep support ---------- */

// Level-triggered: keeps firing while the pin stays at its wake level, so it
// disables all three pin interrupts before notifying the task. The GPIO ISR
// service is installed without ESP_INTR_FLAG_IRAM, so this never runs while
// the flash cache is off and does not need to be in IRAM.
static void wake_isr(void *arg)
{
    for (size_t i = 0; i < PIN_COUNT; i++) {
        gpio_intr_disable(s_pins[i]);
    }
    s_wake_fired = true;
    BaseType_t woken = pdFALSE;
    if (s_task) {
        xTaskNotifyFromISR(s_task, NOTIFY_WAKE, eSetBits, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

static void disarm_pins(void)
{
    for (size_t i = 0; i < PIN_COUNT; i++) {
        gpio_wakeup_disable(s_pins[i]);
        gpio_isr_handler_remove(s_pins[i]);
        gpio_set_intr_type(s_pins[i], GPIO_INTR_DISABLE);
    }
    keep_pins_in_sleep();                       // gpio_wakeup_disable re-enabled isolation
}

// Restarts PCNT and the poll task. Called with s_sleep_mutex held.
static esp_err_t resume_locked(void)
{
    s_wake_armed = false;
    disarm_pins();

    esp_err_t err = pcnt_unit_enable(s_unit);
    if (err == ESP_OK || err == ESP_ERR_INVALID_STATE) {      // INVALID_STATE: still enabled
        err = pcnt_unit_start(s_unit);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "PCNT restart failed: %s", esp_err_to_name(err));
    }

    s_rebaseline = true;
    s_park_req = false;
    xTaskNotify(s_task, NOTIFY_RESUME, eSetBits);
    note_activity(esp_timer_get_time());
    return err;
}

int64_t encoder_last_activity_us(void)
{
    portENTER_CRITICAL(&s_act_lock);
    int64_t t = s_last_activity_us;
    portEXIT_CRITICAL(&s_act_lock);
    return t;
}

void encoder_set_wake_callback(void (*cb)(void))
{
    s_wake_cb = cb;
}

esp_err_t encoder_sleep_enter(void)
{
    if (s_task == NULL || s_unit == NULL || s_sleep_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_sleep_mutex, portMAX_DELAY);
    if (s_asleep) {
        xSemaphoreGive(s_sleep_mutex);
        return ESP_OK;
    }

    // 1. Park the poll task (it must not read PCNT or the button meanwhile)
    xSemaphoreTake(s_parked_sem, 0);            // drop a stale token
    s_park_req = true;
    if (xSemaphoreTake(s_parked_sem, pdMS_TO_TICKS(PARK_TIMEOUT_MS)) != pdTRUE) {
        s_park_req = false;
        xTaskNotify(s_task, NOTIFY_RESUME, eSetBits);
        xSemaphoreGive(s_sleep_mutex);
        ESP_LOGW(TAG, "poll task did not park");
        return ESP_ERR_TIMEOUT;
    }

    // 2. Stop PCNT: disabling releases its PM lock
    pcnt_unit_stop(s_unit);
    pcnt_unit_disable(s_unit);

    // 3. Arm a level wake opposite to each pin's resting level
    s_wake_fired = false;
    int level[PIN_COUNT] = {0};
    esp_err_t err = ESP_OK;
    for (size_t i = 0; i < PIN_COUNT && err == ESP_OK; i++) {
        level[i] = gpio_get_level(s_pins[i]);
        err = gpio_wakeup_enable(s_pins[i], level[i] ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL);
        if (err == ESP_OK) {
            err = gpio_isr_handler_add(s_pins[i], wake_isr, NULL);
        }
    }
    // 4. GPIO wake source on
    if (err == ESP_OK) {
        err = esp_sleep_enable_gpio_wakeup();
    }
    // 5. A pin that moved while arming would wake at once or never: retry later
    bool moved = s_wake_fired;
    for (size_t i = 0; i < PIN_COUNT && err == ESP_OK && !moved; i++) {
        moved = gpio_get_level(s_pins[i]) != level[i];
    }
    if (err != ESP_OK || moved) {
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "wake arming failed: %s", esp_err_to_name(err));
        } else {
            ESP_LOGI(TAG, "sleep entry aborted, retrying");
        }
        resume_locked();
        xSemaphoreGive(s_sleep_mutex);
        // Real failures keep their own code (gpio_isr_handler_add also returns
        // INVALID_STATE, e.g. without the ISR service), so "moved" is distinct
        return err != ESP_OK ? err : ESP_ERR_NOT_FINISHED;
    }

    s_wake_armed = true;
    s_asleep = true;
    if (s_wake_fired) {
        // The ISR ran between the check above and arming; its notification may
        // have been ignored. Deliver it again (the task calls back only once).
        xTaskNotify(s_task, NOTIFY_WAKE, eSetBits);
    }
    xSemaphoreGive(s_sleep_mutex);
    return ESP_OK;
}

esp_err_t encoder_sleep_exit(void)
{
    if (s_sleep_mutex == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    xSemaphoreTake(s_sleep_mutex, portMAX_DELAY);
    esp_err_t err = ESP_OK;
    if (s_asleep) {
        s_asleep = false;
        err = resume_locked();
    }
    xSemaphoreGive(s_sleep_mutex);
    return err;
}
