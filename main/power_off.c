#include "power_off.h"

#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "board_power.h"
#include "bmp581.h"
#include "display.h"
#include "gps_config.h"
#include "journey_manager.h"
#include "sleep_mode.h"
#include "watchdog.h"

static const char *TAG = "power_off";

#define WAKE_BUTTON_GPIO    GPIO_NUM_13     // encoder push switch, active low (see encoder.c)

// Waits up to POWER_OFF_RELEASE_WAIT_MS for the button to be released. The
// button wake is level-triggered: armed while pressed, it would wake at once.
static bool wait_button_released(void)
{
    // Input with pull-up: already so when the encoder runs, not yet at boot
    const gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << WAKE_BUTTON_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&cfg);
    int64_t deadline = esp_timer_get_time() + (int64_t)POWER_OFF_RELEASE_WAIT_MS * 1000;
    while (gpio_get_level(WAKE_BUTTON_GPIO) == 0) {
        if (esp_timer_get_time() >= deadline) {
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    return true;
}

// Holds the boost off, arms the wake and enters deep sleep. The button's
// internal pull-up is kept through deep sleep (IDF holds the pad when the RTC
// peripherals power down).
static void __attribute__((noreturn)) enter_deep_sleep(void)
{
    board_power_hold_for_deep_sleep();

    // Only the wake armed below: sleep mode may have left the encoder's GPIO
    // wake (and its RTC trigger) enabled, which costs current in deep sleep
    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_ALL);

    if (wait_button_released()) {
        rtc_gpio_pullup_en(WAKE_BUTTON_GPIO);
        rtc_gpio_pulldown_dis(WAKE_BUTTON_GPIO);
        esp_err_t err = esp_sleep_enable_ext1_wakeup_io(1ULL << WAKE_BUTTON_GPIO,
                                                       ESP_EXT1_WAKEUP_ANY_LOW);
        if (err == ESP_OK) {
            ESP_LOGW(TAG, "deep sleep: press the encoder button to wake");
        } else {
            // Wake on a timer instead, so the device can still come back
            ESP_LOGE(TAG, "button wake unavailable (%s): waking every %d s",
                     esp_err_to_name(err), POWER_OFF_TIMER_WAKE_S);
            esp_sleep_enable_timer_wakeup((uint64_t)POWER_OFF_TIMER_WAKE_S * 1000000);
        }
    } else {
        // Still held: a button wake would fire at once. Check again later.
        ESP_LOGW(TAG, "button held: deep sleep, checking again in %d s", POWER_OFF_TIMER_WAKE_S);
        esp_sleep_enable_timer_wakeup((uint64_t)POWER_OFF_TIMER_WAKE_S * 1000000);
    }
    vTaskDelay(pdMS_TO_TICKS(50));          // let the log drain
    esp_deep_sleep_start();
}

void power_off_check_wake(void)
{
    // The reset reason is fixed at boot, so unlike the wake cause it cannot be
    // overwritten by an automatic light sleep before this runs. Only this
    // module uses deep sleep: any deep-sleep wake (button or timer) is ours.
    if (esp_reset_reason() != ESP_RST_DEEPSLEEP) {
        return;                             // cold boot or reset: always boot
    }
    battery_status b = battery_read_percent();
    if (!b.valid) {
        ESP_LOGW(TAG, "woken from shutdown, battery read failed: booting");
        return;
    }
    if (b.percentage >= BATTERY_RESUME_PCT) {
        ESP_LOGI(TAG, "woken from shutdown, battery %u%% (%d mV): booting", b.percentage, b.vbat_mv);
        return;
    }
    // Nothing else is running yet: the boost is off (board_power_init) and the
    // GNSS is still parked from the shutdown. The panel's pins were not driven
    // in deep sleep; a reset glitch would leave it in its default SLPIN anyway.
    ESP_LOGW(TAG, "woken from shutdown, battery %u%% (%d mV) is below %d%%: staying off",
             b.percentage, b.vbat_mv, BATTERY_RESUME_PCT);
    enter_deep_sleep();
}

void power_off_low_battery(const battery_status *batt)
{
    ESP_LOGW(TAG, "battery empty (%d mV): shutting down", batt->vbat_mv);

    // 1. Screen off, done by the sleep task (the display is only ever driven
    //    from one task). From here on encoder wakes are ignored, so a press
    //    cannot light the screen or un-park the GNSS.
    esp_err_t err = sleep_mode_shutdown(POWER_OFF_SCREEN_WAIT_MS);
    if (err == ESP_ERR_INVALID_STATE && !display_is_asleep()) {
        display_sleep_enter();              // no sleep task: nobody else drives it
    } else if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "screen off: %s", esp_err_to_name(err));
    }
    watchdog_service();

    // 2. Journey: no new one can start, a save the UI already began is allowed
    //    to finish, then the active one (if any) is saved. A failed save keeps
    //    the checkpoint file, which is recovered at the next boot.
    journey_disable_start();
    bool saved = false;
    for (int ms = 0; ms < POWER_OFF_SAVE_WAIT_MS && !saved; ms += 1000) {
        saved = journey_wait_saved(1000);
        watchdog_service();                 // the TWDT must stay fed meanwhile
    }
    if (!saved) {
        ESP_LOGW(TAG, "a journey save is still running after %d ms", POWER_OFF_SAVE_WAIT_MS);
    }
    if (journey_is_active()) {
        ESP_LOGI(TAG, "saving the active journey");
        err = journey_stop();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "journey save failed (%s): its checkpoint is kept", esp_err_to_name(err));
        }
        watchdog_service();
    }

    // 3. GNSS parked right away (no debounce, no nav-data save) and kept so
    err = gps_power_park_now(POWER_OFF_GPS_PARK_MS);
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "GNSS parked");
    } else {
        ESP_LOGW(TAG, "GNSS did not park (%s, %s)", esp_err_to_name(err),
                 gps_power_state_name(gps_power_get_state()));
    }
    watchdog_service();

    // 4. Barometer. The boost is switched off and held off in enter_deep_sleep().
    bmp581_power_down();

    enter_deep_sleep();
}
