#include "board_power.h"

#include "driver/gpio.h"
#include "esp_log.h"

static const char *TAG = "power";

#define BOOST_SHDN_N_GPIO   18

static bool s_boost_on;

esp_err_t board_power_init(void)
{
    // Set the level before enabling the output so the pin never glitches high
    gpio_set_level(BOOST_SHDN_N_GPIO, 0);
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << BOOST_SHDN_N_GPIO,
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&cfg);
    if (err == ESP_OK) {
        // After a low-battery shutdown the pin is still held low from deep
        // sleep. It is driving low again now, so release it without a glitch.
        gpio_hold_dis(BOOST_SHDN_N_GPIO);
        // Keep driving the pin in light sleep. Otherwise the sleep GPIO
        // isolation (ESP_SLEEP_GPIO_RESET_WORKAROUND) floats it and the
        // backlight can come on while the device sleeps.
        gpio_sleep_sel_dis(BOOST_SHDN_N_GPIO);
        board_boost_set(false);
    }
    return err;
}

void board_boost_set(bool on)
{
    gpio_set_level(BOOST_SHDN_N_GPIO, on ? 1 : 0);
    s_boost_on = on;
    ESP_LOGI(TAG, "Backlight boost %s", on ? "ON" : "OFF");
}

bool board_boost_get(void)
{
    return s_boost_on;
}

void board_power_hold_for_deep_sleep(void)
{
    board_boost_set(false);
    // Outputs are not driven in deep sleep: hold SHDN_N low so the boost cannot
    // float on. GPIO18 is an RTC pad, so this pad hold lasts through deep sleep
    // on its own. board_power_init() releases it on the next boot.
    gpio_hold_en(BOOST_SHDN_N_GPIO);
}
