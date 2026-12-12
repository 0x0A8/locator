#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "encoder_gesture.h"

#ifdef __cplusplus
extern "C" {
#endif

// Raw quadrature edges per mechanical detent (x4 decoding, typical 1 cycle/detent)
#define ENCODER_COUNTS_PER_DETENT 4

// Rotation is classified by velocity (see encoder_gesture.h):
//   slow rotation -> one STEP event per detent (local action on the current screen)
//   fast rotation -> one NAV event per gesture (screen change)
typedef enum {
    ENCODER_EVT_STEP_CW,    // slow detent clockwise
    ENCODER_EVT_STEP_CCW,   // slow detent counter-clockwise
    ENCODER_EVT_NAV_NEXT,   // fast clockwise gesture
    ENCODER_EVT_NAV_PREV,   // fast counter-clockwise gesture
    ENCODER_EVT_PRESS,
    ENCODER_EVT_RELEASE,
} encoder_event_t;

// PCNT quadrature on A=GPIO47 / B=GPIO48, push switch on GPIO13 (active low).
esp_err_t encoder_init(void);

// Raw accumulated quadrature count (ENCODER_COUNTS_PER_DETENT per click)
int encoder_get_count(void);

// Accumulated detents (count / ENCODER_COUNTS_PER_DETENT)
int encoder_get_detents(void);

void encoder_reset(void);

// Debounced button state and number of presses since boot
bool encoder_btn_pressed(void);
uint32_t encoder_btn_press_count(void);

// Queue of encoder_event_t for UI consumers. Events are dropped if the queue
// is full, so it is safe to leave unread.
QueueHandle_t encoder_get_event_queue(void);

// Gesture tuning. Safe to call from any task, before or after encoder_init();
// the poll task applies a new config at its next cycle.
void encoder_set_gesture_config(const encoder_gesture_config_t *cfg);
encoder_gesture_config_t encoder_get_gesture_config(void);

// Smoothed rotation speed of the current gesture, detents/s (0 when idle)
float encoder_get_velocity_dps(void);

// ---- Sleep support (used by sleep_mode) ----

// esp_timer time (us) of the last raw activity: a detent change or a debounced
// button edge. Set to the init time at boot and to the wake time on exit.
int64_t encoder_last_activity_us(void);

// Called from the encoder task (not an ISR) when an encoder pin wakes the
// device while sleep is armed. Keep it short: signal another task and return.
void encoder_set_wake_callback(void (*cb)(void));

// Parks the poll task, stops PCNT (releasing its PM lock, so light sleep can
// happen) and arms a GPIO level wake on A, B and SW, opposite to each pin's
// current level. Returns ESP_ERR_NOT_FINISHED, with everything undone and
// the encoder running again, if a pin moved while arming: retry later. Any
// other error is a real failure (ESP_ERR_INVALID_STATE: encoder not running).
esp_err_t encoder_sleep_enter(void);

// Disarms the wake, restarts PCNT and the poll task. Movement made while
// asleep is not reported as detents. Safe to call when not asleep.
esp_err_t encoder_sleep_exit(void);

#ifdef __cplusplus
}
#endif
