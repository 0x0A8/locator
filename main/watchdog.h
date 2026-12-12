#pragma once

// Task health supervisor on top of the ESP-IDF task watchdog (TWDT).
//
// Each long-running task registers once (from inside the task) with the
// longest silence it should ever have, then calls watchdog_checkin() on every
// pass of its loop. A task that waits on purpose for an unbounded time (GNSS
// parked, screen asleep, empty work queue) brackets that wait with
// watchdog_set_idle(id, true / false), so being idle is never taken for a hang.
//
// The main service loop calls watchdog_service() about once a second. It feeds
// the TWDT only while every registered, non-idle task has checked in within its
// limit. When one has not, it logs the task, records its name in RTC memory
// and restarts; the next boot logs the reset reason and that name. If the main
// loop itself hangs, the TWDT (WATCHDOG_HW_TIMEOUT_MS, panic on timeout) resets
// the chip; it also still watches both idle tasks for CPU starvation.
//
// All functions are safe from any task, before watchdog_start(), and with an
// invalid id (WATCHDOG_ID_NONE: e.g. registration failed), which is a no-op.

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define WATCHDOG_MAX_TASKS          10
#define WATCHDOG_HW_TIMEOUT_MS      30000   // main loop silence before the TWDT resets (asleep pass is 5 s)

typedef int watchdog_id_t;
#define WATCHDOG_ID_NONE            (-1)

// Registers the calling task. Its first deadline starts now. name must be a
// string literal (it is kept, not copied).
watchdog_id_t watchdog_register(const char *name, uint32_t max_silence_ms);

void watchdog_checkin(watchdog_id_t id);

// idle = true: not monitored until set false again. Setting it false counts as
// a check-in.
void watchdog_set_idle(watchdog_id_t id, bool idle);

// Logs the previous reset's reason (and the hung task, if the supervisor
// caused it), reconfigures the TWDT to panic on timeout and subscribes the
// calling task (the main loop). Call once, after module init, before the loop.
esp_err_t watchdog_start(void);

// From the main loop, about once a second: feeds the TWDT if every task is
// healthy, otherwise restarts. Also call it during long main-task work
// (e.g. a shutdown) to keep the TWDT fed.
void watchdog_service(void);

#ifdef __cplusplus
}
#endif
