# Power Saving Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Get the Locator to at least 6 h on its 2000 mAh LiPo through three
changes:
- the LC86G in periodic mode while a journey records or the screen is on,
  and in standby otherwise
- a 60 s-inactivity sleep mode: screen off, LVGL stopped, encoder wakes the
  device
- ESP32-S3 auto light sleep with DFS

**Architecture:**
- `gps_config` owns every `$PAIR` exchange. It turns two inputs (journey
  recording, screen awake) into a GNSS mode: PERIODIC, REFRESH or STANDBY.
- A new `sleep_mode` module owns the inactivity timer and drives
  `display`, `encoder` and `gps_config` into and out of sleep.
- ESP-IDF power management (DFS + auto light sleep + tickless idle) is
  always on. The PM locks the drivers already take, plus two new ones (GPS
  RX, `$PAIR` commands), keep the chip awake only when needed.

**Tech Stack:** ESP-IDF v6.0.2 (`C:/esp/v6.0.2/esp-idf`), FreeRTOS, LVGL 9,
esp_lcd, PCNT, UART, esp_pm.

**Spec:** `docs/superpowers/specs/2026-12-04-power-saving-design.md`.
Read it first. Constraint values, `$PAIR` syntax and the reasons behind each
choice are there, and this plan doesn't repeat them.

## Global Constraints

- **Do not run `idf.py build`, `flash` or `monitor`.** The user builds and
  flashes. Verify every ESP-IDF API name and signature against the local
  v6.0.2 headers before using it.
- **No host toolchain or unit-test harness exists** (no gcc; nothing under
  `test/`). Each task's "test" is a hardware check the user runs. The task
  states the exact log lines that mean it passed. Execution stops at each
  **CHECKPOINT** until the user reports back.
- **No git commits** unless the user asks. The tree is on `main` with a lot
  of unrelated uncommitted work.
- **Never edit the generated SquareLine files in `/ui`.** Behaviour changes
  go in `main/app_ui/`.
- **Keep the layering:**
  - drivers (`gps.c`, `encoder.c`, `display.c`, `ili9163.c`, `bmp581.c`)
  - data (`nav_state.c`, `journey_manager.c`)
  - system (`gps_config.c`, new `sleep_mode.c`, `main.c`)
  - UI (`main/app_ui/`)

  Only `main/app_ui/` touches LVGL objects. Other tasks call LVGL only under
  `display_lock()`.
- **Exact values from the spec:**
  - sleep timeout 60000 ms
  - periodic: strict mode 2, run 3 s, sleep 5 s; no-signal run 10 s,
    no-signal sleep 5 s; run + sleep ≤ 10 s with a signal
  - refresh window 60 s, refresh period 2 h
  - standby debounce 5 s
  - wake swallow: 300 ms quiet, 1000 ms cap
  - UI staleness: 20 s in PERIODIC, 5 s in REFRESH, 20 s after a wake
  - GNSS constellations: `$PAIR066,1,0,1,0,1,0`
  - NMEA output: RMC + GGA only
  - DFS 160 / 40 MHz
  - GPS UART clock `UART_SCLK_XTAL`
  - GPS RX quiet timeout 1500 ms
  - asleep cadence: barometer 5 s, battery 60 s, status log 60 s
- **The ESP cannot reset or power-cycle the LC86G.** Never send `$PAIR003`
  without a freshly ACKed `$PAIR382,1` immediately before it.

## Review Focus

1. **An encoder pin sits at its wake level when sleep is entered.** Expected:
   the device does not wake straight back up or loop between sleep and
   wake. If a pin changes while wake is being armed, sleep entry is aborted
   and retried on the next 1 s tick. The test is in Task 4.
2. **The user wakes the device while the GNSS is part-way into standby**
   (inside the 5 s debounce, or mid-`$PAIR003`). Expected: the GNSS ends in
   PERIODIC and a fix arrives within about 10 s. It must not get stuck in
   STANDBY. The test is in Task 6.
3. **Pin levels during light sleep.** Expected:
   - `BOOST_SHDN_N` (GPIO18) stays low, so the backlight never flickers
     while asleep
   - LCD CS (GPIO10) stays inactive
   - the encoder pull-ups stay on

   The test is in Task 6.
4. **The sleep timeout expires while a journey is being saved, loaded or
   deleted.** Expected: sleep waits until the flash work is finished, and
   the journey file is complete. The test is in Task 6.
5. **USB connected to a computer.** Expected:
   - light sleep is blocked (`CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION`)
   - logs keep flowing
   - sleep mode itself (screen off, GNSS standby, encoder wake) still works

   The test is in Task 3 (logs) and Task 6 (sleep mode on USB).

---

### Task 1: GNSS bench test mode (temporary)

**Files:**
- Create: `main/gps_bench.c`, `main/gps_bench.h`
- Modify: `main/gps_config.c` (expose the command helper; call the bench
  from the task)
- Modify: `main/CMakeLists.txt` (add `gps_bench.c`)

**Interfaces:**
- Produces, used only by the bench and removed in Task 2:
  `esp_err_t gps_config_pair_cmd(const char *body, int tries, const char *reply_tag, char *reply, size_t reply_len);`
  This is today's static `pair_cmd()`, renamed and made non-static. Declare
  it in `gps_bench.h`, not `gps_config.h`.
- `#define GPS_BENCH 1` in `gps_bench.h` turns the bench on. With it at 0,
  everything compiles out.
- `void gps_bench_run(void);` runs inside the gps_cfg task, which owns the
  `$PAIR` response queue.

- [ ] **Step 1: Add the bench hook.** In `gps_config_task`, when
  `GPS_BENCH` is set, call `gps_bench_run()`:
  - right after `configure_module()`
  - or at task start, before boot detection, when the saved phase is H
    (see step 2)

  It never returns. Keep the phase counter in an `RTC_NOINIT_ATTR` variable
  with a magic word, so it survives `esp_restart()`.
- [ ] **Step 2: Implement the phases in `gps_bench.c`.**
  - **No satellite signal is assumed** (the user's building has none). The
    bench only tests that commands are ACKed and that NMEA output starts and
    stops as expected. The module sends RMC/GGA with status 'V' even with no
    fix, so the presence of NMEA is the signal used.
  - Nothing in the bench may wait for, or judge, a valid fix or PPS.
  - Each phase logs `BENCH <phase> ...` summary lines at `ESP_LOGW`, so
    they're easy to grep.
  - Turn on `gps_set_raw_echo(true)` only during B-D.

  Phases:
  - **A (standby wake):**
    - Loop: `PAIR382,1` (must ACK) -> `PAIR003` -> wait -> `PAIR002` -> NMEA
      within 6 s?
    - 10 cycles with a 30 s wait, then 2 cycles with a 120 s wait.
    - Per cycle log:
      `BENCH A <i>/<n> wait=<s>s ack382=<OK|err> ack003=<OK|err> ack002=<OK|err> nmea=<yes|no>`
  - **B (periodic, lock on):**
    - `PAIR382,1`, then `PAIR690,2,3,5,10,5`. Log
      `BENCH B ack690=<OK|err>`.
    - Query `PAIR691` once and log its reply fields.
    - With no signal the module should use the second run/sleep (10 s / 5 s).
    - For 180 s, timestamp every RMC and log every gap over 2 s as
      `BENCH B gap=<ms>`, so the run/sleep pattern is visible.
    - Every 7 s send `PAIR691` and log
      `BENCH B q691 ack=<ok|timeout> since_nmea=<ms>`. A `since_nmea` over
      1500 ms means the query landed in a sleep stage.
    - Then send `PAIR690,0` with 10 tries. Pass means 1 Hz NMEA resumes (at
      least 2 RMC within 3 s):
      `BENCH B exit=<OK|FAIL> gaps=<n> avg_gap_ms=<n> q_sleep_ok=<n>/<n>`
      `q_sleep_ok` counts queries ACKed during a sleep stage.
  - **C:** same as B, but send `PAIR382,0` instead of `PAIR382,1` first.
    Prefix `BENCH C`.
  - **D:** same as B with smart mode: `PAIR690,1,3,5,10,5`. Prefix
    `BENCH D`.
  - **E:** send `PAIR690,2,3,5,10,5`, set phase F, log
    `BENCH E restarting`, then `esp_restart()`.
  - **F (after the reboot):**
    - Send nothing for 30 s.
    - Log `BENCH F periodic_persists=<yes|no>`. "yes" means an RMC gap of
      at least 4 s was seen.
    - Then `PAIR690,0`, `PAIR382,1`, `PAIR003`, set phase H, log
      `BENCH F restarting in standby`, and `esp_restart()`.
  - **H (after the reboot):**
    - Let the normal boot path run (quiet -> NO_RESPONSE -> `do_wake()`).
    - Log `BENCH H recovered=<yes|no> after=<ms>` once NMEA flows, or after
      60 s.
    - Clear the phase and log `BENCH DONE`.
- [ ] **Step 3: Static check.** Grep the code you added for every `$PAIR`
  string. Each one must match the spec's syntax: `PAIR690` has 5 fields;
  `PAIR382`, `PAIR003` and `PAIR002` have the forms quoted in the spec. Also
  confirm `esp_restart` and `RTC_NOINIT_ATTR` exist in v6.0.2
  (`esp_system.h`, `esp_attr.h`).
- [ ] **Step 4: CHECKPOINT. The user builds, flashes and runs the bench
  indoors on USB.** No signal is needed, and it takes about 20 minutes.
  - Ask the user to paste every `BENCH` line.
  - Record the results in the spec under part A as a dated "Bench results
    (no signal)" subsection.
  - Set Task 2's constants from them:
    - `GPS_CFG_PERIODIC_SLEEP_LOCK`: 0 only if C's queries were all ACKed,
      including those in sleep stages, and C exited OK; otherwise 1.
    - `GPS_CFG_PERIODIC_MODE`: 2 (strict). This stays the default because
      fix quality can't be compared without a signal. Use 1 only if strict
      mode's command was rejected and smart mode's was accepted.
    - `GPS_CFG_BOOT_QUIET_MS`: 16000 if F says yes. That's longer than one
      15 s no-signal cycle. Otherwise keep 3000.
  - **Stop and go back to the user if:**
    - any A cycle failed, which means standby is not safe (spec part A
      outcomes), or
    - B and D both failed (`PAIR690` rejected, or `PAIR690,0` never exits),
      which means falling back to FLP and changing the constellations.
  - **Not covered here, because it needs a signal:** fixes per run stage and
    PPS behaviour. These are checked outdoors in Task 2's optional step.

---

### Task 2: GNSS mode state machine, constellations, NMEA trim

**Files:**
- Delete: `main/gps_bench.c`, `main/gps_bench.h`. Remove their CMake entry
  and the hook. `pair_cmd` goes back to being static.
- Modify: `main/gps_config.h`, `main/gps_config.c`
- Modify: `main/app_ui/ui_journeys.c` (journey hooks)
- Modify: `main/main.c` (status log and stale warning)

**Interfaces:**
- Produces (`gps_config.h`):
  - `typedef enum { GPS_POWER_STARTING = 0, GPS_POWER_PERIODIC, GPS_POWER_REFRESH, GPS_POWER_STANDBY, GPS_POWER_TRANSITIONING, GPS_POWER_NO_RESPONSE } gps_power_state_t;`
    This replaces `GPS_POWER_RUN` / `GPS_POWER_SLEEP`.
  - `void gps_power_set_journey(bool recording);`: true while a journey is
    active and not paused.
  - `void gps_power_set_screen_awake(bool awake);`: defaults to true at
    boot.
  - `gps_power_state_t gps_power_get_state(void);` and
    `const char *gps_power_state_name(gps_power_state_t);` stay.
    `gps_power_state_name` returns "PERIODIC", "REFRESH", "STANDBY",
    "STARTING", "TRANSITION" or "NO RESPONSE".
  - `gps_config_status_t`:
    - `constellations_all_on` becomes `constellations_match` (exactly GPS +
      Galileo + QZSS)
    - add `bool refresh_done;` (at least one refresh completed this boot)
    - add `int64_t last_refresh_age_s;` (-1 if none)
  - Removed: `gps_power_sleep()` and `gps_power_wake()`. Nothing calls them
    today; check with grep.

- [ ] **Step 1: Remove the bench.** Grep `GPS_BENCH`, `gps_bench` and
  `gps_config_pair_cmd`; all must return nothing.
- [ ] **Step 2: Constellations.** `configure_constellations()` targets
  `PAIR066,1,0,1,0,1,0`. "Match" means GPS=1, GLONASS=0, Galileo=1, BDS=0,
  QZSS≠0. Keep:
  - the one-try rule
  - the wait for the reboot
  - `send_sleep_lock()` afterwards
  - marking settings dirty

  Update the log line and the main.c `sys` letters (they already show '-'
  for disabled systems).
- [ ] **Step 3: NMEA trim.** Add `configure_nmea_output(bool *dirty)`, called
  from `configure_module()` before the `$PAIR513` save:
  - for each type in {1, 2, 3, 5, 6, 7, 8, 9}, query `PAIR063,<t>`; if the
    rate isn't 0, send `PAIR062,<t>,0`
  - query types 0 and 4 (GGA, RMC); if the rate isn't 1, send
    `PAIR062,<t>,1`
  - an ACK result of 3 or 4 is logged and skipped, never fatal
- [ ] **Step 4: Mode state machine.**
  - Replace `s_want_sleep` and the loop body in `gps_config_task` with:
    - inputs `s_journey` (default false) and `s_screen_awake` (default
      true), written by the two setters
    - each setter `xTaskNotifyGive`s the task
  - Desired mode, computed in a pure helper:
    `static gps_power_state_t desired_mode(bool journey, bool screen, bool refresh_due, bool have_fresh_fix, int64_t standby_wanted_ms)`
    - REFRESH if (journey || screen) && refresh_due && have_fresh_fix
      (valid fix in the last 2 s)
    - PERIODIC if (journey || screen)
    - STANDBY only once `standby_wanted_ms` ≥ 5000
    - otherwise the current mode
  - `refresh_due`: no refresh this boot, or at least 7200 s since the last
    one ended.
  - REFRESH lasts 60 s from entry, then `save_nav_data("refresh")` and the
    last-refresh time is set.
  - If the desired mode becomes STANDBY mid-window, abandon it: no save, and
    `refresh_due` stays true.
  - Transitions. Each `PAIR690` send uses
    `GPS_CFG_PERIODIC_CMD_RETRIES 10`, which covers more than one full
    cycle:
    - STANDBY -> PERIODIC: `do_wake()`, then `periodic_on()`
    - PERIODIC -> STANDBY: `PAIR690,0`, then `do_sleep()` (sends a fresh
      `PAIR382,1` before `PAIR003`)
    - PERIODIC -> REFRESH: `PAIR690,0`
    - REFRESH -> PERIODIC: save, then `periodic_on()`
    - boot (module in its default continuous mode after configuration) ->
      whatever the inputs want
  - `periodic_on()`:
    - if `GPS_CFG_PERIODIC_SLEEP_LOCK == 0`, send `PAIR382,0`
    - then
      `PAIR690,<GPS_CFG_PERIODIC_MODE>,<GPS_CFG_RUN_S>,<GPS_CFG_SLEEP_S>,<GPS_CFG_NOSIG_RUN_S>,<GPS_CFG_NOSIG_SLEEP_S>`
      with defaults 2, 3, 5, 10, 5
  - Delete the old "first save 180 s after first fix" rule
    (`GPS_CFG_FIRST_SAVE_S`). Keep the 30-min periodic save and the
    standby-entry save rule.
  - Log every mode change as `mode <OLD> -> <NEW> (journey=%d screen=%d)`.
  - A failed transition keeps today's retry behaviour
    (`GPS_CFG_RETRY_PERIOD_MS`).
- [ ] **Step 5: Journey hooks in `ui_journeys.c`.** All in the worker or
  `ui_journeys_toggle_pause`:
  - `REQ_START`: after `journey_start()`, call `gps_power_set_journey(true)`
  - `REQ_STOP`: before `journey_stop()`, call `gps_power_set_journey(false)`
  - `ui_journeys_toggle_pause`: call `gps_power_set_journey(!pause)` after
    `journey_set_paused()`
- [ ] **Step 6: main.c.**
  - Replace the stale check: warn when
    `gps_power_get_state() == GPS_POWER_PERIODIC && nav.gps_age_ms > 20000`.
    Rename the constant `GPS_STALE_PERIODIC_MS`.
  - Remove the outdated "sleep only via gps_power_sleep()" comment.
  - Add `ref <age>s` to `log_gnss_status()`.
- [ ] **Step 7: Static check.**
  - grep `GPS_POWER_RUN|GPS_POWER_SLEEP|gps_power_sleep|gps_power_wake|constellations_all_on`:
    nothing
  - grep `PAIR003`: every call site is preceded by `send_sleep_lock()`
    returning `ESP_OK`
- [ ] **Step 8: CHECKPOINT (indoors, no signal). User flashes and watches
  the log with the screen on and untouched.** Expected:
  - `constellations: GPS 1 GLONASS 0 Galileo 1 BDS 0 QZSS 1`. The first
    boot reboots the module once.
  - the NMEA trim commands are ACKed, and `settings saved to module flash`
    appears
  - `mode STARTING -> PERIODIC`
  - with no signal there's no REFRESH. That's correct: REFRESH needs a valid
    fix.
  - starting, pausing and stopping a journey logs `journey=1` / `journey=0`.
    The mode stays PERIODIC, because the screen is still on.
- [ ] **Step 9 (optional, outdoors when convenient; does not block Task 3):**
  - after the first valid fix: `mode PERIODIC -> REFRESH`; about 60 s
    later, `navigation data saved ... (refresh)` and
    `mode REFRESH -> PERIODIC`
  - in PERIODIC, the status line's fix age stays under 10 s and no
    `GPS data is stale` warnings appear

---

### Task 3: ESP32-S3 power management and sleep-safe GPS UART

**Files:**
- Modify: `sdkconfig.defaults`, `sdkconfig`
- Modify: `main/CMakeLists.txt` (add `esp_pm` to REQUIRES)
- Modify: `main/main.c` (`esp_pm_configure` at the top of `app_main`)
- Modify: `main/gps.c` (UART clock, UART wakeup, RX PM lock)
- Modify: `main/gps_config.c` (command PM lock)

**Interfaces:**
- Consumes: Task 2's `gps_config` task structure.
- Produces: nothing new for other tasks. Light sleep simply becomes
  possible.

- [ ] **Step 1: Kconfig.** Add the following to `sdkconfig.defaults` with a
  comment, and set the same lines in `sdkconfig`. Replace the existing
  `# CONFIG_PM_ENABLE is not set` line; the next build's kconfgen fills in
  the dependent symbols.
  - `CONFIG_PM_ENABLE=y`
  - `CONFIG_FREERTOS_USE_TICKLESS_IDLE=y`
  - `CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION=y`

  Keep `CONFIG_FREERTOS_HZ=1000`.
- [ ] **Step 2: `esp_pm_configure()`.** First thing in `app_main`, with
  `esp_pm_config_t { .max_freq_mhz = 160, .min_freq_mhz = 40, .light_sleep_enable = true }`.
  Log `pm: DFS 160/40 MHz, auto light sleep on`. On error, log and carry on.
- [ ] **Step 3: gps.c UART.**
  - Set `.source_clk = UART_SCLK_XTAL`.
  - After `uart_set_pin`, call `uart_set_wakeup_threshold(GPS_UART_NUM, 3)`
    and `esp_sleep_enable_uart_wakeup(GPS_UART_NUM)`. Check the minimum
    threshold in `uart.h`.
  - Under `#if CONFIG_PM_ENABLE`:
    - create `s_rx_lock` (`ESP_PM_NO_LIGHT_SLEEP`, name `"gps_rx"`)
    - in the reader task, acquire it on the first `UART_DATA` event while
      not held
    - while held, wait on the event queue with a 1500 ms timeout (otherwise
      `portMAX_DELAY`), and release the lock when the wait times out
- [ ] **Step 4: gps_config command lock.** Under `#if CONFIG_PM_ENABLE`:
  - create `s_cmd_lock` (`ESP_PM_NO_LIGHT_SLEEP`, `"gps_cmd"`)
  - hold it for the whole of each `pair_cmd()` call, and across `do_wake()`
    and `do_sleep()` including their NMEA waits
- [ ] **Step 5: Static check.** Confirm these exist in v6.0.2 with the
  signatures used:
  - `esp_pm_configure`, `esp_pm_config_t` (fields), `esp_pm_lock_create`,
    `esp_pm_lock_acquire`, `esp_pm_lock_release`
  - `uart_set_wakeup_threshold`, `esp_sleep_enable_uart_wakeup`
  - `UART_SCLK_XTAL`
- [ ] **Step 6: CHECKPOINT. User wipes nothing, builds and flashes.**
  Expected:
  - the `pm:` line appears at boot
  - with USB connected, logs keep flowing (light sleep is blocked by the
    USB rule), which is Review Focus 5
  - fixes still arrive, as in Task 2's checkpoint
  - the `bad` checksum count in the status line goes up by at most a few
    per minute

  Then unplug USB and let it run on battery for 10 minutes with the screen
  on. After reconnecting, the device still works (UI responds, Position
  updates).

---

### Task 4: Encoder sleep support

**Files:**
- Modify: `main/encoder.h`, `main/encoder.c`

**Interfaces:**
- Produces (`encoder.h`):
  - `int64_t encoder_last_activity_us(void);`: `esp_timer` time of the last
    detent change or debounced button edge. Set to the init time at boot.
  - `void encoder_set_wake_callback(void (*cb)(void));`: called from the
    encoder task, not an ISR, after a GPIO wake interrupt.
  - `esp_err_t encoder_sleep_enter(void);`:
    1. parks the poll task (returns only once the task is blocked)
    2. `pcnt_unit_stop`, then `pcnt_unit_disable`
    3. for each of A (47), B (48) and SW (13): reads the level, then
       `gpio_wakeup_enable(pin, level ? GPIO_INTR_LOW_LEVEL : GPIO_INTR_HIGH_LEVEL)`
       and `gpio_isr_handler_add(pin, wake_isr, ...)`
    4. `esp_sleep_enable_gpio_wakeup()`
    5. **re-reads all three pins.** If any differs from the level sampled in
       step 3, it undoes everything (as `encoder_sleep_exit` does) and
       returns `ESP_ERR_INVALID_STATE`
  - `esp_err_t encoder_sleep_exit(void);`:
    1. for each pin: `gpio_wakeup_disable`, `gpio_isr_handler_remove`, and
       restore `GPIO_INTR_DISABLE`
    2. `pcnt_unit_enable`, then `pcnt_unit_start`
    3. resets the task's `last_detents` baseline to the current count, so no
       phantom detents appear
    4. unparks the poll task
    5. sets last activity to now
  - `wake_isr` (IRAM): disables the interrupt on all three pins and notifies
    the encoder task. The task calls the wake callback.

- [ ] **Step 1: Implement the four functions above** and the park/unpark
  handshake: a flag checked at the top of the poll loop, plus a binary
  semaphore for "parked" and a task notification to resume. Update
  `s_last_activity_us` where a detent delta ≠ 0 or a debounced button edge
  is accepted.
- [ ] **Step 2: Static check.**
  - `gpio_wakeup_enable/disable`, `gpio_isr_handler_add/remove` and
    `esp_sleep_enable_gpio_wakeup` match `driver/gpio.h` / `esp_sleep.h`
    (gpio.h:201/212, esp_sleep.h:511).
  - `pcnt_unit_disable` releases the PCNT PM lock (`pulse_cnt.c`).
  - The GPIO ISR service is installed before `encoder_sleep_enter` is
    called. `gps.c` installs it today; make `encoder_init()` call
    `gpio_install_isr_service(0)` too, treating `ESP_ERR_INVALID_STATE` as
    OK.
- [ ] **Step 3: Review Focus 1 test, done during Task 6's checkpoint.**
  Leave the knob resting between two detents, wait for sleep, and watch the
  log for 2 minutes. Expected: at most one
  `encoder: sleep entry aborted, retrying` line, then a single
  `sleep: enter`, and no wake until the knob is touched.

---

### Task 5: Display sleep

**Files:**
- Modify: `main/display.h`, `main/display.c`

**Interfaces:**
- Produces (`display.h`):
  - `esp_err_t display_sleep_enter(void);`:
    1. parks the LVGL task: sets a flag, then takes and releases
       `display_lock(-1)`, so any `lv_timer_handler()` in progress has
       finished. The task then blocks on a notification and calls no LVGL
       functions until unparked
    2. `display_backlight_set(false)`
    3. `esp_lcd_panel_disp_on_off(s_panel, false)`
    4. `esp_lcd_panel_disp_sleep(s_panel, true)`
  - `esp_err_t display_sleep_exit(void);`:
    1. `esp_lcd_panel_disp_sleep(s_panel, false)`
    2. `esp_lcd_panel_disp_on_off(s_panel, true)`
    3. under `display_lock(-1)`: `lv_obj_invalidate(lv_screen_active())`,
       then `lv_refr_now(NULL)`
    4. `display_backlight_set(true)`
    5. unparks the LVGL task
  - `bool display_is_asleep(void);`

- [ ] **Step 1: Implement** the three functions and the park check in
  `lvgl_task`. The ILI9163 sleep and on/off functions already exist
  (`ili9163.c:280/288`). `SLPIN`/`SLPOUT` already wait 120 ms each.
- [ ] **Step 2: Static check.** `esp_lcd_panel_disp_on_off`,
  `esp_lcd_panel_disp_sleep`, `lv_obj_invalidate`, `lv_refr_now` and
  `lv_screen_active` exist with these signatures (esp_lcd and
  managed_components lvgl headers).

---

### Task 6: Sleep mode module and UI hooks

**Files:**
- Create: `main/sleep_mode.c`, `main/sleep_mode.h`
- Modify: `main/CMakeLists.txt` (add `sleep_mode.c`)
- Modify: `main/main.c` (call `sleep_mode_init()` after `ui_app_start()`)
- Modify: `main/app_ui/ui_app.c` (drop input during the wake swallow; boot
  blocker)
- Modify: `main/app_ui/ui_journeys.c` (flash-work blocker)

**Interfaces:**
- Consumes:
  - Task 4: `encoder_sleep_enter/exit`, `encoder_last_activity_us`,
    `encoder_set_wake_callback`, `encoder_btn_pressed`
  - Task 5: `display_sleep_enter/exit`
  - Task 2: `gps_power_set_screen_awake`
- Produces (`sleep_mode.h`):
  - `typedef enum { SLEEP_BLOCK_BOOT = 1 << 0, SLEEP_BLOCK_JOURNEY_IO = 1 << 1 } sleep_block_t;`
  - `esp_err_t sleep_mode_init(void);`: starts with `SLEEP_BLOCK_BOOT`
    set. Its task has priority 3, any core, stack 4096.
  - `void sleep_mode_block(sleep_block_t reason, bool on);`
  - `bool sleep_mode_is_asleep(void);`
  - `bool sleep_mode_drop_input(void);`: true from wake until the button is
    released AND no activity for 300 ms, or until 1000 ms after the wake,
    whichever comes first
  - `int64_t sleep_mode_ms_since_wake(void);`: time since the last wake, or
    since boot if there hasn't been one
  - `#define SLEEP_TIMEOUT_MS 60000`, `SLEEP_SWALLOW_QUIET_MS 300`,
    `SLEEP_SWALLOW_MAX_MS 1000`
  - `sleep_mode_block`, `sleep_mode_is_asleep`, `sleep_mode_drop_input` and
    `sleep_mode_ms_since_wake` must be safe to call before
    `sleep_mode_init()`, using static state with atomic or critical-section
    access. The journey worker and the LVGL timers start before it. The same
    goes for Task 2's `gps_power_set_*` setters before `gps_config_start()`:
    they set the variable and notify only if the task exists.

- [ ] **Step 1: Task loop.** `ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1000))`.
  - **Awake:** if there are no blocks and
    `now - encoder_last_activity_us() ≥ SLEEP_TIMEOUT_MS`, enter sleep:
    1. `display_sleep_enter()`
    2. `encoder_sleep_enter()`. On `ESP_ERR_INVALID_STATE`: run
       `display_sleep_exit()`, log
       `encoder: sleep entry aborted, retrying`, and try again next tick
    3. `gps_power_set_screen_awake(false)`
    4. set asleep and log `sleep: enter`
  - **Asleep:** on a notification from the wake callback:
    1. `encoder_sleep_exit()`
    2. record the wake time (this starts the swallow window)
    3. `display_sleep_exit()`
    4. `gps_power_set_screen_awake(true)`
    5. clear asleep and log `sleep: wake (<ms> ms)` (entry to backlight on)
- [ ] **Step 2: `ui_app.c`.**
  - In `encoder_timer_cb`, when `sleep_mode_drop_input()` is true, drain
    the queue and discard everything.
  - Track `booting()` and call `sleep_mode_block(SLEEP_BLOCK_BOOT, booting())`
    when it changes. This already runs in LVGL context.
- [ ] **Step 3: `ui_journeys.c`.** In the worker, wrap every request
  (LIST, LOAD, START, STOP, DELETE) in
  `sleep_mode_block(SLEEP_BLOCK_JOURNEY_IO, true)` /
  `sleep_mode_block(SLEEP_BLOCK_JOURNEY_IO, false)`.
- [ ] **Step 4: Static check.**
  - No LVGL call in `sleep_mode.c`.
  - `ui_app.c` and `ui_journeys.c` include `sleep_mode.h` (the include path
    `"."` already covers `main/`).
- [ ] **Step 5: CHECKPOINT. User flashes and runs on battery** (USB
  unplugged, then plugged in to read the log afterwards; or on USB, where
  sleep mode still runs but light sleep doesn't). Expected:
  - Untouched for 60 s: the screen goes dark and the backlight is off. On
    USB the log shows `sleep: enter`, and about 5 s later
    `mode PERIODIC -> STANDBY (journey=0 screen=0)`.
  - One detent wakes it: the picture comes back in about 0.25 s, on the
    same screen, with no screen change.
  - A press-and-hold to wake doesn't press the hovered button.
  - The log shows `sleep: wake` and `mode STANDBY -> PERIODIC`, and the
    Position screen updates within about 10 s. This and the next three
    bullets are the Review Focus tests.
  - **Review Focus 2:** wake within 5 s of sleep entry. The mode never
    shows STANDBY, or returns to PERIODIC within 10 s.
  - **Review Focus 3:** in a dark room, the backlight never flickers during
    5 minutes asleep.
  - **Review Focus 4:** stop a long journey, then leave it alone. Sleep is
    entered only after the `Saved`/list refresh log, and the journey loads
    fine afterwards.
  - With a journey recording (works indoors): let it sleep for 10 minutes,
    then wake. The log shows the mode stayed PERIODIC (`journey=1 screen=0`)
    throughout, and NMEA bursts kept arriving. Optional, outdoors when
    convenient: walk during those 10 minutes, and the journey's distance
    and track have grown after waking.
  - **Review Focus 5:** with USB connected, the above still works and logs
    keep flowing.

---

### Task 7: Background cadence, BMP581 rate, UI staleness

**Files:**
- Modify: `main/main.c` (service loop)
- Modify: `main/bmp581.c` (ODR)
- Modify: `main/app_ui/ui_data.c` (staleness rule)

**Interfaces:**
- Consumes: `sleep_mode_is_asleep()`, `sleep_mode_ms_since_wake()` (Task 6),
  `gps_power_get_state()` (Task 2).

- [ ] **Step 1: Service loop.**
  - The loop delay is 1000 ms awake and 5000 ms asleep.
  - Work is scheduled by elapsed `esp_timer` seconds, not loop counts:
    - barometer: every pass
    - battery: every 5 s awake, 60 s asleep
    - status log: every 10 s awake, 60 s asleep
  - Keep `vTaskDelayUntil`, and re-base `last_wake` after the asleep/awake
    switch so it doesn't race to catch up.
- [ ] **Step 2: BMP581.** Change `s_cfg.odr` from `BMP5_ODR_50_HZ` to the
  5 Hz constant in `components/bmp5/bmp5_defs.h`. Confirm the name, and
  that OSR 16x press / 2x temp is valid at that ODR per the BMP5 API's
  OSR/ODR check. If not, lower the press OSR to the highest valid value.
- [ ] **Step 3: `ui_data.c` staleness.** Replace the fixed `GPS_STALE_MS`
  test at line 211 with a pure helper:
  `static bool gps_is_live(const nav_snapshot_t *nav, gps_power_state_t st, int64_t ms_since_wake)`
  - false if `!nav->has_gps || nav->gps_age_ms < 0`
  - true if `ms_since_wake < 20000`, so the last fix is shown with no
    pop-up while the GNSS is coming out of standby
  - otherwise `gps_age_ms ≤ (st == GPS_POWER_REFRESH ? 5000 : 20000)`
- [ ] **Step 4: CHECKPOINT.** Expected:
  - while asleep on USB, the status log appears once a minute, not every
    10 s
  - after waking, Position and Journey Editor show the last position with
    no "no gps connection" pop-up, then live updates
  - during a journey with the screen on, the pop-up never flashes between
    fixes

  Final real-world check: a full charge with a journey recording and the
  screen mostly asleep. Note the hours.
