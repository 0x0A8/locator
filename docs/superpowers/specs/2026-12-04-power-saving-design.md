# Power saving: GPS duty cycling, sleep mode, ESP32-S3 light sleep

Date: 2026-12-04. Status: draft for approval.

## Intent

The Locator runs about 2 hours on a charge from a 2000 mAh LiPo. The
original hope was 20 h. The user's real requirement is at least about 6 h;
20 h is a nice-to-have. Today nothing in the firmware saves
power:

- The LC86G runs continuously with all five constellations on: 34 mA typical
  for the LC86G (LA) (LC86G Hardware Design v1.1, Table 28). LC86GLAMD is the
  (LA) variant.
- The ESP32-S3 runs at a fixed 160 MHz with power management off
  (`CONFIG_PM_ENABLE` unset). A 2 ms encoder poll task, the LVGL task and a
  1 kHz tick keep it busy.
- The backlight (8.8 V boost through 750 ohms, `BOOST_SHDN_N` on GPIO18) is
  switched on at boot (`ui_app.c:226`) and never off. LVGL redraws all the
  time.

The device is a handheld GPS tracker. It has to keep recording a journey
reliably while it sits in a pocket with the screen off.

## Goals

1. **Journey active (not paused):** the GNSS uses the module's own periodic
   power-saving mode (`$PAIR690`). It sleeps between fixes and delivers a fix
   at least once every 10 s. Target cycle: about 8 s (3 s run + 5 s sleep).
2. **No journey (or journey paused):**
   - While the screen is awake, the GNSS runs in the same periodic mode, so
     the Position screen keeps updating (user's choice).
   - When sleep mode starts, the GNSS is **parked**: periodic mode with a
     3 s run per 3600 s (`$PAIR690,2,3,3600,3,3600`), sleep lock on. It is
     woken on demand with `$PAIR690,0`; on the bench, data was back within
     about 360 ms every time. `$PAIR003` standby is never used (see Bench
     results).
   - A screen wake starts periodic mode again, which gives a fresh fix within
     a few seconds.
   - At boot the screen is awake, so periodic mode starts once configuration
     is done.
2b. **Orbit-data refresh (user approved):** the GNSS runs continuously
   (periodic mode off, 1 Hz) for 60 s, then saves its navigation data
   (`$PAIR511`). This happens:
   - after the first valid fix following power-on
   - again whenever more than 2 h have passed since the last refresh

   Reason: a receiver needs about 30 s of uninterrupted tracking to download
   ephemeris, and short periodic runs never give it that. During a journey
   the window temporarily replaces the cycle (fixes every second, so the 10 s
   requirement still holds). If the GNSS is parked when the 2 h mark
   passes, the refresh waits for the next time the GNSS runs anyway; it
   never wakes the GNSS by itself (my call).
3. **Constellations:** GPS + Galileo + QZSS only (`$PAIR066,1,0,1,0,1,0`),
   saved with `$PAIR513`.
4. **Sleep mode:** after 60 s with no encoder input (rotation or press), the
   device enters sleep mode:
   - backlight off (boost off)
   - display panel off and asleep (`DISPOFF` + `SLPIN`)
   - LVGL completely stopped: no rendering, no LVGL timers
   - background work reduced (see Design, part E)
   - the ESP32-S3 in automatic light sleep whenever nothing is running

   Any encoder rotation or press wakes it. Sleep mode applies both when the
   device is idle and while a journey is recording. Recording continues
   normally while asleep.
5. **The input that wakes the device only wakes it.** It is consumed: it does
   not change screens, move the hover or press a button.
6. **ESP32-S3 power management is always on:** dynamic frequency scaling plus
   automatic light sleep with tickless idle, not only in sleep mode. Light
   sleep is blocked only while something needs the chip awake.

## Non-goals

- Backlight dimming. The hardware only switches the boost on or off. PWM on
  `BOOST_SHDN_N` is not attempted.
- Deep sleep. It would reboot the chip and lose the active journey, the UI
  state and the boot-time GPS setup. Light sleep keeps RAM and wakes in
  milliseconds.
- Hardware changes. There is no ESP pin for the GNSS RESET_N or its power.
- Changes to the generated SquareLine files in `/ui`.
- Changes to the journey file format.
- Timed backup mode (`$PAIR650`). Its minimum is 10 s, which gives a fix only
  every 12-13 s. Rejected (see Approaches).

## Anti-goals (failure even if it "works")

- Losing journey points or corrupting a journey file because of sleep.
- Leaving the GNSS unable to respond. The ESP cannot reset or power-cycle
  it, so a module that stops listening stays dead until the user turns the
  device off.
- Wake-up input acting on the UI.
- Breaking USB logging and debugging while plugged in.

## Constraints and facts

Sources: LC26G(AB)&LC76G&LC86G GNSS Protocol Specification V1.1 ("Spec") and
LC86G Hardware Design V1.1 ("HD"), plus local ESP-IDF v6.0.2 sources.

**LC86G (LA)**
- Tracking and acquisition: 34 mA typical, 56 mA peak (HD Table 28). Hot
  start TTFF 1 s; warm start with EASY 2 s (HD Table 3).
- `$PAIR690,<Mode>,<FirstRun>,<FirstSleep>,<SecondRun>,<SecondSleep>` (Spec
  2.3.49):
  - Mode: 0 off, 1 smart periodic, 2 strict periodic.
  - Run/Sleep: 3-518400 s.
  - SecondRun/SecondSleep are used "when there is no signal". They are 0 or
    3-518400, and SecondSleep can be 0 only if SecondRun is 0.
  - Query with `$PAIR691`.
- Enabling FLP, ALP or GLP turns periodic mode off (Spec 2.3.47/51/53).
- `$PAIR066` (Spec 2.3.15): the (LA) supports GPS + Galileo + QZSS. The
  module reboots on this command.
- `$PAIR062,<type>,<N>`: outputs a sentence type every N fixes, 0 = off
  (Spec 2.3.12). Type numbers: GGA 0, GLL 1, GSA 2, GSV 3, RMC 4, VTG 5,
  ZDA 6, GRS 7, GST 8, GNS 9.
- `$PAIR003` (Spec 2.3.3): on LC86G the CPU sleeps, and it keeps accepting
  commands only if `$PAIR382,1` was ACKed first. The `$PAIR002` note (Spec
  2.3.2) says LC86G "no longer supports" `$PAIR002` to power on after
  `$PAIR003`. The two notes contradict each other. This has never run on
  this hardware (nothing calls `gps_power_sleep()`).
- Standby current and the periodic-mode sleep-stage current are not
  published.
- `V_BCKP` stays powered while the device is on, so RTC RAM survives standby
  and periodic sleep (hot starts).

**ESP-IDF v6.0.2 / ESP32-S3**
- PCNT creates an `ESP_PM_NO_LIGHT_SLEEP` (or `APB_FREQ_MAX`) lock and holds
  it while the unit is enabled (`esp_driver_pcnt/src/pulse_cnt.c:1008`). The
  encoder blocks light sleep unless the unit is disabled.
- The UART driver holds `APB_FREQ_MAX` only during TX (`uart.c:1590/1630`).
  RX needs a clock that does not change with DFS: `UART_SCLK_XTAL` is
  supported on S3.
- UART wakeup on S3 uses the active-edge threshold mode. The waking
  characters are lost (sleep_modes.rst, "UART Wakeup").
  `CONFIG_PM_POWER_DOWN_PERIPHERAL_IN_LIGHT_SLEEP` would disable UART wakeup,
  so leave it off.
- The SPI master holds its PM lock only during transactions.
- `CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION` is available on S3. With it, light
  sleep is blocked while the USB Serial/JTAG port is connected to a host.
- `CONFIG_FREERTOS_HZ=1000` stays (the encoder gesture timing needs 2 ms
  polls). It is compatible with tickless idle.

**Project structure**
- Encoder events: encoder task (2 ms) -> queue -> LVGL timer
  (`ui_app.c encoder_timer_cb`, 20 ms).
- Journey start/stop/pause happen in `ui_journeys.c` (worker task, lines
  ~115-119 and 425).
- Keep the existing layering: hardware drivers, GPS/altitude processing,
  journey recording/storage and LVGL UI stay separate.

## Approaches considered (GPS during a journey)

1. **Module periodic mode (`$PAIR690`). Chosen by the user.** It is set once
   per journey and the module cycles run/sleep on its own. The ESP sends no
   commands each cycle, so a failed wake can't leave the GNSS dead.
   Sleep-stage current and whether commands are accepted during the sleep
   stage are unknown, and the bench test (part A) answers both.
2. **ESP-driven standby cycling (`$PAIR003`/`$PAIR002` every cycle).** Any
   interval works, but every cycle depends on the wake command the spec
   contradicts itself about. It adds command traffic and retries each cycle,
   and its standby current is unknown and possibly mA-level, since the sleep
   lock keeps the module CPU awake. Rejected.
3. **Timed backup (`$PAIR650,<s>`).** Lowest sleep current (about 35 uA, HD
   3.3.3), but the minimum is 10 s plus a 1-3 s restart and fix, so a fix
   only every 12-13 s. That misses the 10 s requirement. Rejected.

Fallback, not chosen: FLP (`$PAIR730`) keeps the module at 1 Hz with internal
duty cycling, plus `$PAIR062` to output every 5th fix. Use it only if
periodic mode fails the bench test. FLP does not support GPS + Galileo; it
would need GPS + BDS + QZSS or GPS + GLONASS + QZSS.

## Design

### A. Bench test first

Nothing below may rely on unverified LC86G behaviour. The first deliverable
is a temporary, removable test hook. It can be a console command or a
compile-time test mode in `gps_config`; the builder picks. The user runs it on
the hardware, and the results are recorded in this doc before parts B-E are
built on them.

The bench runs indoors with **no satellite signal** (user's constraint). It
tests only that commands are ACKed and that NMEA output starts and stops.
Fix quality and PPS are checked outdoors later, as an optional step.

1. **Standby wake:** `$PAIR382,1` (ACKed) -> `$PAIR003` -> wait 30 s ->
   `$PAIR002` -> NMEA resumes? Repeat at least 20 times, including waits of
   5 min. Also check whether an ESP reboot while the GNSS is in standby is
   recoverable. The existing boot path assumes it is.
2. **Periodic mode:** send `$PAIR690,2,3,5,10,5` (strict) and log raw NMEA
   with timestamps. Check:
   - how many fixes come per run stage, and how many are valid
   - the actual cycle length
   - whether `$PAIR` commands are ACKed during the sleep stage
   - whether `$PAIR690,0` exits periodic mode cleanly
   - whether the setting survives an ESP reboot (the module stays powered)
   - whether the PPS pulses during the run stage

   Repeat with smart mode (1).
3. (No current meter is available, so the tests judge behaviour only, not
   current.)
4. **Sleep lock in periodic mode (my call):** run test 2 both with
   `$PAIR382,1` in effect and with `$PAIR382,0` sent before `$PAIR690`.
   - The lock keeps the module CPU awake and may cancel the sleep-stage
     saving.
   - Ship with the lock off only if every command sent during a run stage
     is ACKed and `$PAIR690,0` always works across the test runs.
   - Otherwise ship with the lock on.
   - No long soak test (user's decision). The orbit-data refresh (goal 2b)
     is the guard against slow starts as orbit data ages.

Outcomes:
#### Bench results (no signal, 2026-12-04)

Round 1 (`$PAIR003` standby and periodic mode):
- **A:** standby/wake cycles passed (user report; 1/12 pasted:
  `ack382=OK ack003=OK ack002=OK nmea=yes`).
- **D** (smart mode, lock on):
  - exit OK
  - average gap 5273 ms, matching the 5 s no-signal sleep
  - queries ACKed in sleep stages 6/6 and in run stages 19/19
- **B, C:** passed by user report (lines not pasted).
- **F: FAILED.**
  - Sequence: after an ESP restart in periodic mode, `$PAIR690,0` OK ->
    `$PAIR382,1` OK -> `$PAIR003` got no ACK in 5 tries.
  - The module went deaf. After the next restart it answered nothing (67
    wake attempts), and only a power cycle recovered it.
- `$PAIR491` (EASY status) is not supported by this module.

Round 2 ("parking" instead of standby; `$PAIR003` never sent):
- **P:** 10/10 rounds woke on command.
  - Parked with `$PAIR690,2,3,600,3,600`; the module went quiet about
    9 s later.
  - `$PAIR690,0` was sent 5-50 s into the sleep.
  - It was ACKed in about 6 ms, and RMC/GGA resumed in 359-360 ms at 1 Hz.
- **R:** after an ESP restart while parked, `$PAIR690,0` woke it in 360 ms.

Decisions:
- `$PAIR003` is never used. "Standby" becomes PARKED (periodic mode with a
  long sleep) and is woken with `$PAIR690,0`.
- Sleep lock stays on (`GPS_CFG_PERIODIC_SLEEP_LOCK 1`). It is proven with
  commands in sleep stages; lock-off (C) was not pasted.
- Periodic mode stays strict (2).
- The boot path wakes a silent module with `$PAIR690,0` (proven by R), so
  `GPS_CFG_BOOT_QUIET_MS` stays 3000.

- If (1) fails, idle mode cannot rely on standby. Stop and come back to the
  user. A likely alternative is periodic mode with a long sleep in idle.
- If (2) fails, use the FLP fallback for journeys. This also means changing
  the constellations (see Approaches) and checking back with the user.

### B. GNSS power policy (`gps_config.c` / `.h`)

`gps_config` keeps owning all `$PAIR` traffic. The bare sleep/wake requests
are replaced by two inputs that the gps_config task turns into a GNSS mode.
The builder picks the exact names.

- **Inputs:**
  - `gps_power_set_journey(bool recording)`: true while a journey is active
    and not paused.
  - `gps_power_set_screen_awake(bool awake)`.
- **Modes:**
  - **PERIODIC** when `recording || screen_awake`. Order: if parked,
    `$PAIR690,0` and wait for NMEA, then
    -> `$PAIR690,<mode>,3,5,<second run>,<second sleep>`.
  - **PARKED** otherwise. Order: `$PAIR382,1` ->
    `$PAIR690,<mode>,3,3600,3,3600`. Never `$PAIR003`.
  - **REFRESH** (goal 2b) overrides PERIODIC for its 60 s: `$PAIR690,0`, run
    at 1 Hz, then `$PAIR511`, then back to whatever the inputs say. If the
    inputs drop to PARKED mid-window, the window is abandoned (no save) and
    retried the next time the GNSS runs (my call).
- **Debounce:** the task applies changes from its own loop, so a quick
  sleep/wake/sleep collapses into one transition. PARKED is entered only
  after the inputs have asked for it for about 5 s (my call).
- **At boot:** the existing configuration runs, then the inputs decide.
  The first valid fix starts the first REFRESH.
- **ACQUIRING (added after the final review, user-approved):** until the
  first valid fix of a power-on, PERIODIC is replaced by continuous 1 Hz
  (`$PAIR690,0`). V_BCKP is switched, so every power-on is a warm or cold
  start, and 10 s periodic runs may never decode ephemeris. ACQUIRING is
  capped at 300 s of time spent searching; time spent parked does not
  count. When the cap runs out without a fix, the GNSS falls back to
  PERIODIC and logs a warning. The first fix goes straight to REFRESH, so
  the 60 s window starts at the fix. This applies only after power-on,
  not after an unpark.
- **Who calls it:**
  - The journey worker in `ui_journeys.c`: start or resume -> recording
    true; stop or pause -> false.
  - The sleep-mode module (part D): screen awake true/false on wake and on
    sleep.
- **Run-time saves:** the old "first save 180 s after the first fix" rule is
  replaced by the save at the end of each REFRESH window.
- **Constellations:** the boot check changes from "all five on" to "exactly
  GPS + Galileo + QZSS". `constellations_all_on` becomes a "matches target"
  flag. Same one-try `$PAIR066` rule (the module reboots), then `$PAIR382,1`
  again and `$PAIR513`.
- **NMEA output:** at boot, turn off every sentence except RMC and GGA
  (`$PAIR062,<type>,0` for GLL, GSA, GSV, VTG, ZDA, GRS, GST, GNS), then save
  with `$PAIR513`. `gps.c` only decodes RMC/GGA. Shorter bursts mean less ESP
  awake time.
- **Periodic parameters:**
  - Strict mode (2), run 3 s, sleep 5 s.
  - When there's no signal: second run 10 s, second sleep 5 s. This gives a
    longer window to reacquire without stretching the normal cycle.
  - Constants live in `gps_config.c`; the values are finalized from the
    bench test.
  - Hard limit: run + sleep ≤ 10 s when a signal is present.
- **Nav-data saves (`$PAIR511`):**
  - each REFRESH window ends with one
  - a save when parking (at most every 15 min), replacing the old
    standby-entry save
  - the fix rate stays ≤ 1 Hz, so the multi-Hz wrapping is not needed
- **Journey points:** every valid fix the module sends is passed to
  `journey_update()` as today. That's 1-3 per run stage; the existing 3 m
  segment filter handles jitter.
- **Stale-data warning:** the warning in `main.c` (`GPS_STALE_MS` 5000) is
  adjusted. Warn only in PERIODIC, after more than 2 full cycles without a
  fix pair (for example 20 s).

### C. ESP32-S3 power management (`sdkconfig.defaults`, `main.c`, drivers)

- `sdkconfig.defaults`:
  - `CONFIG_PM_ENABLE=y`
  - `CONFIG_FREERTOS_USE_TICKLESS_IDLE=y`
  - `CONFIG_USJ_NO_AUTO_LS_ON_CONNECTION=y`

  The builder may add `CONFIG_PM_SLP_IRAM_OPT` / `CONFIG_PM_RTOS_IDLE_OPT` if
  IRAM allows.
- `esp_pm_configure()` early in `app_main`: max 160 MHz, min 40 MHz (XTAL),
  `light_sleep_enable = true`.
- **GPS UART (`gps.c`):**
  - `source_clk = UART_SCLK_XTAL`, so the baud rate survives DFS.
  - Enable UART wakeup on UART1 (`uart_set_wakeup_threshold` +
    `esp_sleep_enable_uart_wakeup`) with a small edge threshold.
  - On RX activity, the GPS task takes an `ESP_PM_NO_LIGHT_SLEEP` lock. It
    releases the lock after RX has been quiet for about 1.5 s, which means
    the run stage has ended.
  - The first partial sentence of each burst is lost to the wakeup. That's
    acceptable: it's counted as a bad checksum, and it's normally the first
    (often invalid) fix of a run stage.
- **`gps_config`:** holds the same no-light-sleep lock for the whole of any
  `pair_cmd()` exchange and any wake/transition. ACKs must never be lost to
  sleep.
- **Pin states in light sleep (found while building Task 4):** with tickless
  idle on, `CONFIG_ESP_SLEEP_GPIO_RESET_WORKAROUND` (default on the S3) selects
  `PM_SLP_DISABLE_GPIO`. At boot every GPIO gets a "disabled, floating" sleep
  configuration that applies automatically in light sleep, unless the pin
  opts out with `gpio_sleep_sel_dis()`. The UART driver opts out its TX/RX.
  The firmware opts out:
  - BOOST_SHDN_N (18), so the backlight stays off
  - LCD RST (8) and CS (10)
  - BMP581 I2C (6, 7), which uses the internal pull-ups
  - encoder A/B/SW (47, 48, 13), re-applied after every `gpio_wakeup_disable()`
    because that call turns isolation back on
- **PPS ISR:** stays diagnostic. It doesn't fire in light sleep, which is
  fine.
- **Later tuning, not required now:** wake on PPS for the 2nd and later fixes
  of a run, and drop the lock after each RMC+GGA pair. This would cut ESP
  awake time from about 3 s per cycle to about 0.3 s per fix. Only do it if
  measurements show the ESP is a big share of journey current.

### D. Sleep mode (new module, e.g. `main/sleep_mode.c/.h`)

Sleep mode is a small state machine, AWAKE <-> ASLEEP. It owns the
inactivity timer. It sits between the drivers and the UI: it calls the
display, encoder and GPS APIs, and the UI only reports activity.

- **Activity source:** the encoder task records the time of the last raw
  encoder activity (any detent change or button edge) and tells
  `sleep_mode`. This doesn't use `lv_display_get_inactive_time()`, because
  LVGL is stopped while asleep.
- **Timeout:** `SLEEP_TIMEOUT_MS = 60000`. Sleep is not entered:
  - during the boot animation
  - while the journey worker is saving, loading or deleting (flash work in
    progress)
- **Entering sleep (in this order):**
  1. Stop LVGL: the LVGL task finishes its current `lv_timer_handler()`, then
     blocks on a notification. No LVGL timers run, no rendering.
  2. Backlight off (`board_boost_set(false)`).
  3. Panel `disp_on_off(false)`, then `disp_sleep(true)` (`SLPIN`; the
     driver already waits 120 ms).
  4. Encoder to wake mode:
     - stop the 2 ms poll loop (the task blocks on a notification)
     - `pcnt_unit_stop` + `pcnt_unit_disable`, which releases the PCNT PM
       lock
     - enable GPIO wakeup on A (47), B (48) and SW (13): `gpio_wakeup_enable`
       with the level opposite to each pin's current level, plus
       `esp_sleep_enable_gpio_wakeup()`
  5. Main service loop switches to its sleep cadence (part E).
- **Waking (any encoder GPIO wake, handled in task context, not in the
  ISR):**
  1. Disable GPIO wakeup on the encoder pins. Re-enable PCNT and restart the
     poll loop.
  2. Swallow the waking input: drop any encoder events until the button is
     released and no detent has arrived for about 300 ms, with a hard cap of
     about 1 s. This keeps a long press from turning into a press, and a
     spin from turning into navigation.
  3. Panel `disp_sleep(false)` (`SLPOUT`, 120 ms), then `disp_on_off(true)`.
  4. Resume LVGL: invalidate the active screen, `lv_refr_now()`, then
     backlight on. The first frame is drawn before the light comes on, as at
     boot. Expected wake latency is about 150-250 ms.
  5. Call `gps_power_set_screen_awake(true)` (part B). Entering sleep calls
     it with false.
  6. Reset the inactivity timer.
- **Encoder wake reliability:** a GPIO level wake fires on a pin change from
  its rest level. Rest levels vary by detent position, so the wake level is
  taken from each pin's live level at sleep entry. The builder must check
  that no pin can sit at its wake level at entry (that would wake
  immediately), and that a single detent reliably wakes the device.
- **API sketch:** `sleep_mode_init()`, `sleep_mode_note_activity()`,
  `sleep_mode_is_asleep()`, and a hook so other modules can block sleep
  briefly (`sleep_mode_block(bool)`, used by the journey worker).

### E. Background work while asleep

- **Main service loop (`main.c`):**
  - barometer every 5 s instead of 1 s (the altitude history uses 20 s
    bins, so it still fills)
  - battery every 60 s instead of 5 s
  - status log every 60 s instead of 10 s

  The loop already uses `vTaskDelayUntil`, so tickless idle sleeps through
  the gaps.
- **GPS fixes still update `nav_state`.** The GPS task already calls
  `nav_state_on_gps()`, which reads the barometer, so journey altitude is
  unchanged.
- **BMP581:** drop the output data rate from 50 Hz to a low rate (for example
  5 Hz) or use forced mode. The builder picks a valid OSR/ODR pair from the
  BMP5 API. It is read at most once a second.
- **`gps_cfg` task:** its 1 s tick can stay. Each tick is a brief wake. The
  builder may stretch it when the state is stable.
- **LVGL timers** (label refresh 500 ms, charts 5 s, campfire animation,
  `ui_controls` tick, journey-list debounce) don't run while LVGL is
  stopped. Nothing to change in them.

### F. UI staleness while the GNSS sleeps on purpose (my call)

`ui_data.c` has its own `GPS_STALE_MS` (5000). Past that it shows "NO GPS" /
"#SAT --" and fades in the "no gps connection" pop-up. With fixes only every
~8 s, or only on wake, that would flash in normal use. Make the staleness
check aware of the GNSS mode, via a getter from `gps_config`:

- **PERIODIC:** stale only after 2 full cycles without a fix pair (about
  20 s, the same as the log warning).
- **REFRESH:** keep the current 5 s threshold.
- **During a wake:** the screen comes on while the GNSS is still coming out
  of parking. For the first 20 s after a wake:
  - show the last fix's values
  - don't show the pop-up

  After that the PERIODIC rule applies.

## Power estimate (unverified; measure on battery, USB unplugged)

| State | GNSS | ESP32-S3 | Display |
|---|---|---|---|
| Journey, screen asleep | ~34 mA x 3/8 + unknown sleep-stage ≈ 13-15 mA | light sleep, awake ~3 s per 8 s ≈ 4-7 mA | ~0 |
| Idle, screen asleep | parked (unknown sleep-stage current, plus a 3 s run per hour) | mostly light sleep ≈ 1-2 mA | ~0 |
| Screen awake | as above | awake (PCNT lock) ~20-40 mA | backlight ~20-25 mA |

There is no current meter, so no measurements. Battery life is judged by run
time on a full charge.

**Mismatch to keep in mind:** 2000 mAh over 2 h means about 1 A average.
Even today's firmware should draw only about 100-150 mA by the datasheet
figures above, which would already be about 13-20 h. Firmware savings alone
may not explain or fix the 2 h. Possible causes:

- the 3.3 V regulator dropping out while the battery is still well charged
- a battery that isn't delivering its rated capacity
- the on-screen percentage misreporting
- a hardware fault drawing current

This is tracked outside this design.

## Left to the builder

- Exact API names and file split for sleep mode and the GPS mode API.
- The bench-test hook format (console command vs. compile-time mode). It
  must be removable.
- UART wakeup edge threshold, the RX-quiet timeout, and the wake-swallow
  timings, within the bounds above.
- BMP581 OSR/ODR choice.
- Optional IRAM-placement PM options.
- How the LVGL task is paused and resumed (notification, semaphore, or a
  flag around `lv_timer_handler()`), as long as no LVGL code runs while
  asleep.
- Verifying every ESP-IDF API against the local v6.0.2 sources. The user
  builds and flashes; the builder does not run `idf.py build` or `flash`.
