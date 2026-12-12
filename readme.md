# syncc locator

A handheld GPS tracker I designed and built from scratch: custom ESP32-S3 board, LC86G GNSS receiver, BMP581 barometer, a 1.8" TFT, and a single rotary encoder for all input. It records hikes, shows where you are on an offline topo map, tracks elevation, and runs on a 2000 mAh LiPo.

It's meant to feel like a dedicated outdoor GPS (think old Garmin eTrex) rather than a phone app. No touchscreen, no phone, no internet. Everything it needs is already on the device.

<!-- PHOTO: hero shot of the device, ideally outside / on a pack strap -->

<!-- VIDEO: 20-30 s clip of booting up, spinning through screens, starting a journey -->

---

## Contents

- [What it does](#what-it-does)
- [Hardware](#hardware)
- [Screens](#screens)
- [Controls](#controls)
- [How it works](#how-it-works)
- [Offline maps](#offline-maps)
- [Building and flashing](#building-and-flashing)
- [Repo layout](#repo-layout)
- [Known issues and Rev B notes](#known-issues-and-rev-b-notes)
- [Credits](#credits)

---

## What it does

- **Records journeys.** Start, pause, resume, and stop a trip. Each one is saved to flash with distance, moving time, average and max speed, total ascent and descent, min/max altitude, and the full track.
- **Shows a live topo map** of your surroundings (trails, roads, water, contour lines) with your track drawn on top. The maps are built on a PC from OpenStreetMap and USGS elevation data and flashed to the device.
- **Tracks elevation** with the barometer. The altimeter calibrates itself against GPS altitude and keeps a 32-minute elevation history even when you aren't recording anything.
- **Lets you review old trips.** Scroll through saved journeys, see their stats, and view their track and elevation profile. Delete the ones you don't want.
- **Lasts.** The GPS, the screen, and the ESP32 all duty-cycle aggressively. The device sleeps after a minute without input and shuts itself off cleanly before the battery is empty.
- **Doesn't lose data.** A journey in progress is checkpointed to flash every minute, so a crash or a dead battery costs at most about a minute of track.

---

## Hardware

<!-- PHOTO: bare PCB, front and back -->

| Part | What it does |
|---|---|
| **ESP32-S3-WROOM-1 N8R8** | Main MCU. 8 MB flash, 8 MB octal PSRAM |
| **Quectel LC86G** | GNSS receiver (GPS + Galileo + QZSS), UART at 115200, plus 1PPS |
| **Bosch BMP581** | Barometric pressure and temperature, over I2C |
| **DT018BTFT-SHB** | 1.8" 128x160 TFT, ILI9163 controller, SPI at 20 MHz |
| **Rotary encoder with push switch** | The only input. 24 detents per revolution |
| **MCP73831** | Single-cell LiPo charger, fed from USB-C |
| **AP3012** | Boost converter that drives the backlight from an 8.8 V rail (switchable) |
| **654065 LiPo** | 2000 mAh, 3.7 V |
| **USB-C** | Charging, flashing, and log output over the S3's native USB Serial/JTAG |

Battery voltage is measured with a plain 100k/100k divider into the ADC, with no fuel gauge IC. See [Battery](#battery) for how that becomes a percentage.

### Pinout (Rev 1)

| Signal | GPIO | Notes |
|---|---|---|
| BAT_SENSE | 5 | ADC1_CH4, VBAT / 2 |
| BMP581 SCL / SDA | 4 / 21 | see [known issues](#known-issues-and-rev-b-notes); the schematic has 6 / 7 |
| LCD RST / DC / CS / SDA / SCL | 8 / 9 / 10 / 11 / 12 | write-only SPI, TE not connected |
| Encoder switch | 13 | active low |
| GPS UART TX → LC86G RX | 14 | |
| GPS UART RX ← LC86G TX | 15 | |
| GPS 1PPS | 16 | used for diagnostics only |
| Charger STAT | 17 | doesn't work on this rev, see below |
| Boost SHDN | 18 | backlight on/off |
| USB D- / D+ | 19 / 20 | native USB |
| Encoder A / B | 47 / 48 | read with the PCNT peripheral |

### Enclosure

<!-- PHOTO: enclosure, open and closed. Add a link to the STL / CAD if you publish it -->

A screwless 3D-printed case with a backpack clip on the back.

---

## Screens

There are six screens arranged in a ring. A fast spin of the encoder moves to the next or previous screen, and it wraps around at the ends.

```
Journey Editor → Elevation → Position → Journey Viewer → Journey Graph Viewer → Settings ─┐
      ↑                                                                                   │
      └───────────────────────────────────────────────────────────────────────────────────┘
```

Every screen except the boot screen has a status bar with the clock (local time from GPS, DST handled), the battery gauge, and a small pinging dot animation that only plays while a journey is recording.

<!-- SCREENSHOT/PHOTO: all six screens side by side -->

**Boot.** Plays an animation, then fades into the main UI.

**Journey Editor.** Start or end a journey, and see the elapsed time (paused time not counted). A "pause journey" button shows up only while you're recording. There's also a looping campfire animation, because why not.

**Elevation.** Current altitude, peak altitude, and an altitude-over-time chart. While you're recording it shows the journey's profile. Otherwise it shows the barometer history since power-on, so the screen is useful even without a GPS fix.

**Position.** Latitude and longitude in degrees/minutes/seconds, satellite count, fix status with an estimated accuracy (`GPS FIX +10ft`, from HDOP), your average speed on the current journey, and the live map.

**Journey Viewer.** Pick a journey (the one in progress, or any saved one, labeled by start time like `11/05 3:04 PM`) and see elevation gain, distance, average speed, and total time.

**Journey Graph Viewer.** The selected journey's track shape and elevation profile, plus its peak altitude. This is also where you delete journeys. The two viewer screens share one selection, so picking a trip on one picks it on the other.

**Settings.** Switches for metric/imperial units and 12/24-hour time (both saved across reboots), plus a temperature readout from the barometer.

If something is wrong, a small pop-up slides in under the status bar: `no gps connection` on screens that need a fix, `altimeter disabled` on the elevation screen if the BMP581 dies, and `save failed` everywhere if a journey couldn't be written.

---

## Controls

Everything is done with one knob. The trick that makes this work is that the firmware looks at **how fast** you turn it, not just which way.

| Input | What happens |
|---|---|
| **Slow turn** | Moves the highlight between buttons/switches on the current screen, or scrolls an open journey list |
| **Fast spin** | Next / previous screen (one screen per flick) |
| **Press** | Presses the highlighted button, opens/closes a list, or flips a switch |

Some smaller things:

- The highlight clears itself after 5 seconds idle and whenever you change screens. An open list closes after 10 seconds.
- Buttons act on **release**, and show a pressed state while held.
- Deleting a journey needs a second press within 3 seconds (`confirm delete?`).
- The pause button stays faint until it's highlighted, and the highlight skips it when you aren't recording.

### Velocity-based gesture detection

`main/encoder_gesture.c` is pure logic (no FreeRTOS, no hardware), fed timestamped detents from a task polling the PCNT every 2 ms. The scheduler tick is 1 kHz just so these timestamps are accurate.

- **Velocity** comes from the time between consecutive detents, smoothed with an EMA (α = 0.4).
- **Fast mode** starts at ≥ 30 detents/s **and** at least 4 detents in the same direction. A quick two- or three-click adjustment can never change the screen by accident.
- **Hysteresis:** once fast, a gesture stays fast until it drops below 15 detents/s, reverses, or goes idle for 150 ms. That way the slowing tail of a flick doesn't get read as a bunch of slow steps.
- **Buffering:** slow detents are held for up to 110 ms before they're applied. That's just long enough to cover the 100 ms a minimal fast gesture takes, so the start of a flick never edits anything, and it's short enough that slow turning still feels instant.
- **Cooldown:** after a screen change, nothing happens for 300 ms (longer than the 200 ms slide animation). One flick only ever moves one screen, and leftover spin doesn't poke at the new screen.

All of these are `#define`s at the top of `encoder_gesture.h` and can be changed at runtime.

---

## How it works

### Firmware architecture

ESP-IDF 6.0 + FreeRTOS, with LVGL 9.4 for the UI. The screen layouts are designed in SquareLine Studio (`ui/`), and everything that makes them live is hand-written in `main/app_ui/`.

| Task | Priority | Job |
|---|---|---|
| `gps` | 5 | Reads NMEA over UART, parses RMC + GGA, hands fixes to `nav_state` |
| `encoder` | 4 | Polls the PCNT and button, classifies gestures, queues events |
| `lvgl` | 3 | Rendering, timers, UI input (pinned to core 1) |
| `gps_cfg` | 2 | LC86G setup, power modes, recovery |
| `ui_journeys` | 2 | All journey flash I/O, so the UI never stalls on LittleFS |
| `main` | 1 | Samples the barometer every second, reads the battery, runs the watchdog, logs a health line |

`nav_state` sits between the drivers and everything else. It holds the latest merged GPS + barometer snapshot behind a mutex, so the UI and the journey recorder never touch hardware directly.

Each module initializes on its own. If one fails, it gets logged and skipped, and the rest of the device keeps working (for example, no barometer just means no altitude).

### GPS power management

The LC86G draws about 34 mA while tracking, which is more than everything else combined, so most of the power work is here (`gps_config.c`).

At boot the module is set to GPS + Galileo + QZSS only, RMC and GGA output only, EASY orbit prediction on, and its "fitness" navigation mode for walking speeds. Those settings are saved to the module's own flash, because its backup RAM is lost every time the board powers off.

After that it moves between modes depending on whether a journey is recording and whether the screen is on:

| Mode | When | What the receiver does |
|---|---|---|
| **Acquiring** | First fix after power-on, or after a 5 min outage | Continuous 1 Hz until a fix (max 10 min, at most once per 30 min) |
| **Refresh** | 60 s after the first fix, then every 30 min | Continuous 1 Hz to download ephemeris, then saves nav data |
| **Periodic** | Recording or screen awake | Module's built-in duty cycle: 5 s on / 5 s asleep |
| **Parked** | Neither, for 5+ seconds | Wakes for 3 s per hour; wakes on demand in ~0.4 s |

The obvious way to idle the receiver, its standby command (`$PAIR003`), turned out to be a trap. During bench testing it could leave the module completely deaf until a full power cycle. So "off" is really periodic mode with a very long sleep. If the module ever stops talking (no NMEA for 30 s, or 3 failed mode changes in a row), the firmware tries to wake it and retries with exponential backoff, from 5 s up to 5 min.

The UI holds onto the last good fix for 20 s, so the display doesn't flicker between `GPS FIX` and `NO FIX` on every periodic cycle.

### Sleep

After 60 seconds with no input:

1. The encoder stops its pulse counter and arms a GPIO wake on its pins, so the chip can actually light-sleep.
2. LVGL stops, and the backlight and panel turn off.
3. The GPS is told the screen is asleep and parks after 5 s, unless a journey is recording.
4. The main loop slows from 1 s to 5 s (battery checks from 5 s to 60 s).

Underneath that, the ESP32 is always scaling between 160 and 40 MHz and light-sleeping whenever every task is blocked.

**Waking is deliberately picky.** Any edge on an encoder pin wakes the chip, but the screen stays dark for a 250 ms window while it watches the encoder. Only a press or a real flick (more than one detent of net rotation) turns the screen on. If it was just a bump in the backpack, it goes straight back to sleep without touching the display or the GPS. The input that woke it is also swallowed, so the wake-up spin or press doesn't do anything on screen.

When you plug in a computer, the USB Serial/JTAG driver blocks light sleep so the log console keeps working.

### Altimeter

Altitude comes from pressure plus a sea-level reference. If that reference is just the standard 1013.25 hPa, the weather alone throws it off by about 27 ft per hPa. So the reference is **auto-calibrated from GPS**:

- It averages 5 good fixes (5+ satellites, HDOP ≤ 2.5) and picks the sea-level pressure that makes the barometer agree with GPS altitude.
- A fix that disagrees with the running average by more than 30 m is treated as a multipath spike and skipped. Three in a row restart the average.
- It reruns every 30 minutes to follow the weather.
- It **never** recalibrates while a journey is recording, since the jump would show up as fake climb.
- The reference is saved to NVS, so the next boot starts close to correct even before there's a fix.
- A manual calibration (known altitude, or a QNH from a weather report) overrides it for the rest of that boot.

Ascent and the elevation chart are relative, so they're accurate even before any calibration.

### Journey recording

Not every GPS fix gets counted. `journey_manager.c` filters out the junk:

- **Fixes** with HDOP > 5 or fewer than 4 satellites are dropped entirely.
- **Jitter:** moves under 3 m don't add distance, and altitude changes under 1 m don't add ascent.
- **Jumps:** a segment faster than 50 m/s is a position glitch, so it isn't counted toward distance or max speed.
- **Gaps:** after 30 s with no good fix, distance restarts from the next fix instead of drawing a straight line across the gap.
- **Pause:** while paused nothing is recorded, ground covered isn't counted, and paused time is left out of the average speed.
- **Track points** are only stored when you've moved 5 m, climbed 3 m, or 30 s have passed. Stats still use every accepted fix, so long trips stay small.

**Storage:** journeys live on a 2 MB LittleFS partition as simple binary files (a header with the stats, then the points). File names carry the local start time: `journey_20261105_150400.bin`.

**Crash safety:** while recording, new points are appended to `active.part` every 60 s (or every 60 points). If the device resets or dies, the next boot turns that file into a normal saved journey.

**If the flash is full,** the save fails, but the journey **stays active with all its data** and keeps recording. You can delete an old trip and try stopping again.

Loading a saved journey for the charts streams the file in small chunks and picks 100 evenly spaced points. It needs the same amount of RAM no matter how long the trip was.

### Battery

The STAT pin doesn't work and there's no fuel gauge, so the percentage comes from the voltage alone. I ran a full light-load discharge (about 10 hours, 3,563 samples, from 4.04 V down to the cutoff) and turned it into a 21-point lookup table with linear interpolation. Each reading averages 50 ADC samples using the ESP32's factory ADC calibration.

<!-- IMAGE: discharge curve plot -->

**Low-battery shutdown:** the board has no load switch, so "off" means:

1. Save the journey.
2. Park the GPS.
3. Put the panel in sleep, turn off the backlight boost, and put the BMP581 in deep standby.
4. Put the ESP32 in deep sleep.

It takes 3 low readings in a row to trigger, so one dip during a GPS search doesn't shut it down. The percentage shown is rescaled so that 0% is exactly where it cuts off.

When you press the button to wake it, it **stays off** until the battery is back to at least 5%. That avoids the boot → sag → shutdown loop you'd get with a nearly flat cell.

### Watchdog

Each long-running task registers with the longest silence it should ever have and checks in on every loop. Tasks that wait on purpose (GPS parked, screen asleep, empty work queue) mark themselves idle so they aren't mistaken for a hang.

The main loop feeds the hardware watchdog only while every task is healthy. If one hangs, its name is written to RTC memory and the chip restarts. The next boot logs which task it was. If the main loop itself hangs, the hardware watchdog resets the chip after 30 s.

### UI details

- **Frame animations** (campfire, recording dot) use my own player, `ui_frame_anim.c`, instead of SquareLine's generated one. SquareLine's version sorts frames by file name (so 1, 10, 11, …, 2), clips frames, and drifts every loop. Mine plays only while its screen is visible and resumes on the same frame. Scaled frames are resampled once into PSRAM so LVGL doesn't rescale them on every redraw.
- **Refresh:** labels update twice a second and charts every 5 s, but only on the screen you're looking at (or the one sliding in). Text is only redrawn when it actually changes.
- **First frame before the backlight:** the backlight stays off until the first frame is drawn, at boot and on every wake, so you never see a flash of garbage.
- **Units** are converted only at the edges. Internally it's always meters, mph, °C, and Pa, so switching units never touches stored data.

---

## Offline maps

<!-- PHOTO: close-up of the position screen showing trails + contours -->

The Position screen draws a 109x83 px map at **1 px = 10 m** (about 1.1 x 0.8 km), north-up and centered on you.

**Layers, bottom to top:**

1. Gray background
2. 200 m UTM grid
3. 20/40 m contours, plus brighter major contours
4. Water
5. Roads
6. Trails
7. Your current track in lime green, at full resolution
8. A position dot

The map only redraws when you've moved at least a pixel or the track has changed.

**On the device:** map data lives in a raw 4.4 MB flash partition, split into 2 km tiles on the UTM zone 19N grid. Each tile is a list of polylines in whole meters, grouped by layer. At boot the tile index is checked with a CRC and loaded into PSRAM, and a 4-tile LRU cache keeps redraws fast.

**On the PC:** `tools/mapgen/` is a Python pipeline that pulls OpenStreetMap extracts from Geofabrik (trails, roads, water) and USGS 3DEP 1 arc-second elevation data (contours). It cuts them into tiles and writes `maps.bin`, then prints a size breakdown per region and layer and tells you if it won't fit. `--preview` renders each region to a PNG in the device's colors so you can check it before flashing. The pipeline has its own pytest suite.

**Current coverage** (see `tools/mapgen/regions.json`):

- Boston
- Western Connecticut, from Danbury down to the coast
- The White Mountains, NH (40 m contours to fit)

Flashing the firmware never touches the maps partition, so maps survive app updates. Full instructions are in [`tools/mapgen/README.md`](tools/mapgen/README.md).

---

## Building and flashing

You need **ESP-IDF 6.0.x**. The component manager pulls in LVGL 9.4 and `joltwallet/littlefs` automatically.

```
idf.py set-target esp32s3
idf.py build
idf.py -p COMx flash monitor
```

`sdkconfig.defaults` sets everything the project needs: 8 MB flash, octal PSRAM, the custom partition table, power management, a 1 kHz tick, and the USB console.

To add maps, build `maps.bin` with `tools/mapgen` and write it to the `maps` partition with `parttool.py` (see the [mapgen README](tools/mapgen/README.md)). Without maps, the Position screen still shows the grid, your track and position, with a small `NO MAP` note in the corner.

### Partition table

| Name | Size | Use |
|---|---|---|
| nvs | 24 KB | settings, altimeter calibration |
| phy_init | 4 KB | |
| factory | 1.5 MB | firmware |
| coredump | 64 KB | crash dumps |
| journeys | 2 MB | LittleFS, saved trips |
| maps | 4.4 MB | raw map tiles from `mapgen` |

### Serial log

With USB plugged in, the device prints a health line every 10 seconds:

```
gnss PERIODIC | sys G-E-Q | easy on 3d | nav saves 4 (0 failed), last 212 s ago | ref 840 s ago
baro 1342 ft (cal gps, 1016.40 hPa) | 968.9 hPa | 21.3 C / 70.3 F
batt 81% 3871 mV | fix OK q1 sats 9 hdop 0.9 | 42.339871, -71.088502 | alt 1342 ft (gps 1351 ft) | 2.6 mph | trip REC
```

<!-- Replace with a real log snippet from your device -->

---

## Repo layout

```
main/                 firmware
  app_ui/             UI glue: navigation, controls, live data, charts, map, animations
  gps.c               NMEA reader + parser
  gps_config.c        LC86G setup and power policy
  nav_state.c         merged GPS + baro state, altimeter auto-calibration
  journey_manager.c   recording, filtering, storage, crash recovery
  encoder.c           PCNT + button, sleep/wake
  encoder_gesture.c   velocity-based gesture classifier
  sleep_mode.c        screen timeout and wake confirmation
  power_off.c         low-battery shutdown
  watchdog.c          task supervisor
  battery.c           ADC + discharge curve
  bmp581.c            barometer + calibration
  map_store.c         map partition reader and tile decoder
  geo_utm.c           lat/lon → UTM
  display.c, ili9163.c  panel driver + LVGL port
ui/                   SquareLine Studio export (generated, don't hand-edit)
components/bmp5/      Bosch BMP5 SensorAPI
tools/mapgen/         map builder (Python)
docs/                 design notes for power saving and the map
```

---

## Known issues and Rev B notes

Things I'd change on the next board, and what's still rough:

- **Charger STAT pin is useless.** With USB unplugged it's clamped low through the charger's unpowered VDD, so it always reads "charging." The firmware ignores it, so there's no charging indicator. Fix: pull STAT up from VBUS, or add a separate VBUS sense line.
- **BMP581 moved off-board.** The schematic routes it to GPIO6/7. On my unit it's a separate module wired to GPIO21/4.
- **Temperature reads high.** The barometer sits inside a sealed case with the ESP32, GPS, and backlight, so it reads somewhere between ambient and "inside of the box." There's a `BMP581_TEMP_OFFSET_C` hook, but a fixed offset can't fully fix it. It needs better sensor placement and a vent.
- **No power switch latch.** "Off" is deep sleep plus a parked GPS, not truly zero current. A load switch would fix this.
- **Time zone is hard-coded** to US Eastern in `main.c`.
- **Maps are UTM zone 19N only**, which covers New England. Other areas would need per-tile zones.
- **No way to get journeys off the device** yet besides dumping the partition. GPX export over USB is the obvious next feature.
- **Battery life** hasn't been fully measured since the power-saving work. <!-- add measured runtime: screen on / recording with screen off / idle -->

---

## Credits

- [LVGL](https://lvgl.io) for the graphics library, and [SquareLine Studio](https://squareline.io) for the screen layouts
- [Bosch Sensortec BMP5 SensorAPI](https://github.com/boschsensortec/BMP5_SensorAPI), BSD-3-Clause
- [joltwallet/esp_littlefs](https://github.com/joltwallet/esp_littlefs)
- Map data © [OpenStreetMap](https://www.openstreetmap.org/copyright) contributors (ODbL), extracts from [Geofabrik](https://download.geofabrik.de)
- Elevation data: [USGS 3D Elevation Program](https://www.usgs.gov/3d-elevation-program)

Designed and built by Evan Demers / SYNCC.
