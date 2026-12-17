# mapgen: build the Locator's map partition

`mapgen.py` builds `out/maps.bin` from free public data. The data covers
the regions in `regions.json` and includes trails, roads and water from
OpenStreetMap, plus contour lines from the USGS 3DEP 1 arc-second elevation
model, which is bare earth with no trees or buildings. The file goes into
the device's `maps` flash partition (0x3A0000, 4,587,520 bytes).

The design is in `docs/superpowers/specs/2026-12-06-position-map-design.md`,
and the file format is in `lmap/fmt.py`, which must match `main/map_store.c`.

## Setup (once)

This tool uses its own virtual environment. Never install these packages
into the ESP-IDF Python environment that `python`/`pip` point at.

```
py -3.11 -m venv tools\mapgen\.venv
tools\mapgen\.venv\Scripts\python.exe -m pip install -r tools\mapgen\requirements.txt
```

## Run the tests

```
tools\mapgen\.venv\Scripts\python.exe -m pytest tools\mapgen\tests -v
```

## Build maps.bin

```
tools\mapgen\.venv\Scripts\python.exe tools\mapgen\mapgen.py --preview
```

- **First run:** downloads roughly 0.5–1 GB into `tools\mapgen\cache\`
  (Geofabrik state extracts and USGS DEM tiles). Later runs reuse the
  cache.
- **Output:** a size table per region and layer, the total against the
  partition size, and a line like
  `selfcheck tile te=165 tn=2345 polylines=812 points=9120`. Write that
  line down: the device logs the same line at boot when the maps are
  flashed correctly.
- **`--preview`** writes `out\<region>.png` at the device scale (1 px = 20/3 m) in the device
  colors, so you can check the result before flashing.
- **`--only white_mtns`** builds one region, which is handy for checking
  sizes.
- **Exit code 2:** the file doesn't fit the partition. Shrink a region box
  in `regions.json`. The White Mountains already use 40 m contours.

## Tuning `regions.json`

Each region has:
- a lat/lon box
- the Geofabrik state extract(s) that cover it (US state names as in
  `https://download.geofabrik.de/north-america/us/`)
- a contour interval in meters

Major (brighter) contours are every 100 m in 20 m regions and every 200 m
in 40 m regions.

A box that crosses a state line needs that state's extract added to its
`extracts` list, otherwise the far side has contours but no trails, roads
or water.

## Flashing (first time, in this order)

Run these from an ESP-IDF shell, with `COMx` being your port.

1. **Back up saved journeys (optional).** The new partition table moves the
   journeys partition, which wipes it. Run this **before** flashing the new
   table, while the old one is still on the device:
   ```
   python %IDF_PATH%\components\partition_table\parttool.py --port COMx read_partition --partition-name journeys --output journeys_backup.bin
   ```
2. **Build and flash the firmware** (`idf.py flash`). This writes the new
   partition table. Journeys reformat themselves on first boot. The boot log
   shows `maps: unavailable (...)` until step 3.
3. **Write the maps:**
   ```
   python %IDF_PATH%\components\partition_table\parttool.py --port COMx write_partition --partition-name maps --input tools\mapgen\out\maps.bin
   ```
   Reboot. The log shows `maps: <N> tiles, index crc ok` and the same
   `selfcheck tile ...` line `mapgen.py` printed.

`idf.py flash` never touches the maps partition, so app updates keep the
maps. `idf.py erase-flash` erases them. To update maps later, repeat
step 3 only.
