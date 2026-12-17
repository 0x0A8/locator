# Position screen map: trails, roads, water, contours

Date: 2026-12-06. Status: approved by the user 2026-12-06.

## Intent

The Position screen's 109x83 relative-track chart (`ui_position_chart`) shows
only the shape of the active journey, with no context. The user wants it
replaced by a small topographic map around the current GPS position:
trails, roads, streams/rivers/lakes, and elevation contours, with the
recorded track drawn on top so they can see where they've been against the
trails. Everything is stored in on-board flash. There is no Wi-Fi or download
path. The map data is built on a PC by a Python script from free public data
and flashed once.

Coverage for now: the Boston region, lower western Connecticut, and the New
Hampshire White Mountains.

## Goals

1. **Map view (user's choice):** fills exactly the box the chart uses today:
   109x83 px, `LV_ALIGN_CENTER`, x = -2, y = 23 on `ui_Position`. Fixed
   scale of **1 px = 20/3 m** (view about 727 m x 554 m; was 10 m, changed
   2026-12-16 to a fixed 1.5x zoom, with mapgen simplifying to 3.33 m and
   dropping contours under 100 m to match). **No zoom control.**
2. **North-up, centered on the current position** (my proposal, user OK'd),
   with a position marker at the center.
3. **Layers and colors (user's choice for colors, my starting hex values, to be
   tuned on the real panel).** Drawn bottom to top:

   | Layer | Color | Width |
   |---|---|---|
   | Background | gray `#5A5A5A` | — |
   | Grid, every 200 m on the UTM grid | faded green `#4E6B52` | 1 px |
   | Contours, every 20 m | thin white, minor `#C8C8C8` | 1 px |
   | Contours, every 100 m | brighter white `#FFFFFF` | 1 px |
   | Water (streams, rivers, canals, coastline, lake/pond outlines) | blue `#3D7FD9` | 1 px |
   | Roads, minor | darker gray `#383838` | 1 px |
   | Roads, major (motorway–secondary) | darker gray `#383838` | 2 px |
   | Trails | brownish gray `#9C8B78` | 1 px |
   | Recorded track | **lime green `#7CFC00`** (user's choice) | 2 px |
   | Position marker | white 7 px round dot with a 1 px black outline (user request; was a square) | — |

   The grid moves with the map (fixed to real-world UTM coordinates, like
   gridlines on a paper map). The minor and major contour shades, the
   major/minor road widths and the marker style are my calls.
4. **Track:** the active journey's points (same source the chart uses today:
   `journey_graph_lats/lons` under `journey_lock`), at **full resolution**,
   not the 100-point downsample `copy_live_graph` makes for the chart. At 10
   m/px a downsampled track would cut corners across trails. When no
   journey is recording, no track is drawn.
5. **Flash layout (user's sizes):** factory ≥ 1.5 MB, journeys 2 MB, the rest
   is maps.
6. **Python pipeline** `tools/mapgen/` turns public data into one `maps.bin`
   that fits the maps partition, and reports its size per region and layer.

## Non-goals

- Zoom or multiple scales.
- Filled lake polygons (outlines only for now).
- Labels (trail names, road names, elevations).
- Heading-up rotation.
- Showing saved journeys on the map (the journey graph viewer keeps its
  existing chart).
- Loading maps at runtime (USB/Wi-Fi). Maps change only by reflashing the
  partition.
- Routing or navigation.

## Anti-goals

- The map must not make the Position screen sluggish or stall the encoder.
  A redraw must finish well under 100 ms at the 40 MHz DFS floor.
- Rebuilding or reflashing the app must not wipe or require reflashing the
  map data.
- No fake contours from buildings or tree canopy (hence a bare-earth DEM,
  below).
- The Position screen must stay usable with the maps partition empty or
  corrupt: background, grid, track and "NO MAP", never a crash.

## Constraints

- ESP32-S3-WROOM-1 N8R8: 8 MB flash, 8 MB octal PSRAM (`SPIRAM_USE_MALLOC`).
- Display ILI9163 128x160, LVGL 9, RGB565 (`CONFIG_LV_COLOR_DEPTH_16`),
  `LV_USE_CANVAS=y`.
- ESP-IDF v6.0.2. The user builds and flashes. Nothing is built or flashed for
  them.
- Power management: DFS 160/40 MHz with automatic light sleep. The Position
  screen's chart path refreshes every `CHART_REFRESH_MS` (5000 ms) in
  `ui_data.c`. GPS fixes arrive about every 8 s in periodic mode.
- The SquareLine export in `ui/` is regenerated. Generated files are never
  hand-edited.
- Python 3.11 is installed, but `python`/`pip` resolve to the ESP-IDF venv
  (`C:\Espressif\tools\python\v6.0.2\venv`). Map tooling must use its own
  venv.
- Windows host: dependencies must have Windows wheels (no GDAL/osmium-tool
  CLI installs).

## Approaches

Considered:

- **A. Pre-built vector tiles for everything (chosen by the user).** The
  script fetches OSM data for trails, roads and water, generates contours
  from a DEM, simplifies and quantizes the lines, and packs them into fixed
  square tiles in a raw flash partition. The firmware only decodes polylines
  and draws lines. This gives the simplest firmware and predictable draw time.
  Contours dominate the size, but the partition has room.
- **B. Vectors for OSM features plus an elevation grid, with contours
  generated on the device.** It might be smaller in the mountains and would
  give ground elevation at your position. The costs are more firmware
  (marching squares per redraw) and slower redraws. Not needed with ~4.4 MB
  available.
- **C. Pre-rendered raster tiles.** Dropped: images take far more storage
  and look muddy at 128x160.

## Design

### 1. Partition table (`partitions.csv`)

| Name | Type | SubType | Offset | Size |
|---|---|---|---|---|
| nvs | data | nvs | 0x9000 | 0x6000 |
| phy_init | data | phy | 0xF000 | 0x1000 |
| factory | app | factory | 0x10000 | 0x180000 (1.5 MB) |
| coredump | data | coredump | 0x190000 | 0x10000 |
| journeys | data | spiffs | 0x1A0000 | 0x200000 (2 MB) |
| maps | data | 0x40 | 0x3A0000 | 0x460000 (4.375 MB) |

Ends exactly at 0x800000. The current `build/locator.bin` is 1,311,376 bytes,
leaving ~255 KB (17%) of app headroom. The IDF build fails with a clear error
if the app outgrows 1.5 MB.

**Consequence the user must act on:** the journeys partition moves, so
existing saved journeys are lost. `journey_manager.c` mounts with
`format_if_mount_failed = true`, so the new partition self-formats on first
boot. The plan includes an optional backup step before the new table is
flashed: `parttool.py read_partition --partition-name journeys` while the
old table is still on the device.

`idf.py flash` writes the bootloader, partition table and app only. It does
not touch `maps`, so app reflashes keep the map data. `idf.py erase-flash`
erases it.

### 2. Projection and tiling

- **Everything is in UTM zone 19N meters (WGS84),** forced for all regions.
  Boston and the White Mountains are in zone 19. Lower western CT is in zone
  18, 1–2° west of the zone 19 boundary. The scale error there is about
  0.15%, which can't be seen at 10 m/px. One projection keeps the firmware
  math single-path, and the 200 m grid is the real UTM grid. In CT,
  "north-up" is grid north, about 3° off true north, and the grid isn't
  the zone 18 grid printed on paper maps. Neither is visible against the
  device's own data (accepted, my call).
- **Tiles are 2 km x 2 km,** aligned to UTM multiples of 2000 m. A
  1090x830 m view touches at most 2x2 tiles. Tile id = (floor(E/2000),
  floor(N/2000)), which fits in int16.
- Lines are clipped to the tile square. A line crossing a boundary is split,
  and its continuation lives in the neighbor tile, so drawing adjacent tiles
  is seamless.
- Only tiles with data are stored. The three regions are far apart, and the
  index lists only the tiles that exist.

### 3. `maps.bin` format (version 1, little-endian)

**Header (32 bytes):**

| Off | Type | Field |
|---|---|---|
| 0 | char[4] | magic `"LMAP"` |
| 4 | u16 | version = 1 |
| 6 | u8 | UTM zone = 19 |
| 7 | u8 | hemisphere = `'N'` |
| 8 | u16 | tile size in meters = 2000 |
| 10 | u16 | reserved = 0 |
| 12 | u32 | tile count |
| 16 | u32 | index offset (from start of file) |
| 20 | u32 | data offset (from start of file) |
| 24 | u32 | data size |
| 28 | u32 | CRC-32 of the index bytes |

**Index:** `tile count` entries of 12 bytes, sorted by (`tn`, `te`) for
binary search:

| Type | Field |
|---|---|
| i16 | `te` = floor(E / tile size) |
| i16 | `tn` = floor(N / tile size) |
| u32 | offset of the tile body, from the data offset |
| u32 | size of the tile body in bytes |

**Tile body:** layer blocks in draw order. A layer with no lines is
omitted.

```
layer block := layer_id:u8  polyline_count:varint  polyline*
polyline    := npts:varint(>=2)  x0:zz  y0:zz  (dx:zz dy:zz){npts-1}
```

- `varint` is unsigned LEB128. `zz` is a zigzag-encoded signed varint.
- Coordinates are in whole meters relative to the tile's SW corner (0..2000
  after clipping). Deltas are between consecutive points.
- Layer ids, in draw order: 1 contour minor, 2 contour major, 3 water line,
  4 water area outline, 5 road minor, 6 road major, 7 trail. The firmware
  draws by `layer_id`, not by block position, so a future reorder stays
  compatible. Unknown ids are skipped (the block can be walked without
  knowing the id).
- Colors and widths live in firmware, not in the file.

### 4. Python pipeline (`tools/mapgen/`)

Files:
- `tools/mapgen/requirements.txt`
- `tools/mapgen/regions.json`
- `tools/mapgen/mapgen.py`
- `tools/mapgen/README.md`, with setup:
  `py -3.11 -m venv tools/mapgen/.venv`, then install the requirements.

`.venv/` and the download cache (`tools/mapgen/cache/`) go in `.gitignore`.

**Dependencies:** `osmium` (pyosmium), `shapely>=2`, `pyproj`, `rasterio`,
`numpy`, `contourpy`, `scipy` (Gaussian blur), `requests`. All have Windows
wheels.

**`regions.json`** (starting boxes, user to correct):

| Region | Lat | Lon | Geofabrik extracts | Contour interval |
|---|---|---|---|---|
| boston | 42.20 – 42.55 | -71.35 – -70.90 | massachusetts | 20 m |
| fairfield_ct | 41.00 – 41.55 | -73.73 – -73.05 | connecticut | 20 m |
| white_mtns | 43.85 – 44.50 | -71.95 – -71.00 | new-hampshire | **40 m** (user's choice) |

The contour interval is set per region in `regions.json` (meters, not
feet). Major contours stay at multiples of 100 m in every region. With a
40 m interval, the lines at multiples of 200 m are the ones that land on a
100 m multiple, so the major interval for 40 m regions is **200 m** (my
call). An estimate put 20 m White Mountains contours alone at 2.5–3.5 MB,
which risks overflowing the 4.4 MB partition. If the file still doesn't
fit, the next lever is region box size; per-tile compression stays out of
v1.

The CT box stops at the NY line and the NH box at the ME line, so one state
extract covers each. Widening a box past a state line means adding that
state's extract to its list.

**Steps for each region:**

1. **Download (cached):**
   - Geofabrik `north-america/us/<state>-latest.osm.pbf`.
   - USGS 3DEP 1 arc-second DEM (bare earth, ~30 m), 1x1° GeoTIFFs from
     `https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/1/TIFF/current/<nXXwYYY>/USGS_1_<nXXwYYY>.tif`,
     where the name gives the tile's NW corner. The builder should confirm
     the exact path against the USGS bucket listing.
2. **OSM extraction** with pyosmium, locations on, multipolygons assembled
   for areas. Keep a way if any node is inside the region box. Then project
   to UTM 19N.
   - **Trails:** `highway` ∈ {path, footway, track, bridleway, steps}.
     Exclude `footway` ∈ {sidewalk, crossing, access_aisle} and
     `area=yes`.
   - **Roads:** `highway` ∈ {motorway, trunk, primary, secondary, tertiary,
     their `_link`s, unclassified, residential, living_street}.
     motorway–secondary (+links) are major; the rest are minor. `service`
     is excluded (driveways and parking aisles), which is my call.
   - **Water lines:** `waterway` ∈ {river, stream, canal}, plus
     `natural=coastline`, so Boston Harbor and Long Island Sound get a
     shoreline.
   - **Water areas:** `natural=water`, `waterway=riverbank`,
     `landuse=reservoir`, including multipolygon relations. Store the outer
     and inner rings as outlines. Drop areas smaller than 400 m² (2x2 px).
3. **Contours:**
   - Mosaic the DEM tiles covering the box.
   - Reproject to a 10 m UTM 19N grid (bilinear).
   - Gaussian blur, sigma ≈ 1.5 cells, to remove stair-stepping; the exact
     value is the builder's to tune.
   - Run `contourpy` at the region's interval (20 m or 40 m). A level is
     major if it is a multiple of 100 m (20 m regions) or 200 m (40 m
     regions), i.e. a multiple of lcm(interval, 100).
   - Drop contour pieces shorter than 150 m (was 50 m; cut to fit the partition).
4. **Simplify** every line with Douglas–Peucker at 5 m tolerance (0.5 px; was 3 m, cut to fit the partition),
   then round to whole meters and drop consecutive duplicate points.
5. **Tile:**
   - Clip each line to every 2 km tile it crosses (shapely `clip_by_rect`),
     then re-round.
   - Encode per section 3.
   - Merge all regions into one index. A tile shared by two regions (none
     today) merges its lines.
6. **Write** `tools/mapgen/out/maps.bin`. Print:
   - a table of bytes per region x layer
   - the total size against the partition size (0x460000)
   - the tile count

   Exit non-zero if the file is larger than the partition.
7. **Self-check:** re-decode every tile from the written file and confirm
   point counts match. Optionally (`--preview`) write a PNG per region drawn
   with the firmware colors at 1 px = 10 m, so output can be reviewed on the
   PC before flashing.

**Flashing** (README):

```
python %IDF_PATH%\components\partition_table\parttool.py --port COMx write_partition --partition-name maps --input tools\mapgen\out\maps.bin
```

Run it from an ESP-IDF shell. The partition table must already be flashed
(`idf.py flash` once after the table change).

### 5. Firmware

**SquareLine (user does this):** delete `ui_position_chart` (and its axis
children) from the Position screen and re-export. After that,
`ui_chart_bind(&s_pos_chart, ui_position_chart, NULL)` (`ui_data.c:696`) and
the `ui_chart_show_track(&s_pos_chart, ...)` call (`ui_data.c:522`) no longer
compile. The firmware change below removes both, so the export and the
firmware change go in together.

**New: `main/map_store.c/.h`** (map data access)
- `esp_err_t map_store_init(void)`, called once at boot:
  - find the partition with `esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
    ESP_PARTITION_SUBTYPE_ANY, "maps")`
  - read and validate the header (magic, version, zone, offsets inside the
    partition)
  - read the index into PSRAM and check its CRC

  On any failure, log it and mark maps unavailable (not fatal).
- `bool map_store_available(void)`.
- `const uint8_t *map_store_tile(int16_t te, int16_t tn, size_t *len)`:
  - binary-search the index
  - return the tile body from a small LRU cache (4 entries, PSRAM, filled
    with `esp_partition_read`)
  - return NULL if there is no tile

  The LVGL task is the only caller.
- `esp_partition` is used through `esp_partition`/`spi_flash` (add to
  `REQUIRES`).

**New: `main/geo_utm.c/.h`**: `void geo_utm_from_latlon(double lat, double
lon, int zone, double *e, double *n)`. Standard WGS84 transverse Mercator
(Krüger series or the USGS formula), in double. Unit-check against pyproj
for one point per region; reference values go in a comment.

**New: `main/app_ui/ui_map.c/.h`** (the view)
- `void ui_map_init(lv_obj_t *screen)`:
  - create an `lv_canvas` 109x83, `LV_COLOR_FORMAT_RGB565`, buffer in PSRAM
    (~18 KB), at `LV_ALIGN_CENTER`, x = -2, y = 23
  - create a hidden "NO MAP" label (smallest existing font) in the canvas's
    top-left corner
- `void ui_map_refresh(bool have_pos, double lat, double lon)`:
  - convert the center to UTM; the view is center ± (545 m, 415 m)
  - **skip the redraw** if the center moved less than 10 m (1 px), the
    journey point count is unchanged, and nothing else changed (maps
    availability, first show)
  - otherwise draw in this order:
    1. fill the background
    2. grid lines at multiples of 200 m
    3. for each of the ≤4 tiles: decode and draw layers 1–7 in order. Map a
       point at tile-relative (x, y) to pixel px = (tileE + x − viewE0) / 10,
       py = (viewN1 − (tileN + y)) / 10.
    4. the track
    5. the marker

  Lines are drawn by **our own integer Bresenham into the canvas buffer**
  (1 px and a 2 px variant), with Cohen–Sutherland clipping to the canvas,
  then `lv_obj_invalidate`. My call: per-segment `lv_draw_line` tasks are
  too slow for thousands of segments under the software renderer, and
  anti-aliasing isn't wanted at this size.
- **"NO MAP"** is shown when maps are unavailable or none of the tiles the
  view touches exist. The background, grid, track and marker still draw.
- **No position ever:** background only. The existing "no gps connection"
  popup covers it.
- **Track cache:**
  - keep a PSRAM array of the active journey's points already converted to
    UTM (int32 meters)
  - on refresh, under `journey_lock`, convert only the points added since
    last time
  - the cache is keyed on the active journey's identity (its `start_time`
    from `journey_get_active()`, or a generation counter if that is cheaper
    to expose), not only the point count. A new journey started while away
    from the Position screen must not leave old points behind.
  - if the key changes, the count shrinks, or no journey is active, reset
  - draw only segments with an endpoint near the view, as one connected
    line in lime at 2 px

**Changes in `main/app_ui/ui_data.c`:**
- drop `s_pos_chart` and its bind
- call `ui_map_init(ui_Position)` in the same init where the charts are
  bound
- in `refresh_charts`, the `ui_Position` branch calls `ui_map_refresh`
  with the position the labels show (`c->fix ? last_fix : last valid
  position held by ui_data`), and `have_pos` = a position exists
- the 5 s chart timer and the on-show refresh path stay as they are. My
  call: a fix arrives about every 8 s, so a faster map timer gains nothing.

**Init order:** `map_store_init()` runs from `app_main` before the UI starts.
It does not depend on LittleFS.

**`main/CMakeLists.txt`:** add `map_store.c`, `geo_utm.c`,
`app_ui/ui_map.c`, and `esp_partition` to `REQUIRES`.

### 6. Verification (the user runs on hardware)

- The build fits in 1.5 MB.
- Boot log shows the maps header, tile count and index CRC OK.
- With an empty maps partition: "NO MAP", no crash.
- In each region: trails, roads and water line up with reality while walking
  a known trail.
- Redraw time: log `esp_timer_get_time()` around a redraw in downtown Boston
  (densest roads). It must stay well under 100 ms.
- Journey recording: the lime track follows the walked path and survives
  stop/start of a new journey (resets).

## Left to the builder

- Exact Gaussian sigma, minimum contour length, area threshold and
  simplification tolerance, tuned using `--preview` PNGs.
- The pyosmium handler structure, and whether to pre-filter the PBF by bbox
  for speed.
- The LRU cache policy details.
- Thick-line (2 px) rasterization method.
- The "NO MAP" font and placement within the corner.
- The final hex colors after viewing on the panel.
