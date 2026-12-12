# Position Screen Map Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replace the Position screen's 109x83 track chart with a fixed-scale
(1 px = 10 m) topographic map built offline from OSM and USGS data, with the
active journey's track drawn on top.

**Architecture:**
- A Python pipeline (`tools/mapgen/`) builds one `maps.bin` of 2 km UTM-19N
  vector tiles, which is flashed to a raw `maps` partition.
- Firmware reads tiles with `esp_partition_read` (`map_store`), projects
  lat/lon to UTM (`geo_utm`), and rasterizes lines with its own Bresenham
  into an LVGL canvas (`ui_map`). The `ui_data.c` chart timer drives it.

**Tech Stack:**
- Python 3.11 with pyosmium, shapely 2, pyproj, rasterio, numpy, contourpy,
  scipy, requests, Pillow and pytest.
- ESP-IDF v6.0.2 (`C:/esp/v6.0.2/esp-idf`), LVGL 9
  (`managed_components/lvgl__lvgl`), esp_partition.

**Spec:** `docs/superpowers/specs/2026-12-06-position-map-design.md`.
Read it first. The format tables, OSM tag filters, colors and region boxes
are there, and this plan doesn't repeat them except where a task pins a
value.

## Global Constraints

- **Do not run `idf.py build`, `flash` or `monitor`, and do not flash
  anything.** The user builds and flashes.
  - Verify every ESP-IDF and LVGL API name and signature against the local
    headers (`C:/esp/v6.0.2/esp-idf/components`,
    `managed_components/lvgl__lvgl/src`) before using it.
  - Firmware tasks end in a **CHECKPOINT**. Stop there until the user
    reports the stated log lines.
- **No host C compiler exists** (no gcc). C is verified on hardware through
  boot-log self-tests. Python is verified with pytest.
- **Python always runs from `tools/mapgen/.venv`**
  (`tools/mapgen/.venv/Scripts/python.exe`). Never pip-install into the
  ESP-IDF venv that `python`/`pip` resolve to.
- **No git commits** unless the user asks. The tree is on `main` with a lot
  of unrelated uncommitted work.
- **Never edit generated SquareLine files in `/ui`.** The user deletes
  `ui_position_chart` in SquareLine.
- **Exact values, shared by Python and C. Define them once on each side and
  keep them identical:**
  - magic `"LMAP"`, version 1, UTM zone 19, hemisphere `'N'`, tile size
    2000 m, header 32 bytes, index entry 12 bytes, little-endian
  - layer ids: 1 contour minor, 2 contour major, 3 water line, 4 water area
    outline, 5 road minor, 6 road major, 7 trail
  - maps partition: offset 0x3A0000, size 0x460000 (4,587,520 bytes),
    subtype 0x40, label `maps`
  - view: 109x83 px at 10 m/px. The center pixel is (54, 41), so the view
    origin is E0 = cE − 545, N1 = cN + 415, and pixel
    (px, py) = (floor((E − E0)/10), floor((N1 − N)/10)).
  - colors and widths: the spec's Goals table 3 (the track is `#7CFC00` at
    2 px)
  - contour intervals: boston and fairfield_ct 20 m (major every 100 m);
    white_mtns 40 m (major every 200 m)
  - grid every 200 m

## Review Focus

1. **View straddling tile corners at a region edge** (some of the ≤4 tiles
   missing): draw the tiles that exist, with no "NO MAP". Test in Task 6
   (self-test case) and Task 7 (CHECKPOINT walk).
2. **Maps partition erased (all 0xFF), corrupt, or missing from an old
   partition table:** "NO MAP", background, grid and track still draw,
   no crash. Test in Task 6 (log line) and Task 7 (CHECKPOINT).
3. **Truncated or corrupt tile body** (a varint runs past `len`): the
   decoder stops at the end of the buffer and draws what it has. Tests in
   Task 1 (Python) and Task 6 (C self-test on a truncated copy).
4. **Long journeys** (thousands of track points, many far off-view): no
   int overflow in the pixel maths, and off-view segments are skipped
   cheaply. Test in Task 7 (clip the segment in int32 meters before
   rasterizing; CHECKPOINT redraw timing).
5. **Odd OSM/DEM geometry:**
   - a way with one node in the box
   - invalid multipolygons
   - a clip result that is a Point or GeometryCollection
   - DEM nodata
   These are skipped and counted, never a crash. Tests in Tasks 2, 3 and
   4.

---

### Task 1: `maps.bin` format (Python encoder/decoder) and the mapgen venv

**Files:**
- Create: `tools/mapgen/requirements.txt`
- Create: `tools/mapgen/lmap/__init__.py`
- Create: `tools/mapgen/lmap/fmt.py`
- Create: `tools/mapgen/tests/test_fmt.py`
- Modify: `.gitignore` (add `tools/mapgen/cache/` and `tools/mapgen/out/`)

**Interfaces:**
- Produces (`lmap/fmt.py`):
  - `LAYER_CONTOUR_MINOR=1 … LAYER_TRAIL=7`, `TILE_SIZE_M=2000`,
    `PARTITION_SIZE=0x460000`
  - `Polyline = list[tuple[int, int]]`, tile-relative whole meters
  - `encode_varint(n:int)->bytes`, `encode_zz(n:int)->bytes`
  - `encode_tile(layers: dict[int, list[Polyline]]) -> bytes`: blocks in
    ascending layer id; empty layers and polylines under 2 points are
    omitted
  - `decode_tile(buf: bytes) -> dict[int, list[Polyline]]`: stops cleanly
    at a truncated end
  - `write_maps(tiles: dict[tuple[int,int], bytes]) -> bytes`: header,
    index sorted by (tn, te), data, CRC = `zlib.crc32(index_bytes)`
  - `read_maps(buf: bytes) -> dict[tuple[int,int], bytes]`: validates
    magic, version and CRC; raises `ValueError`

- [ ] **Step 1: Create the venv.** `py -3.11 -m venv tools/mapgen/.venv`.
  `requirements.txt` lists `osmium shapely>=2 pyproj rasterio numpy
  contourpy scipy requests Pillow pytest`. Install with
  `tools/mapgen/.venv/Scripts/python.exe -m pip install -r
  tools/mapgen/requirements.txt`.
  Expected: it installs with no compiler errors (all wheels).
- [ ] **Step 2: Write the failing tests** in `tests/test_fmt.py`:
  - `test_varint_values`:
    `encode_varint(0)==b'\x00'`, `encode_varint(127)==b'\x7f'`,
    `encode_varint(128)==b'\x80\x01'`, `encode_zz(-1)==b'\x01'`,
    `encode_zz(1)==b'\x02'`, `encode_zz(-64)==b'\x7f'`
  - `test_tile_roundtrip`: layers
    `{7:[[(0,0),(10,-3),(2000,2000)]], 1:[[(5,5),(6,6)]]}` round-trip
    through `decode_tile(encode_tile(...))` unchanged
  - `test_tile_layer_order`: the first byte of the encoded tile is `1` (the
    lowest layer id) even though it was inserted second
  - `test_tile_truncated` (Review Focus 3): `decode_tile(enc[:-3])` returns
    without raising, and holds at most the lines that fully decoded
  - `test_maps_header_and_index`: for `write_maps({(300,2300):b'ab',
    (299,2300):b'c'})`:
    - bytes 0–4 are `b'LMAP'`
    - `struct.unpack_from('<HBBHHIIIII', buf, 4)` gives version 1, zone
      19, `ord('N')`, 2000, 0, count 2
    - the index's first entry is te=299
    - `read_maps` returns the same dict
  - `test_maps_bad_crc`: flipping one index byte makes `read_maps` raise
    `ValueError`
- [ ] **Step 3: Run** `tools/mapgen/.venv/Scripts/python.exe -m pytest
  tools/mapgen/tests/test_fmt.py -v`. Expected: FAIL, import error.
- [ ] **Step 4: Implement `lmap/fmt.py`** per spec section 3. The index
  entry is `struct.pack('<hhII', te, tn, offset, size)`. Offsets are
  relative to the data offset. The data offset is 32 + 12·count.
- [ ] **Step 5: Run the tests.** Expected: all PASS.

### Task 2: Geometry: simplify, quantize, clip to tiles

**Files:**
- Create: `tools/mapgen/lmap/tiling.py`
- Create: `tools/mapgen/tests/test_tiling.py`

**Interfaces:**
- Consumes: `Polyline`, `TILE_SIZE_M` from Task 1
- Produces: `tile_lines(lines: dict[int, list[shapely.LineString]],
  simplify_m: float = 3.0) -> dict[tuple[int,int], dict[int,
  list[Polyline]]]`
  - input lines are in UTM 19N meters
  - each line is simplified (Douglas–Peucker, `preserve_topology=False`),
    then clipped with `shapely.clip_by_rect` to every 2 km tile its bounds
    touch
  - clip results are flattened to LineStrings; Points and empties are
    dropped
  - coordinates become tile-relative and rounded to whole meters
  - consecutive duplicates are removed, and lines left with fewer than 2
    points are dropped
  - Tile key = `(floor(minx/2000), floor(miny/2000))`.

- [ ] **Step 1: Write the failing tests:**
  - `test_line_crossing_tiles`: `LineString([(1000,1000),(3000,1000)])` in
    layer 7 gives tiles `(0,0)` with `[(1000,1000),(2000,1000)]` and
    `(1,0)` with `[(0,1000),(1000,1000)]`
  - `test_simplify_drops_jitter`: a 100-point line along y=500 with ±1 m
    noise becomes a 2-point line
  - `test_boundary_touch_dropped` (Review Focus 5): a line that only
    touches x=2000 at one point adds nothing to tile (1,0)
  - `test_negative_tile`: a line at x=−500 goes to tile (−1, 0) with
    x=1500
- [ ] **Step 2: Run** `.../python.exe -m pytest tools/mapgen/tests/test_tiling.py -v`.
  Expected: FAIL.
- [ ] **Step 3: Implement `tile_lines`.**
- [ ] **Step 4: Run.** Expected: PASS.

### Task 3: OSM extraction

**Files:**
- Create: `tools/mapgen/lmap/osm.py`
- Create: `tools/mapgen/tests/test_osm.py`
- Create: `tools/mapgen/tests/data/tiny.osm` (hand-written OSM XML)

**Interfaces:**
- Produces:
  - `classify_way(tags: dict[str,str]) -> int | None`: returns the layer
    id from the spec's tag rules (trails, roads minor/major, water line)
  - `is_water_area(tags) -> bool`
  - `extract(pbf_path: str, bbox: tuple[float,float,float,float]) ->
    tuple[dict[int, list[LineString]], dict[str,int]]`
    - `bbox` is (lat_min, lat_max, lon_min, lon_max)
    - lines are projected to EPSG:32619 with pyproj
    - water-area rings (outer and inner) go in layer 4, and areas under
      400 m² are dropped
    - the second value counts skipped/invalid items by reason

- [ ] **Step 1: Write the failing tests:**
  - `test_classify`:
    - `{'highway':'path'}`→7
    - `{'highway':'footway','footway':'sidewalk'}`→None
    - `{'highway':'secondary_link'}`→6
    - `{'highway':'residential'}`→5
    - `{'highway':'service'}`→None
    - `{'waterway':'stream'}`→3
    - `{'natural':'coastline'}`→3
    - `{'highway':'path','area':'yes'}`→None
  - `test_extract_tiny`: `tiny.osm` holds:
    - a trail inside the box
    - a road with only its first node in the box
    - a 30x30 m pond (natural=water)
    - a 10x10 m pond
    - a way outside the box

    Expect:
    - one layer-7 line, one layer-5 line and one layer-4 ring
    - the outside way is absent
    - the 10x10 pond is counted in `skipped['small_area']`
  - `test_extract_invalid_area` (Review Focus 5): a self-intersecting
    closed water way is counted in `skipped`, with no exception.
- [ ] **Step 2: Run.** Expected: FAIL.
- [ ] **Step 3: Implement.** Use pyosmium with locations and area
  assembly. The handler structure and any bbox pre-filter are the
  implementer's call (spec: Left to the builder).
- [ ] **Step 4: Run.** Expected: PASS.

### Task 4: DEM tiles and contours

**Files:**
- Create: `tools/mapgen/lmap/dem.py`
- Create: `tools/mapgen/tests/test_dem.py`

**Interfaces:**
- Produces:
  - `usgs_tile_names(bbox) -> list[str]`: 1x1° cells overlapping the box,
    half-open, named by the NW corner, e.g. `'n43w072'`
  - `usgs_url(name) -> str`:
    `https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/1/TIFF/current/{name}/USGS_1_{name}.tif`
  - `contours(tif_paths: list[str], bbox, interval_m: int, sigma: float =
    1.5, min_len_m: float = 50.0) -> dict[int, list[LineString]]`
    - mosaic the tiles, then reproject to a 10 m EPSG:32619 grid covering
      the box (bilinear)
    - mask nodata as NaN, then Gaussian blur
    - run `contourpy` at multiples of `interval_m`
    - a level that is a multiple of `lcm(interval_m, 100)` goes to layer 2,
      the rest to layer 1
    - drop lines under `min_len_m`
  - `contours_from_array(z: np.ndarray, x0: float, y1: float, cell_m:
    float, interval_m: int, …)`: the same, from an in-memory grid (used by
    the tests)

- [ ] **Step 1: Write the failing tests:**
  - `test_tile_names`:
    - Boston box `(42.20,42.55,-71.35,-70.90)` gives
      `{'n43w072','n43w071'}`
    - White Mountains box `(43.85,44.50,-71.95,-71.00)` gives
      `{'n44w072','n45w072'}`
    - CT box gives `{'n42w074'}`
  - `test_cone_contours`: a 200x200 cone at 10 m cells, peak 250 m at the
    center, falling 2.5 m per cell, so every ring is closed inside the
    grid.
    - `interval_m=20`: levels 20…240, 12 rings. The 100 m and 200 m rings
      are in layer 2, the other 10 in layer 1.
    - `interval_m=40`: the 200 m ring is in layer 2, and 40/80/120/160/240
      are in layer 1.
  - `test_nodata_no_crash` (Review Focus 5): a cone with a NaN block in
    one corner returns without raising.
- [ ] **Step 2: Run.** Expected: FAIL.
- [ ] **Step 3: Implement.**
- [ ] **Step 4: Run.** Expected: PASS.

### Task 5: `mapgen.py` CLI: regions, downloads, report, self-check, preview

**Files:**
- Create: `tools/mapgen/mapgen.py`
- Create: `tools/mapgen/regions.json`
- Create: `tools/mapgen/lmap/build.py`
- Create: `tools/mapgen/lmap/preview.py`
- Create: `tools/mapgen/tests/test_build.py`
- Create: `tools/mapgen/README.md`

**Interfaces:**
- Consumes: Tasks 1–4.
- Produces:
  - `regions.json`: a list of `{name, lat_min, lat_max, lon_min, lon_max,
    extracts: [str], contour_interval_m}` with the spec's three boxes and
    intervals (20/20/40)
  - `build.build_maps(region_layers: dict[str, dict[int,
    list[LineString]]]) -> tuple[bytes, dict]`: tiles and merges all
    regions (a shared tile merges its lines), encodes, writes. The second
    value is the report: bytes per region × layer, tile count, total.
  - `build.selfcheck(buf: bytes, probe_lat=42.3550, probe_lon=-71.0656) ->
    str`
    - re-decodes every tile and asserts it matches
    - returns the line `selfcheck tile te=<te> tn=<tn> polylines=<P>
      points=<Q>` for the tile containing the probe (Boston Common), or
      `selfcheck tile none` if absent
    - Task 6 logs the same line from the firmware
  - CLI: `mapgen.py [--regions regions.json] [--out out/maps.bin]
    [--preview] [--only NAME]`
    - downloads into `cache/` (Geofabrik
      `https://download.geofabrik.de/north-america/us/<state>-latest.osm.pbf`,
      USGS per Task 4), skipping files already present
    - prints the report table, the size against 0x460000 and the
      self-check line
    - **exits 2 if the file is larger than 0x460000**
    - `--preview` writes `out/<region>.png` at 1 px = 10 m in the spec
      colors

- [ ] **Step 1: Write the failing tests:**
  - `test_build_two_regions`: two synthetic regions with one line each in
    different tiles give a buffer `read_maps` accepts, with 2 tiles, and a
    report whose per-region totals sum to the data size
  - `test_selfcheck_line`: a line through the probe point's UTM position
    gives a self-check line matching
    `^selfcheck tile te=\d+ tn=\d+ polylines=1 points=2$`
  - `test_oversize_exit`: `mapgen.main([...])`, with `build_maps` patched
    to return `PARTITION_SIZE+1` bytes, returns 2
- [ ] **Step 2: Run.** Expected: FAIL.
- [ ] **Step 3: Implement.** The README covers:
  - venv setup
  - running the pipeline
  - downloading the journeys backup **before** the new partition table:
    `parttool.py --port COMx read_partition --partition-name journeys
    --output journeys_backup.bin`
  - flashing maps:
    `parttool.py --port COMx write_partition --partition-name maps --input
    tools\mapgen\out\maps.bin`
- [ ] **Step 4: Run the full suite:** `.../python.exe -m pytest
  tools/mapgen/tests -v`. Expected: all PASS.
- [ ] **Step 5: CHECKPOINT: real run.** Ask the user before running it.
  It downloads ~0.5–1 GB, and they may prefer to run it themselves:
  `tools/mapgen/.venv/Scripts/python.exe tools/mapgen/mapgen.py --preview`.
  Expected:
  - exit 0
  - the report table, with total ≤ 4,587,520 bytes
  - a self-check line
  - three PNGs

  Show the user the report and the PNGs. If the file is over the
  partition, stop: the spec says box size is the next lever, and that is
  the user's decision.

### Task 6: Partition table, `geo_utm`, `map_store` (firmware data side)

**Files:**
- Modify: `partitions.csv` (the spec's section 1 table)
- Create: `main/geo_utm.c`, `main/geo_utm.h`
- Create: `main/map_store.c`, `main/map_store.h`
- Modify: `main/main.c`: `report("map_store", map_store_init());` right
  after the `journey` line (~202)
- Modify: `main/CMakeLists.txt`: add `geo_utm.c` and `map_store.c`; add
  `esp_partition` to `REQUIRES`

**Interfaces:**
- Produces (`geo_utm.h`):
  `void geo_utm_from_latlon(double lat_deg, double lon_deg, int zone,
  double *easting_m, double *northing_m);` (WGS84, northern hemisphere)
- Produces (`map_store.h`):
  - `#define MAP_TILE_SIZE_M 2000`
  - `MAP_LAYER_CONTOUR_MINOR 1 … MAP_LAYER_TRAIL 7`
  - `esp_err_t map_store_init(void);`
    - **always returns ESP_OK**: a missing or invalid map is logged, not
      a boot failure
  - `bool map_store_available(void);`
  - `const uint8_t *map_store_tile(int16_t te, int16_t tn, size_t *len);`
    - NULL if absent
    - the pointer stays valid until the 4th later call (4-entry LRU,
      PSRAM)
    - LVGL task only
  - `typedef bool (*map_line_cb)(int layer, const int32_t *xy, int npts,
    void *user);`
  - `void map_tile_decode(const uint8_t *buf, size_t len, map_line_cb cb,
    void *user);`
    - xy are tile-relative meters, interleaved
    - points are decoded into a caller-free static scratch (up to 4096
      points; longer polylines are split, which the pipeline never
      produces)
    - stops at a truncated end

- [ ] **Step 1: Get geo_utm reference values.** Compute them with pyproj in
  the mapgen venv (EPSG:4326→32619) for:
  - (42.3550, −71.0656) Boston Common
  - (41.1400, −73.4200) Fairfield County
  - (44.2706, −71.3033) Mt Washington

  Paste them into a comment in `geo_utm.c`.
- [ ] **Step 2: Implement `geo_utm_from_latlon`.** Use the Krüger series
  (n-series to n⁴) or the USGS formula, in double.
- [ ] **Step 3: Implement `map_store`.**
  - `esp_partition_find_first(ESP_PARTITION_TYPE_DATA,
    ESP_PARTITION_SUBTYPE_ANY, "maps")`
  - read the 32-byte header and validate it: magic, version 1, zone 19,
    tile size 2000, and index and data ranges inside the partition size
  - read the index into `heap_caps_malloc(MALLOC_CAP_SPIRAM)` and check
    the CRC. Use the ROM CRC (`esp_rom_crc32_le(0, …)` from
    `esp_rom_crc.h`), and confirm against the header comment that it
    equals zlib's CRC-32.
  - binary-search `(tn, te)`
  - check every bounds with `len` in the varint reader
- [ ] **Step 4: Add boot self-tests** in `map_store_init`, logged at INFO
  with tag `map_store`:
  - `utm selftest PASS|FAIL`: all three reference points within 0.5 m
  - when available: `maps: <count> tiles, index crc ok`, then the same
    `selfcheck tile te=… tn=… polylines=… points=…` line Task 5 prints for
    the Boston Common probe
  - `decode truncated ok`: decode the probe tile with `len-3` and confirm
    it returns
  - when unavailable: `maps: unavailable (<reason>)`, where reason is
    `no partition`, `bad magic` (erased flash reads 0xFF), `bad crc` or
    `bad header`
- [ ] **Step 5: Review against the headers.** Check
  `esp_partition_read`, `esp_partition_find_first`, `heap_caps_malloc`
  and `esp_rom_crc32_le` signatures in the local IDF; check `main.c`'s
  `report()` usage.
- [ ] **Step 6: CHECKPOINT (the user, in order):**
  1. Optional: back up journeys (README).
  2. Build and `idf.py flash` (the new table, so journeys reformat).
     Boot log shows:
     - `utm selftest PASS`
     - `maps: unavailable (bad magic)`, or `no partition` if it was never
       written
     - LittleFS mounted with ~2 MB total
  3. Write `maps.bin` with parttool and reboot. Boot log shows
     `maps: N tiles, index crc ok` and a self-check line **identical** to
     Task 5's output, plus `decode truncated ok`.

### Task 7: Map view on the Position screen

**Files:**
- Create: `main/app_ui/ui_map.c`, `main/app_ui/ui_map.h`
- Modify: `main/journey_manager.c`, `main/journey_manager.h`: add
  `uint32_t journey_graph_generation(void);`, incremented in
  `journey_graph_reset()`
- Modify: `main/app_ui/ui_data.c`:
  - remove `s_pos_chart` and its `ui_chart_bind` (line 696)
  - remove the `ui_chart_show_track(&s_pos_chart…)` branch (line 522)
  - call `ui_map_init(ui_Position)` in `ui_data_init`
  - the `ui_Position` branch of `refresh_charts` calls
    `ui_map_refresh(s_have_fix, s_fix_lat, s_fix_lon)`
- Modify: `main/CMakeLists.txt`: add `app_ui/ui_map.c`
- User (SquareLine): delete `ui_position_chart` and its axis children, then
  re-export

**Interfaces:**
- Consumes:
  - `map_store_*`, `map_tile_decode` and `geo_utm_from_latlon` (Task 6)
  - `journey_lock/unlock`, `journey_graph_lats/lons/count`,
    `journey_is_active`, `journey_graph_generation`
- Produces (`ui_map.h`):
  - `void ui_map_init(lv_obj_t *screen);`
  - `void ui_map_refresh(bool have_pos, double lat_deg, double lon_deg);`

- [ ] **Step 1: Add `journey_graph_generation()`.** A static `uint32_t`,
  `++` inside `journey_graph_reset()`; the getter is lock-free (a 32-bit
  read).
- [ ] **Step 2: `ui_map_init`.**
  - `lv_draw_buf_create(109, 83, LV_COLOR_FORMAT_RGB565, 0)` +
    `lv_canvas_create(screen)` + `lv_canvas_set_draw_buf`
  - `LV_ALIGN_CENTER`, x = −2, y = 23
  - write pixels through `draw_buf->data` using `header.stride`; never
    assume stride = 218
  - the "NO MAP" label is a child of the canvas, top-left, hidden; the
    font is the implementer's pick of the smallest font already enabled
  - colors are `lv_color_to_u16(lv_color_hex(…))` constants from the
    spec table
- [ ] **Step 3: Implement the line rasterizer** (static in `ui_map.c`):
  - `static void draw_line(int32_t x0, int32_t y0, int32_t x1, int32_t y1,
    uint16_t color, int width)`
  - inputs are pixel coords as int32; clip to the canvas with
    Cohen–Sutherland, then run Bresenham
  - `width==2` also plots (x+1, y) for steep lines and (x, y+1) for
    shallow ones
- [ ] **Step 4: Implement `ui_map_refresh`.**
  - **Skip the redraw** unless something changed: the center moved ≥ 10 m,
    the journey generation or point count changed, `have_pos` flipped,
    or it's the first call.
  - Draw order:
    1. background
    2. if `have_pos`: grid every 200 m
    3. if available: tiles `floor(E0/2000)…floor((E0+1090)/2000)` ×
       `floor((N1−830)/2000)…floor(N1/2000)`, decoded through
       `map_line_cb`, layers drawn in id order 1→7. For each layer, walk
       the ≤4 tiles; that's 7 decode passes, and tiles are small. Layer 6
       is drawn 2 px.
    4. track, only if `journey_is_active()`
    5. marker: 3x3 white with a 1 px black outline at (54, 41)
  - "NO MAP" shows iff `!map_store_available()` or none of the view's
    tiles exist (Review Focus 1, 2).
  - `have_pos == false`: background only, no label (the popup covers it).
  - **Track cache:**
    - a growable PSRAM `int32_t` E/N array, keyed on
      `journey_graph_generation()`
    - under `journey_lock`, convert only the points past the cached count;
      reset if the generation changed or the count shrank
    - draw each segment only if its bounding box intersects the view
      expanded by 10 m, comparing in int32 meters before converting to
      pixels (Review Focus 4)
    - lime, 2 px
  - Log `ui_map: redraw <us> us` at DEBUG level with `esp_timer_get_time`
    around the draw.
- [ ] **Step 5: Review against the headers.** Check `lv_draw_buf_create`,
  `lv_canvas_set_draw_buf`, `lv_color_to_u16` and
  `lv_obj_add_flag(LV_OBJ_FLAG_HIDDEN)` signatures in
  `managed_components/lvgl__lvgl/src`. Check that nothing else references
  `ui_position_chart`
  (`grep -rn ui_position_chart main components`).
- [ ] **Step 6: CHECKPOINT (the user):**
  1. Delete the chart in SquareLine and re-export.
  2. Build; it must fit in 1.5 MB.
  3. Set the `ui_map` log level to DEBUG.
  4. On hardware, check:
     - at a known Boston spot, the trails, roads and water line up and
       the grid slides as you move
     - redraw < 100 ms in downtown Boston
     - at a region edge, partial tiles with no "NO MAP"
     - outside every region: "NO MAP" with grid and marker
     - start a journey and walk: the lime track follows; stop it and start
       a new one: the old track is gone
     - with `parttool.py erase_partition --partition-name maps`: "NO
       MAP", no crash

  Colors get tuned only after this check.
