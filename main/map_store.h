#pragma once

// Map data in the raw "maps" flash partition, written by tools/mapgen
// (LMAP v1 format: docs/superpowers/specs/2026-12-06-position-map-design.md,
// section 3; tools/mapgen/lmap/fmt.py must stay identical).
//
// Tiles are 2 km squares on the UTM zone 19N grid. Each tile body holds
// polylines in whole meters relative to the tile's SW corner, grouped by
// layer. Everything here is called from the LVGL task only (after init).

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAP_UTM_ZONE            19
#define MAP_TILE_SIZE_M         2000

#define MAP_LAYER_CONTOUR_MINOR 1
#define MAP_LAYER_CONTOUR_MAJOR 2
#define MAP_LAYER_WATER_LINE    3
#define MAP_LAYER_WATER_AREA    4
#define MAP_LAYER_ROAD_MINOR    5
#define MAP_LAYER_ROAD_MAJOR    6
#define MAP_LAYER_TRAIL         7
#define MAP_LAYER_COUNT         7

// Opens and validates the maps partition and loads its index into PSRAM.
// Always returns ESP_OK: a missing or invalid map is logged, and
// map_store_available() then returns false. Also logs the boot self-tests.
esp_err_t map_store_init(void);

bool map_store_available(void);

// Body of tile (te, tn) (te = floor(E / 2000), tn = floor(N / 2000)), or NULL
// if there is no such tile. The pointer stays valid until the 4th later call
// (4-entry LRU cache in PSRAM).
const uint8_t *map_store_tile(int16_t te, int16_t tn, size_t *len);

// Called once per polyline: xy holds npts interleaved (x, y) tile-relative
// meters. Return false to stop decoding.
typedef bool (*map_line_cb)(int layer, const int32_t *xy, int npts, void *user);

// Decodes a tile body, calling cb for each polyline in file order (ascending
// layer id). A polyline longer than the decoder's scratch (1024 points) is
// delivered in overlapping pieces. Stops cleanly at a truncated end.
void map_tile_decode(const uint8_t *buf, size_t len, map_line_cb cb, void *user);

#ifdef __cplusplus
}
#endif
