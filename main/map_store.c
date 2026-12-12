// Map tiles from the raw "maps" partition (LMAP v1, see map_store.h).

#include "map_store.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_rom_crc.h"
#include "geo_utm.h"

static const char *TAG = "map_store";

#define MAP_PARTITION_LABEL "maps"          // must match partitions.csv
#define LMAP_VERSION        1
#define LMAP_HEADER_SIZE    32
#define LMAP_INDEX_ENTRY    12
#define CACHE_ENTRIES       4
#define DECODE_MAX_POINTS   1024            // scratch for map_tile_decode (8 KB, PSRAM)

// Boston Common: tools/mapgen prints the same self-check line for this point
#define PROBE_LAT           42.3550
#define PROBE_LON           -71.0656

typedef struct {
    bool valid;
    int16_t te, tn;
    uint32_t age;
    size_t len;
    size_t cap;
    uint8_t *buf;
} cache_entry_t;

static const esp_partition_t *s_part;
static bool s_avail;
static uint8_t *s_index;                    // tile count x 12 bytes, sorted by (tn, te)
static uint32_t s_count;
static uint32_t s_data_off;
static uint32_t s_data_size;
static cache_entry_t s_cache[CACHE_ENTRIES];
static uint32_t s_age;
static int32_t *s_scratch;                  // DECODE_MAX_POINTS x 2

/* ---------- Little-endian readers ---------- */

static uint16_t rd_u16(const uint8_t *p) { return (uint16_t)(p[0] | (p[1] << 8)); }
static int16_t  rd_i16(const uint8_t *p) { return (int16_t)rd_u16(p); }
static uint32_t rd_u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static void *psram_alloc(size_t size)
{
    void *p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    return p ? p : malloc(size);
}

/* ---------- Varints ---------- */

static bool rd_varint(const uint8_t **pp, const uint8_t *end, uint32_t *out)
{
    const uint8_t *p = *pp;
    uint32_t v = 0;
    for (int shift = 0; shift < 35; shift += 7) {
        if (p >= end) {
            return false;
        }
        uint8_t b = *p++;
        v |= (uint32_t)(b & 0x7F) << shift;
        if (!(b & 0x80)) {
            *out = v;
            *pp = p;
            return true;
        }
    }
    return false;
}

static bool rd_zz(const uint8_t **pp, const uint8_t *end, int32_t *out)
{
    uint32_t v;
    if (!rd_varint(pp, end, &v)) {
        return false;
    }
    *out = (int32_t)(v >> 1) ^ -(int32_t)(v & 1);
    return true;
}

/* ---------- Tile decoding ---------- */

void map_tile_decode(const uint8_t *buf, size_t len, map_line_cb cb, void *user)
{
    if (buf == NULL || cb == NULL || s_scratch == NULL) {
        return;
    }
    const uint8_t *p = buf;
    const uint8_t *end = buf + len;
    while (p < end) {
        int layer = *p++;
        uint32_t count;
        if (!rd_varint(&p, end, &count)) {
            return;
        }
        for (uint32_t i = 0; i < count; i++) {
            uint32_t npts;
            int32_t x, y;
            if (!rd_varint(&p, end, &npts) || !rd_zz(&p, end, &x) || !rd_zz(&p, end, &y)) {
                return;
            }
            int n = 0;
            s_scratch[0] = x;
            s_scratch[1] = y;
            n = 1;
            for (uint32_t k = 1; k < npts; k++) {
                int32_t dx, dy;
                if (!rd_zz(&p, end, &dx) || !rd_zz(&p, end, &dy)) {
                    return;                 // truncated: drop the partial line, like fmt.py
                }
                x += dx;
                y += dy;
                if (n == DECODE_MAX_POINTS) {
                    // Deliver this piece and continue from its last point
                    if (!cb(layer, s_scratch, n, user)) {
                        return;
                    }
                    s_scratch[0] = s_scratch[2 * (n - 1)];
                    s_scratch[1] = s_scratch[2 * (n - 1) + 1];
                    n = 1;
                }
                s_scratch[2 * n] = x;
                s_scratch[2 * n + 1] = y;
                n++;
            }
            if (n >= 2 && !cb(layer, s_scratch, n, user)) {
                return;
            }
        }
    }
}

// Polyline and point counts over a tile, counted exactly like fmt.polyline_stats().
// false if the body is truncated.
static bool tile_stats(const uint8_t *buf, size_t len, uint32_t *lines, uint32_t *points)
{
    const uint8_t *p = buf;
    const uint8_t *end = buf + len;
    *lines = 0;
    *points = 0;
    while (p < end) {
        p++;                                // layer id
        uint32_t count;
        if (!rd_varint(&p, end, &count)) {
            return false;
        }
        for (uint32_t i = 0; i < count; i++) {
            uint32_t npts;
            int32_t v;
            if (!rd_varint(&p, end, &npts)) {
                return false;
            }
            for (uint32_t k = 0; k < 2 * npts; k++) {
                if (!rd_zz(&p, end, &v)) {
                    return false;
                }
            }
            (*lines)++;
            *points += npts;
        }
    }
    return true;
}

/* ---------- Index and cache ---------- */

// Index position of (te, tn), or -1
static int32_t index_find(int16_t te, int16_t tn)
{
    int32_t lo = 0, hi = (int32_t)s_count - 1;
    while (lo <= hi) {
        int32_t mid = lo + (hi - lo) / 2;
        const uint8_t *e = s_index + (size_t)mid * LMAP_INDEX_ENTRY;
        int16_t mte = rd_i16(e), mtn = rd_i16(e + 2);
        int cmp = (mtn != tn) ? (mtn < tn ? -1 : 1) : (mte != te ? (mte < te ? -1 : 1) : 0);
        if (cmp == 0) {
            return mid;
        }
        if (cmp < 0) {
            lo = mid + 1;
        } else {
            hi = mid - 1;
        }
    }
    return -1;
}

const uint8_t *map_store_tile(int16_t te, int16_t tn, size_t *len)
{
    if (!s_avail) {
        return NULL;
    }
    s_age++;
    for (int i = 0; i < CACHE_ENTRIES; i++) {
        cache_entry_t *c = &s_cache[i];
        if (c->valid && c->te == te && c->tn == tn) {
            c->age = s_age;
            if (len) {
                *len = c->len;
            }
            return c->buf;
        }
    }

    int32_t idx = index_find(te, tn);
    if (idx < 0) {
        return NULL;
    }
    const uint8_t *e = s_index + (size_t)idx * LMAP_INDEX_ENTRY;
    uint32_t off = rd_u32(e + 4), size = rd_u32(e + 8);
    if ((uint64_t)off + size > s_data_size || size == 0) {
        ESP_LOGW(TAG, "tile (%d,%d) outside data", te, tn);
        return NULL;
    }

    // Least recently used entry
    cache_entry_t *c = &s_cache[0];
    for (int i = 1; i < CACHE_ENTRIES; i++) {
        if (!s_cache[i].valid || (c->valid && s_cache[i].age < c->age)) {
            c = &s_cache[i];
        }
    }
    c->valid = false;
    if (c->cap < size) {
        free(c->buf);
        c->buf = psram_alloc(size);
        c->cap = c->buf ? size : 0;
        if (c->buf == NULL) {
            ESP_LOGE(TAG, "no memory for a %u B tile", (unsigned)size);
            return NULL;
        }
    }
    esp_err_t err = esp_partition_read(s_part, s_data_off + off, c->buf, size);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "tile (%d,%d) read failed: %s", te, tn, esp_err_to_name(err));
        return NULL;
    }
    c->valid = true;
    c->te = te;
    c->tn = tn;
    c->len = size;
    c->age = s_age;
    if (len) {
        *len = size;
    }
    return c->buf;
}

bool map_store_available(void)
{
    return s_avail;
}

/* ---------- Init ---------- */

static const char *open_maps(void)
{
    s_part = esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY,
                                      MAP_PARTITION_LABEL);
    if (s_part == NULL) {
        return "no partition";
    }
    uint8_t h[LMAP_HEADER_SIZE];
    if (esp_partition_read(s_part, 0, h, sizeof(h)) != ESP_OK) {
        return "read failed";
    }
    if (memcmp(h, "LMAP", 4) != 0) {
        return "bad magic";
    }
    uint16_t version = rd_u16(h + 4);
    uint8_t zone = h[6], hemi = h[7];
    uint16_t tile_size = rd_u16(h + 8);
    uint32_t count = rd_u32(h + 12);
    uint32_t index_off = rd_u32(h + 16);
    uint32_t data_off = rd_u32(h + 20);
    uint32_t data_size = rd_u32(h + 24);
    uint32_t crc = rd_u32(h + 28);
    uint64_t index_end = (uint64_t)index_off + (uint64_t)count * LMAP_INDEX_ENTRY;
    if (version != LMAP_VERSION || zone != MAP_UTM_ZONE || hemi != 'N'
            || tile_size != MAP_TILE_SIZE_M || index_off < LMAP_HEADER_SIZE
            || index_end > s_part->size || (uint64_t)data_off + data_size > s_part->size) {
        return "bad header";
    }

    size_t index_len = (size_t)count * LMAP_INDEX_ENTRY;
    uint8_t *index = psram_alloc(index_len ? index_len : 1);
    if (index == NULL) {
        return "no memory";
    }
    if (index_len && esp_partition_read(s_part, index_off, index, index_len) != ESP_OK) {
        free(index);
        return "read failed";
    }
    // esp_rom_crc32_le(0, ...) is the standard CRC-32 (zlib.crc32): the ROM
    // functions apply the ~init / ~result themselves (esp_rom_crc.h)
    uint32_t got = esp_rom_crc32_le(0, index, index_len);
    if (got != crc) {
        ESP_LOGW(TAG, "index crc %08lx, header says %08lx", (unsigned long)got, (unsigned long)crc);
        free(index);
        return "bad crc";
    }
    s_index = index;
    s_count = count;
    s_data_off = data_off;
    s_data_size = data_size;
    return NULL;
}

static bool count_cb(int layer, const int32_t *xy, int npts, void *user)
{
    (void)layer;
    (void)xy;
    (void)npts;
    (*(uint32_t *)user)++;
    return true;
}

static void selftest_tiles(void)
{
    double e, n;
    geo_utm_from_latlon(PROBE_LAT, PROBE_LON, MAP_UTM_ZONE, &e, &n);
    int16_t te = (int16_t)floor(e / MAP_TILE_SIZE_M);
    int16_t tn = (int16_t)floor(n / MAP_TILE_SIZE_M);
    size_t len = 0;
    const uint8_t *body = map_store_tile(te, tn, &len);
    if (body == NULL) {
        ESP_LOGI(TAG, "selfcheck tile none");
        return;
    }
    uint32_t lines = 0, points = 0;
    if (!tile_stats(body, len, &lines, &points)) {
        ESP_LOGW(TAG, "selfcheck tile te=%d tn=%d truncated", te, tn);
        return;
    }
    ESP_LOGI(TAG, "selfcheck tile te=%d tn=%d polylines=%lu points=%lu",
             te, tn, (unsigned long)lines, (unsigned long)points);

    if (len > 3) {
        uint32_t pieces = 0;
        map_tile_decode(body, len - 3, count_cb, &pieces);
        ESP_LOGI(TAG, "decode truncated ok");
    }
}

esp_err_t map_store_init(void)
{
    ESP_LOGI(TAG, "utm selftest %s", geo_utm_selftest() ? "PASS" : "FAIL");

    s_scratch = psram_alloc(DECODE_MAX_POINTS * 2 * sizeof(int32_t));
    if (s_scratch == NULL) {
        ESP_LOGE(TAG, "maps: unavailable (no memory)");
        return ESP_OK;
    }

    const char *why = open_maps();
    if (why != NULL) {
        ESP_LOGW(TAG, "maps: unavailable (%s)", why);
        return ESP_OK;
    }
    s_avail = true;
    ESP_LOGI(TAG, "maps: %lu tiles, index crc ok", (unsigned long)s_count);
    selftest_tiles();
    return ESP_OK;
}
