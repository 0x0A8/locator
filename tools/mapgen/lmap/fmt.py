"""LMAP v1 file format (see docs/superpowers/specs/2026-12-06-position-map-design.md, section 3).

Must stay identical to main/map_store.c / main/map_store.h.

File:   header (32 B) | index (12 B x tile count, sorted by (tn, te)) | tile data
Header: "LMAP" u16 version, u8 zone, u8 hemisphere, u16 tile size m, u16 reserved,
        u32 tile count, u32 index offset, u32 data offset, u32 data size,
        u32 CRC-32 (zlib) of the index bytes. Little-endian.
Index:  i16 te, i16 tn, u32 offset (from data offset), u32 size
Tile:   layer blocks, ascending layer id:
            layer_id:u8  polyline_count:varint  polyline*
        polyline := npts:varint(>=2)  x0:zz  y0:zz  (dx:zz dy:zz){npts-1}
        Coordinates: whole meters relative to the tile's SW corner.
"""

import struct
import zlib
from typing import Dict, List, Tuple

MAGIC = b"LMAP"
VERSION = 1
UTM_ZONE = 19
HEMISPHERE = "N"
TILE_SIZE_M = 2000
HEADER_SIZE = 32
INDEX_ENTRY_SIZE = 12
PARTITION_SIZE = 0x460000

LAYER_CONTOUR_MINOR = 1
LAYER_CONTOUR_MAJOR = 2
LAYER_WATER_LINE = 3
LAYER_WATER_AREA = 4
LAYER_ROAD_MINOR = 5
LAYER_ROAD_MAJOR = 6
LAYER_TRAIL = 7

LAYER_NAMES = {
    LAYER_CONTOUR_MINOR: "contour_minor",
    LAYER_CONTOUR_MAJOR: "contour_major",
    LAYER_WATER_LINE: "water_line",
    LAYER_WATER_AREA: "water_area",
    LAYER_ROAD_MINOR: "road_minor",
    LAYER_ROAD_MAJOR: "road_major",
    LAYER_TRAIL: "trail",
}

Polyline = List[Tuple[int, int]]
TileKey = Tuple[int, int]

_HEADER_FMT = "<4sHBBHHIIIII"
_INDEX_FMT = "<hhII"


class _Truncated(Exception):
    pass


def encode_varint(n: int) -> bytes:
    if n < 0:
        raise ValueError("varint must be non-negative")
    out = bytearray()
    while True:
        b = n & 0x7F
        n >>= 7
        if n:
            out.append(b | 0x80)
        else:
            out.append(b)
            return bytes(out)


def encode_zz(n: int) -> bytes:
    return encode_varint((n << 1) if n >= 0 else ((-n << 1) - 1))


def _read_varint(buf: bytes, pos: int) -> Tuple[int, int]:
    result = 0
    shift = 0
    while True:
        if pos >= len(buf) or shift > 63:
            raise _Truncated()
        b = buf[pos]
        pos += 1
        result |= (b & 0x7F) << shift
        if not b & 0x80:
            return result, pos
        shift += 7


def _read_zz(buf: bytes, pos: int) -> Tuple[int, int]:
    v, pos = _read_varint(buf, pos)
    return (v >> 1) ^ -(v & 1), pos


def encode_tile(layers: Dict[int, List[Polyline]]) -> bytes:
    out = bytearray()
    for layer_id in sorted(layers):
        lines = [ln for ln in layers[layer_id] if len(ln) >= 2]
        if not lines:
            continue
        if not 0 < layer_id < 256:
            raise ValueError(f"bad layer id {layer_id}")
        out.append(layer_id)
        out += encode_varint(len(lines))
        for line in lines:
            out += encode_varint(len(line))
            px, py = line[0]
            out += encode_zz(int(px))
            out += encode_zz(int(py))
            for x, y in line[1:]:
                out += encode_zz(int(x) - px)
                out += encode_zz(int(y) - py)
                px, py = int(x), int(y)
    return bytes(out)


def decode_tile(buf: bytes) -> Dict[int, List[Polyline]]:
    """Decodes a tile body. A truncated body yields the polylines that decoded fully."""
    layers: Dict[int, List[Polyline]] = {}
    pos = 0
    try:
        while pos < len(buf):
            layer_id = buf[pos]
            pos += 1
            count, pos = _read_varint(buf, pos)
            for _ in range(count):
                npts, pos = _read_varint(buf, pos)
                x, pos = _read_zz(buf, pos)
                y, pos = _read_zz(buf, pos)
                line = [(x, y)]
                for _ in range(npts - 1):
                    dx, pos = _read_zz(buf, pos)
                    dy, pos = _read_zz(buf, pos)
                    x += dx
                    y += dy
                    line.append((x, y))
                layers.setdefault(layer_id, []).append(line)
    except _Truncated:
        pass
    return layers


def write_maps(tiles: Dict[TileKey, bytes]) -> bytes:
    keys = sorted(tiles, key=lambda k: (k[1], k[0]))
    index = bytearray()
    data = bytearray()
    for te, tn in keys:
        body = tiles[(te, tn)]
        index += struct.pack(_INDEX_FMT, te, tn, len(data), len(body))
        data += body
    index_off = HEADER_SIZE
    data_off = HEADER_SIZE + INDEX_ENTRY_SIZE * len(keys)
    header = struct.pack(
        _HEADER_FMT, MAGIC, VERSION, UTM_ZONE, ord(HEMISPHERE), TILE_SIZE_M, 0,
        len(keys), index_off, data_off, len(data), zlib.crc32(bytes(index)) & 0xFFFFFFFF,
    )
    assert len(header) == HEADER_SIZE
    return header + bytes(index) + bytes(data)


def read_maps(buf: bytes) -> Dict[TileKey, bytes]:
    if len(buf) < HEADER_SIZE:
        raise ValueError("file shorter than header")
    (magic, version, zone, hemi, tile_size, _reserved, count,
     index_off, data_off, data_size, crc) = struct.unpack_from(_HEADER_FMT, buf, 0)
    if magic != MAGIC:
        raise ValueError("bad magic")
    if version != VERSION or zone != UTM_ZONE or hemi != ord(HEMISPHERE) or tile_size != TILE_SIZE_M:
        raise ValueError("unsupported header")
    index_end = index_off + INDEX_ENTRY_SIZE * count
    if index_end > len(buf) or data_off + data_size > len(buf):
        raise ValueError("header ranges outside file")
    index = buf[index_off:index_end]
    if zlib.crc32(index) & 0xFFFFFFFF != crc:
        raise ValueError("bad index crc")
    tiles: Dict[TileKey, bytes] = {}
    for i in range(count):
        te, tn, off, size = struct.unpack_from(_INDEX_FMT, index, i * INDEX_ENTRY_SIZE)
        if off + size > data_size:
            raise ValueError(f"tile ({te},{tn}) outside data")
        tiles[(te, tn)] = bytes(buf[data_off + off:data_off + off + size])
    return tiles


def polyline_stats(layers: Dict[int, List[Polyline]]) -> Tuple[int, int]:
    """(polyline count, point count) over all layers; the firmware self-check counts the same."""
    lines = sum(len(v) for v in layers.values())
    points = sum(len(ln) for v in layers.values() for ln in v)
    return lines, points
