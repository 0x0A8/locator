"""Tiles every region, merges them, writes maps.bin, and reports sizes (spec pipeline steps 5-7)."""

import math
from typing import Dict, List, Tuple

from pyproj import Transformer
from shapely.geometry import LineString

from .fmt import (
    LAYER_NAMES,
    TILE_SIZE_M,
    decode_tile,
    encode_tile,
    polyline_stats,
    read_maps,
    write_maps,
)
from .tiling import TileLayers, merge_tiles, tile_lines

# Boston Common: the firmware logs the same self-check line for this point at boot
PROBE_LAT = 42.3550
PROBE_LON = -71.0656

_TO_UTM = Transformer.from_crs("EPSG:4326", "EPSG:32619", always_xy=True)


def region_polygon(bbox: Tuple[float, float, float, float]):
    """The lat/lon box (lat_min, lat_max, lon_min, lon_max) as a UTM 19N polygon (edges densified)."""
    from shapely.geometry import Polygon
    lat_min, lat_max, lon_min, lon_max = bbox
    steps = 20
    ring = []
    for i in range(steps):
        ring.append((lon_min + (lon_max - lon_min) * i / steps, lat_min))
    for i in range(steps):
        ring.append((lon_max, lat_min + (lat_max - lat_min) * i / steps))
    for i in range(steps):
        ring.append((lon_max - (lon_max - lon_min) * i / steps, lat_max))
    for i in range(steps):
        ring.append((lon_min, lat_max - (lat_max - lat_min) * i / steps))
    xs, ys = _TO_UTM.transform([p[0] for p in ring], [p[1] for p in ring])
    return Polygon(list(zip(xs, ys)))


def clip_to_region(lines: Dict[int, List[LineString]], bbox) -> Dict[int, List[LineString]]:
    """Cuts every line to the region box, so a long road leaving the box adds no tiles outside it."""
    import shapely
    poly = region_polygon(bbox)
    shapely.prepare(poly)
    out: Dict[int, List[LineString]] = {}
    for layer, geoms in lines.items():
        for g in geoms:
            if poly.contains(g):
                out.setdefault(layer, []).append(g)
                continue
            if not poly.intersects(g):
                continue
            part = g.intersection(poly)
            for ls in _flatten_lines(part):
                out.setdefault(layer, []).append(ls)
    return out


def _flatten_lines(geom):
    if geom.is_empty:
        return
    if geom.geom_type == "LineString":
        yield geom
    elif hasattr(geom, "geoms"):
        for g in geom.geoms:
            yield from _flatten_lines(g)


def build_tiles(region_layers: Dict[str, Dict[int, List[LineString]]]
                ) -> Tuple[TileLayers, Dict[str, TileLayers]]:
    """(merged tiles, per-region tiles) from per-region UTM lines."""
    merged: TileLayers = {}
    per_region: Dict[str, TileLayers] = {}
    for name, lines in region_layers.items():
        t = tile_lines(lines)
        per_region[name] = t
        merge_tiles(merged, t)
    return merged, per_region


def build_maps(region_layers: Dict[str, Dict[int, List[LineString]]]) -> Tuple[bytes, dict]:
    """Returns (maps.bin bytes, report).

    report = {"regions": {region: {layer_name: bytes}}, "tiles": n, "data_bytes": d, "total_bytes": t}
    A layer's bytes are the size of its blocks in that region's own tiles, so with no tiles shared
    between regions the per-region totals add up to data_bytes.
    """
    merged, per_region = build_tiles(region_layers)
    bodies = {key: encode_tile(layers) for key, layers in merged.items()}
    bodies = {k: v for k, v in bodies.items() if v}
    buf = write_maps(bodies)

    regions_report: Dict[str, Dict[str, int]] = {}
    for name, tiles in per_region.items():
        sizes: Dict[str, int] = {}
        for layers in tiles.values():
            for layer, polys in layers.items():
                n = len(encode_tile({layer: polys}))
                sizes[LAYER_NAMES.get(layer, str(layer))] = sizes.get(LAYER_NAMES.get(layer, str(layer)), 0) + n
        regions_report[name] = sizes
    report = {
        "regions": regions_report,
        "tiles": len(bodies),
        "data_bytes": sum(len(b) for b in bodies.values()),
        "total_bytes": len(buf),
    }
    return buf, report


def probe_tile(lat: float = PROBE_LAT, lon: float = PROBE_LON) -> Tuple[int, int]:
    e, n = _TO_UTM.transform(lon, lat)
    return math.floor(e / TILE_SIZE_M), math.floor(n / TILE_SIZE_M)


def selfcheck(buf: bytes, probe_lat: float = PROBE_LAT, probe_lon: float = PROBE_LON) -> str:
    """Re-decodes every tile (raises AssertionError on a mismatch) and returns the probe line.

    Line format (identical in main/map_store.c):
        selfcheck tile te=<te> tn=<tn> polylines=<P> points=<Q>
    or  selfcheck tile none
    """
    tiles = read_maps(buf)
    for key, body in tiles.items():
        layers = decode_tile(body)
        assert encode_tile(layers) == body, f"tile {key} does not round-trip"
    te, tn = probe_tile(probe_lat, probe_lon)
    body = tiles.get((te, tn))
    if body is None:
        return "selfcheck tile none"
    p, q = polyline_stats(decode_tile(body))
    return f"selfcheck tile te={te} tn={tn} polylines={p} points={q}"


def format_report(report: dict, partition_size: int) -> str:
    layer_cols = [LAYER_NAMES[k] for k in sorted(LAYER_NAMES)]
    w = max([len("region")] + [len(r) for r in report["regions"]])
    head = f"{'region':<{w}} " + " ".join(f"{c:>13}" for c in layer_cols) + f" {'total':>10}"
    rows = [head, "-" * len(head)]
    for name, sizes in report["regions"].items():
        cells = " ".join(f"{sizes.get(c, 0):>13,}" for c in layer_cols)
        rows.append(f"{name:<{w}} {cells} {sum(sizes.values()):>10,}")
    total = report["total_bytes"]
    pct = 100.0 * total / partition_size
    rows.append("")
    rows.append(f"tiles: {report['tiles']:,}   data: {report['data_bytes']:,} B   "
                f"file: {total:,} B of {partition_size:,} B partition ({pct:.1f}%)")
    return "\n".join(rows)
