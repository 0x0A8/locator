"""Simplify, clip and quantize UTM lines into 2 km tiles (spec section 2 and pipeline step 4-5)."""

import math
from typing import Dict, Iterable, List

import shapely
from shapely.geometry import LineString
from shapely.geometry.base import BaseGeometry

from .fmt import TILE_SIZE_M, Polyline, TileKey

TileLayers = Dict[TileKey, Dict[int, List[Polyline]]]

# Douglas-Peucker tolerance: half a pixel at 1 px = 10 m (was 3 m; 5 m keeps the map
# inside the maps partition with no visible change)
SIMPLIFY_M = 5.0


def _linestrings(geom: BaseGeometry) -> Iterable[LineString]:
    """Flattens a clip result to LineStrings; Points and empties are dropped."""
    if geom is None or geom.is_empty:
        return
    gt = geom.geom_type
    if gt == "LineString":
        yield geom
    elif gt == "LinearRing":
        yield LineString(geom.coords)
    elif gt in ("MultiLineString", "GeometryCollection"):
        for g in geom.geoms:
            yield from _linestrings(g)
    elif gt in ("Polygon", "MultiPolygon"):
        # Not expected (inputs are lines), but keep their rings as outlines
        polys = [geom] if gt == "Polygon" else list(geom.geoms)
        for p in polys:
            yield LineString(p.exterior.coords)
            for ring in p.interiors:
                yield LineString(ring.coords)
    # Point / MultiPoint: dropped


def _quantize(line: LineString, ox: float, oy: float) -> Polyline:
    out: Polyline = []
    for x, y in line.coords:
        p = (int(round(x - ox)), int(round(y - oy)))
        if not out or out[-1] != p:
            out.append(p)
    return out


def tile_lines(lines: Dict[int, List[LineString]], simplify_m: float = SIMPLIFY_M) -> TileLayers:
    """UTM-meter lines per layer -> {(te, tn): {layer: [tile-relative whole-meter polylines]}}."""
    tiles: TileLayers = {}
    ts = TILE_SIZE_M
    for layer, geoms in lines.items():
        for geom in geoms:
            if geom is None or geom.is_empty:
                continue
            simple = shapely.simplify(geom, simplify_m, preserve_topology=False) if simplify_m > 0 else geom
            if simple.is_empty:
                continue
            minx, miny, maxx, maxy = simple.bounds
            for tn in range(math.floor(miny / ts), math.floor(maxy / ts) + 1):
                for te in range(math.floor(minx / ts), math.floor(maxx / ts) + 1):
                    x0, y0 = te * ts, tn * ts
                    clipped = shapely.clip_by_rect(simple, x0, y0, x0 + ts, y0 + ts)
                    for part in _linestrings(clipped):
                        q = _quantize(part, x0, y0)
                        if len(q) >= 2:
                            tiles.setdefault((te, tn), {}).setdefault(layer, []).append(q)
    return tiles


def merge_tiles(into: TileLayers, other: TileLayers) -> None:
    """Merges `other` into `into` (a tile shared by two regions keeps both regions' lines)."""
    for key, layers in other.items():
        dst = into.setdefault(key, {})
        for layer, polys in layers.items():
            dst.setdefault(layer, []).extend(polys)
