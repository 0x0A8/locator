"""OSM extraction: trails, roads, water lines and water-area outlines (spec pipeline step 2).

All output geometry is in UTM zone 19N meters (EPSG:32619).
"""

from collections import Counter
from typing import Dict, List, Optional, Sequence, Tuple

import osmium
from pyproj import Transformer
from shapely.geometry import LineString, Polygon

from .fmt import (
    LAYER_ROAD_MAJOR,
    LAYER_ROAD_MINOR,
    LAYER_TRAIL,
    LAYER_WATER_AREA,
    LAYER_WATER_LINE,
)

Bbox = Tuple[float, float, float, float]   # lat_min, lat_max, lon_min, lon_max

MIN_WATER_AREA_M2 = 400.0

TRAIL_HIGHWAYS = {"path", "footway", "track", "bridleway", "steps"}
SIDEWALK_FOOTWAYS = {"sidewalk", "crossing", "access_aisle"}
MAJOR_ROADS = {"motorway", "trunk", "primary", "secondary",
               "motorway_link", "trunk_link", "primary_link", "secondary_link"}
MINOR_ROADS = {"tertiary", "tertiary_link", "unclassified", "residential", "living_street"}
WATER_LINES = {"river", "stream", "canal"}

_TO_UTM = Transformer.from_crs("EPSG:4326", "EPSG:32619", always_xy=True)


def classify_way(tags: Dict[str, str]) -> Optional[int]:
    """Layer id for a linear way, or None if it is not drawn as a line."""
    hw = tags.get("highway")
    if hw is not None:
        if tags.get("area") == "yes":
            return None
        if hw in TRAIL_HIGHWAYS:
            if hw == "footway" and tags.get("footway") in SIDEWALK_FOOTWAYS:
                return None
            return LAYER_TRAIL
        if hw in MAJOR_ROADS:
            return LAYER_ROAD_MAJOR
        if hw in MINOR_ROADS:
            return LAYER_ROAD_MINOR
        return None
    if tags.get("waterway") in WATER_LINES:
        return LAYER_WATER_LINE
    if tags.get("natural") == "coastline":
        return LAYER_WATER_LINE
    return None


def is_water_area(tags: Dict[str, str]) -> bool:
    return (tags.get("natural") == "water"
            or tags.get("waterway") == "riverbank"
            or tags.get("landuse") == "reservoir")


def _in_bbox(lon: float, lat: float, bbox: Bbox) -> bool:
    return bbox[0] <= lat <= bbox[1] and bbox[2] <= lon <= bbox[3]


def _project(coords: Sequence[Tuple[float, float]]) -> List[Tuple[float, float]]:
    xs, ys = _TO_UTM.transform([c[0] for c in coords], [c[1] for c in coords])
    return list(zip(xs, ys))


class _Handler(osmium.SimpleHandler):
    def __init__(self, bbox: Bbox):
        super().__init__()
        self.bbox = bbox
        self.lines: Dict[int, List[LineString]] = {}
        self.skipped: Counter = Counter()

    def _coords(self, nodes) -> Optional[List[Tuple[float, float]]]:
        coords = []
        inside = False
        try:
            for n in nodes:
                lon, lat = n.lon, n.lat
                coords.append((lon, lat))
                if not inside and _in_bbox(lon, lat, self.bbox):
                    inside = True
        except osmium.InvalidLocationError:
            self.skipped["bad_location"] += 1
            return None
        return coords if inside else None

    def _add(self, layer: int, geom: LineString) -> None:
        self.lines.setdefault(layer, []).append(geom)

    def _add_water_polygon(self, outer, inners) -> None:
        try:
            poly = Polygon(_project(outer), [_project(r) for r in inners])
        except (ValueError, TypeError):
            self.skipped["invalid_area"] += 1
            return
        if not poly.is_valid:
            self.skipped["invalid_area"] += 1
            return
        if poly.area < MIN_WATER_AREA_M2:
            self.skipped["small_area"] += 1
            return
        self._add(LAYER_WATER_AREA, LineString(poly.exterior.coords))
        for ring in poly.interiors:
            self._add(LAYER_WATER_AREA, LineString(ring.coords))

    def way(self, w) -> None:
        tags = w.tags
        if "highway" not in tags and "waterway" not in tags and "natural" not in tags \
                and "landuse" not in tags:
            return
        tagd = {t.k: t.v for t in tags}
        layer = classify_way(tagd)
        water_area = layer is None and is_water_area(tagd) and w.is_closed()
        if layer is None and not water_area:
            return
        coords = self._coords(w.nodes)
        if coords is None or len(coords) < 2:
            return
        if water_area:
            if len(coords) < 4:
                self.skipped["invalid_area"] += 1
                return
            self._add_water_polygon(coords, [])
        else:
            self._add(layer, LineString(_project(coords)))

    def area(self, a) -> None:
        # Closed ways are handled in way(); only multipolygon relations here
        if a.from_way():
            return
        tagd = {t.k: t.v for t in a.tags}
        if not is_water_area(tagd):
            return
        try:
            for outer in a.outer_rings():
                outer_coords = self._coords(outer)
                if outer_coords is None:
                    continue
                inners = []
                for inner in a.inner_rings(outer):
                    ic = [(n.lon, n.lat) for n in inner]
                    if len(ic) >= 4:
                        inners.append(ic)
                if len(outer_coords) < 4:
                    self.skipped["invalid_area"] += 1
                    continue
                self._add_water_polygon(outer_coords, inners)
        except (osmium.InvalidLocationError, RuntimeError):
            self.skipped["invalid_area"] += 1


def extract(pbf_path: str, bbox: Bbox) -> Tuple[Dict[int, List[LineString]], Dict[str, int]]:
    """Reads an .osm.pbf (or .osm XML) and returns ({layer: [UTM LineString]}, skipped counts).

    A way is kept if any of its nodes is inside bbox; clipping to tiles happens later.
    """
    h = _Handler(bbox)
    h.apply_file(pbf_path, locations=True)
    return h.lines, dict(h.skipped)
