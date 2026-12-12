import os

from lmap.fmt import LAYER_ROAD_MINOR, LAYER_TRAIL, LAYER_WATER_AREA
from lmap.osm import classify_way, extract

TINY = os.path.join(os.path.dirname(__file__), "data", "tiny.osm")
BBOX = (42.30, 42.40, -71.10, -71.00)


def test_classify():
    assert classify_way({"highway": "path"}) == 7
    assert classify_way({"highway": "footway", "footway": "sidewalk"}) is None
    assert classify_way({"highway": "secondary_link"}) == 6
    assert classify_way({"highway": "residential"}) == 5
    assert classify_way({"highway": "service"}) is None
    assert classify_way({"waterway": "stream"}) == 3
    assert classify_way({"natural": "coastline"}) == 3
    assert classify_way({"highway": "path", "area": "yes"}) is None


def test_extract_tiny():
    lines, skipped = extract(TINY, BBOX)
    assert len(lines.get(LAYER_TRAIL, [])) == 1
    assert len(lines.get(LAYER_ROAD_MINOR, [])) == 1
    assert len(lines.get(LAYER_WATER_AREA, [])) == 1
    assert skipped.get("small_area", 0) == 1
    # The outside path is absent: the only trail is the one inside the box (UTM 19N, ~x 330 km)
    trail = lines[LAYER_TRAIL][0]
    assert 4_680_000 < trail.coords[0][1] < 4_700_000


def test_extract_invalid_area():
    _lines, skipped = extract(TINY, BBOX)
    assert skipped.get("invalid_area", 0) >= 1
