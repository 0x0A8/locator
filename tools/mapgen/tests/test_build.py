import re

from pyproj import Transformer
from shapely.geometry import LineString

import mapgen
from lmap.build import PROBE_LAT, PROBE_LON, build_maps, selfcheck
from lmap.fmt import PARTITION_SIZE, read_maps

_TO_UTM = Transformer.from_crs("EPSG:4326", "EPSG:32619", always_xy=True)


def test_build_two_regions():
    a = {7: [LineString([(330_100, 4_690_100), (330_500, 4_690_500)])]}
    b = {5: [LineString([(310_100, 4_900_100), (310_900, 4_900_300)])]}
    buf, report = build_maps({"a": a, "b": b})
    assert len(read_maps(buf)) == 2
    assert report["tiles"] == 2
    per_region = sum(sum(sizes.values()) for sizes in report["regions"].values())
    assert per_region == report["data_bytes"]
    assert report["total_bytes"] == len(buf)


def test_selfcheck_line():
    e, n = _TO_UTM.transform(PROBE_LON, PROBE_LAT)
    line = LineString([(e - 10, n), (e + 10, n)])
    buf, _ = build_maps({"boston": {7: [line]}})
    assert re.match(r"^selfcheck tile te=\d+ tn=\d+ polylines=1 points=2$", selfcheck(buf))


def test_selfcheck_none():
    buf, _ = build_maps({"far": {7: [LineString([(100_000, 100_000), (100_100, 100_000)])]}})
    assert selfcheck(buf) == "selfcheck tile none"


def test_oversize_exit(monkeypatch, tmp_path):
    monkeypatch.setattr(mapgen, "collect_layers", lambda regions, cache: {})
    monkeypatch.setattr(mapgen, "build_maps",
                        lambda layers: (b"\0" * (PARTITION_SIZE + 1),
                                        {"regions": {}, "tiles": 0, "data_bytes": 0,
                                         "total_bytes": PARTITION_SIZE + 1}))
    out = tmp_path / "maps.bin"
    assert mapgen.main(["--out", str(out)]) == 2
    assert not out.exists()
