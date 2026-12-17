import numpy as np

from lmap.dem import contours_from_array, usgs_tile_names, usgs_url
from lmap.fmt import LAYER_CONTOUR_MAJOR, LAYER_CONTOUR_MINOR


def _cone(n=200, peak=250.0, slope_per_cell=2.5):
    r, c = np.mgrid[0:n, 0:n]
    d = np.hypot(r - (n - 1) / 2, c - (n - 1) / 2)
    return peak - slope_per_cell * d


def _levels(lines):
    # Every ring is a circle around the center: its radius gives back its level
    out = []
    for ln in lines:
        x, y = np.array(ln.coords).T
        out.append(float(np.hypot(x - 1000, y + 1000).mean()))
    return out


def test_tile_names():
    assert set(usgs_tile_names((42.20, 42.55, -71.35, -70.90))) == {"n43w072", "n43w071"}
    assert set(usgs_tile_names((43.85, 44.50, -71.95, -71.00))) == {"n44w072", "n45w072"}
    assert set(usgs_tile_names((41.00, 41.55, -73.73, -73.05))) == {"n42w074"}
    assert usgs_url("n43w072").endswith("/n43w072/USGS_1_n43w072.tif")


def test_cone_contours():
    z = _cone()
    # Grid origin (0, 0) at the NW corner; center of the cone at (1000, -1000)
    out20 = contours_from_array(z, 0.0, 0.0, 10.0, 20, sigma=0)
    assert len(out20[LAYER_CONTOUR_MAJOR]) == 2            # 100 m, 200 m
    assert len(out20[LAYER_CONTOUR_MINOR]) == 10           # 20..240 minus the two majors
    # Rings shrink with height: the 200 m ring is inside the 100 m ring
    r_major = sorted(_levels(out20[LAYER_CONTOUR_MAJOR]))
    assert abs(r_major[0] - 200.0) < 15                     # (250-200)/2.5 cells * 10 m
    assert abs(r_major[1] - 600.0) < 15                     # (250-100)/2.5 cells * 10 m

    out40 = contours_from_array(z, 0.0, 0.0, 10.0, 40, sigma=0)
    assert len(out40[LAYER_CONTOUR_MAJOR]) == 1            # 200 m
    assert len(out40[LAYER_CONTOUR_MINOR]) == 5            # 40, 80, 120, 160, 240


def test_nodata_no_crash():
    z = _cone()
    z[:40, :40] = np.nan
    out = contours_from_array(z, 0.0, 0.0, 10.0, 20)
    assert out


def test_all_nodata_empty():
    z = np.full((10, 10), np.nan)
    assert contours_from_array(z, 0.0, 0.0, 10.0, 20) == {}


def test_short_contours_dropped():
    # Knoll peaking at 30 m: its 20 m ring has a 1.5-cell (15 m) radius, ~94 m around.
    # That is a speck at 1 px = 20/3 m; only rings >= 100 m long are kept by default.
    z = _cone(n=40, peak=30.0, slope_per_cell=20.0 / 3.0)
    assert contours_from_array(z, 0.0, 0.0, 10.0, 20, sigma=0) == {}
    # The same ring survives a 50 m limit, so the default is what removes it
    assert contours_from_array(z, 0.0, 0.0, 10.0, 20, sigma=0, min_len_m=50.0)
