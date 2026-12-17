"""USGS 3DEP 1 arc-second DEM tiles and contour generation (spec pipeline step 3).

Contours are generated on a 10 m UTM 19N grid so they land in the same frame as the OSM lines.
"""

import math
from typing import Dict, List, Sequence, Tuple

import contourpy
import numpy as np
from scipy.ndimage import gaussian_filter
from shapely.geometry import LineString

from .fmt import LAYER_CONTOUR_MAJOR, LAYER_CONTOUR_MINOR

Bbox = Tuple[float, float, float, float]   # lat_min, lat_max, lon_min, lon_max

USGS_URL = ("https://prd-tnm.s3.amazonaws.com/StagedProducts/Elevation/1/TIFF/current/"
            "{name}/USGS_1_{name}.tif")
UTM_CRS = "EPSG:32619"
GRID_M = 10.0
MARGIN_M = 200.0      # extra grid around the box so contours reach the box edge cleanly
MIN_CONTOUR_LEN_M = 100.0   # shorter pieces (knoll rings, DEM noise) are specks at 20/3 m/px (was 150 m at 10 m/px)


def usgs_tile_names(bbox: Bbox) -> List[str]:
    """1x1 degree USGS cells overlapping bbox (half-open), named by their NW corner: 'n43w072'."""
    lat_min, lat_max, lon_min, lon_max = bbox
    names = []
    for lat in range(math.floor(lat_min), math.ceil(lat_max)):
        if not (lat < lat_max and lat + 1 > lat_min):
            continue
        for lon in range(math.floor(lon_min), math.ceil(lon_max)):
            if not (lon < lon_max and lon + 1 > lon_min):
                continue
            ns = "n" if lat + 1 >= 0 else "s"
            ew = "w" if lon < 0 else "e"
            names.append(f"{ns}{abs(lat + 1):02d}{ew}{abs(lon):03d}")
    return names


def usgs_url(name: str) -> str:
    return USGS_URL.format(name=name)


def major_interval(interval_m: int) -> int:
    """Major contours: multiples of lcm(interval, 100) -> 100 m for 20 m, 200 m for 40 m."""
    return interval_m * 100 // math.gcd(interval_m, 100)


def _line_length(xy: np.ndarray) -> float:
    if len(xy) < 2:
        return 0.0
    d = np.diff(xy, axis=0)
    return float(np.hypot(d[:, 0], d[:, 1]).sum())


def contours_from_array(z: np.ndarray, x0: float, y1: float, cell_m: float, interval_m: int,
                        sigma: float = 1.5, min_len_m: float = MIN_CONTOUR_LEN_M) -> Dict[int, List[LineString]]:
    """Contours of a north-up grid.

    z[row, col] is the elevation at the center of the cell whose west edge is x0 + col*cell_m and
    whose north edge is y1 - row*cell_m (meters). NaN = nodata.
    """
    # float32 throughout: a White Mountains grid is ~7800 x 7250 cells, and float64 copies
    # would need several GB of RAM
    z = np.asarray(z, dtype=np.float32)
    nodata = ~np.isfinite(z)
    if sigma > 0:
        # Normalized blur that ignores nodata cells instead of smearing NaN everywhere
        blurred = gaussian_filter(np.where(nodata, np.float32(0), z), sigma)
        weight = gaussian_filter((~nodata).astype(np.float32), sigma)
        with np.errstate(invalid="ignore", divide="ignore"):
            np.divide(blurred, weight, out=blurred)
        del weight
        z = blurred
        z[nodata] = np.nan
    if np.all(~np.isfinite(z)):
        return {}

    rows, cols = z.shape
    xs = x0 + (np.arange(cols) + 0.5) * cell_m
    # contourpy wants increasing coordinates: flip the north-up grid to south-up
    ys = y1 - (np.arange(rows)[::-1] + 0.5) * cell_m
    gen = contourpy.contour_generator(xs, ys, np.ma.masked_invalid(z[::-1, :]),
                                      line_type=contourpy.LineType.Separate)
    zmin, zmax = np.nanmin(z), np.nanmax(z)
    major = major_interval(interval_m)
    out: Dict[int, List[LineString]] = {}
    # No contours at or below sea level: the coastline layer already draws 0 m,
    # and a 0 m "major" line would double it in bright white along the shore
    first = max(interval_m, math.ceil(zmin / interval_m) * interval_m)
    for level in range(int(first), int(math.floor(zmax)) + 1, interval_m):
        layer = LAYER_CONTOUR_MAJOR if level % major == 0 else LAYER_CONTOUR_MINOR
        for xy in gen.lines(level):
            if len(xy) >= 2 and _line_length(xy) >= min_len_m:
                out.setdefault(layer, []).append(LineString(xy))
    return out


def _utm_grid(bbox: Bbox) -> Tuple[float, float, int, int]:
    """10 m UTM grid (x0, y1, cols, rows) covering bbox plus a margin."""
    from pyproj import Transformer
    tr = Transformer.from_crs("EPSG:4326", UTM_CRS, always_xy=True)
    lat_min, lat_max, lon_min, lon_max = bbox
    lons = [lon_min, lon_max, lon_min, lon_max, (lon_min + lon_max) / 2, (lon_min + lon_max) / 2]
    lats = [lat_min, lat_min, lat_max, lat_max, lat_min, lat_max]
    xs, ys = tr.transform(lons, lats)
    x0 = math.floor((min(xs) - MARGIN_M) / GRID_M) * GRID_M
    x1 = math.ceil((max(xs) + MARGIN_M) / GRID_M) * GRID_M
    y0 = math.floor((min(ys) - MARGIN_M) / GRID_M) * GRID_M
    y1 = math.ceil((max(ys) + MARGIN_M) / GRID_M) * GRID_M
    return x0, y1, int((x1 - x0) / GRID_M), int((y1 - y0) / GRID_M)


def contours(tif_paths: Sequence[str], bbox: Bbox, interval_m: int, sigma: float = 1.5,
             min_len_m: float = MIN_CONTOUR_LEN_M) -> Dict[int, List[LineString]]:
    """Mosaics the DEM tiles, reprojects to a 10 m UTM 19N grid over bbox, and contours it."""
    import rasterio
    from rasterio.merge import merge
    from rasterio.transform import from_origin
    from rasterio.warp import Resampling, reproject

    x0, y1, cols, rows = _utm_grid(bbox)
    srcs = [rasterio.open(p) for p in tif_paths]
    try:
        mosaic, mosaic_tf = merge(srcs, nodata=np.nan)
        src_crs = srcs[0].crs
    finally:
        for s in srcs:
            s.close()

    dst = np.full((rows, cols), np.nan, dtype=np.float32)
    reproject(
        source=mosaic[0].astype(np.float32),
        destination=dst,
        src_transform=mosaic_tf,
        src_crs=src_crs,
        src_nodata=np.nan,
        dst_transform=from_origin(x0, y1, GRID_M, GRID_M),
        dst_crs=UTM_CRS,
        dst_nodata=np.nan,
        resampling=Resampling.bilinear,
    )
    # USGS nodata is a large negative sentinel; treat anything absurd as nodata
    dst[(dst < -500) | (dst > 9000)] = np.nan
    return contours_from_array(dst, x0, y1, GRID_M, interval_m, sigma=sigma, min_len_m=min_len_m)
