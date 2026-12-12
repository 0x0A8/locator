"""Builds tools/mapgen/out/maps.bin for the Locator's "maps" flash partition.

    tools/mapgen/.venv/Scripts/python.exe tools/mapgen/mapgen.py [--preview] [--only NAME]

See README.md. Exit codes: 0 ok, 2 file larger than the partition, 1 other error.
"""

import argparse
import json
import os
import sys
from typing import Dict, List

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)

from lmap.build import build_maps, build_tiles, clip_to_region, format_report, selfcheck  # noqa: E402
from lmap.fmt import PARTITION_SIZE  # noqa: E402

GEOFABRIK_URL = "https://download.geofabrik.de/north-america/us/{state}-latest.osm.pbf"


def download(url: str, dest: str) -> str:
    """Downloads url to dest unless dest already exists (cache)."""
    if os.path.exists(dest):
        return dest
    import requests
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    tmp = dest + ".part"
    print(f"download {url}", flush=True)
    with requests.get(url, stream=True, timeout=60) as r:
        r.raise_for_status()
        total = int(r.headers.get("content-length", 0))
        done = 0
        with open(tmp, "wb") as f:
            for chunk in r.iter_content(chunk_size=1 << 20):
                f.write(chunk)
                done += len(chunk)
                if total:
                    print(f"\r  {done >> 20} / {total >> 20} MB", end="", flush=True)
        print()
    os.replace(tmp, dest)
    return dest


def region_bbox(region: dict):
    return (region["lat_min"], region["lat_max"], region["lon_min"], region["lon_max"])


def collect_layers(regions: List[dict], cache_dir: str) -> Dict[str, dict]:
    """Downloads and extracts every region: {region name: {layer: [UTM LineString]}}."""
    from lmap import dem, osm

    out: Dict[str, dict] = {}
    for region in regions:
        name = region["name"]
        bbox = region_bbox(region)
        lines: Dict[int, list] = {}

        for state in region["extracts"]:
            pbf = download(GEOFABRIK_URL.format(state=state),
                           os.path.join(cache_dir, "osm", f"{state}-latest.osm.pbf"))
            print(f"[{name}] OSM {state} ...", flush=True)
            got, skipped = osm.extract(pbf, bbox)
            for layer, geoms in got.items():
                lines.setdefault(layer, []).extend(geoms)
            if skipped:
                print(f"[{name}]   skipped: {skipped}")

        tifs = [download(dem.usgs_url(t), os.path.join(cache_dir, "dem", f"USGS_1_{t}.tif"))
                for t in dem.usgs_tile_names(bbox)]
        print(f"[{name}] contours every {region['contour_interval_m']} m from {len(tifs)} DEM tile(s) ...",
              flush=True)
        for layer, geoms in dem.contours(tifs, bbox, region["contour_interval_m"]).items():
            lines.setdefault(layer, []).extend(geoms)

        out[name] = clip_to_region(lines, bbox)
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--regions", default=os.path.join(HERE, "regions.json"))
    ap.add_argument("--out", default=os.path.join(HERE, "out", "maps.bin"))
    ap.add_argument("--cache", default=os.path.join(HERE, "cache"))
    ap.add_argument("--preview", action="store_true", help="write out/<region>.png at 1 px = 10 m")
    ap.add_argument("--only", metavar="NAME", help="build only this region")
    args = ap.parse_args(argv)

    with open(args.regions, encoding="utf-8") as f:
        regions = json.load(f)
    if args.only:
        regions = [r for r in regions if r["name"] == args.only]
        if not regions:
            print(f"no region named {args.only!r}", file=sys.stderr)
            return 1

    region_layers = collect_layers(regions, args.cache)
    buf, report = build_maps(region_layers)

    print()
    print(format_report(report, PARTITION_SIZE))
    if len(buf) > PARTITION_SIZE:
        print(f"ERROR: maps.bin is {len(buf):,} B, larger than the {PARTITION_SIZE:,} B maps partition. "
              f"Shrink a region box in regions.json.", file=sys.stderr)
        return 2

    print(selfcheck(buf))

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "wb") as f:
        f.write(buf)
    print(f"wrote {args.out}")

    if args.preview:
        from lmap.preview import render
        _merged, per_region = build_tiles(region_layers)
        for name, tiles in per_region.items():
            path = os.path.join(os.path.dirname(os.path.abspath(args.out)), f"{name}.png")
            render(tiles, path)
            print(f"wrote {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
