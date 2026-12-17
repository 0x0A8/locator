"""PNG preview of a region at the firmware scale, 1 px = 20/3 m (1.5x zoom), in the firmware colors."""

from typing import Dict

from PIL import Image, ImageDraw

from .fmt import TILE_SIZE_M
from .tiling import TileLayers

M_PER_PX = 20.0 / 3.0     # main/app_ui/ui_map.c: M_PER_PX_NUM / M_PER_PX_DEN
BACKGROUND = "#5A5A5A"
GRID = "#4E6B52"
GRID_M = 200

# layer id -> (color, width px); drawn in ascending id order like the firmware
STYLE: Dict[int, tuple] = {
    1: ("#C8C8C8", 1),   # contour minor
    2: ("#FFFFFF", 1),   # contour major
    3: ("#3D7FD9", 1),   # water line
    4: ("#3D7FD9", 1),   # water area outline
    5: ("#383838", 1),   # road minor
    6: ("#383838", 2),   # road major
    7: ("#9C8B78", 1),   # trail
}


def render(tiles: TileLayers, path: str) -> None:
    if not tiles:
        return
    tes = [k[0] for k in tiles]
    tns = [k[1] for k in tiles]
    e0 = min(tes) * TILE_SIZE_M
    n1 = (max(tns) + 1) * TILE_SIZE_M
    w = int((max(tes) - min(tes) + 1) * TILE_SIZE_M / M_PER_PX)
    h = int((max(tns) - min(tns) + 1) * TILE_SIZE_M / M_PER_PX)
    img = Image.new("RGB", (w, h), BACKGROUND)
    d = ImageDraw.Draw(img)
    grid_px = GRID_M / M_PER_PX
    for i in range(int(w / grid_px) + 1):
        x = int(i * grid_px)
        d.line([(x, 0), (x, h)], fill=GRID)
    for i in range(int(h / grid_px) + 1):
        y = int(i * grid_px)
        d.line([(0, y), (w, y)], fill=GRID)
    for layer in sorted(STYLE):
        color, width = STYLE[layer]
        for (te, tn), layers in tiles.items():
            ox, oy = te * TILE_SIZE_M, tn * TILE_SIZE_M
            for poly in layers.get(layer, []):
                pts = [((ox + x - e0) / M_PER_PX, (n1 - (oy + y)) / M_PER_PX) for x, y in poly]
                d.line(pts, fill=color, width=width)
    img.save(path)
