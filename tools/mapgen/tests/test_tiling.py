import random

from shapely.geometry import LineString

from lmap.tiling import tile_lines


def test_line_crossing_tiles():
    tiles = tile_lines({7: [LineString([(1000, 1000), (3000, 1000)])]})
    assert tiles[(0, 0)][7] == [[(1000, 1000), (2000, 1000)]]
    assert tiles[(1, 0)][7] == [[(0, 1000), (1000, 1000)]]


def test_simplify_drops_jitter():
    rnd = random.Random(1)
    pts = [(10 + i * 10, 500 + rnd.uniform(-1, 1)) for i in range(100)]
    pts[0] = (10, 500)
    pts[-1] = (1000, 500)
    tiles = tile_lines({7: [LineString(pts)]})
    lines = tiles[(0, 0)][7]
    assert len(lines) == 1
    assert len(lines[0]) == 2


def test_boundary_touch_dropped():
    # Touches x=2000 at a single point only: nothing lands in tile (1, 0)
    tiles = tile_lines({7: [LineString([(1000, 500), (2000, 1000), (1000, 1500)])]})
    assert (1, 0) not in tiles or 7 not in tiles[(1, 0)]
    assert (0, 0) in tiles


def test_negative_tile():
    tiles = tile_lines({3: [LineString([(-500, 100), (-500, 900)])]})
    assert tiles[(-1, 0)][3] == [[(1500, 100), (1500, 900)]]


def test_simplify_drops_sub_half_pixel_wiggle():
    # +-3 m zigzag: under half a pixel (1 px = 20/3 m), so it simplifies to a straight line
    pts = [(10 + i * 20, 500 + (3 if i % 2 else -3)) for i in range(50)]
    pts[0] = (10, 500)
    pts[-1] = (990, 500)
    lines = tile_lines({7: [LineString(pts)]})[(0, 0)][7]
    assert lines == [[(10, 500), (990, 500)]]
