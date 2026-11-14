"""Reference path L_ref: region goal, inflation, detours, unreachable regions."""
import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from robot_eval.planning import OccGrid, come_here_reference

RES = 0.05


def empty_grid(width_m=6.0, height_m=4.0):
    w, h = int(width_m / RES), int(height_m / RES)
    return OccGrid([0] * (w * h), w, h, RES, 0.0, 0.0)


def add_wall(grid, x0, y0, x1, y1):
    for row in range(grid.height):
        for col in range(grid.width):
            x, y = grid.center(col, row)
            if x0 <= x <= x1 and y0 <= y <= y1:
                grid.data[row * grid.width + col] = 100


def test_open_floor_reference_is_straight_line_to_the_zone():
    grid = empty_grid()
    length, path = come_here_reference(grid, (0.5, 2.0), (4.5, 2.0), 0.3, 0.9)
    # 4.0 m apart, the zone starts 0.9 m before the person.
    assert length is not None and math.isclose(length, 3.1, abs_tol=0.08)
    assert len(path) <= 3


def test_wall_forces_a_measured_detour():
    grid = empty_grid()
    add_wall(grid, 2.4, 0.0, 2.6, 3.0)        # gap only above y = 3.0
    length, _ = come_here_reference(grid, (0.5, 1.0), (4.5, 1.0), 0.3, 0.9)
    straight = 3.1
    assert length is not None and length > straight + 1.5


def test_unreachable_zone_returns_none():
    grid = empty_grid()
    add_wall(grid, 2.4, 0.0, 2.6, 4.0)        # wall across the whole room
    length, path = come_here_reference(grid, (0.5, 2.0), (4.5, 2.0), 0.3, 0.9)
    assert length is None and path is None


def test_start_next_to_furniture_is_not_unreachable():
    grid = empty_grid()
    add_wall(grid, 0.0, 0.0, 6.0, 0.5)
    length, _ = come_here_reference(grid, (2.0, 0.6), (2.0, 3.0), 0.3, 0.9)
    assert length is not None and length > 0.0
