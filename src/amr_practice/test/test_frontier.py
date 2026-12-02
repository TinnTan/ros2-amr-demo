"""Behavior tests for selecting and checking exploration targets."""

from math import pi

from amr_practice.frontier import Grid, frontier_candidates


def make_grid(rows, resolution=0.1):
    occupancy = {'.': 0, '#': 100, '?': -1}
    return Grid(len(rows[0]), len(rows), resolution, (0, 0),
                [occupancy[cell] for row in rows for cell in row])


def test_known_path_cannot_jump_over_unknown():
    grid = make_grid(['..?..'])
    assert grid.path_is_known([grid.point((0, 0)), grid.point((1, 0))])
    assert not grid.path_is_known([grid.point((0, 0)), grid.point((4, 0))])
    assert not grid.path_is_known([])


def test_frontiers_require_clearance_and_skip_unreachable_island():
    grid = make_grid(['........????#....????'] * 9)
    origin = grid.point((2, 4))
    targets = frontier_candidates(grid, origin, (1.9, 0.45))
    assert targets
    for point in targets:
        x, y = grid.cell(point)
        assert 2 <= x <= 5
        assert 2 <= y <= 6


def test_visited_target_area_is_not_reselected():
    grid = make_grid(['........????'] * 9)
    start = grid.point((2, 4))
    target = (1.1, 0.45)
    first = frontier_candidates(grid, start, target)[0]
    assert first not in frontier_candidates(grid, start, target, visited=[first])


def test_goal_conversion_uses_current_map_origin():
    original = Grid(10, 10, 0.1, (0, 0), [0] * 100)
    expanded = Grid(20, 10, 0.1, (-1, 0), [0] * 200)
    goal = (0.55, 0.45)
    assert original.cell(goal) == (5, 4)
    assert expanded.cell(goal) == (15, 4)


def test_map_coordinates_respect_origin_rotation():
    grid = Grid(10, 10, 0.1, (-1, 2), [0] * 100, yaw=pi / 2)
    assert grid.cell(grid.point((2, 5))) == (2, 5)
