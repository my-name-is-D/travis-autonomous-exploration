"""
Unit tests for the visiting order of a plan (exploration/tour_order.py and
explore_costmap_map.whole_route_plan_order / plan_waypoints' tour_order option).

Covers:
  - Solver on distance matrices: exact on small cases (Held-Karp == brute force),
    never longer than nearest-first, a permutation, deterministic, unchanged when no gain.
  - Map level: whole_route_plan_order returns the same waypoints as nearest_neighbor_order,
    in a route not longer than it, and falls back to it where evaluated so.
  - plan_waypoints: default is nearest_first (behaviour unchanged), an unknown value is
    rejected, whole_route_plan only changes the order.

Evidence for the option (benchmarks and decision sheet):
tests/algo_evaluation/test_nearest-first_vs_best_visiting_order/
"""
import math
import random
from itertools import permutations

import numpy as np
import pytest

from exploration import tour_order as T
from exploration.explore_costmap_map import (
    MapData,
    navigable_distance_matrix,
    nearest_neighbor_order,
    pixel_to_world,
    plan_waypoints,
    whole_route_plan_order,
    world_to_pixel,
)


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def _euclid(pts):
    return [[math.dist(a, b) for b in pts] for a in pts]


def _instance(n, seed):
    rnd = random.Random(seed)
    pts = [(rnd.uniform(0, 50), rnd.uniform(0, 30)) for _ in range(n + 1)]
    return _euclid(pts), list(range(1, n + 1))


def _brute_force(D, nodes, start=0):
    """Reference optimum, tiny N only."""
    return list(min(permutations(nodes), key=lambda o: T.path_length(D, o, start)))


def _open_map(H, W):
    free = np.ones((H, W), dtype=bool)
    return MapData(
        pgm_array=np.full((H, W), 254, dtype=np.uint8),
        resolution=0.05, origin_x=0.0, origin_y=0.0,
        free_mask=free, occupied_mask=np.zeros((H, W), dtype=bool),
        unknown_mask=np.zeros((H, W), dtype=bool),
        navigable_mask=free.copy(), covered_mask=np.zeros((H, W), dtype=bool),
    )


def _world(md, col, row):
    return pixel_to_world(col, row, md.resolution, md.origin_x, md.origin_y, md.pgm_array.shape[0])


def _route_px(md, start_px, waypoints):
    D = navigable_distance_matrix(md, start_px, [(w.col, w.row) for w in waypoints])
    return T.path_length(D, list(range(1, len(waypoints) + 1)))


def _plan_config(**extra):
    cfg = {
        "max_detection_range": 6.0, "fov_horizontal": 87.0,
        "observation_rotation_increment": 30.0, "sampling_step_m": 3.0, "num_rays": 360,
        "frontier_weight": 1.0, "coverage_weight": 1.0,
        "exploration_completion_threshold": 0.90, "planner_coverage_warning_threshold": 0.50,
        "is_slam": False,
    }
    cfg.update(extra)
    return cfg


# ===========================================================================
# 1. Solver on distance matrices
# ===========================================================================

class TestWholeRouteOrderSolver:

    @pytest.mark.parametrize("n", range(1, 9))
    @pytest.mark.parametrize("seed", range(15))
    def test_held_karp_equals_brute_force(self, n, seed):
        """Verifies: the exact search finds the true shortest route on small cases."""
        D, nodes = _instance(n, seed)
        hk = T.path_length(D, T.held_karp(D, nodes))
        bf = T.path_length(D, _brute_force(D, nodes))
        assert hk == pytest.approx(bf, abs=1e-9)

    @pytest.mark.parametrize("n", [3, 6, 9, 10, 11, 15, 25, 40, 80])
    @pytest.mark.parametrize("seed", range(10))
    def test_never_longer_than_nearest_first_and_is_permutation(self, n, seed):
        """Verifies: the guarantee, on both sides of EXACT_MAX."""
        D, nodes = _instance(n, seed)
        order = T.whole_route_order(D, nodes)
        assert sorted(order) == nodes
        assert T.path_length(D, order) <= T.path_length(D, T.nearest_first(D, nodes)) + 1e-9

    @pytest.mark.parametrize("seed", range(20))
    def test_heuristic_close_to_optimum_on_exact_sizes(self, seed):
        """Verifies: the search used above EXACT_MAX, forced at N=10, is within 5 % of the optimum."""
        D, nodes = _instance(10, seed)
        opt = T.path_length(D, T.held_karp(D, nodes))
        heur = T.path_length(D, T.whole_route_order(D, nodes, exact_max=0))
        assert heur <= opt * 1.05 + 1e-9

    def test_returns_nearest_first_unchanged_when_no_gain(self):
        """Verifies: points on a line with the robot at one end, nearest-first is optimal and kept."""
        pts = [(0, 0)] + [(x, 0) for x in range(1, 13)]
        D = _euclid(pts)
        nodes = list(range(1, len(pts)))
        assert T.whole_route_order(D, nodes) == T.nearest_first(D, nodes)

    def test_known_counterexample_improves(self):
        """Verifies: robot in the middle, nearest-first zig-zags; the whole route is shorter."""
        pts = [(0, 0), (-1, 0), (1.5, 0), (-6, 0)]
        D = _euclid(pts)
        nn = T.nearest_first(D, [1, 2, 3])
        best = T.whole_route_order(D, [1, 2, 3])
        assert nn == [1, 2, 3]
        assert T.path_length(D, best) < T.path_length(D, nn)

    def test_deterministic(self):
        """Verifies: same input, same order (fixed seed for the perturbations)."""
        D, nodes = _instance(30, 7)
        assert T.whole_route_order(D, nodes) == T.whole_route_order(D, nodes)


# ===========================================================================
# 2. Map level: whole_route_plan_order
# ===========================================================================

class TestWholeRoutePlanOrder:

    def _vis(self, pts):
        return {p: (set(), set()) for p in pts}

    def test_corridor_counterexample_shorter_than_nearest_first(self):
        """
        Verifies: on a map, the whole route can start at a waypoint that is not the nearest.
        Input: 20x200 open corridor, robot at col 100; waypoints at cols 90 (nearest), 115, 40.
        Nearest-first: 90 -> 115 -> 40 = 10 + 25 + 75 = 110 px. Whole route: 115 -> 90 -> 40 = 90 px.
        Measures: first waypoint is col 115 and the route is shorter.
        """
        md = _open_map(20, 200)
        pts = [(90, 10), (115, 10), (40, 10)]
        rx, ry = _world(md, 100, 10)
        nn = nearest_neighbor_order(pts, md, self._vis(pts), rx, ry)
        wr = whole_route_plan_order(pts, md, self._vis(pts), rx, ry)
        start = world_to_pixel(rx, ry, md.resolution, md.origin_x, md.origin_y, md.pgm_array.shape[0])
        assert (nn[0].col, wr[0].col) == (90, 115)
        assert _route_px(md, start, wr) < _route_px(md, start, nn)

    def test_same_waypoints_and_coordinates_as_nearest_first(self):
        """Verifies: only the order differs; every Waypoint carries the same position as nearest-first's."""
        md = _open_map(200, 200)
        pts = [(10, 10), (190, 10), (100, 100), (10, 190), (190, 190), (60, 150)]
        rx, ry = _world(md, 100, 20)
        nn = nearest_neighbor_order(pts, md, self._vis(pts), rx, ry)
        wr = whole_route_plan_order(pts, md, self._vis(pts), rx, ry)
        key = lambda w: (w.col, w.row, w.x, w.y)  # noqa: E731
        assert sorted(map(key, wr)) == sorted(map(key, nn))

    @pytest.mark.parametrize("n_pts,with_robot", [(2, True), (5, False), (0, True)])
    def test_falls_back_to_nearest_first(self, n_pts, with_robot):
        """Verifies: fewer than 3 waypoints or no robot position give nearest-first's result, as evaluated."""
        md = _open_map(200, 200)
        pts = [(10, 10), (190, 10), (100, 100), (10, 190), (190, 190)][:n_pts]
        rx, ry = _world(md, 100, 20) if with_robot else (None, None)
        nn = nearest_neighbor_order(pts, md, self._vis(pts), rx, ry)
        wr = whole_route_plan_order(pts, md, self._vis(pts), rx, ry)
        assert [(w.col, w.row) for w in wr] == [(w.col, w.row) for w in nn]


# ===========================================================================
# 3. plan_waypoints: the tour_order option
# ===========================================================================

class TestPlanWaypointsTourOrder:

    def _plan(self, **extra):
        md = _open_map(240, 240)                     # 12 m x 12 m, several viewpoints at 3 m spacing
        rx, ry = _world(md, 20, 20)
        wps, ratio, _, _ = plan_waypoints(md, _plan_config(**extra), rx, ry)
        return wps, ratio

    def test_default_is_nearest_first(self):
        """Verifies: without the key, behaviour is unchanged (nearest-first)."""
        default, _ = self._plan()
        explicit, _ = self._plan(tour_order=T.NEAREST_FIRST)
        assert [(w.col, w.row) for w in default] == [(w.col, w.row) for w in explicit]

    def test_unknown_value_rejected(self):
        """Verifies: a typo fails loudly instead of silently falling back."""
        with pytest.raises(ValueError):
            self._plan(tour_order="optimised")

    def test_whole_route_plan_changes_only_the_order(self):
        """Verifies: same waypoints and same coverage ratio as nearest-first."""
        nn, r_nn = self._plan(tour_order=T.NEAREST_FIRST)
        wr, r_wr = self._plan(tour_order=T.WHOLE_ROUTE_PLAN)
        assert len(nn) >= 3
        assert sorted((w.col, w.row) for w in wr) == sorted((w.col, w.row) for w in nn)
        assert r_wr == r_nn
