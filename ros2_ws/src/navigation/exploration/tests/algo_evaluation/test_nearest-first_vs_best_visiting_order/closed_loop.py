"""Closed-loop offline simulation of the V2.0 exploration loop, with a swappable visiting order.

Production code (exploration.*) is driven as a black box exactly as the node drives it:
ExplorationSession.plan_waypoints_raw -> per waypoint: goal yaw = best uncovered heading
(computed when the goal is sent, as _send_nav_goal does) -> travel along a BFS path
(Nav2 stand-in, demo_robot.find_path) with see-while-moving camera marks every 0.5 m and
the session's mid-path diversion check -> arrival look at the requested yaw (worst case
within Nav2's yaw tolerance) -> on_arrive. SLAM: replan every 2 arrivals, no-progress
stop after 3 low-gain arrivals, completion when no frontiers and ratio >= 0.90. Known
map: drain the whole plan, completion on coverage. Parameters come from the production
YAML (config/exploration_system_parameters.yaml), planner inflation from the TurtleBot3
Nav2 params (0.4 m; results produced before 2026-12-11 used 0.6 m, the MiR value).

The ONLY difference between the two order arms is the planner config value tour_order,
set exactly as the node sets it: "nearest_first" (production nearest_neighbor_order) or
"whole_route_plan" (production whole_route_plan_order, same wall-aware distances). The
arm label "best" in the result files is the whole_route_plan arm. Everything that is scored is computed by an independent
ray-caster that does not import exploration.* (reused from the existing bench
tests/algo_evaluation/test_see_while_moving.py).

Sensors: camera 87 deg / 6 m marks coverage; a 360 deg LiDAR at 12 m reveals the SLAM map
(720 rays, every 0.5 m of travel and at every stop). The SUT map is rebuilt from the
revealed cells every 1.5 m of travel and at every stop (slam_toolbox publishes /map every
few seconds, ~1.3 m at 0.26 m/s), and before each plan.
"""
from __future__ import annotations

import math
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from paths import PKG, WORLDS, tb3_inflation_m  # noqa: E402

sys.path.insert(0, str(PKG))
sys.path.insert(0, str(PKG / "tests"))
sys.path.insert(0, str(PKG / "tests" / "algo_evaluation"))

from exploration.execution_strategy import ExplorationSession  # noqa: E402
from exploration.tour_order import NEAREST_FIRST, WHOLE_ROUTE_PLAN  # noqa: E402
from exploration.explore_costmap_map import (  # noqa: E402
    build_map_data, compute_headings_for_waypoint, compute_visibility,
    pixel_to_world, update_covered_mask,
)
from demo_robot import find_path  # noqa: E402
from exploration.explore_costmap_map import _SNAP_MARGIN_PX, _snap_to_navigable  # noqa: E402
from test_see_while_moving import _cast_fov  # noqa: E402  (independent scorer, no exploration.* inside)


CONFIG_YAML = PKG / "config" / "exploration_system_parameters.yaml"
PLANNER_INFLATION_M = tb3_inflation_m()   # 0.4 m, as a TurtleBot3 run forwards it to the planner
LIDAR_RANGE_M = 12.0
LIDAR_RAYS = 720
MAP_UPDATE_EVERY_M = 1.5
YAW_TOL_DEG = math.degrees(0.35)          # nav2 yaw_goal_tolerance (config comment: ~0.35 rad)
LINEAR_SPEED_MPS = 0.26                   # same report-time constants as test_see_while_moving
ROT_SPEED_DPS = 45.0
FREE_T, OCC_T = 0.196, 0.65



def production_config(is_slam: bool, mid_path_ratio: float | None = None) -> dict:
    """Planner config dict built like ros2_exploration_node.__init__ from the YAML."""
    y = yaml.safe_load(open(CONFIG_YAML))["exploration_node"]["ros__parameters"]
    p = yaml.safe_load(open(PKG.parents[1] / "perception" / "config" / "perception_system_parameters.yaml"))
    cam, lid = p["camera"], p["lidar"]
    g = lambda k: y[f"exploration.{k}"]  # noqa: E731
    mw = g("max_waypoints_per_plan")
    return {
        "sampling_step_m": g("sampling_step_m"),
        "observation_rotation_increment": g("observation_rotation_increment"),
        "frontier_weight": g("frontier_weight"),
        "coverage_weight": g("coverage_weight"),
        "travel_cost_weight": g("travel_cost_weight"),
        "exploration_completion_threshold": g("exploration_completion_threshold"),
        "planner_coverage_warning_threshold": g("planner_coverage_warning_threshold"),
        "max_detection_range": float(cam.get("max_detection_range", 6.0)),
        "fov_horizontal": float(cam.get("fov_horizontal", 87.0)),
        "num_rays": int(lid.get("num_rays", 360)),
        "max_waypoints_per_plan": mw if mw > 0 else None,
        "mid_path_replan_ratio": g("mid_path_replan_ratio") if mid_path_ratio is None else mid_path_ratio,
        "min_frontier_cells": g("min_frontier_cells"),
        "abort_blacklist_after": g("abort_blacklist_after"),
        "is_slam": is_slam,
        "_replan_every_n": g("replan_every_n_step"),
        "_no_progress_streak": g("no_progress_streak"),
        "_no_progress_eps": g("no_progress_eps"),
        "_observe_step_m": g("observe_step_m"),
    }


ORDERS = {"nearest_first": NEAREST_FIRST, "best": WHOLE_ROUTE_PLAN}   # arm label -> config tour_order


@dataclass
class World:
    name: str
    p_occ: np.ndarray
    resolution: float
    origin_x: float
    origin_y: float

    @property
    def free(self):
        return self.p_occ < FREE_T

    @property
    def occupied(self):
        return self.p_occ > OCC_T


def load_world(name: str) -> World:
    d = np.load(WORLDS / f"{name}.npz")
    return World(name, d["p_occ"], float(d["resolution"]), float(d["origin_x"]), float(d["origin_y"]))


@dataclass
class Result:
    world: str
    mode: str
    order: str
    mid_path_ratio: float
    start: tuple
    driven_m: float = 0.0
    turned_deg: float = 0.0
    final_coverage: float = 0.0
    n_plans: int = 0
    n_arrivals: int = 0
    n_mid_path_replans: int = 0
    n_inflation_escapes: int = 0   # times the robot started a leg inside the inflation band
    plan_time_s: float = 0.0
    order_time_s: float = 0.0
    stop_reason: str = ""
    curve: list = field(default_factory=list)       # (driven_m, coverage)
    trajectory: list = field(default_factory=list)  # (col,row) every step
    arrivals: list = field(default_factory=list)    # (col,row)

    @property
    def est_time_s(self):
        return self.driven_m / LINEAR_SPEED_MPS + self.turned_deg / ROT_SPEED_DPS


def nav_path(md, start, goal):
    """Nav2 stand-in. A SLAM map update can put the robot's own cell inside the inflation
    band; Nav2 still drives out of it, and the planner already snaps its start the same way
    (navigable_distance_map). So: if the start is not navigable, first step to the nearest
    navigable cell within inflation + margin, then BFS. Returns (path, escaped)."""
    col, row = start
    if md.navigable_mask[row, col]:
        return find_path(md.navigable_mask, start, goal), False
    snap = _snap_to_navigable(md.navigable_mask, col, row, md.inflation_px + _SNAP_MARGIN_PX)
    if snap is None:
        return [start], False
    rest = find_path(md.navigable_mask, snap, goal)
    if len(rest) == 1 and snap != goal:
        return [start], False
    return [start] + rest, True


def _heading_of(prev, cur):
    return math.degrees(math.atan2(-(cur[1] - prev[1]), cur[0] - prev[0])) % 360.0


def _turn(a, b):
    return abs((b - a + 180.0) % 360.0 - 180.0)


def simulate(world_name: str, mode: str, order: str, start_px: tuple[int, int],
             mid_path_ratio: float | None = None, max_plans: int = 400,
             keep_trajectory: bool = False) -> Result:
    is_slam = mode == "slam"
    cfg = production_config(is_slam, mid_path_ratio)
    cfg["tour_order"] = ORDERS[order]                    # the only lever, as the node sets it
    w = load_world(world_name)
    res = w.resolution
    H, W = w.p_occ.shape
    cam_px = max(1, int(cfg["max_detection_range"] / res))
    lidar_px = max(1, int(LIDAR_RANGE_M / res))
    fov, nrays = cfg["fov_horizontal"], cfg["num_rays"]
    incr = cfg["observation_rotation_increment"]
    thresh = cfg["exploration_completion_threshold"]
    observe_step = cfg["_observe_step_m"]
    replan_n = cfg["_replan_every_n"] if is_slam else 0
    streak_max = cfg["_no_progress_streak"] if is_slam else 0
    eps = cfg["_no_progress_eps"]

    out = Result(world_name, mode, order, cfg["mid_path_replan_ratio"], tuple(start_px))
    free = w.free
    denom = int(free.sum())
    covered = np.zeros((H, W), bool)                      # independent scorer mask
    sut_p = w.p_occ.copy() if not is_slam else np.full((H, W), 0.5)

    def cov():
        return float((covered & free).sum()) / denom

    def lidar(col, row):
        if is_slam:
            seen = _cast_fov(w, col, row, 0.0, 360.0, lidar_px, LIDAR_RAYS)
            new = seen & (sut_p == 0.5)
            sut_p[new] = w.p_occ[new]

    def camera(col, row, hdg):
        nonlocal covered
        seen = _cast_fov(w, col, row, hdg, fov, cam_px, nrays)
        covered |= seen & free

    def make_md(cmask):
        return build_map_data(sut_p, res, w.origin_x, w.origin_y, inflation_radius_m=PLANNER_INFLATION_M,
                              free_thresh=FREE_T, occ_thresh=OCC_T, covered_mask=cmask,
                              pgm_array=(sut_p * 255).astype(np.uint8))

    col, row = start_px
    lidar(col, row)
    md = make_md(np.zeros((H, W), bool))
    session = ExplorationSession(md, cfg)
    heading = 0.0
    out.trajectory.append((col, row))

    def refresh_map():
        nonlocal md
        if is_slam:
            md = make_md(md.covered_mask)
            session.set_map(md)

    stale = 0
    cov_last = cov()
    while out.n_plans < max_plans:
        refresh_map()
        rx, ry = pixel_to_world(col, row, res, w.origin_x, w.origin_y, H)
        t0 = time.perf_counter()
        wps, ratio, no_frontiers, _ = session.plan_waypoints_raw(rx, ry)
        out.plan_time_s += time.perf_counter() - t0
        if no_frontiers and ratio >= thresh:
            out.stop_reason = "complete"
            break
        if not wps:
            out.stop_reason = "empty_plan"
            break
        out.n_plans += 1
        stale = 0
        arrived_this_plan = 0
        diverted = False
        for wp in wps:
            # goal yaw chosen when the goal is sent (node: _send_nav_goal -> _best_uncovered_heading)
            vis, _ = compute_visibility((wp.col, wp.row), md, cam_px, nrays)
            hs = compute_headings_for_waypoint(wp.col, wp.row, vis, fov_deg=fov, increment_deg=incr)
            goal_yaw = float(hs[0]) if hs else heading
            path, escaped = nav_path(md, (col, row), (wp.col, wp.row))
            out.n_inflation_escapes += escaped
            if session.on_unreachable(wp, path):
                continue
            since_obs = since_map = 0.0
            prev = path[0]
            for step in path[1:]:
                seg = math.hypot(step[0] - prev[0], step[1] - prev[1]) * res
                out.driven_m += seg
                h = _heading_of(prev, step)
                out.turned_deg += _turn(heading, h)
                heading = h
                col, row = step
                if keep_trajectory:
                    out.trajectory.append(step)
                since_obs += seg
                since_map += seg
                if since_obs >= observe_step:
                    since_obs = 0.0
                    lidar(col, row)
                    camera(col, row, heading)
                    update_covered_mask(md, col, row, heading, fov, cam_px, nrays)
                    out.curve.append((round(out.driven_m, 3), round(cov(), 5)))
                if since_map >= MAP_UPDATE_EVERY_M:
                    since_map = 0.0
                    refresh_map()
                if session.on_step(step, wp, wps):
                    diverted = True
                    out.n_mid_path_replans += 1
                    break
                prev = step
            if diverted:
                break
            # arrival: Nav2 leaves the robot within yaw tolerance of goal_yaw; worst case for the camera
            cands = [goal_yaw, (goal_yaw - YAW_TOL_DEG) % 360, (goal_yaw + YAW_TOL_DEG) % 360]
            achieved = min(cands, key=lambda a: int((_cast_fov(w, col, row, a, fov, cam_px, nrays)
                                                     & free & ~covered).sum()))
            out.turned_deg += _turn(heading, achieved)
            heading = achieved
            lidar(col, row)
            camera(col, row, heading)
            update_covered_mask(md, col, row, heading, fov, cam_px, nrays)
            refresh_map()
            session.on_arrive(wp)
            out.n_arrivals += 1
            out.arrivals.append((col, row))
            arrived_this_plan += 1
            c = cov()
            out.curve.append((round(out.driven_m, 3), round(c, 5)))
            if streak_max > 0:
                stale = stale + 1 if (c - cov_last) < eps else 0
                cov_last = c
                if stale >= streak_max:
                    out.stop_reason = "no_progress"
                    break
            if replan_n > 0 and arrived_this_plan >= replan_n:
                break
        if out.stop_reason:
            break
    else:
        out.stop_reason = "plan_cap"
    out.final_coverage = cov()
    return out


def random_starts(world_name: str, k: int, seed: int = 0) -> list[tuple[int, int]]:
    """k start cells, navigable at planner inflation on the full map, in its largest
    connected region, spread out (seeded farthest-point sampling). Same for every arm."""
    from scipy.ndimage import label
    w = load_world(world_name)
    md = build_map_data(w.p_occ, w.resolution, w.origin_x, w.origin_y, inflation_radius_m=PLANNER_INFLATION_M,
                        pgm_array=(w.p_occ * 255).astype(np.uint8))
    lab, _ = label(md.navigable_mask, structure=np.ones((3, 3)))
    big = np.argmax(np.bincount(lab.ravel())[1:]) + 1
    ys, xs = np.where(lab == big)
    rnd = np.random.default_rng(seed)
    pts = [int(rnd.integers(len(xs)))]
    d = np.hypot(xs - xs[pts[0]], ys - ys[pts[0]])
    while len(pts) < k:
        j = int(np.argmax(d))
        pts.append(j)
        d = np.minimum(d, np.hypot(xs - xs[j], ys - ys[j]))
    return [(int(xs[j]), int(ys[j])) for j in pts]
