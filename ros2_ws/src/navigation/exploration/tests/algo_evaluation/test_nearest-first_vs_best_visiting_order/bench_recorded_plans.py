"""Open-loop check on REAL recorded plans: nearest-first vs best order, same stops.

For every plan the robot actually published (published_waypoints.csv), rebuild the
map it planned on (SLAM: the maps_completion snapshot of that plan; known map: the
loaded map saved as map_final.npy) with production's build_map_data at the planner's
inflation (0.6 m, verified on every recorded waypoint), take the robot pose at the
PLANNING tick (plans.csv), and compute the planned path length of
  * the recorded order,
  * nearest-first recomputed (sanity check: should equal the recorded order),
  * the best order (exploration.tour_order.whole_route_order, the "whole_route_plan" option).
Nothing in the run zips is modified.

Output: tour_order/recorded_plans.csv (one row per plan).
"""
from __future__ import annotations

import csv
import io
import re
import sys
import time
import zipfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from paths import PKG, RESULTS, RUNS_DIR  # noqa: E402
sys.path.insert(0, str(PKG))
from exploration.explore_costmap_map import _snap_to_navigable, build_map_data, navigable_distance_matrix, world_to_pixel  # noqa: E402
from exploration import tour_order as T  # noqa: E402

PLANNER_INFLATION_M = 0.6   # what the RECORDED runs planned with (MiR params default of exploration.launch.py); keep it, it reproduces them
OUT = RESULTS / "recorded_plans.csv"
BIG = 1e8
SNAP_PX = 3.0      # logged x/y have 3 decimals; a stop can round 1-2 cells into the inflation band


def _p_occ_from_grid(arr: np.ndarray) -> np.ndarray:
    data = np.flipud(arr.astype(np.float64))                 # ROS row 0 = world bottom
    return np.where(data < 0, 0.5, data / 100.0)              # same as node _on_map


def _csv(z, suffix):
    name = [n for n in z.namelist() if n.endswith(suffix) and n.count("/") == 1]
    return list(csv.DictReader(io.StringIO(z.read(name[0]).decode()))) if name else []


def _map(z, prefix):
    arr = np.load(io.BytesIO(z.read(prefix + ".npy")))
    meta_name = prefix + "_meta.yaml" if not prefix.endswith("map_final") else prefix[:-len("map_final")] + "map_meta.yaml"
    meta = yaml.safe_load(z.read(meta_name))
    return arr, meta


def map_from_bag(z, topic: str = "/map"):
    """First nav_msgs/OccupancyGrid on `topic` in the run's mcap, as (int8 grid, meta).

    Known-map runs load the map from a file, so the recorder saved no map_final.npy;
    the map server's latched /map message in the bag is the exact map the planner got.
    """
    import struct
    bags = [n for n in z.namelist() if n.endswith(".mcap")]
    if not bags:
        return None
    chans = {}

    def _s(b, o):
        n = struct.unpack_from("<I", b, o)[0]
        return b[o + 4:o + 4 + n].decode(errors="replace"), o + 4 + n

    with z.open(bags[0]) as f:
        f.read(8)
        while True:
            head = f.read(9)
            if len(head) < 9:
                return None
            op, length = struct.unpack("<BQ", head)
            data = f.read(length)
            records = [(op, data)]
            if op == 6:
                comp, o = _s(data, 28)
                if comp:
                    return None
                n = struct.unpack_from("<Q", data, o)[0]
                raw = data[o + 8:o + 8 + n]
                records, k = [], 0
                while k < len(raw):
                    oo, ll = struct.unpack_from("<BQ", raw, k)
                    records.append((oo, raw[k + 9:k + 9 + ll]))
                    k += 9 + ll
            for oo, dd in records:
                if oo == 4:
                    chans[struct.unpack_from("<H", dd, 0)[0]] = _s(dd, 4)[0]
                elif oo == 5 and chans.get(struct.unpack_from("<H", dd, 0)[0]) == topic:
                    m = dd[22 + 4:]                       # skip record fields + CDR encapsulation
                    al = lambda o, a: (o + a - 1) // a * a    # noqa: E731
                    o = 8
                    n = struct.unpack_from("<I", m, o)[0]
                    o = al(o + 4 + n, 4) + 8                  # frame_id, then map_load_time
                    res, w, h = struct.unpack_from("<fII", m, o)
                    o = al(o + 12, 8)
                    ox, oy = struct.unpack_from("<dd", m, o)
                    o = al(o + 56, 4)
                    nd = struct.unpack_from("<I", m, o)[0]
                    grid = np.frombuffer(m, dtype=np.int8, count=nd, offset=o + 4).reshape(h, w)
                    return grid.copy(), {"resolution": res, "origin_x": ox, "origin_y": oy}


def process_run(path: str) -> list[dict]:
    z = zipfile.ZipFile(path)
    root = z.namelist()[0].split("/")[0]
    meta = yaml.safe_load(z.read(f"{root}/meta.yaml")) if f"{root}/meta.yaml" in z.namelist() else {}
    mode = meta.get("mode", "?")
    scene = meta.get("scene", "?")
    wps = _csv(z, "published_waypoints.csv")
    plans = _csv(z, "plans.csv")
    if not wps or not plans:
        return []
    pose = {}
    for r in plans:
        if r["state"] == "PLANNING" and r["plan_id"] not in pose:
            pose[r["plan_id"]] = (float(r["robot_x_m"]), float(r["robot_y_m"]))
    snaps = sorted(int(m.group(1)) for n in z.namelist()
                   if (m := re.search(r"maps_completion/map_(\d+)\.npy$", n)))
    by_plan: dict[str, list] = {}
    for r in wps:
        if r["kind"] == "waypoint":
            by_plan.setdefault(r["plan_id"], []).append((int(r["rank"]), float(r["x_m"]), float(r["y_m"])))

    cache = {}
    rows = []
    for pid, items in by_plan.items():
        items = sorted(set(items))
        if len(items) < 2 or pid not in pose:
            continue
        if mode == "slam":
            usable = [s for s in snaps if s <= int(pid)]
            if not usable:
                continue
            key = f"{root}/maps_completion/map_{usable[-1]:03d}"
        else:
            key = f"{root}/map_final"
        if key not in cache:
            if key + ".npy" in z.namelist():
                arr, m = _map(z, key)
            else:
                got = map_from_bag(z) if mode != "slam" else None
                if got is None:
                    continue
                arr, m = got
            p = _p_occ_from_grid(arr)
            cache[key] = build_map_data(p, float(m["resolution"]), float(m["origin_x"]), float(m["origin_y"]),
                                        inflation_radius_m=PLANNER_INFLATION_M, pgm_array=(p * 255).astype(np.uint8))
        md = cache[key]
        H = md.navigable_mask.shape[0]
        to_px = lambda x, y: world_to_pixel(x, y, md.resolution, md.origin_x, md.origin_y, H)  # noqa: E731
        start = to_px(*pose[pid])
        pts, n_snapped = [], 0
        for _, x, y in items:
            c, r = to_px(x, y)
            if not md.navigable_mask[r, c]:
                snapped = _snap_to_navigable(md.navigable_mask, c, r, SNAP_PX)
                if snapped is not None:
                    c, r = snapped
                    n_snapped += 1
            pts.append((c, r))
        D = navigable_distance_matrix(md, start, pts)
        nodes = list(range(1, len(pts) + 1))
        if any(D[0][j] >= BIG for j in nodes) or any(D[i][j] >= BIG for i in nodes for j in nodes):
            rows.append({"run": root, "scene": scene, "mode": mode, "plan_id": pid, "n_stops": len(pts),
                         "n_snapped": n_snapped, "skipped": "unreachable pair on snapshot"})
            continue
        recorded = nodes                                    # ranks ascending = recorded order
        nn = T.nearest_first(D, nodes)
        t0 = time.perf_counter()
        best = T.whole_route_order(D, nodes)
        dt = time.perf_counter() - t0
        res = md.resolution
        L = lambda o: T.path_length(D, o) * res             # noqa: E731
        rows.append({
            "run": root, "scene": scene, "mode": mode, "plan_id": pid, "n_stops": len(pts),
            "n_snapped": n_snapped, "recorded_m": round(L(recorded), 3), "nearest_first_m": round(L(nn), 3), "best_m": round(L(best), 3),
            "recorded_equals_nearest_first": recorded == nn,
            "saving_vs_nearest_first_pct": round(100 * (1 - L(best) / L(nn)), 3) if L(nn) > 0 else 0.0,
            "first_stop_changes": best[0] != nn[0],
            "first_two_change": best[:2] != nn[:2],
            "first_two_legs_nn_m": round(T.path_length(D, nn[:2]) * res, 3),
            "first_two_legs_best_m": round(T.path_length(D, best[:2]) * res, 3),
            "order_time_s": round(dt, 4), "skipped": "",
        })
    return rows


def main():
    zips = sorted(str(p) for p in RUNS_DIR.rglob("*.zip")
                  if p.name != "summary.zip")
    OUT.parent.mkdir(parents=True, exist_ok=True)
    rows = []
    with ProcessPoolExecutor(max_workers=4) as ex:
        for p, r in zip(zips, ex.map(process_run, zips)):
            print(f"{Path(p).name[:60]:60s} plans={len(r)}", flush=True)
            rows += r
    cols = ["run", "scene", "mode", "plan_id", "n_stops", "n_snapped", "recorded_m", "nearest_first_m", "best_m",
            "recorded_equals_nearest_first", "saving_vs_nearest_first_pct", "first_stop_changes",
            "first_two_change", "first_two_legs_nn_m", "first_two_legs_best_m", "order_time_s", "skipped"]
    with open(OUT, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in rows:
            w.writerow({c: r.get(c, "") for c in cols})
    print("wrote", OUT, len(rows))


if __name__ == "__main__":
    main()
