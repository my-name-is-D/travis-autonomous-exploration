"""Closed-loop A/B grid: nearest-first vs best order, both modes, three buildings.

Every (world, mode, start, mid-path ratio) is simulated with both orders; the starts are
fixed per world (seeded, spread out) and identical for both orders. Results are appended
to tour_order/closed_loop_runs.jsonl (resumable: finished keys are skipped).

    python bench_closed_loop.py --worlds house_aws lab_ghent --starts 10 --workers 6
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor, as_completed
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from paths import RESULTS  # noqa: E402
OUT = RESULTS / "closed_loop_runs.jsonl"


def key_of(d):
    return f"{d['world']}|{d['mode']}|{d['order']}|{d['mid_path_ratio']}|{d['start'][0]},{d['start'][1]}"


def one(job):
    import closed_loop as C
    world, mode, order, ratio, start = job
    t0 = time.perf_counter()
    r = C.simulate(world, mode, order, tuple(start), mid_path_ratio=ratio, keep_trajectory=True)
    traj = r.trajectory[::4]
    return {
        "world": world, "mode": mode, "order": order, "mid_path_ratio": ratio, "start": list(start),
        "driven_m": round(r.driven_m, 3), "turned_deg": round(r.turned_deg, 1), "est_time_s": round(r.est_time_s, 1),
        "final_coverage": round(r.final_coverage, 5), "n_plans": r.n_plans, "n_arrivals": r.n_arrivals,
        "n_mid_path_replans": r.n_mid_path_replans, "n_inflation_escapes": r.n_inflation_escapes, "plan_time_s": round(r.plan_time_s, 2),
        "stop_reason": r.stop_reason, "wall_s": round(time.perf_counter() - t0, 1),
        "curve": r.curve, "arrivals": r.arrivals, "trajectory": traj,
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--worlds", nargs="+", default=["house_aws", "lab_ghent", "hospital_aws"])
    ap.add_argument("--modes", nargs="+", default=["known_map", "slam"])
    ap.add_argument("--ratios", nargs="+", type=float, default=[0.75, 0.0])
    ap.add_argument("--starts", type=int, default=10)
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument("--out", type=Path, default=OUT,
                    help="results file; give each concurrent bench its own (decision_sheet reads closed_loop_runs*.jsonl)")
    a = ap.parse_args()
    out = a.out

    import closed_loop as C
    done = set()
    if out.exists():
        for line in out.open():
            done.add(key_of(json.loads(line)))
    jobs = []
    for w in a.worlds:
        starts = C.random_starts(w, a.starts, seed=0)
        for mode in a.modes:
            for ratio in a.ratios:
                for s in starts:
                    for order in ("nearest_first", "best"):
                        d = {"world": w, "mode": mode, "order": order, "mid_path_ratio": ratio, "start": list(s)}
                        if key_of(d) not in done:
                            jobs.append((w, mode, order, ratio, list(s)))
    print(f"{len(jobs)} runs to do ({len(done)} already done)", flush=True)
    out.parent.mkdir(parents=True, exist_ok=True)
    with ProcessPoolExecutor(max_workers=a.workers) as ex, out.open("a") as f:
        futs = {ex.submit(one, j): j for j in jobs}
        for i, fu in enumerate(as_completed(futs), 1):
            j = futs[fu]
            try:
                d = fu.result()
            except Exception as e:  # keep going, record the failure
                print("FAILED", j, repr(e)[:200], flush=True)
                continue
            f.write(json.dumps(d) + "\n")
            f.flush()
            print(f"[{i}/{len(jobs)}] {d['world']} {d['mode']} {d['order']:13s} r={d['mid_path_ratio']} "
                  f"driven={d['driven_m']:.1f} cov={d['final_coverage']:.3f} stop={d['stop_reason']} "
                  f"wall={d['wall_s']}s", flush=True)


if __name__ == "__main__":
    main()
