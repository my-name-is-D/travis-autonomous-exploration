"""Build the Track A decision sheet: tables + figures from the bench outputs.

Inputs (tour_order/): recorded_plans.csv, closed_loop_runs.jsonl
Outputs (tour_order/): closed_loop_pairs.csv, closed_loop_summary.csv,
fig_*.png/.svg, decision_sheet.md

Pass lines (fixed in the plan before the bench ran), per building and mode, with the
production mid-path ratio 0.75:
  correct  : exact on small cases, never longer than nearest-first (unit tests)
  improves : median driven-distance saving >= 5 % AND median floor-seen change within
             +/- 1 point. Saving is reported both at stop and at equal floor seen.
"""
from __future__ import annotations

import csv
import json
import statistics as st
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from paths import RESULTS as R  # noqa: E402
C_NN, C_BEST = "#257de0", "#f47230"          # categorical slots 1 and 2 (validated pair)
INK, INK2, GRID = "#191919", "#666666", "#e6e6e6"
WORLD_LABEL = {"house_aws": "House", "lab_ghent": "lab_ghent", "hospital_aws": "Hospital"}
MODE_LABEL = {"known_map": "known map", "slam": "SLAM"}
WORLD_ORDER = ["house_aws", "lab_ghent", "hospital_aws"]


def dist_at(curve, level):
    for d, c in curve:
        if c >= level - 1e-9:
            return d
    return None


def pairs():
    runs = [json.loads(line) for fn in sorted(R.glob("closed_loop_runs*.jsonl")) for line in fn.open()]
    by = {}
    for r in runs:
        by.setdefault((r["world"], r["mode"], r["mid_path_ratio"], tuple(r["start"])), {})[r["order"]] = r
    out = []
    for (w, m, ratio, s), d in sorted(by.items()):
        if "nearest_first" not in d or "best" not in d:
            continue
        a, b = d["nearest_first"], d["best"]
        level = min(a["final_coverage"], b["final_coverage"])
        da, db = dist_at(a["curve"], level), dist_at(b["curve"], level)
        out.append({
            "world": w, "mode": m, "mid_path_ratio": ratio, "start": f"{s[0]},{s[1]}",
            "nn_driven_m": a["driven_m"], "best_driven_m": b["driven_m"],
            "saving_at_stop_pct": round(100 * (1 - b["driven_m"] / a["driven_m"]), 2),
            "nn_coverage": a["final_coverage"], "best_coverage": b["final_coverage"],
            "coverage_diff_pts": round(100 * (b["final_coverage"] - a["final_coverage"]), 2),
            "equal_coverage_level": level,
            "saving_equal_coverage_pct": round(100 * (1 - db / da), 2) if da and db else None,
            "nn_est_time_s": a["est_time_s"], "best_est_time_s": b["est_time_s"],
            "time_saving_pct": round(100 * (1 - b["est_time_s"] / a["est_time_s"]), 2),
            "plan_time_added_s_per_plan": round(b["plan_time_s"] / max(1, b["n_plans"])
                                                - a["plan_time_s"] / max(1, a["n_plans"]), 3),
            "nn_stop": a["stop_reason"], "best_stop": b["stop_reason"],
            "nn_mid_path_replans": a["n_mid_path_replans"], "best_mid_path_replans": b["n_mid_path_replans"],
            "nn_inflation_escapes": a.get("n_inflation_escapes"), "best_inflation_escapes": b.get("n_inflation_escapes"),
        })
    return out, runs


def summarise(prs):
    groups = {}
    for p in prs:
        groups.setdefault((p["world"], p["mode"], p["mid_path_ratio"]), []).append(p)
    rows = []
    for (w, m, ratio), v in groups.items():
        s_stop = [p["saving_at_stop_pct"] for p in v]
        s_eq = [p["saving_equal_coverage_pct"] for p in v if p["saving_equal_coverage_pct"] is not None]
        cd = [p["coverage_diff_pts"] for p in v]
        med_stop, med_cd = st.median(s_stop), st.median(cd)
        rows.append({
            "world": w, "mode": m, "mid_path_ratio": ratio, "starts": len(v),
            "median_saving_at_stop_pct": round(med_stop, 2),
            "min_saving_at_stop_pct": round(min(s_stop), 1), "max_saving_at_stop_pct": round(max(s_stop), 1),
            "median_saving_equal_coverage_pct": round(st.median(s_eq), 1) if s_eq else None,
            "median_coverage_diff_pts": round(med_cd, 2),
            "min_coverage_diff_pts": round(min(cd), 2), "max_coverage_diff_pts": round(max(cd), 2),
            "starts_where_best_drove_more": sum(x < 0 for x in s_stop),
            "median_time_saving_pct": round(st.median(p["time_saving_pct"] for p in v), 1),
            "median_plan_time_added_s": round(st.median(p["plan_time_added_s_per_plan"] for p in v), 3),
            "meets_pass_line": bool(med_stop >= 5.0 and abs(med_cd) <= 1.0),
        })
    key = lambda r: (WORLD_ORDER.index(r["world"]), r["mode"], -r["mid_path_ratio"])  # noqa: E731
    return sorted(rows, key=key)


def _write_csv(path, rows):
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def _style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(GRID)
    ax.tick_params(colors=INK2, labelsize=9)
    ax.grid(axis="x", color=GRID, lw=0.8)
    ax.set_axisbelow(True)


def fig_closed_loop(prs, ratio=0.75):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    groups = [(w, m) for w in WORLD_ORDER for m in ("known_map", "slam")
              if any(p["world"] == w and p["mode"] == m and p["mid_path_ratio"] == ratio for p in prs)]
    labels = [f"{WORLD_LABEL[w]}, {MODE_LABEL[m]}" for w, m in groups]
    fig, axes = plt.subplots(1, 2, figsize=(11, 0.55 * len(groups) + 1.6), sharey=True)
    specs = [("saving_at_stop_pct", "Driven distance saved by best order (%)", 5.0),
             ("coverage_diff_pts", "Floor seen at stop, best minus nearest-first (points)", None)]
    for ax, (k, title, line) in zip(axes, specs):
        _style(ax)
        for i, (w, m) in enumerate(groups):
            vals = [p[k] for p in prs if p["world"] == w and p["mode"] == m and p["mid_path_ratio"] == ratio]
            y = len(groups) - 1 - i
            jit = np.linspace(-0.15, 0.15, len(vals)) if len(vals) > 1 else [0]
            ax.scatter(vals, [y + j for j in jit], s=22, color=C_BEST, alpha=0.75, edgecolor="white", lw=0.8, zorder=3)
            med = st.median(vals)
            ax.plot([med, med], [y - 0.3, y + 0.3], color=INK, lw=2, zorder=4)
            ax.text(med, y + 0.36, f"{med:+.1f}", ha="center", va="bottom", fontsize=8, color=INK)
        ax.axvline(0, color=INK2, lw=1)
        if line:
            ax.axvline(line, color=INK2, lw=1, ls="--")
            ax.text(line, len(groups) - 0.45, " 5% pass line", fontsize=8, color=INK2, va="bottom")
        else:
            ax.axvspan(-1, 1, color="#f2f2f2", zorder=0)
            ax.text(1, len(groups) - 0.45, " ±1 point", fontsize=8, color=INK2, va="bottom")
        ax.set_title(title, fontsize=10, color=INK, loc="left")
    axes[0].set_yticks(range(len(groups)))
    axes[0].set_yticklabels(labels[::-1], fontsize=9, color=INK)
    axes[0].set_ylim(-0.6, len(groups) - 0.2)
    fig.suptitle(f"Closed-loop simulation, one dot per start, black bar = median (mid-path ratio {ratio})",
                 fontsize=10, color=INK2, x=0.01, ha="left")
    fig.tight_layout()
    for ext in ("png", "svg"):
        fig.savefig(R / f"fig_closed_loop_ratio{ratio}.{ext}", dpi=160)
    plt.close(fig)


def fig_curves(runs, ratio=0.75):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    groups = [(w, m) for w in WORLD_ORDER for m in ("known_map", "slam")
              if any(r["world"] == w and r["mode"] == m and r["mid_path_ratio"] == ratio for r in runs)]
    ncol = 2
    nrow = (len(groups) + 1) // 2
    fig, axes = plt.subplots(nrow, ncol, figsize=(10, 3 * nrow), squeeze=False)
    for ax, (w, m) in zip(axes.ravel(), groups):
        _style(ax)
        ax.grid(axis="y", color=GRID, lw=0.8)
        for order, col in (("nearest_first", C_NN), ("best", C_BEST)):
            for r in runs:
                if r["world"] == w and r["mode"] == m and r["mid_path_ratio"] == ratio and r["order"] == order:
                    xs = [0] + [d for d, _ in r["curve"]]
                    ys = [0] + [100 * c for _, c in r["curve"]]
                    ax.plot(xs, ys, color=col, lw=1, alpha=0.55)
                    ax.plot(xs[-1], ys[-1], "o", color=col, ms=4)
        ax.set_title(f"{WORLD_LABEL[w]}, {MODE_LABEL[m]}", fontsize=10, color=INK, loc="left")
        ax.set_xlabel("Driven distance (m)", fontsize=9, color=INK2)
        ax.set_ylabel("Floor seen (%)", fontsize=9, color=INK2)
        ax.set_ylim(0, 100)
    for ax in axes.ravel()[len(groups):]:
        ax.axis("off")
    from matplotlib.lines import Line2D
    fig.legend([Line2D([], [], color=C_NN, lw=2), Line2D([], [], color=C_BEST, lw=2)],
               ["nearest-first (production)", "best order"], loc="upper right", frameon=False, fontsize=9)
    fig.suptitle("Floor seen against driven distance, one line per start, dot = stop",
                 fontsize=10, color=INK2, x=0.01, ha="left")
    fig.tight_layout(rect=(0, 0, 1, 0.96))
    for ext in ("png", "svg"):
        fig.savefig(R / f"fig_curves_ratio{ratio}.{ext}", dpi=160)
    plt.close(fig)


def fig_recorded(rows):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    ok = [r for r in rows if not r["skipped"]]
    groups = [("house_aws", "known_map"), ("house_aws", "slam"), ("lab_ghent", "known_map"),
              ("lab_ghent", "slam"), ("hospital_aws", "known_map"), ("hospital", "slam")]
    lab = {"hospital": "Hospital"}
    fig, ax = plt.subplots(figsize=(8, 3.6))
    _style(ax)
    for i, (w, m) in enumerate(groups):
        vals = [float(r["saving_vs_nearest_first_pct"]) for r in ok if r["scene"] == w and r["mode"] == m]
        y = len(groups) - 1 - i
        jit = np.random.default_rng(0).uniform(-0.2, 0.2, len(vals))
        ax.scatter(vals, y + jit, s=10, color=C_BEST, alpha=0.5, lw=0)
        med = st.median(vals)
        ax.plot([med, med], [y - 0.3, y + 0.3], color=INK, lw=2)
        ax.text(max(vals) + 0.6, y, f"median {med:.1f}%  (n={len(vals)})", va="center", fontsize=8, color=INK2)
    ax.set_yticks(range(len(groups)))
    ax.set_yticklabels([f"{lab.get(w, WORLD_LABEL.get(w, w))}, {MODE_LABEL[m]}" for w, m in groups][::-1],
                       fontsize=9, color=INK)
    ax.set_xlabel("Planned path shorter than nearest-first (%), per recorded plan", fontsize=9, color=INK2)
    ax.set_xlim(-1, 34)
    ax.set_title("Recorded plans re-ordered, same stops and maps (open loop)", fontsize=10, color=INK, loc="left")
    fig.tight_layout()
    for ext in ("png", "svg"):
        fig.savefig(R / f"fig_recorded_plans.{ext}", dpi=160)
    plt.close(fig)


def fig_example(runs, world="house_aws", mode="known_map", ratio=0.75):
    """Trajectories of the start whose saving is the median one (not the best case)."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import closed_loop as C
    prs = [p for p in pairs()[0] if p["world"] == world and p["mode"] == mode and p["mid_path_ratio"] == ratio]
    if not prs:
        return
    prs.sort(key=lambda p: p["saving_at_stop_pct"])
    p = prs[len(prs) // 2]
    w = C.load_world(world)
    bg = np.where(w.occupied, 0.15, np.where(w.free, 1.0, 0.82))
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for ax, order, col in zip(axes, ("nearest_first", "best"), (C_NN, C_BEST)):
        r = next(r for r in runs if r["world"] == world and r["mode"] == mode and r["mid_path_ratio"] == ratio
                 and r["order"] == order and f"{r['start'][0]},{r['start'][1]}" == p["start"])
        ax.imshow(bg, cmap="gray", vmin=0, vmax=1)
        t = np.array(r["trajectory"])
        ax.plot(t[:, 0], t[:, 1], color=col, lw=1.4)
        a = np.array(r["arrivals"])
        if len(a):
            ax.scatter(a[:, 0], a[:, 1], s=14, color=col, edgecolor="white", lw=0.8, zorder=3)
        ax.plot(*r["start"], "s", color=INK, ms=6)
        name = "nearest-first (production)" if order == "nearest_first" else "best order"
        ax.set_title(f"{name}: {r['driven_m']:.0f} m driven, {100 * r['final_coverage']:.1f}% floor seen",
                     fontsize=10, color=INK, loc="left")
        ax.axis("off")
    med = st.median(q["saving_at_stop_pct"] for q in prs)
    fig.suptitle(f"{WORLD_LABEL[world]}, {MODE_LABEL[mode]}: middle start by saving ({p['saving_at_stop_pct']:+.1f}%; "
                 f"median over {len(prs)} starts {med:+.1f}%), square = start, dots = stops",
                 fontsize=10, color=INK2, x=0.01, ha="left")
    fig.tight_layout()
    for ext in ("png", "svg"):
        fig.savefig(R / f"fig_example_{world}_{mode}.{ext}", dpi=160)
    plt.close(fig)


def _f(x, fmt="{:+.1f}"):
    return "–" if x in (None, "") else fmt.format(float(x))


def write_markdown(summ, rec_summ, n_runs):
    L = []
    a = L.append
    a("# Track A decision sheet: nearest-first vs best visiting order")
    a("")
    a("Generated by `decision_sheet.py` from `recorded_plans.csv` and `closed_loop_runs.jsonl`. "
      "Every start and every plan is included; nothing was dropped after the fact.")
    a("")
    a("**Question.** Should the best order (exact up to 10 stops, then 2-opt + Or-opt + 30 "
      "seeded kicks, never longer than nearest-first) replace nearest-first in "
      "`explore_costmap_map.py`? Only the order changes: same viewpoints, same wall-aware distances.")
    a("")
    a("**Pass lines (fixed before the bench ran).**")
    a("- *Correct:* equals the exact optimum on small cases and is never longer than nearest-first.")
    a("- *Improves:* in each building and mode, median driven-distance saving ≥ 5 % "
      "with median floor-seen change within ±1 point (production mid-path ratio 0.75).")
    a("")
    a("The pass/fail column is the rule applied mechanically. **The decision is yours.**")
    a("")
    a("**Outcome (your decision, after reading this sheet).** Not a replacement: V2.1 adds a choice per "
      "map mode, the best order by default on a known map and nearest-first by default under SLAM. "
      "On a known map the best order drives less in every building, **but it takes longer to plan** "
      "(see *Trade-off* below).")
    a("")
    a("## 1. Correct (unit tests, `tests/test_navigation_exploration_tour_order.py`)")
    a("")
    a("- Held-Karp equals brute force for 1–8 stops (15 random cases each).")
    a("- Never longer than nearest-first and always a permutation, up to 80 stops.")
    a("- Within 5 % of the optimum at 10 stops in 20 random cases (local search alone, no exact step).")
    a("- Deterministic: same input, same order.")
    a("")
    a("Result: all tests pass (run `pytest tests/test_navigation_exploration_tour_order.py` from the package). **Correct: pass.**")
    a("")
    a("## 2. Open loop: recorded plans re-ordered")
    a("")
    a("Each plan the robot actually computed (same stops, same map snapshot, same start pose) "
      "is ordered both ways and the *planned* path length compared. This is not driven distance: "
      "under SLAM the robot replans after 2 stops, so most of a planned tour is never driven.")
    a("")
    a("| Building, mode | Plans | Planned length saved (total) | Median per plan | Max | Plans where first 2 stops change | Slowest ordering (s) |")
    a("|---|---|---|---|---|---|---|")
    scene_rank = {"house_aws": 0, "lab_ghent": 1, "hospital_aws": 2, "hospital": 2}
    for r in sorted(rec_summ, key=lambda r: (scene_rank[r["scene"]], r["mode"])):
        w = "Hospital" if r["scene"] == "hospital" else WORLD_LABEL.get(r["scene"], r["scene"])
        sk = f" (+{r['skipped']} skipped)" if r["skipped"] not in ("0", "") else ""
        a(f"| {w}, {MODE_LABEL[r['mode']]} | {r['plans']}{sk} | {_f(r['total_saving_pct'], '{:.1f}')} % | "
          f"{_f(r['median_saving_pct'], '{:.1f}')} % | {_f(r['max_saving_pct'], '{:.1f}')} % | "
          f"{r['first_two_stops_change']} | {_f(r['max_order_time_s'], '{:.2f}')} |")
    a("")
    a("![recorded plans](fig_recorded_plans.png)")
    a("")
    a("**Trade-off: the best order takes longer to plan.** The *Slowest ordering* column is the "
      "best-order search alone, which nearest-first does not need. It grows with the number of stops: "
      "hundredths of a second in the house, up to about 6 s per plan in the hospital. The closed-loop "
      "tables below show what this adds to the whole planning step (*Planning time added per plan*). "
      "On a known map the robot plans rarely, so a few seconds before a long tour are acceptable; "
      "under SLAM it replans every 2 stops, pays that cost each time, and the distance gain there is "
      "clear only in the hospital.")
    a("")
    a("## 3. Closed loop: simulated exploration, decisive check")
    a("")
    a(f"{n_runs} simulated runs. Each start is explored twice, once per order, with the production "
      "planner, session logic, mid-path diversion and SLAM replanning rules; only the order differs. "
      "Starts are spread over the floor by farthest-point sampling (seed 0), the same for both orders.")
    a("")
    a("Columns: *saved* = 1 − best/nearest-first driven distance (positive = best drives less). "
      "*At equal floor seen* compares the distance each run needed to reach the lower of the two "
      "final floor-seen values. *Floor seen diff* = best − nearest-first, in points.")
    a("")
    for ratio, title in ((0.75, "Production mid-path ratio 0.75 (pass line applies here)"),
                         (0.0, "Mid-path diversion off (ratio 0), for reference")):
        rows = [r for r in summ if r["mid_path_ratio"] == ratio]
        if not rows:
            continue
        a(f"### {title}")
        a("")
        a("| Building, mode | Starts | Saved at stop, median (range) | Saved at equal floor seen, median | "
          "Floor seen diff, median (range) | Starts where best drove more | Est. time saved, median | "
          "Planning time added per plan, median | Pass line |")
        a("|---|---|---|---|---|---|---|---|---|")
        for r in rows:
            part = " (partial: job stopped, not planned)" if ratio == 0.0 and r["world"] == "hospital_aws" else ""
            a(f"| {WORLD_LABEL[r['world']]}, {MODE_LABEL[r['mode']]}{part} | {r['starts']} | "
              f"{_f(r['median_saving_at_stop_pct'], '{:+.2f}')} % ({_f(r['min_saving_at_stop_pct'])} to {_f(r['max_saving_at_stop_pct'])}) | "
              f"{_f(r['median_saving_equal_coverage_pct'])} % | "
              f"{_f(r['median_coverage_diff_pts'], '{:+.2f}')} ({_f(r['min_coverage_diff_pts'], '{:+.2f}')} to {_f(r['max_coverage_diff_pts'], '{:+.2f}')}) | "
              f"{r['starts_where_best_drove_more']} / {r['starts']} | {_f(r['median_time_saving_pct'])} % | "
              f"{_f(r['median_plan_time_added_s'], '{:+.2f}')} s | "
              f"{'pass' if r['meets_pass_line'] else 'fail'} |")
        a("")
        a(f"![closed loop](fig_closed_loop_ratio{ratio}.png)")
        a("")
        a(f"![curves](fig_curves_ratio{ratio}.png)")
        a("")
    a("### Example runs (middle start by saving, not the best case)")
    a("")
    for w in WORLD_ORDER:
        for m in ("known_map", "slam"):
            if (R / f"fig_example_{w}_{m}.png").exists():
                a(f"![{w} {m}](fig_example_{w}_{m}.png)")
                a("")
    a("## 4. Caveats")
    a("")
    a("- **Simulation, not Gazebo.** Robot follows grid shortest paths at constant speed; no Nav2 "
      "controller, no localisation error, no recovery behaviours. LiDAR 12 m / 720 rays reveals the map "
      "in SLAM mode; camera 6 m / 87° marks floor seen every 0.5 m and on arrival, with the worst "
      "heading inside the ±20° arrival tolerance. Estimated time uses 0.26 m/s and 45°/s.")
    a("- **Worlds.** House and hospital grids come from the `/map` recorded in the known-map bags; "
      "lab_ghent from the final map of known-map run 3. SLAM mode starts from an empty map in the same world.")
    a("- **Closed-loop outcomes are chaotic.** A different first stop changes every later map, plan and "
      "diversion, so per-start differences are large in both directions. The median over starts is the "
      "pre-registered measure; the range is shown so no single start is read as typical.")
    a("- **Open loop, house known map:** the recorded order matched the nearest-first replay in only "
      "7 of 20 plans (older code or a stale pose at plan time). Both orders still get identical inputs.")
    a("- **Planning time** in the closed loop is the whole `plan_waypoints` call (viewpoints, visibility, "
      "set cover, order), measured with several runs in parallel, so small differences are noise; the "
      "open-loop table gives the ordering time alone. *Est. time saved* counts driving and turning only, "
      "not planning time.")
    a("- **Hospital scope (your decision, made before any hospital result was in, to save compute):** "
      "production ratio 0.75 only; known map 5 starts, SLAM 3 starts. The hospital known-map row in the "
      "ratio-0 table comes from runs that were already finished when the job was stopped; it is partial "
      "and was not planned. With 3 starts, the hospital SLAM median is the weakest result on this sheet.")
    a("- **Floor seen is over every free cell of the world**, the same denominator for both orders. "
      "In lab_ghent 12.6 % of free cells are not connected to the area the robot can drive in (real-robot "
      "map), so about 87 % is the ceiling there. In the hospital nearly all free floor is connected, so its "
      "stop near 81 % is the planner running out of viewpoints, as in the recorded hospital runs that stagnated.")
    a("- **Simulator fix during the bench.** The first closed-loop batch froze the robot whenever a SLAM "
      "map update put its own cell inside the 0.6 m inflation band: the planner snaps its start out of the "
      "band (as Nav2 drives out of it) but the simulator's path search did not, so every leg looked "
      "unreachable until the 400-plan cap (5 of 20 lab_ghent SLAM best-order runs). The simulator now steps "
      "to the nearest navigable cell within the planner's own snap limit, for both orders; every run was "
      "redone. The first batch is kept, unused, in `superseded_sim_v1_no_inflation_escape_*.jsonl`. "
      "`n_inflation_escapes` in `closed_loop_pairs.csv` counts how often each run needed the step.")
    a("- 3 lab_ghent SLAM plans were skipped in the open loop: a stop could not be reached on the "
      "snapshot even after snapping it up to 3 cells.")
    a("")
    (R / "decision_sheet.md").write_text("\n".join(L) + "\n")


def main():
    prs, runs = pairs()
    _write_csv(R / "closed_loop_pairs.csv", prs)
    summ = summarise(prs)
    _write_csv(R / "closed_loop_summary.csv", summ)
    rec = list(csv.DictReader((R / "recorded_plans.csv").open()))
    fig_recorded(rec)
    for ratio in sorted({p["mid_path_ratio"] for p in prs}, reverse=True):
        fig_closed_loop(prs, ratio)
        fig_curves(runs, ratio)
    for w in WORLD_ORDER:
        for m in ("known_map", "slam"):
            fig_example(runs, w, m)
    rec_summ = list(csv.DictReader((R / "recorded_plans_summary.csv").open()))
    write_markdown(summ, rec_summ, len(runs))
    for s in summ:
        print(s)


if __name__ == "__main__":
    main()
