"""Summary table of tour_order/recorded_plans.csv (stdlib only)."""
import csv
import statistics as st
from pathlib import Path

SRC = Path(__file__).resolve().parent / "tour_order" / "recorded_plans.csv"


def summary(rows):
    ok = [r for r in rows if not r["skipped"]]
    groups = {}
    for r in ok:
        groups.setdefault((r["scene"], r["mode"]), []).append(r)
    out = []
    for (scene, mode), v in sorted(groups.items()):
        nn = sum(float(r["nearest_first_m"]) for r in v)
        best = sum(float(r["best_m"]) for r in v)
        s = [float(r["saving_vs_nearest_first_pct"]) for r in v]
        out.append({
            "scene": scene, "mode": mode, "plans": len(v),
            "skipped": sum(1 for r in rows if r["skipped"] and r["scene"] == scene and r["mode"] == mode),
            "stops_median": st.median(int(r["n_stops"]) for r in v),
            "stops_max": max(int(r["n_stops"]) for r in v),
            "planned_m_nearest_first": round(nn, 1), "planned_m_best": round(best, 1),
            "total_saving_pct": round(100 * (1 - best / nn), 1),
            "median_saving_pct": round(st.median(s), 1), "max_saving_pct": round(max(s), 1),
            "plans_with_no_gain": sum(x < 1e-6 for x in s),
            "first_two_stops_change": sum(r["first_two_change"] == "True" for r in v),
            "recorded_equals_nearest_first": sum(r["recorded_equals_nearest_first"] == "True" for r in v),
            "stops_snapped": sum(int(r["n_snapped"] or 0) for r in v),
            "max_order_time_s": max(float(r["order_time_s"]) for r in v),
        })
    return out


if __name__ == "__main__":
    rows = list(csv.DictReader(open(SRC)))
    res = summary(rows)
    out = SRC.with_name("recorded_plans_summary.csv")
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(res[0]))
        w.writeheader()
        w.writerows(res)
    for r in res:
        print(r)
