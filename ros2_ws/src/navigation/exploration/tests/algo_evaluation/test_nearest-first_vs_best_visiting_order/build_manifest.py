"""Inventory of every recorded run and human baseline (read-only, stdlib only).

For each zip: sha256, size, scene/mode/run from meta.yaml, LiDAR range_max and
ray count read from the first scan messages in the bag, the planner code
version hint (line numbers of execution_strategy.py in the logs) and the stop
reason found in the logs. Nothing in the run folders is modified.

    python3 -I build_manifest.py            # writes manifest_recorded_runs.csv
"""
from __future__ import annotations

import csv
import hashlib
import re
import struct
import sys
import zipfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from paths import BASELINES_DIR, MANIFEST, RUNS_DIR  # noqa: E402

PROTOCOL_LIDAR_M = 12.0
STOP_PATTERNS = [
    r"Robot stuck[^\n]*", r"[Ee]xploration complete[^\n]*", r"candidate pool exhausted[^\n]*",
    r"[Nn]o progress[^\n]*stop[^\n]*", r"plan exhausted[^\n]*", r"EXPLORATION_COMPLETE[^\n]*",
]


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def _str(b: bytes, o: int):
    n = struct.unpack_from("<I", b, o)[0]
    return b[o + 4:o + 4 + n].decode(), o + 4 + n


def scan_info(z: zipfile.ZipFile, max_bytes: float = 80e6):
    """(topic, range_max, n_rays) from the first LaserScan in the first mcap, else None."""
    bags = [n for n in z.namelist() if n.endswith(".mcap")]
    if not bags:
        return None
    chans = {}
    with z.open(bags[0]) as f:
        f.read(8)
        read = 0
        while read < max_bytes:
            head = f.read(9)
            if len(head) < 9:
                return None
            op, length = struct.unpack("<BQ", head)
            data = f.read(length)
            read += length
            records = [(op, data)]
            if op == 6:                                   # chunk
                comp, o = _str(data, 28)
                if comp:                                  # recorder writes uncompressed chunks
                    return ("compressed:" + comp, None, None)
                n = struct.unpack_from("<Q", data, o)[0]
                raw = data[o + 8:o + 8 + n]
                records, k = [], 0
                while k < len(raw):
                    oo, ll = struct.unpack_from("<BQ", raw, k)
                    records.append((oo, raw[k + 9:k + 9 + ll]))
                    k += 9 + ll
            for oo, dd in records:
                if oo == 4:                               # channel
                    chans[struct.unpack_from("<H", dd, 0)[0]] = _str(dd, 4)[0]
                elif oo == 5:                             # message
                    topic = chans.get(struct.unpack_from("<H", dd, 0)[0], "")
                    if not topic.endswith("scan"):
                        continue
                    m = dd[22:]                           # skip channel/seq/log/publish time; CDR follows
                    n = struct.unpack_from("<I", m, 12)[0]            # frame_id length
                    q = 16 + n
                    q = 4 + ((q - 4 + 3) // 4) * 4                    # align (CDR offset excludes 4-byte header)
                    vals = struct.unpack_from("<7f", m, q)
                    n_rays = struct.unpack_from("<I", m, q + 28)[0]
                    return (topic, round(vals[6], 2), n_rays)
    return None


def text_of(z: zipfile.ZipFile, suffixes=(".log",)) -> str:
    out = []
    for n in z.namelist():
        if n.endswith(suffixes):
            try:
                out.append(z.read(n).decode(errors="replace"))
            except Exception:
                pass
    return "\n".join(out)


def meta_of(z: zipfile.ZipFile) -> dict:
    m = [n for n in z.namelist() if n.endswith("/meta.yaml") and n.count("/") == 1]
    if not m:
        return {}
    meta = {}
    for line in z.read(m[0]).decode().splitlines():
        if ":" in line and not line.startswith(" "):
            k, v = line.split(":", 1)
            meta[k.strip()] = v.strip().strip("'")
    return meta


def row_for(path: Path, root: Path, kind: str) -> dict:
    row = {"kind": kind, "path": str(path.relative_to(root.parent)), "bytes": path.stat().st_size,
           "sha256": sha256(path)}
    try:
        z = zipfile.ZipFile(path)
    except zipfile.BadZipFile:
        row["notes"] = "not a valid zip"
        return row
    with z:
        meta = meta_of(z)
        row.update({k: meta.get(k, "") for k in ("scene", "mode", "run_index", "time_source")})
        info = scan_info(z)
        if info:
            row["scan_topic"], row["lidar_range_max_m"], row["lidar_rays"] = info
        logs = text_of(z)
        row["has_logs"] = bool(logs.strip())
        lines = sorted({int(x) for x in re.findall(r"execution_strategy\.py:(\d+)", logs)})
        row["code_hint_execution_strategy_lines"] = " ".join(map(str, lines))
        clean = re.sub(r"\x1b\[[0-9;]*m", "", logs)
        stops = []
        for p in STOP_PATTERNS:
            for s in re.findall(p, clean):
                s = s.strip()[:100]
                if s not in stops:
                    stops.append(s)
        row["stop_reason_from_logs"] = " | ".join(stops)
        row["has_motion_csv"] = any(n.endswith("motion.csv") for n in z.namelist())
        row["has_plans_csv"] = any(n.endswith("plans.csv") for n in z.namelist())
    rng = row.get("lidar_range_max_m")
    row["lidar_matches_protocol_12m"] = "" if rng in (None, "") else bool(abs(float(rng) - PROTOCOL_LIDAR_M) < 0.01)
    return row


def main():
    rows = []
    for root, kind in ((RUNS_DIR, "autonomous"), (BASELINES_DIR, "human_baseline")):
        for p in sorted(root.rglob("*.zip")):
            if "v2.1" in p.parts:
                continue
            print("…", p.relative_to(root.parent), flush=True)
            rows.append(row_for(p, root, kind))
    cols = ["kind", "path", "scene", "mode", "run_index", "time_source", "scan_topic", "lidar_range_max_m",
            "lidar_rays", "lidar_matches_protocol_12m", "code_hint_execution_strategy_lines",
            "stop_reason_from_logs", "has_logs", "has_motion_csv", "has_plans_csv", "bytes", "sha256", "notes"]
    MANIFEST.parent.mkdir(parents=True, exist_ok=True)
    out = MANIFEST
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for r in rows:
            w.writerow({c: r.get(c, "") for c in cols})
    print("wrote", out, len(rows), "rows")


if __name__ == "__main__":
    main()
