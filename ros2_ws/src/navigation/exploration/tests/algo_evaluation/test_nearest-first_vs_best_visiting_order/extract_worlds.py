"""Extract the ground-truth maps used by the closed-loop simulation (read-only on runs).

For each building, the "true world" is the map the robot was given in its known-map
runs (that is the map the planner actually planned on):
  house_aws    : latched /map in the bag of house_aws_known_map_run5 (map loaded from file)
  hospital_aws : latched /map in the bag of hospital_aws_known_map_run1 (== assets/hospital)
  lab_ghent    : map_final.npy of lab_ghent_known_map_run3 (real robot)

Writes data/worlds/<name>.npz with p_occ (image orientation, unknown = 0.5),
resolution, origin_x, origin_y. Small files, safe to commit.
"""
from __future__ import annotations

import io
import sys
import zipfile
from pathlib import Path

import numpy as np
import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from paths import RUNS_DIR, WORLDS  # noqa: E402
from bench_recorded_plans import _p_occ_from_grid, map_from_bag  # noqa: E402

OUT = WORLDS
SOURCES = {
    "house_aws": ("house_aws_known_map/house_aws_known_map_run5_20260723_122843.zip", "bag"),
    "hospital_aws": ("hospital_known_map/hospital_aws_known_map_run1_20260724_160256.zip", "bag"),
    "lab_ghent": ("lab_ghent_known_map/lab_ghent_known_map_run3_20260814_135439.zip", "map_final"),
}


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    for name, (rel, how) in SOURCES.items():
        z = zipfile.ZipFile(RUNS_DIR / rel)
        root = z.namelist()[0].split("/")[0]
        if how == "bag":
            grid, meta = map_from_bag(z)
        else:
            grid = np.load(io.BytesIO(z.read(f"{root}/map_final.npy")))
            meta = yaml.safe_load(z.read(f"{root}/map_meta.yaml"))
        p_occ = _p_occ_from_grid(grid)
        np.savez_compressed(OUT / f"{name}.npz", p_occ=p_occ, resolution=float(meta["resolution"]),
                            origin_x=float(meta["origin_x"]), origin_y=float(meta["origin_y"]), source=rel)
        free = int((p_occ < 0.196).sum())
        print(f"{name:13s} {p_occ.shape} free={free * float(meta['resolution']) ** 2:.0f} m2  <- {rel}")


if __name__ == "__main__":
    main()
