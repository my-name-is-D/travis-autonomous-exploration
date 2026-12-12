"""Single place for every data path used by the visiting-order evaluation scripts."""
from pathlib import Path

HERE = Path(__file__).resolve().parent                    # .../tests/algo_evaluation/test_nearest-first_vs_best_visiting_order
PKG = HERE.parents[2]                                     # .../navigation/exploration
REPO_ROOT = PKG.parents[3]
SYSTEM = PKG / "tests" / "system"
RUNS_ROOT = SYSTEM / "travis_runs"                        # all Gazebo and robot runs (read-only, git-ignored)
RUNS_DIR = RUNS_ROOT / "V2.0_nearest_first"               # runs recorded before V2.1, evaluated here
BASELINES_DIR = SYSTEM / "baselines_runs"                 # human (manual Nav2) runs (read-only, git-ignored)
V21_DIR = RUNS_ROOT / "V2.1_whole_route_plan"             # Gazebo runs of V2.1, not part of this evaluation
ASSETS = REPO_ROOT / "assets"
WORLDS = HERE / "data" / "worlds"                         # ground-truth maps extracted by extract_worlds.py
RESULTS = HERE / "tour_order"                             # CSVs, run logs, figures and decision_sheet.md
MANIFEST = HERE / "manifest_recorded_runs.csv"
TB3_NAV2_PARAMS = PKG.parent / "nav2" / "config" / "nav2_turtle3_jazzy_params.yaml"  # TurtleBot3 sim Nav2 params


def tb3_inflation_m() -> float:
    """Planner inflation of a TurtleBot3 run: the TB3 global costmap inflation_radius,
    the value exploration.launch.py forwards to the node when given these Nav2 params."""
    import yaml
    y = yaml.safe_load(open(TB3_NAV2_PARAMS))
    return float(y["global_costmap"]["global_costmap"]["ros__parameters"]["inflation_layer"]["inflation_radius"])
