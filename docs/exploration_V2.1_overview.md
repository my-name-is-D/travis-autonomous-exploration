# TRAVIS Exploration, V2.1 Overview

V2.1 keeps everything in [V2.0](exploration_V2.0_overview.md) and changes one step: the **order in which the robot visits the waypoints of a plan**. The short version: a new option, `whole_route_plan`, plans the whole route instead of always driving to the nearest waypoint next. Offline it drove less for the same coverage, but in Gazebo it left a large patch of floor unseen (see *Gazebo check* below), so the default stays `nearest_first` in both modes and V2.1 behaves as V2.0 unless the option is set.

## The principle

The planner answers three questions (see V2.0, *The big picture*): where could I stand, which of those places together let me see the most, and in what order do I visit them. V2.1 only touches the third. The places chosen, the wall-aware distances and the coverage are the same; only the sequence changes.

**Nearest-first (V2.0)** always drives to the closest unvisited waypoint. It is fast, but greedy: it can take a waypoint that is slightly closer now and leave a far one for the end, then cross the building again to reach it.

**Whole-route plan (V2.1)** looks at all the waypoints of the plan together and orders them so that the *whole* route is short:

- up to 10 waypoints: the exact shortest route (every order is checked implicitly, Held-Karp);
- more than 10: start from the nearest-first order and improve it by reversing route segments and moving groups of 1 to 3 stops elsewhere, until no move helps (2-opt and Or-opt, plus 30 fixed-seed perturbations to escape local minima).

It is not longer than nearest-first: when no shorter order is found, the nearest-first order is kept unchanged. The result is deterministic. However it takes longer to plan (About 6s in >1000 m^2 maps)

Example: the robot stands in a corridor, with waypoints 0.5 m to its left, 0.75 m to its right and 3 m to its left. Nearest-first goes left, then right, then all the way back left: 5.5 m. The whole route goes right first, then left once: 4.5 m.

## Why it is a choice per map mode

| | Known map | SLAM |
|---|---|---|
| How much of each planned route is driven | All of it: the plan is drained | Only the start: the robot replans every 2 arrivals (`replan_every_n_step`) |
| Effect of a shorter route | Fully realised | Mostly discarded by the next replan |
| Default `tour_order_*` | `nearest_first` (see *Gazebo check*) | `nearest_first` |

**The cost: whole-route plan takes longer to compute.** The search adds hundredths of a second per plan in a building of about 150 m^2 and up to about 6 s per plan in a building of more than 1000 m^2. On a known map the robot plans rarely and then drives the whole route, so a few seconds before a long tour pay off. Under SLAM it replans often, pays that time each time, and the distance gain was clear only in the largest building.

## Results

Simulated exploration (offline closed loop: production planner, session logic, mid-path diversion at the production ratio 0.75 and SLAM replanning), each start explored once per order. *Saved* = driven distance saved by whole-route plan, median over starts (range). *Floor seen* = difference in percentage points.

| Building | Mode | Starts | Saved | Floor seen | Planning time added per plan |
|---|---|---|---|---|---|
| 157 m^2 house | known map | 10 | +5.0 % (-31.3 to +24.4) | +0.52 | -0.16 s (noise) |
| 242 m^2 cluttered lab (real-robot map) | known map | 10 | +9.6 % (-0.3 to +19.2) | -0.32 | +0.03 s |
| 1171 m^2 hospital | known map | 5 | +18.5 % (+11.2 to +19.2) | +0.16 | +6.35 s |
| 157 m^2 house | SLAM | 10 | -2.6 % (-17.0 to +32.0) | +0.04 | +0.10 s |
| 242 m^2 cluttered lab | SLAM | 10 | -12.7 % (-259.7 to +20.1) | +2.65 | +0.04 s |
| 1171 m^2 hospital | SLAM | 3 | +9.0 % (+6.8 to +20.1) | -0.56 | +1.80 s |

- On a known map the gain grows with building size, with the same floor seen.
- Under SLAM results are mixed and noisy: a different first stop changes every later map and plan, so single starts swing widely in both directions. In the lab, several nearest-first runs stopped early while whole-route plan explored further, which counts as "more driving" here.
- The pre-registered pass line (at least 5 % saved with floor seen within 1 point, in every building and mode) was not met overall. Making the order a per-mode choice, rather than a replacement, was decided from these results.

Limits: this is an offline simulation (grid paths at constant speed, no Nav2 controller, no localisation error); the 1171 m^2 SLAM row rests on 3 starts. Full evidence, including the recorded plans re-ordered offline, every run and every caveat: [decision sheet](../ros2_ws/src/navigation/exploration/tests/algo_evaluation/test_nearest-first_vs_best_visiting_order/tour_order/decision_sheet.md).

![Same start, both orders, 1171 m^2 hospital, known map](../ros2_ws/src/navigation/exploration/tests/algo_evaluation/test_nearest-first_vs_best_visiting_order/tour_order/fig_example_hospital_aws_known_map.png)

## How to switch

In `config/exploration_system_parameters.yaml`:

```yaml
exploration.tour_order_known_map: "nearest_first"      # or "whole_route_plan"
exploration.tour_order_slam: "nearest_first"           # or "whole_route_plan"
```

The node picks the one matching the map source (a map file given = known map, otherwise SLAM), logs `Visiting order: ...` at start-up, and refuses any other value.

## Code

| What | Where |
|---|---|
| Route search on a distance matrix | `exploration/tour_order.py` (`whole_route_order`) |
| Wall-aware distance matrix, Waypoint output | `explore_costmap_map.py`: `navigable_distance_matrix`, `whole_route_plan_order` |
| Choice inside the planner | `plan_waypoints`, config key `tour_order` (default `nearest_first`, so callers that do not set it behave as in V2.0) |
| Choice per map mode | `ros2_exploration_node.py`, parameters `exploration.tour_order_known_map` / `exploration.tour_order_slam` |
| Unit tests | `tests/test_navigation_exploration_tour_order.py` |
| Evaluation (benchmarks, figures, decision sheet) | `tests/algo_evaluation/test_nearest-first_vs_best_visiting_order/` |

## Gazebo check (house, known map)

Headless Gazebo, AWS small house with static furniture, TurtleBot3 Waffle, 12 m LiDAR, mid-path diversion off (ratio 0) so each planned order is driven as planned; 2 runs per order on 2026-12-11/12.

| | `whole_route_plan` | `nearest_first` |
|---|---|---|
| Floor seen (node's count) | 90.1 %, 90.2 % | 95.8 %, 95.8 % |
| Distance driven | 39.9 m, 41.4 m | 46.9 m, 48.2 m |
| Largest unseen floor patch | 6.3 m², 6.7 m² | 0.8 m², 0.8 m² |

Both orders used the same 12 waypoints, each run repeating the same plan. `whole_route_plan` drove about 15 % less but left the corridor south of the central block unseen, and the run stopped there because coverage was above the 90 % threshold.

Cause: waypoints are chosen as if the robot saw a full 360° circle around each one, but with `see_while_moving` the robot takes a single 87° look per waypoint, aimed at the most unseen floor *when the goal is sent*. The visiting order therefore decides where each look points: visited early, a waypoint looks at whatever is still unseen nearby, not at the patch the rest of the route will miss. Nearest-first covered the same patch only because its route happened to drive through it. Planning waypoints with the camera's real field of view (`camera.fov_horizontal`) is the follow-up change.

## What V2.1 does *not* change

Which waypoints are chosen, where the camera looks, mid-path diversion, SLAM replanning, stop conditions and failure handling are all as in V2.0. With the default `nearest_first` in both modes, V2.1 behaves exactly as V2.0.
