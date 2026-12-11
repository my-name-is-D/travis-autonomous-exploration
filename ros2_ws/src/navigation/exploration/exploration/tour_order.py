"""Visiting order of a plan's waypoints: the "whole_route_plan" option.

The planner first chooses WHICH places to stand (greedy set cover in
explore_costmap_map.plan_waypoints); this module only decides in WHICH SEQUENCE to
visit them. Two orders are available, selected per map mode by the parameters
exploration.tour_order_known_map and exploration.tour_order_slam:

  * "nearest_first"    : always drive to the closest unvisited waypoint next
                         (explore_costmap_map.nearest_neighbor_order). Fast, but
                         greedy: it can leave a far waypoint for the end and come
                         back across the building for it.
  * "whole_route_plan" : order the waypoints so that the WHOLE route is short.
      - up to EXACT_MAX waypoints: the exact shortest route (Held-Karp);
      - more: start from nearest-first and improve it with 2-opt and Or-opt
        (move 1-3 consecutive stops), plus ILS_KICKS seeded perturbations.
    Guarantee: not longer than nearest-first; when nothing shorter exists the
    nearest-first order is returned unchanged. Deterministic (fixed seed).

Distances are the same wall-aware navigable distances nearest-first uses, on the
same inflated mask, so only the order changes.

Trade-off: whole_route_plan takes longer to compute. Measured on recorded plans, the
search takes hundredths of a second in a building of about 150 m^2 and up to about 6 s per
plan in a building of more than 1000 m^2. On a known map the robot plans rarely and drives the whole
route, so the shorter route pays off; under SLAM it replans every few stops and the
gain was not clear. Evidence and decision sheet:
tests/algo_evaluation/test_nearest-first_vs_best_visiting_order/tour_order/decision_sheet.md

The functions here work on a plain distance matrix D (row/column 0 = robot start),
so they are testable without maps. explore_costmap_map.whole_route_plan_order builds
D from a map and returns Waypoints.
"""
from __future__ import annotations

import math
import random

NEAREST_FIRST = "nearest_first"
WHOLE_ROUTE_PLAN = "whole_route_plan"
TOUR_ORDERS = (NEAREST_FIRST, WHOLE_ROUTE_PLAN)

EXACT_MAX = 10           # exact search up to this many waypoints (2^10 * 10^2 ~ 0.1 M steps)
ILS_KICKS = 30           # seeded perturbations tried above EXACT_MAX
_EPS = 1e-9


def path_length(D, order, start: int = 0) -> float:
    """Length of the open route start -> order[0] -> ... -> order[-1]."""
    total, prev = 0.0, start
    for k in order:
        total += D[prev][k]
        prev = k
    return total


def nearest_first(D, nodes, start: int = 0) -> list[int]:
    """Greedy order on D, ties to the lowest index (as production's min over a list)."""
    left = sorted(nodes)
    order, cur = [], start
    while left:
        nxt = min(left, key=lambda j: D[cur][j])
        order.append(nxt)
        left.remove(nxt)
        cur = nxt
    return order


def held_karp(D, nodes, start: int = 0) -> list[int]:
    """Exact shortest open route from `start` through all `nodes` (any end point)."""
    nodes = list(nodes)
    n = len(nodes)
    if n <= 1:
        return nodes
    INF = math.inf
    full = 1 << n
    cost = [[INF] * n for _ in range(full)]
    parent = [[-1] * n for _ in range(full)]
    for i in range(n):
        cost[1 << i][i] = D[start][nodes[i]]
    for mask in range(1, full):
        row = cost[mask]
        for last in range(n):
            c = row[last]
            if c == INF or not (mask >> last) & 1:
                continue
            dl = D[nodes[last]]
            for nxt in range(n):
                if (mask >> nxt) & 1:
                    continue
                m2 = mask | (1 << nxt)
                v = c + dl[nodes[nxt]]
                if v < cost[m2][nxt] - _EPS:
                    cost[m2][nxt] = v
                    parent[m2][nxt] = last
    mask = full - 1
    last = min(range(n), key=lambda i: cost[mask][i])
    seq = []
    while last != -1:
        seq.append(nodes[last])
        prev = parent[mask][last]
        mask ^= 1 << last
        last = prev
    return seq[::-1]


def _improve(D, order, start: int) -> list[int]:
    """2-opt + Or-opt on an open route with a fixed start, first improvement until stable.

    Waypoint-to-waypoint distances are navigable distances on an undirected grid
    graph, hence symmetric; the caller symmetrises them so reversal deltas are exact.
    """
    p = [start] + list(order)
    n = len(p)
    improved = True
    while improved:
        improved = False
        # 2-opt: reverse p[i..j]
        for i in range(1, n - 1):
            a, b = p[i - 1], p[i]
            for j in range(i + 1, n):
                c = p[j]
                d = p[j + 1] if j + 1 < n else None
                delta = D[a][c] - D[a][b]
                if d is not None:
                    delta += D[b][d] - D[c][d]
                if delta < -_EPS:
                    p[i:j + 1] = reversed(p[i:j + 1])
                    improved = True
                    b = p[i]
        # Or-opt: move a segment of 1..3 stops elsewhere (either orientation)
        for seg in (1, 2, 3):
            i = 1
            while i + seg - 1 < n:
                j = i + seg - 1
                s_first, s_last = p[i], p[j]
                prev, nxt = p[i - 1], (p[j + 1] if j + 1 < n else None)
                remove_gain = D[prev][s_first] + (D[s_last][nxt] - D[prev][nxt] if nxt is not None else 0.0)
                rest = p[:i] + p[j + 1:]
                best = (0.0, None, None)
                for k in range(len(rest)):              # insert after rest[k]
                    u = rest[k]
                    v = rest[k + 1] if k + 1 < len(rest) else None
                    if k == i - 1:
                        continue                         # original position
                    for rev in (False, True):
                        f, l = (s_last, s_first) if rev else (s_first, s_last)
                        add = D[u][f] + (D[l][v] - D[u][v] if v is not None else 0.0)
                        delta = add - remove_gain
                        if delta < best[0] - _EPS:
                            best = (delta, k, rev)
                if best[1] is not None:
                    _, k, rev = best
                    segment = p[i:j + 1][::-1] if rev else p[i:j + 1]
                    p = rest[:k + 1] + segment + rest[k + 1:]
                    improved = True
                else:
                    i += 1
    return p[1:]


def _iterated_local_search(D, order, start: int, kicks: int, seed: int = 0) -> list[int]:
    """Local search, then `kicks` times: swap two random segments (double bridge) and
    re-optimise; keep the result if shorter. Fixed seed, so fully deterministic."""
    rnd = random.Random(seed)
    best = _improve(D, order, start)
    best_len = path_length(D, best, start)
    n = len(best)
    if n < 8:
        return best
    for _ in range(kicks):
        i, j, k = sorted(rnd.sample(range(1, n), 3))
        cand = best[:i] + best[j:k] + best[i:j] + best[k:]
        cand = _improve(D, cand, start)
        L = path_length(D, cand, start)
        if L < best_len - _EPS:
            best, best_len = cand, L
    return best


def whole_route_order(D, nodes, start: int = 0, exact_max: int = EXACT_MAX,
                      kicks: int = ILS_KICKS) -> list[int]:
    """Shortest route found through `nodes`; never longer than nearest_first, equal to it when no gain."""
    nodes = list(nodes)
    nn = nearest_first(D, nodes, start)
    if len(nodes) <= exact_max:
        cand = held_karp(D, nodes, start)
    else:
        cand = _iterated_local_search(D, nn, start, kicks)
    if path_length(D, cand, start) < path_length(D, nn, start) - _EPS:
        return cand
    return nn
