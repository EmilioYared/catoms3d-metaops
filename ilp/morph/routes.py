"""Exact minimum-rotation morphing by route restriction.

The monolithic ILP in `exact.py` carries every rotation of every cell at every step, and that is
what stops it around N=24. This solver reaches the same provable optimum with a model that only
contains rotations which could possibly belong to an optimal plan.

The argument. Take any plan with total cost M. It decomposes into one trajectory per module,
a -> b, of length l >= d(a, b), the shortest-path distance in the static rotation graph (all
occupancy-dependent rules dropped, geometry kept). The set of (a, b) pairs is a perfect matching
of A onto B, so sum d(a, b) >= LB, the assignment optimum. Hence

    M - LB  >=  [sum d(a,b) - LB]  +  sum_i [l_i - d(a_i, b_i)]

-- one shared slack S = M - LB pays for both a suboptimal matching and every detour. For a
rotation (u, v) used on trajectory a -> b that costs at least

    Delta(a, b) + d(a, u) + 1 + d(v, b) - d(a, b)

of that slack, where Delta(a, b) is the exact extra cost of forcing (a, b) into the matching.
So a rotation can only appear in a plan of cost <= M if that quantity is <= S for SOME pair.
Restricting the ILP to those rotations, and to the cells they touch plus A and B, therefore
excludes no plan of cost <= M. Every cell outside the restricted set is genuinely empty
throughout such a plan, so clearance, tight-space and connectivity are evaluated faithfully.

Solve at M = LB, LB+1, ... with a horizon of M turns (a plan with M moves needs at most M
turns). The first feasible M is the global minimum; each infeasible one is a proof, not a
guess. In every case measured so far the assignment bound was tight, so the first model is also
the smallest: essentially "schedule the assignment's routes".

    python -m morph.routes --a slab --b slab2 --n 24 --spacing 1
"""
from __future__ import annotations

import argparse
import json
import time
from collections import defaultdict, deque
from typing import Dict, List, Optional, Sequence, Set, Tuple

import numpy as np
from scipy.optimize import linear_sum_assignment

from .catoms_rules import REL_REACHABLE, move_variants
from .exact import Variant, _solve_horizon, is_connected, verify_rotations
from .lattice import Cell, hop_distances
from . import shapes

Edge = Tuple[Cell, Cell]
BIG = 10 ** 6


# ---------------------------------------------------------------- static rotation graph

def _geometric_offsets() -> Dict[int, Tuple[Cell, ...]]:
    """Per z parity, the offsets a module can rotate by when nothing is in the way."""
    out = {}
    for par, ref in ((0, (5, 5, 4)), (1, (5, 5, 5))):
        out[par] = tuple(d for d in REL_REACHABLE
                         if move_variants(ref, (ref[0] + d[0], ref[1] + d[1], ref[2] + d[2])))
    return out


GEOM = _geometric_offsets()


def _static_neighbors(u: Cell, region: Set[Cell]):
    for d in GEOM[u[2] % 2]:
        v = (u[0] + d[0], u[1] + d[1], u[2] + d[2])
        if v in region:
            yield v


def _bfs(src: Cell, region: Set[Cell]) -> Dict[Cell, int]:
    dist = {src: 0}
    q = deque([src])
    while q:
        u = q.popleft()
        for v in _static_neighbors(u, region):
            if v not in dist:
                dist[v] = dist[u] + 1
                q.append(v)
    return dist


# ---------------------------------------------------------------- the bound and its sensitivity

def _assignment(a: Sequence[Cell], b: Sequence[Cell],
                dA: Dict[Cell, Dict[Cell, int]]) -> Tuple[int, np.ndarray, np.ndarray]:
    cost = np.array([[0 if x == y else dA[x].get(y, BIG) for y in b] for x in a], dtype=float)
    r, c = linear_sum_assignment(cost)
    return int(cost[r, c].sum()), cost, (r, c)


def _forced_extra(cost: np.ndarray, lb: int) -> np.ndarray:
    """Delta[i,j]: exact extra cost of any matching that must contain pair (i, j)."""
    n = cost.shape[0]
    delta = np.full((n, n), float(BIG))
    for i in range(n):
        for j in range(n):
            if cost[i, j] >= BIG:
                continue
            sub = np.delete(np.delete(cost, i, axis=0), j, axis=1)
            if sub.size:
                r, c = linear_sum_assignment(sub)
                rest = sub[r, c].sum()
            else:
                rest = 0.0
            delta[i, j] = cost[i, j] + rest - lb
    return delta


# ---------------------------------------------------------------- restricted model

def _ways_for(u: Cell, v: Cell, cellset: Set[Cell]) -> List[Variant]:
    ways = [(p, frozenset(c for c in need if c in cellset))
            for p, need in move_variants(u, v) if p in cellset]
    keep = []
    for i, (p, need) in enumerate(ways):
        if any(q == p and (n2 < need or (n2 == need and j < i))
               for j, (q, n2) in enumerate(ways) if j != i):
            continue
        keep.append((u, v, p, need))
    return keep


def candidate_edges(a: Sequence[Cell], b: Sequence[Cell], region: Set[Cell],
                    dA: Dict[Cell, Dict[Cell, int]], dB: Dict[Cell, Dict[Cell, int]],
                    cost: np.ndarray, delta: np.ndarray, slack: int) -> Set[Edge]:
    """Rotations that some plan of cost <= LB + slack could use."""
    edges: Set[Edge] = set()
    for i, x in enumerate(a):
        for j, y in enumerate(b):
            if delta[i, j] > slack:
                continue
            budget = int(cost[i, j] + slack - delta[i, j])     # d(x,y) + remaining slack
            dx, dy = dA[x], dB[y]
            for u, du in dx.items():
                if du + 1 > budget:
                    continue
                for v in _static_neighbors(u, region):
                    dv = dy.get(v)
                    if dv is not None and du + 1 + dv <= budget:
                        edges.add((u, v))
    return edges


def _try(a, b, cells, variants, M, T, spacing, time_limit, verbose, reach=None,
         nonempty=False):
    """One horizon at one cost cap, with the mid-step connectivity cut loop. Returns
    ("ok", steps) / ("infeasible", None) / ("unknown", None)."""
    skel_cuts: List[Tuple[frozenset, tuple]] = []
    for _ in range(80):
        kind, configs, per_step, _ = _solve_horizon(
            a, b, cells, variants, T, spacing, [], skel_cuts, True, time_limit,
            objective="moves", flow=True, max_moves=M, reach=reach, nonempty=nonempty)
        if kind != "ok":
            return kind, None
        split = None
        for t in range(T):
            skel = configs[t] - {u for (u, _) in per_step[t]}
            if skel and not is_connected(skel):
                split = (frozenset(skel), tuple(per_step[t]))
                break
        if split is None:
            return "ok", [st for st in per_step if st]          # drop idle turns
        skel_cuts.append(split)
        if verbose:
            print(f"      structure would split mid-step, cut ({len(skel_cuts)})")
    return "unknown", None


#: seconds given to the pruned model (and then to the matched-routes model) on a horizon before
#: the plain full model gets the whole limit. Measured trade-off: easy proofs take ~7s with or
#: without pruning, the pruned model proved one hard horizon (slab->tower N=32, T=11) that plain
#: could not in 600s, and on the feasible horizon the budget is pure overhead. 20s keeps the
#: easy baseline near its 56s while still giving hard proofs a chance.
PROOF_BUDGET = 20
#: the matched-routes find is the common way the final horizon is solved (N=32 slab->slab2:
#: 20.7s), so it gets its own, larger budget rather than sharing the proof budget
FAST_BUDGET = 60


def _horizon(a, b, cells, variants, M, T, spacing, time_limit, verbose, reach, nonempty,
             fast=None):
    """Three-phase solve of one horizon, each phase chosen from measurement.

    1. PROVE with time-indexed pruning under a short budget. Pruning fixes to zero every cell and
       rotation that cannot be reached from A in t steps or reach B in the T - t remaining. It
       makes no difference on easy infeasibility proofs (N=40 T=9: 7.7s vs 6.4s) but it proved
       slab->tower N=32 horizon 11 twice where the plain model could not inside 600s -- and it
       makes the FEASIBLE solve 4x slower (N=32 T=9: 56s -> 230s), so it is never used to find.
    2. FIND on the routes of one optimal matching only (column-generation flavour): the edges on
       shortest paths of that matching's pairs. A tiny model that usually finds the plan in
       seconds. Nothing it finds needs further proof -- its cost is the lower bound and the
       horizon below was already proven infeasible by the full model in phase 1 earlier.
    3. Otherwise solve the full model plain with the whole time limit.
    All three models are exact for what they claim, so the answer cannot change.
    """
    kind, steps = _try(a, b, cells, variants, M, T, spacing, min(PROOF_BUDGET, time_limit),
                       verbose, reach=reach, nonempty=nonempty)
    if kind != "unknown":
        return kind, steps
    if fast is not None:
        f_cells, f_variants = fast
        kind, steps = _try(a, b, f_cells, f_variants, M, T, spacing,
                           min(FAST_BUDGET, time_limit), verbose)
        if verbose:
            print(f"    horizon {T}: matched-routes model ({len(f_variants)} ways): {kind}")
        if kind == "ok":
            return kind, steps
    if verbose:
        print(f"    horizon {T}: solving the full model plain")
    return _try(a, b, cells, variants, M, T, spacing, time_limit, verbose)


def _matched_routes(a, b, A, B, region, dA, dB, cost, assign):
    """Cells and ways on shortest paths of ONE optimal matching -- the fast-find model."""
    r, c = assign
    edges: Set[Edge] = set()
    for i, j in zip(r, c):
        x, y = A[i], B[j]
        d = int(cost[i, j])
        if d == 0:
            continue
        dx, dy = dA[x], dB[y]
        for u, du in dx.items():
            if du + 1 > d:
                continue
            for v in _static_neighbors(u, region):
                dv = dy.get(v)
                if dv is not None and du + 1 + dv == d:
                    edges.add((u, v))
    cellset = set(a) | set(b) | {q for e in edges for q in e}
    variants: List[Variant] = []
    for (u, v) in sorted(edges):
        variants += _ways_for(u, v, cellset)
    return sorted(cellset), variants


def solve_routes(a: Set[Cell], b: Set[Cell], spacing: int = 1, slack_max: int = 6,
                 time_limit: int = 1800, compress: bool = True,
                 verbose: bool = True) -> Optional[Dict]:
    """Global minimum number of rotations by exact route restriction; then, with that count
    fixed, the fewest turns it can be done in."""
    t0 = time.time()
    A, B = sorted(a), sorted(b)
    n = len(A)

    # Distances must be exact, so the region must contain every path that could matter. A
    # trajectory in a plan of cost <= LB + slack has length <= d(x, y) + slack <= D + slack, where
    # D is the longest shortest path between any A cell and any B cell, and each rotation covers
    # at most 2 lattice hops -- so a margin of 2 (D + slack) + 2 around A u B suffices. D itself
    # is found by fixpoint: a distance measured inside a region can only be an overestimate, so
    # once the region is wide enough for the D it reports, every true shortest path is inside
    # and every distance is exact. (Bounding a single path by the whole plan's cost instead gave
    # a 319k-cell region at N=24 and spent 84 of 100 seconds on BFS.)
    def sized(margin: int):
        reg = {c for c in hop_distances(a | b, limit=margin) if c[2] >= 0}
        return reg, {x: _bfs(x, reg) for x in A}, {y: _bfs(y, reg) for y in B}

    D = 4
    while True:
        margin = 2 * D + 2
        region, dA, dB = sized(margin)
        d_all = max(dA[x].get(y, BIG) for x in A for y in B)
        if d_all >= BIG:
            D *= 2                                  # some pair not yet reachable: widen
            continue
        if 2 * d_all + 2 <= margin:
            D = d_all
            break
        D = d_all
    lb, cost, assign = _assignment(A, B, dA)
    delta = _forced_extra(cost, lb)
    fast = _matched_routes(a, b, A, B, region, dA, dB, cost, assign)
    if verbose:
        print(f"routes: N={n} lower bound {lb} rotations, longest path {D}, "
              f"region {len(region)} cells ({time.time() - t0:.1f}s)")

    found = None
    for slack in range(slack_max + 1):
        M = lb + slack
        if slack:
            region, dA, dB = sized(2 * (D + slack) + 2)
        edges = candidate_edges(A, B, region, dA, dB, cost, delta, slack)
        cellset = set(a) | set(b) | {c for e in edges for c in e}
        cells = sorted(cellset)
        variants: List[Variant] = []
        for (u, v) in sorted(edges):
            variants += _ways_for(u, v, cellset)
        t_from = {c: min(dA[x].get(c, BIG) for x in A) for c in cells}
        t_to = {c: min(dB[y].get(c, BIG) for y in B) for c in cells}
        reach = (t_from, t_to)
        # No plan can take fewer steps than its longest trajectory, and among matchings of cost
        # <= M the smallest possible longest edge is a bottleneck assignment: binary-search the
        # threshold L such that forbidding pairs farther than L still admits cost <= M.
        lo, hi = 1, int(cost[cost < BIG].max())
        while lo < hi:
            mid = (lo + hi) // 2
            capped = np.where(cost <= mid, cost, float(BIG))
            r, c_ = linear_sum_assignment(capped)
            if capped[r, c_].sum() <= M:
                hi = mid
            else:
                lo = mid + 1
        t_start = lo
        if verbose:
            print(f"  cost <= {M}: {len(edges)} rotations, {len(cells)} cells, "
                  f"{len(variants)} ways; steps >= {t_start}")
        # Find at short horizons first; the horizon M, which any plan with M moves fits in, is
        # only needed to PROVE that no plan of this cost exists. Feasibility is monotone in the
        # horizon (an idle turn is always allowed), and an infeasible horizon is a cheap proof
        # while a feasible one at a horizon larger than necessary is the expensive solve -- at
        # N=32 jumping from 8 straight to 16 cost 826s for a plan that needs 9 turns. So: double
        # while still far from feasible, then walk up one turn at a time. The first feasible
        # horizon is then also the smallest, which is what the turn objective wants anyway.
        T, last_infeasible = max(2, t_start), t_start - 1
        while True:
            T = min(T, M)
            kind, steps = _horizon(a, b, cells, variants, M, T, spacing, time_limit, verbose,
                                   reach, last_infeasible == T - 1,
                                   fast=fast if slack == 0 else None)
            if verbose:
                print(f"    horizon {T}: {kind}")
            if kind == "ok":
                found = (M, cells, variants, steps, last_infeasible)
                break
            if kind == "unknown":
                if verbose:
                    print("    solver gave up: the result would not be a proof")
                return None
            last_infeasible = T
            if T >= M:
                break                              # proven: no plan with <= M rotations
            T = min(T * 2, 8) if T < 8 else T + 1   # double, but never jump past 8
        if found:
            found = found + (reach,)
            break
    if not found:
        if verbose:
            print(f"no plan within {slack_max} rotations of the bound")
        return None

    M, cells, variants, steps, last_infeasible, reach = found
    if verbose:
        print(f"  OPTIMAL: {M} rotations (lower bound {lb}) found over {len(steps)} turns, "
              f"{time.time() - t0:.1f}s")
    if compress and len(steps) > last_infeasible + 1:
        # same rotations budget, fewest turns: only horizons not already proven infeasible
        for T in range(last_infeasible + 1, len(steps)):
            kind, st2 = _horizon(a, b, cells, variants, M, T, spacing, time_limit, False,
                                 reach, T == last_infeasible + 1)
            if kind == "ok":
                steps = st2
                break
            last_infeasible = T
        if verbose:
            print(f"  compressed to {len(steps)} turns ({time.time() - t0:.1f}s)")

    dt = time.time() - t0
    return {"n": n, "spacing": spacing, "reached": True,
            "steps_count": len(steps), "moves_count": M, "seconds": round(dt, 2),
            "A": [list(c) for c in A], "B": [list(c) for c in B],
            "steps": [[{"id": 0, "from": list(u), "to": list(v)} for (u, v) in st]
                      for st in steps],
            "turns_used": len(steps), "moves_lower_bound": lb,
            "proven_move_optimal": True, "solver": "routes"}


def solve_turns(a: Set[Cell], b: Set[Cell], spacing: int = 1, t_max: int = 40,
                time_limit: int = 1800, verbose: bool = True) -> Optional[Dict]:
    """Absolute minimum number of turns, then the fewest rotations for that many turns.

    Exact, by a different restriction argument from `solve_routes`: in a plan with T turns a
    catom rotates at most once per turn, so every trajectory a -> b has length <= T, and a
    rotation (u, v) can only be used if  d(a, u) + 1 + d(v, b) <= T  for some a in A, b in B.
    Restricting the model to those rotations (and the cells they touch plus A and B) excludes no
    T-turn plan, so an infeasible horizon is a proof and the first feasible one is the minimum.
    Within that horizon the objective minimises rotations, giving the lexicographic optimum.
    """
    t0 = time.time()
    A, B = sorted(a), sorted(b)
    n = len(A)
    for T in range(1, t_max + 1):
        # a path of <= T rotations from A stays within 2T lattice hops, so this region makes
        # every distance that matters exact
        region = {c for c in hop_distances(a | b, limit=2 * T + 2) if c[2] >= 0}
        dA = {x: _bfs(x, region) for x in A}
        dB = {y: _bfs(y, region) for y in B}
        near_a = {u: min(dA[x].get(u, BIG) for x in A) for u in region}
        near_b = {v: min(dB[y].get(v, BIG) for y in B) for v in region}
        edges = {(u, v) for u in region if near_a[u] + 1 <= T
                 for v in _static_neighbors(u, region) if near_a[u] + 1 + near_b[v] <= T}
        cellset = set(a) | set(b) | {c for e in edges for c in e}
        cells = sorted(cellset)
        variants: List[Variant] = []
        for (u, v) in sorted(edges):
            variants += _ways_for(u, v, cellset)
        if verbose:
            print(f"  {T} turn(s): {len(edges)} rotations, {len(cells)} cells, "
                  f"{len(variants)} ways")
        kind, steps = _try(a, b, cells, variants, 0, T, spacing, time_limit, verbose)
        if verbose:
            print(f"    {kind}")
        if kind == "unknown":
            if verbose:
                print("    solver gave up: the result would not be a proof")
            return None
        if kind == "ok":
            total = sum(len(st) for st in steps)
            dt = time.time() - t0
            if verbose:
                print(f"  OPTIMAL: {T} turn(s) is the minimum; fewest rotations in {T} turns: "
                      f"{total} ({dt:.1f}s)")
            return {"n": n, "spacing": spacing, "reached": True,
                    "steps_count": len(steps), "moves_count": total, "seconds": round(dt, 2),
                    "A": [list(c) for c in A], "B": [list(c) for c in B],
                    "steps": [[{"id": 0, "from": list(u), "to": list(v)} for (u, v) in st]
                              for st in steps],
                    "turns_used": len(steps), "optimal_turns": T, "proven_minimum": True,
                    "proven_turn_optimal": True, "solver": "routes-turns"}
    if verbose:
        print(f"no plan within {t_max} turns")
    return None


def main() -> None:
    ap = argparse.ArgumentParser(description="Exact minimum-rotation morphing by route restriction")
    ap.add_argument("--a", default="slab")
    ap.add_argument("--b", default="slab2")
    ap.add_argument("--n", type=int, default=12)
    ap.add_argument("--spacing", type=int, default=1)
    ap.add_argument("--slack-max", type=int, default=6)
    ap.add_argument("--time-limit", type=int, default=1800)
    ap.add_argument("--out", default=None)
    ap.add_argument("--objective", choices=["rotations", "turns"], default="rotations",
                    help="fewest total rotations, then fewest steps (default); or the reverse")
    args = ap.parse_args()
    A, B = shapes.make(args.a, args.n), shapes.make(args.b, args.n)
    print(f"route-restricted exact morph {args.a} -> {args.b}, N={args.n}, "
          f"objective={args.objective}")
    if args.objective == "turns":
        p = solve_turns(A, B, spacing=args.spacing, time_limit=args.time_limit)
    else:
        p = solve_routes(A, B, spacing=args.spacing, slack_max=args.slack_max,
                         time_limit=args.time_limit)
    if p:
        verify_rotations(p)
        if args.out:
            with open(args.out, "w", encoding="utf-8") as f:
                json.dump(p, f)
            print(f"  wrote {args.out}")


if __name__ == "__main__":
    main()
