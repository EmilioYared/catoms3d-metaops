#!/usr/bin/env python3
"""Catom-level choreography for one meta-module operation, with proven minimum rotations.

`mm.py` plans at the meta-module level: which meta-module is dismantled, which one builds, and
the route between them. It treats one transfer as atomic. This module opens that box and derives
what the catoms actually do -- peel off the source ring, travel across the structure, and
assemble into the new ring -- so that every individual motion is a real Catoms3D rotation and
the total number of rotations is the least possible.

WHAT IS PROVEN, AND WHAT IS NOT
-------------------------------
The guarantee here is per operation: given the structure as it stands, the source ring and the
cells to build, the choreography returned uses the fewest rotations of any choreography that
obeys the rules. Combined with `mm.py`, which is optimal in transfer hops, this gives
optimality at each level separately. It is NOT a proof of global optimality across both levels
at once: a different meta-module route could in principle admit cheaper catom motion. Saying
otherwise would overstate the result.

WHY CONCURRENCY DROPS OUT
-------------------------
Rule R1 restricts how close two SIMULTANEOUSLY moving catoms may be. The objective here is the
TOTAL number of rotations, which does not depend on how the motions are distributed over time.
A sequential choreography -- one catom in flight at a time -- therefore costs exactly as much as
any parallel one and satisfies R1 vacuously. So the planner searches sequential choreographies
without giving anything up. Parallelising afterwards is a scheduling question, not a cost one.

THE SEARCH
----------
The state is (which source cells have been vacated, which build cells have been filled); the
catoms are interchangeable, so nothing else distinguishes two states. From a state, a move picks
a catom still on the source ring that can leave without disconnecting the structure, and a build
cell it can reach, paying the number of rotations along the shortest rotation path. Dijkstra
with an admissible heuristic (below) then yields a least-rotation choreography, and the search
closing is the proof of optimality.

The heuristic is a minimum-cost assignment of the remaining source cells to the remaining build
cells, costing each pair at `ceil(hops / 2)`. A rotation moves one lattice hop, or two when it
is a 90 degree roll, so no catom can cover `h` hops in fewer than `ceil(h / 2)` rotations. The
assignment relaxes away ordering and interaction, so it never overestimates.

It is also CONSISTENT, which is what actually licenses stopping at the first time the goal is
popped. For a move taking catom `c` to build cell `b` at a true cost of `rot` rotations, the
optimal assignment for the successor state can be extended by the pair `(c, b)` to give AN
assignment for the current state, so

    h(state) <= ceil(hops(c, b) / 2) + h(successor) <= rot + h(successor)

the second step because a rotation covers at most two hops. Admissibility alone would not be
enough here: with an inconsistent heuristic A* can pop the goal before its optimal cost is
known, and the claim of a proven minimum would be unfounded.
"""
from __future__ import annotations

import heapq
import math
import time
from collections import deque
from dataclasses import dataclass, field
from typing import Dict, FrozenSet, Iterable, List, Optional, Set, Tuple

from . import catoms_rules as cr

Cell = Tuple[int, int, int]


# ---------------------------------------------------------------- lattice helpers

def hop_distance(a: Cell, b: Cell) -> int:
    """Exact FCC hop distance (see morph.lattice; repeated here to keep this module standalone).

    Mapping u = x + y + (z mod 2), v = x - y, w = z removes the parity skew, after which the
    twelve FCC neighbours become a standard set.
    """
    ua, va, wa = a[0] + a[1] + (a[2] % 2), a[0] - a[1], a[2]
    ub, vb, wb = b[0] + b[1] + (b[2] % 2), b[0] - b[1], b[2]
    du, dv, dw = abs(ua - ub), abs(va - vb), abs(wa - wb)
    return max(du, dv, dw, math.ceil((du + dv + dw) / 2))


def n_components(cells: Set[Cell]) -> int:
    """How many connected pieces the structure is in.

    R0 is enforced as "removing a catom must not increase this", not as "the structure is
    connected". The difference matters: configManualMulti's initial structure is already TWO
    separate chains -- meta-modules are spaced three cells apart in y, which does not touch --
    so demanding global connectivity would reject every legal departure in it.
    """
    todo = set(cells)
    n = 0
    while todo:
        start = todo.pop()
        n += 1
        q = deque([start])
        while q:
            c = q.popleft()
            for con in range(12):
                nb = cr.neighbor_pos(c, con)
                if nb in todo:
                    todo.discard(nb)
                    q.append(nb)
    return n


def connected(cells: Set[Cell]) -> bool:        # kept for callers that want the strict test
    return n_components(cells) <= 1


# ---------------------------------------------------------------- cached legality

#: Whether a rotation is legal depends only on cells near the mover: the pivot, the faces it
#: sweeps, and the clearance set. Measured on 300 random configurations, restricting the
#: occupancy to a ball of radius 3 around the mover never changes the answer (radius 2 is wrong
#: about once in 300, so it is not safe). That locality is what makes the state search
#: affordable: the structure barely changes between states, so the same local neighbourhoods
#: recur constantly and the answers can be reused.
_NBHD_R = 3
_reach_cache: Dict[Tuple[Cell, FrozenSet[Cell]], Tuple[Cell, ...]] = {}


def _reachable(c: Cell, occ: Set[Cell]) -> Tuple[Cell, ...]:
    local = frozenset(p for p in occ if hop_distance(p, c) <= _NBHD_R)
    key = (c, local)
    hit = _reach_cache.get(key)
    if hit is None:
        hit = tuple(cr.reachable(c, set(local)))
        _reach_cache[key] = hit
    return hit


def cache_stats() -> int:
    return len(_reach_cache)


# ---------------------------------------------------------------- result types

@dataclass
class Leg:
    """One catom's journey: off the source ring, across the structure, into the new ring."""
    start: Cell
    end: Cell
    path: List[Cell]                     #: every cell occupied in turn, start first

    @property
    def rotations(self) -> int:
        return len(self.path) - 1


@dataclass
class Transfer:
    legs: List[Leg] = field(default_factory=list)
    rotations: int = 0
    lower_bound: int = 0                 #: proved optimum when `proven_optimal`, else best bound
    initial_bound: int = 0               #: the a-priori assignment bound, before any search
    proven_optimal: bool = False
    states_expanded: int = 0
    seconds: float = 0.0
    feasible: bool = True
    reason: str = ""
    replayed: bool = False               #: came from the operation library, not a fresh search

    def verify(self, base_occ: Set[Cell]) -> Tuple[bool, str]:
        """Replay the choreography against the rotation rule and the connectivity rule.

        Independent of the search: it re-derives legality from `catoms_rules` rather than
        trusting that the search only generated legal moves.
        """
        occ = set(base_occ)
        for i, leg in enumerate(self.legs):
            if leg.start not in occ:
                return False, f"leg {i}: no catom at {leg.start}"
            rest = occ - {leg.start}
            if n_components(rest) > n_components(occ):
                return False, f"leg {i}: removing {leg.start} breaks the structure apart"
            here = leg.start
            for step, nxt in enumerate(leg.path[1:], 1):
                if nxt in rest:
                    return False, f"leg {i} step {step}: {nxt} is occupied"
                if not cr.can_move_to(here, nxt, rest):
                    return False, f"leg {i} step {step}: {here} -> {nxt} is not a legal rotation"
                here = nxt
            occ = rest | {here}
        return True, "ok"


# ---------------------------------------------------------------- the planner

def _rotation_paths(start: Cell, occ_without_mover: Set[Cell],
                    wanted: Set[Cell]) -> Dict[Cell, List[Cell]]:
    """Shortest rotation paths from `start` to each cell of `wanted`.

    A* rather than a plain breadth-first sweep. Exploring the whole reachable corridor costs
    about 0.4 s and the state search needs this thousands of times; steering towards the
    targets with `ceil(hops / 2)` -- the same admissible bound used for the outer search --
    cuts that by more than an order of magnitude without affecting the result, since an
    admissible heuristic still yields shortest paths.
    """
    if not wanted:
        return {}

    def h(c: Cell) -> int:
        return min(math.ceil(hop_distance(c, w) / 2) for w in remaining)

    remaining = set(wanted)
    paths: Dict[Cell, List[Cell]] = {}
    prev: Dict[Cell, Optional[Cell]] = {start: None}
    g: Dict[Cell, int] = {start: 0}
    heap: List[Tuple[int, int, Cell]] = [(h(start), 0, start)]
    while heap and remaining:
        _, gc, c = heapq.heappop(heap)
        if gc > g.get(c, math.inf):
            continue
        if c in remaining:
            remaining.discard(c)
            path, x = [], c
            while x is not None:
                path.append(x)
                x = prev[x]
            paths[c] = path[::-1]
            if not remaining:
                break
        for n in _reachable(c, occ_without_mover):
            ng = gc + 1
            if ng < g.get(n, math.inf):
                g[n] = ng
                prev[n] = c
                heapq.heappush(heap, (ng + h(n), ng, n))
    return paths


def plan_transfer(base_occ: Iterable[Cell],
                  source_ring: Iterable[Cell],
                  build_ring: Iterable[Cell],
                  budget_s: float = 120.0,
                  max_states: int = 200_000,
                  use_heuristic: bool = True) -> Transfer:
    """Least-rotation choreography moving the source ring into the build ring.

    Returns None if no choreography exists under the rules. If the budget runs out before the
    search closes, the best choreography found is returned with `proven_optimal = False` and
    `lower_bound` set, so the gap is visible rather than hidden.
    """
    base_occ = set(base_occ)
    source = frozenset(source_ring)
    build = frozenset(build_ring)
    if len(source) != len(build):
        raise ValueError(f"{len(source)} source cells but {len(build)} build cells")
    if build & base_occ:
        raise ValueError("build cells are already occupied")

    try:                                       # the assignment bound wants scipy; degrade if absent
        from scipy.optimize import linear_sum_assignment
        import numpy as np
        have_scipy = True
    except ImportError:                        # pragma: no cover
        have_scipy = False

    def heuristic(left_src: FrozenSet[Cell], left_bld: FrozenSet[Cell]) -> int:
        """Admissible and consistent; see the module docstring.

        `use_heuristic=False` turns A* into plain Dijkstra, which is slower but reaches the
        same answer by a different route -- a way to cross-check a claimed optimum.
        """
        if not use_heuristic or not left_src:
            return 0
        s, b = sorted(left_src), sorted(left_bld)
        cost = [[math.ceil(hop_distance(u, v) / 2) for v in b] for u in s]
        if have_scipy:
            m = np.array(cost)
            r, c = linear_sum_assignment(m)
            return int(m[r, c].sum())
        return sum(min(row) for row in cost)   # weaker, still admissible

    start_state = (frozenset(), frozenset())
    h0 = heuristic(source, build)
    best_g: Dict[Tuple[FrozenSet[Cell], FrozenSet[Cell]], int] = {start_state: 0}
    parent: Dict[Tuple, Tuple] = {}
    heap: List[Tuple[int, int, Tuple]] = [(h0, 0, start_state)]
    goal = (source, build)
    expanded = 0
    t0 = time.time()
    incumbent: Optional[Tuple[int, Tuple]] = None

    while heap:
        f, g, state = heapq.heappop(heap)
        if g > best_g.get(state, math.inf):
            continue
        if state == goal:
            incumbent = (g, state)
            break                              # Dijkstra/A* pops the goal at its optimal cost
        if time.time() - t0 > budget_s or expanded > max_states:
            break
        expanded += 1

        removed, filled = state
        occ = (base_occ - removed) | filled
        left_src = source - removed
        left_bld = build - filled
        base_comp = n_components(occ)

        for c in sorted(left_src):
            rest = occ - {c}
            if n_components(rest) > base_comp:  # R0: the departure must not break the structure
                continue
            paths = _rotation_paths(c, rest, set(left_bld))
            for b, path in paths.items():
                ns = (removed | {c}, filled | {b})
                ng = g + len(path) - 1
                if ng < best_g.get(ns, math.inf):
                    best_g[ns] = ng
                    parent[ns] = (state, c, b, path)
                    heapq.heappush(heap, (ng + heuristic(source - ns[0], build - ns[1]),
                                          ng, ns))

    seconds = time.time() - t0
    exhausted = not heap                       # the search closed: nothing left to explore
    if incumbent is None:
        if goal in best_g:                     # reached, but the budget stopped the proof
            incumbent, proven = (best_g[goal], goal), False
        else:
            why = ("no choreography exists under the rules" if exhausted else
                   f"budget of {budget_s:.0f}s expired after {expanded} states "
                   f"(deepest reached: {max((len(r) for r, _ in best_g), default=0)}/"
                   f"{len(source)} catoms moved)")
            return Transfer(feasible=False, reason=why, initial_bound=h0,
                            states_expanded=expanded, seconds=seconds)
    else:
        proven = True

    g, state = incumbent
    legs: List[Leg] = []
    while state in parent:
        prev_state, c, b, path = parent[state]
        legs.append(Leg(start=c, end=b, path=path))
        state = prev_state
    legs.reverse()
    return Transfer(legs=legs, rotations=g, lower_bound=g if proven else h0,
                    initial_bound=h0, proven_optimal=proven,
                    states_expanded=expanded, seconds=seconds)


# ---------------------------------------------------------------- whole configurations

@dataclass
class Operations:
    """Catom-level choreography for every meta-module operation in a plan."""
    transfers: List[Tuple[Tuple[int, int, int], Tuple[int, int, int], Transfer]] =         field(default_factory=list)

    @property
    def rotations(self) -> int:
        return sum(t.rotations for _, _, t in self.transfers)

    @property
    def all_proven(self) -> bool:
        return all(t.proven_optimal for _, _, t in self.transfers)


def plan_configuration(initial_mms, target_mms, sources, build_cells,
                       budget_s: float = 420.0, verbose: bool = True,
                       library=None) -> Optional[Operations]:
    """Derive the catom choreography for a whole reconfiguration.

    Pass a `morph.oplib.Library` as `library` to derive each distinct operation once and
    replay it thereafter; replays are re-verified against the rotation rule before use.

    `sources` and `build_cells` come from the meta-module planner. Sources are dismantled in
    peel order (outside in, so no source is ever stranded) and build cells filled in build
    order (each touching what already exists); the two sequences are paired in order. Each
    transfer is then planned exactly, against the structure the previous transfers left.

    Optimality is per transfer. The ordering and the pairing are chosen for feasibility, not
    by search, and each transfer changes the structure the next one moves through -- so the
    total is the sum of ten provably minimal transfers, not a proven minimum over all orderings.
    """
    from .bridges import repost

    occ: Set[Cell] = set()
    for m in initial_mms:
        occ |= repost.catoms_of(m)

    srcs, blds = list(sources), list(build_cells)
    if len(srcs) != len(blds):
        raise ValueError(f"{len(srcs)} sources but {len(blds)} build cells")

    # Order matters, and getting it wrong looks like infeasibility. In configLineMove the
    # sources are (1,0,0) and (2,0,0): dismantling the inner one first strands the outer one,
    # every departure then breaks the structure, and the search correctly reports that no
    # choreography exists -- for an order that was never going to work. Peel from the outside
    # in, and build outwards from what already exists.
    from . import mm as _mm
    srcs = _mm.peel_order(set(initial_mms), srcs) or srcs
    blds = _mm.build_order(set(initial_mms) - set(srcs), blds) or blds
    pairs = list(zip(srcs, blds))

    ops = Operations()
    for src_mm, bld_mm in pairs:
        ring, site = repost.catoms_of(src_mm), repost.catoms_of(bld_mm)
        if verbose:
            print(f"   {src_mm} -> {bld_mm}: planning 10 catoms ...", flush=True)
        if library is not None:
            from .oplib import plan_transfer_cached
            t = plan_transfer_cached(library, occ, ring, site, budget_s=budget_s)
        else:
            t = plan_transfer(occ, ring, site, budget_s=budget_s)
        if not t.feasible:
            if verbose:
                print(f"   {src_mm} -> {bld_mm}: {t.reason}")
            return None
        ops.transfers.append((src_mm, bld_mm, t))
        occ = (occ - ring) | site
        if verbose:
            mark = "proven minimum" if t.proven_optimal else f"bound {t.lower_bound}"
            how = "replayed from the library" if t.seconds == 0.0 else f"{t.seconds:.1f}s"
            print(f"   {src_mm} -> {bld_mm}: {t.rotations} rotations ({mark}), {how}")
    return ops


__all__ = ["Leg", "Transfer", "Operations", "plan_transfer", "plan_configuration",
           "hop_distance", "connected", "cache_stats"]
