"""EXACT global ILP: morph shape A into shape B in the fewest possible turns.

One time-expanded integer program covering all T steps at once -- not a greedy loop. Because it is
exact, it finds a plan whenever one exists within the horizon, and by searching T upward (iterative
deepening) the first feasible T IS the provably minimum number of turns. The only limit is compute.

Every move in the model is a rotation VisibleSim will actually perform. That is not a geometric
approximation: `catoms_rules` reimplements `Catoms3DMotionEngine::canMoveTo` exactly (verified
against the simulator on 7422 modules / 23156 reachable positions with zero disagreements), and
`move_variants` factors it into the form an ILP can carry -- a disjunction over ways to do the
rotation, each of which needs one pivot occupied and a handful of cells empty.

Decision variables
    x[c,t]    in {0,1}   cell c is occupied at time t                    (t = 0..T)
    mv[u,v,t] in {0,1}   a module rotates u -> v during step t           (t = 0..T-1)
    y[k,t]    in [0,1]   way k of that rotation is available at time t   (continuous on purpose:
                         its bounds already force it to 0/1 whenever x is integral, so exactness
                         costs no extra integer variables)

Constraints (all linear)
    x[c,0] = 1 iff c in A ;  x[c,T] = 1 iff c in B                       boundary
    sum_c x[c,t] = N                                                     modules are conserved
    x[c,t+1] = x[c,t] + sum_in mv - sum_out mv                           transition
    sum_out mv <= x[c,t] ;  sum_in mv <= 1 - x[c,t]                      leave full, enter empty
    mv[u,v,t] <= sum_k y[k,t]                                            R3 some way must work
    y[k,t] <= x[p_k,t] - (moves leaving p_k)                             its pivot stays put
    y[k,t] <= 1 - x[c,t] - (moves into c)   each cell it needs clear must stay clear
                                            for the whole step, not just at the start
    sum_in mv[.,c,t] + x[c+d,t] + x[c-d,t] <= 2                          R2 tight space
    (traffic in the ball of radius `spacing` around u,v) <= 2                R1 spacing --
        the move's own departure and arrival are the only two allowed, so no other mover may
        start or land within `spacing` of either end
    R0 connectivity by lazy no-good cuts: solve, then forbid any intermediate configuration that
    turns out disconnected, and any combination of departures that would split the modules left
    standing while the movers are detached. Each cut removes only infeasible points: still exact.

Objective
    fewest moves for the given T (T itself is minimised by the outer search).

CLI:
    python -m morph.exact --a slab --b slab2 --n 8 --spacing 1 --tmax 8 --out plan.json
"""
from __future__ import annotations

import argparse
import gc
import json
import os
import time
from collections import defaultdict
from functools import lru_cache
from typing import Dict, List, Optional, Sequence, Set, Tuple

import pulp

from .catoms_rules import REL_REACHABLE, can_move_to, move_variants
from .lattice import (Cell, antipodal_pairs, hop_distances, is_connected, neighbors)
from . import shapes

BIG_T = 10 ** 6
Move = Tuple[Cell, Cell]
#: one way of performing a rotation: (u, v, pivot, cells that must be empty)
Variant = Tuple[Cell, Cell, Cell, frozenset]


def _components(cells: Set[Cell]) -> List[Set[Cell]]:
    """The connected pieces of a configuration (lattice.components only counts them)."""
    todo = set(cells)
    out: List[Set[Cell]] = []
    while todo:
        seed = todo.pop()
        comp = {seed}
        stack = [seed]
        while stack:
            c = stack.pop()
            for n in neighbors(c):
                if n in todo:
                    todo.discard(n)
                    comp.add(n)
                    stack.append(n)
        out.append(comp)
    return out


def workspace(a: Set[Cell], b: Set[Cell], margin: int = 1, floor_z: int = 0) -> List[Cell]:
    """Cells the modules may ever occupy: A u B grown by `margin` hops, at or above the floor."""
    return sorted(c for c in hop_distances(a | b, limit=margin) if c[2] >= floor_z)


def rotation_variants(cells: Sequence[Cell], max_ways: int = 0) -> List[Variant]:
    """Every way any module could rotate within `cells`, as (u, v, pivot, must-be-empty).

    Cells outside the workspace are dropped from the clearance sets: no module ever occupies them,
    so they are permanently empty and would only bloat the model. After that restriction some ways
    become identical or strictly harder than another way with the same pivot, and those are pruned
    -- legality is a disjunction, so dropping a dominated term changes nothing.

    `max_ways` keeps only that many ways per rotation, preferring the ones needing least clear
    space. This is SOUND but not complete: every move the planner emits is still a rotation
    VisibleSim will perform, but a rotation whose only remaining way is unavailable is now
    invisible, so a horizon may look infeasible when it is not. Use it only where a feasible plan
    is still provably optimal for another reason -- e.g. the horizon below was proven infeasible
    by the full model. It exists because the way-clearance constraints are by far the largest
    family, so trimming them is the strongest lever on solve time.
    """
    cs = set(cells)
    out: List[Variant] = []
    for u in cells:
        for d in REL_REACHABLE:
            v = (u[0] + d[0], u[1] + d[1], u[2] + d[2])
            if v not in cs:
                continue
            ways: List[Tuple[Cell, frozenset]] = []
            for p, need in move_variants(u, v):
                if p not in cs:
                    continue
                ways.append((p, frozenset(c for c in need if c in cs)))
            keep: List[Tuple[Cell, frozenset]] = []
            for i, (p, need) in enumerate(ways):
                if any(q == p and (n2 < need or (n2 == need and j < i))
                       for j, (q, n2) in enumerate(ways) if j != i):
                    continue                       # dominated by another way with the same pivot
                keep.append((p, need))
            if max_ways:
                keep.sort(key=lambda pn: len(pn[1]))
                keep = keep[:max_ways]
            out += [(u, v, p, need) for p, need in keep]
    return out


@lru_cache(maxsize=None)
def _ball(u: Cell, v: Cell, spacing: int) -> Tuple[Cell, ...]:
    """Cells within `spacing` hops of either end of a move (pure geometry, so worth caching)."""
    return tuple(hop_distances([u, v], limit=spacing))


def moves_lower_bound(a: Set[Cell], b: Set[Cell], cells: Sequence[Cell]) -> int:
    """A provable lower bound on the total number of rotations, computable in polynomial time.

    Drop every occupancy-dependent rule and keep only geometry: a module can rotate along any edge
    of the static rotation graph (all 18 landings per cell). Then the cheapest way to turn A into B
    is to transport the modules that must leave A\B to the cells of B\A along shortest paths,
    which is an assignment problem. Every real plan is a feasible point of this relaxation, so its
    total moves can only be higher -- and a plan that reaches this bound is optimal on the spot,
    which is what lets the solver stop without proving anything about longer horizons.
    """
    from scipy.optimize import linear_sum_assignment
    from collections import deque
    cs = set(cells)
    srcs = sorted(a - b)
    dsts = sorted(b - a)
    if not srcs:
        return 0
    adj: Dict[Cell, List[Cell]] = defaultdict(list)
    for u in cells:
        for d in REL_REACHABLE:
            v = (u[0] + d[0], u[1] + d[1], u[2] + d[2])
            if v in cs and move_variants(u, v):
                adj[u].append(v)
    big = 10 ** 6
    cost = []
    for s0 in srcs:
        dist = {s0: 0}
        q = deque([s0])
        while q:
            u = q.popleft()
            for v in adj[u]:
                if v not in dist:
                    dist[v] = dist[u] + 1
                    q.append(v)
        cost.append([dist.get(t, big) for t in dsts])
    import numpy as np
    r, c = linear_sum_assignment(np.array(cost))
    return int(sum(cost[i][j] for i, j in zip(r, c)))


def _build(a: Set[Cell], b: Set[Cell], cells: Sequence[Cell], variants: Sequence[Variant],
           T: int, spacing: int, forbidden: Sequence[Set[Cell]],
           skeleton_cuts: Sequence[Tuple[frozenset, tuple]] = (), tight: bool = True):
    """Assemble the time-expanded ILP for a fixed horizon T."""
    n = len(a)
    cellset = set(cells)
    prob = pulp.LpProblem("morph_exact", pulp.LpMinimize)
    x = {(c, t): pulp.LpVariable(f"x_{c[0]}_{c[1]}_{c[2]}_{t}", cat="Binary")
         for c in cells for t in range(T + 1)}

    moves = sorted({(u, v) for (u, v, _, _) in variants})
    mid = {uv: i for i, uv in enumerate(moves)}
    mv = {(uv, t): pulp.LpVariable(f"m_{mid[uv]}_{t}", cat="Binary")
          for uv in moves for t in range(T)}
    y = {(k, t): pulp.LpVariable(f"y_{k}_{t}", lowBound=0, upBound=1)
         for k in range(len(variants)) for t in range(T)}

    out_of: Dict[Tuple[Cell, int], list] = defaultdict(list)
    into: Dict[Tuple[Cell, int], list] = defaultdict(list)
    for (u, v) in moves:
        for t in range(T):
            out_of[(u, t)].append(mv[((u, v), t)])
            into[(v, t)].append(mv[((u, v), t)])
    ways_of: Dict[Move, List[int]] = defaultdict(list)
    for k, (u, v, _, _) in enumerate(variants):
        ways_of[(u, v)].append(k)
    # These two sums appear in the transition, the flow bounds, R1, R2 and R3. Building them once
    # instead of re-summing at every use is what keeps model construction affordable at N>=20 --
    # PuLP allocates a Python object per term, so the redundancy dominated both time and memory.
    outs = {(c, t): pulp.lpSum(out_of[(c, t)]) for c in cells for t in range(T)}
    ins = {(c, t): pulp.lpSum(into[(c, t)]) for c in cells for t in range(T)}

    prob += pulp.lpSum(mv.values())

    for c in cells:
        prob += x[(c, 0)] == (1 if c in a else 0)
        prob += x[(c, T)] == (1 if c in b else 0)
    for t in range(T + 1):
        prob += pulp.lpSum(x[(c, t)] for c in cells) == n

    for t in range(T):
        for c in cells:
            prob += x[(c, t + 1)] == x[(c, t)] + ins[(c, t)] - outs[(c, t)]
            prob += outs[(c, t)] <= x[(c, t)]
            prob += ins[(c, t)] <= 1 - x[(c, t)]
            # R2 tight space: cannot enter c if two opposite neighbours are occupied
            if tight and into[(c, t)]:
                for (p, q) in antipodal_pairs(c):
                    tp = x[(p, t)] if (p, t) in x else 0
                    tq = x[(q, t)] if (q, t) in x else 0
                    prob += ins[(c, t)] + tp + tq <= 2

        # R3: the move must be a real rotation -- at least one way of doing it must be available
        for uv in moves:
            prob += mv[(uv, t)] <= pulp.lpSum(y[(k, t)] for k in ways_of[uv])
        for k, (u, v, p, need) in enumerate(variants):
            # the pivot must be occupied and must not itself move this step
            prob += y[(k, t)] <= x[(p, t)] - outs[(p, t)]
            for c in need:
                if c != v:                          # v is already forced empty by the flow rules
                    # the cell must be empty when the step begins AND must not be moved into
                    # during it: a module rotating elsewhere this step would otherwise arrive in
                    # the middle of this one's swept path. (Only the module's own arrival at v is
                    # allowed, which is why v is excluded.)
                    prob += y[(k, t)] <= 1 - x[(c, t)] - ins[(c, t)]

        # R1 spacing: two catoms moving at the same time must stay strictly more than `spacing`
        # hops apart, counting BOTH where they start and where they land. One constraint per pair
        # of moves would be quadratic, so instead each move gets a single constraint: nothing else
        # may depart from or arrive in the ball of radius `spacing` drawn around its own start and
        # landing cells. The move's own departure and arrival account for exactly 2 of that
        # traffic, so capping the total at 2 says precisely "no other mover comes within
        # `spacing`". (The previous version constrained only the source cells and leaned on every
        # move being one hop -- which the 90-degree rolls, landing two hops away, broke.)
        for (u, v) in moves:
            traffic = []
            for c in _ball(u, v, spacing):
                if c in cellset:
                    traffic += out_of[(c, t)] + into[(c, t)]
            if len(traffic) <= 2:
                continue
            prob += pulp.lpSum(traffic) <= 2 + len(traffic) * (1 - mv[((u, v), t)])

    # R0: forbid every configuration already proven disconnected (lazy no-good cuts)
    known = set(cells)
    for (u, v, sep) in forbidden:
        if u not in known or v not in known:
            continue
        inside = [c for c in sep if c in known]
        for t in range(T + 1):
            prob += x[(u, t)] + x[(v, t)] - pulp.lpSum(x[(c, t)] for c in inside) <= 1
    # R0 during a step: the modules that stay put must still hold together while the movers are
    # detached. Whether they do depends on the configuration AND on which modules leave, so it is
    # cut lazily too: forbid that combination of stationary cells and departures, at any time.
    for skel, mvs in skeleton_cuts:
        inside = [c for c in skel if c in known]
        pres = [uv for uv in mvs if uv in set(moves)]
        for t in range(T):
            terms = ([x[(c, t)] for c in inside] + [mv[(uv, t)] for uv in pres])
            if terms:
                prob += pulp.lpSum(terms) <= len(terms) - 1

    return prob, x, mv, moves



# --------------------------------------------------------------------------------------------
# scipy/HiGHS backend
#
# PuLP builds a Python object per constraint and per term, which at N=24 (about 33k variables and
# 132k constraints) exhausted memory before HiGHS even saw the model. The constraints here are all
# small and regular, so assembling the sparse matrix directly costs a few megabytes instead, and
# hands the identical problem to the same solver.
# --------------------------------------------------------------------------------------------

def _solve_horizon(a: Set[Cell], b: Set[Cell], cells: Sequence[Cell],
                   variants: Sequence[Variant], T: int, spacing: int,
                   forbidden: Sequence[Tuple[Cell, Cell, frozenset]],
                   skeleton_cuts: Sequence[Tuple[frozenset, tuple]],
                   tight: bool, time_limit: int, objective: str = "moves",
                   node_limit: int = 0, gap: float = 0.0, flow: bool = True,
                   root: Optional[Cell] = None, max_moves: int = 0,
                   reach: Optional[Tuple[Dict[Cell, int], Dict[Cell, int]]] = None,
                   nonempty: bool = False):
    """Solve one horizon.

    Returns ("ok", configs, per_step_moves, moves), ("infeasible", ...) when the horizon is
    provably too short, or ("unknown", ...) when a time or node limit stopped the search first --
    a distinction that matters, because only a PROVEN infeasibility justifies moving on to T+1
    while still calling the eventual answer the minimum number of turns.

    It is the branch-and-bound tree, not the model, that exhausts memory on a hard horizon (the
    model is ~10 MB at N=24). Dropping the objective entirely does NOT help -- measured, it is
    slower, because without it HiGHS loses the bound that prunes the tree. `gap` is the lever that
    works: keep minimising moves, but stop once the incumbent is within that relative gap. Turn
    count -- the thing actually being optimised -- is unaffected, since it comes from the
    deepening search, and an infeasibility verdict is independent of the gap.
    """
    import numpy as np
    from scipy import sparse
    from scipy.optimize import Bounds, LinearConstraint, milp

    n = len(a)
    cellset = set(cells)
    ci = {c: i for i, c in enumerate(cells)}
    moves = sorted({(u, v) for (u, v, _, _) in variants})
    mi = {uv: i for i, uv in enumerate(moves)}
    nC, nM, nW = len(cells), len(moves), len(variants)
    NX, NMV, NY = nC * (T + 1), nM * T, nW * T
    NACT = nC * T                           # per-cell move activity, for R1
    # R0 as a single-commodity flow: one unit is delivered to every occupied cell from a chosen
    # root, and flow may only pass through occupied cells, so a configuration is feasible exactly
    # when it is connected. Cutting disconnected solutions lazily instead needed an unbounded
    # number of rounds -- even as separator inequalities -- because there are combinatorially many
    # of them; this settles connectivity inside a single solve.
    # Choosing the root with binary variables costs one binary per cell per step, which enlarges
    # the branch-and-bound tree badly. Pinning one module in place instead removes all of them.
    # That RESTRICTS the search, so a plan found this way is valid but not automatically optimal --
    # except that the horizon below it was already proven infeasible by the unrestricted model, so
    # a feasible plan here is still minimum-turn.
    edges = ([(u, v) for u in cells for v in neighbors(u) if v in cellset] if flow else [])
    ei = {e: i for i, e in enumerate(edges)}
    NF = len(edges) * (T + 1)
    NR = (nC * (T + 1)) if (flow and root is None) else 0
    total = NX + NMV + NY + NACT + NF + NR

    def X(c, t):
        return ci[c] * (T + 1) + t

    def MV(i, t):
        return NX + i * T + t

    def Y(k, t):
        return NX + NMV + k * T + t

    def ACT(c, t):
        """Departures plus arrivals at cell c during step t (aggregated so R1 stays sparse)."""
        return NX + NMV + NY + ci[c] * T + t

    def F(e, t):
        return NX + NMV + NY + NACT + ei[e] * (T + 1) + t

    def R(c, t):
        return NX + NMV + NY + NACT + NF + ci[c] * (T + 1) + t

    out_idx: Dict[Cell, List[int]] = defaultdict(list)
    in_idx: Dict[Cell, List[int]] = defaultdict(list)
    for i, (u, v) in enumerate(moves):
        out_idx[u].append(i)
        in_idx[v].append(i)
    ways_of: Dict[Move, List[int]] = defaultdict(list)
    for k, (u, v, _, _) in enumerate(variants):
        ways_of[(u, v)].append(k)

    lb = np.zeros(total)
    ub = np.ones(total)
    ub[NX + NMV + NY:NX + NMV + NY + NACT] = 2.0   # one departure and one arrival per cell
    integrality = np.zeros(total)
    integrality[:NX + NMV] = 1                      # y stays continuous: its bounds already
    if flow:                                        # pin it to 0/1 whenever x is integral
        ub[NX + NMV + NY + NACT:NX + NMV + NY + NACT + NF] = float(n)
        if root is None:
            integrality[NX + NMV + NY + NACT + NF:] = 1    # root choice is binary
    for c in cells:
        lb[X(c, 0)] = ub[X(c, 0)] = 1.0 if c in a else 0.0
        lb[X(c, T)] = ub[X(c, T)] = 1.0 if c in b else 0.0
    if reach is not None:
        # Time-indexed pre-pruning (action-dependency style, integrated as variable bounds): a
        # module standing on c at step t must have come from A in at most t rotations and must
        # still reach B in the T - t that remain, and a rotation u -> v at step t needs the same
        # of u before and v after. Anything violating that is fixed to zero before the solver
        # ever sees it, which empties most of the network at early and late steps.
        t_from, t_to = reach
        for c in cells:
            for t in range(T + 1):
                if t_from.get(c, BIG_T) > t or t_to.get(c, BIG_T) > T - t:
                    if lb[X(c, t)] == 0.0:
                        ub[X(c, t)] = 0.0
        for i, (u, v) in enumerate(moves):
            for t in range(T):
                if t_from.get(u, BIG_T) > t or t_to.get(v, BIG_T) > T - t - 1:
                    ub[MV(i, t)] = 0.0

    rows: List[int] = []
    cols: List[int] = []
    vals: List[float] = []
    lo: List[float] = []
    hi: List[float] = []

    def add(terms, low, high):
        r = len(lo)
        for j, coef in terms:
            rows.append(r)
            cols.append(j)
            vals.append(coef)
        lo.append(low)
        hi.append(high)

    for t in range(T + 1):                                   # modules are conserved
        add([(X(c, t), 1.0) for c in cells], n, n)
    if max_moves:                                            # cap on total rotations
        add([(MV(i, t), 1.0) for i in range(nM) for t in range(T)], -np.inf, float(max_moves))
    if nonempty:
        # Temporal symmetry breaking. Valid only when horizon T - 1 has been proven infeasible:
        # a plan with an idle step could drop it and still be a valid (T - 1)-step plan, so at the
        # minimal horizon every step carries at least one rotation. Without this the search tree
        # is full of the same plan shifted around in time.
        for t in range(T):
            add([(MV(i, t), 1.0) for i in range(nM)], 1.0, np.inf)

    if flow:
        out_e: Dict[Cell, List[Tuple[Cell, Cell]]] = defaultdict(list)
        in_e: Dict[Cell, List[Tuple[Cell, Cell]]] = defaultdict(list)
        for e in edges:
            out_e[e[0]].append(e)
            in_e[e[1]].append(e)
        for t in range(T + 1):
            if root is None:
                add([(R(c, t), 1.0) for c in cells], 1.0, 1.0)     # exactly one root
            else:
                lb[X(root, t)] = ub[X(root, t)] = 1.0              # the pinned module stays
            for c in cells:
                if root is None:
                    add([(R(c, t), 1.0), (X(c, t), -1.0)], -np.inf, 0.0)
                # every occupied cell absorbs one unit; the root supplies them all
                terms = ([(F(e, t), 1.0) for e in in_e[c]]
                         + [(F(e, t), -1.0) for e in out_e[c]] + [(X(c, t), -1.0)])
                if root is None:
                    terms.append((R(c, t), float(n)))
                    add(terms, 0.0, 0.0)
                else:
                    add(terms, -float(n) if c == root else 0.0, -float(n) if c == root else 0.0)
            for e in edges:                                    # flow only through occupied cells
                add([(F(e, t), 1.0), (X(e[0], t), -float(n))], -np.inf, 0.0)
                add([(F(e, t), 1.0), (X(e[1], t), -float(n))], -np.inf, 0.0)

    for t in range(T):
        for c in cells:
            # transition
            add([(X(c, t + 1), 1.0), (X(c, t), -1.0)]
                + [(MV(i, t), -1.0) for i in in_idx[c]]
                + [(MV(i, t), 1.0) for i in out_idx[c]], 0.0, 0.0)
            if out_idx[c]:                                   # leave only an occupied cell
                add([(MV(i, t), 1.0) for i in out_idx[c]] + [(X(c, t), -1.0)], -np.inf, 0.0)
            if in_idx[c]:                                    # enter only a free cell
                add([(MV(i, t), 1.0) for i in in_idx[c]] + [(X(c, t), 1.0)], -np.inf, 1.0)
                if tight:                                    # R2 tight space
                    for (p, q) in antipodal_pairs(c):
                        if p not in cellset and q not in cellset:
                            continue
                        terms = [(MV(i, t), 1.0) for i in in_idx[c]]
                        if p in cellset:
                            terms.append((X(p, t), 1.0))
                        if q in cellset:
                            terms.append((X(q, t), 1.0))
                        add(terms, -np.inf, 2.0)

        # R3: the move must be a real rotation -- some way of doing it must be available
        for uv in moves:
            ks = ways_of[uv]
            add([(MV(mi[uv], t), 1.0)] + [(Y(k, t), -1.0) for k in ks], -np.inf, 0.0)
            # Two valid inequalities stated directly on mv. They cut nothing integral away (they
            # are implied by the disjunction) but they tighten the LP relaxation a great deal:
            # without them a fractional spread across many y's makes a move look nearly free, and
            # the branch-and-bound tree is what exhausts memory on a hard horizon.
            pivots = {variants[k][2] for k in ks}
            add([(MV(mi[uv], t), 1.0)] + [(X(p, t), -1.0) for p in pivots]
                + [(MV(j, t), 1.0) for p in pivots for j in out_idx[p]], -np.inf, 0.0)
            common = set.intersection(*[set(variants[k][3]) for k in ks]) if ks else set()
            for c in common:
                if c != uv[1] and c in cellset:
                    add([(MV(mi[uv], t), 1.0), (X(c, t), 1.0)], -np.inf, 1.0)
        for k, (u, v, p, need) in enumerate(variants):
            # the pivot must be occupied and must not itself move this step
            add([(Y(k, t), 1.0), (X(p, t), -1.0)]
                + [(MV(j, t), 1.0) for j in out_idx[p]], -np.inf, 0.0)
            for c in need:
                if c == v:
                    continue          # already forced empty by the flow rules
                # empty when the step begins AND not moved into during it
                add([(Y(k, t), 1.0), (X(c, t), 1.0)]
                    + [(MV(j, t), 1.0) for j in in_idx[c]], -np.inf, 1.0)

        # R1 spacing. `act` is defined once per cell and reused by every move whose ball covers
        # it; stating the rule over raw move variables instead cost ~4.5M matrix nonzeros.
        for c in cells:
            if out_idx[c] or in_idx[c]:
                add([(ACT(c, t), 1.0)]
                    + [(MV(i, t), -1.0) for i in out_idx[c]]
                    + [(MV(i, t), -1.0) for i in in_idx[c]], 0.0, 0.0)
        for (u, v) in moves:
            ball = [c for c in _ball(u, v, spacing) if c in cellset and (out_idx[c] or in_idx[c])]
            if not ball:
                continue
            M = 2.0 * len(ball)
            add([(ACT(c, t), 1.0) for c in ball] + [(MV(mi[(u, v)], t), M)], -np.inf, 2.0 + M)

    # R0 separator cuts. A no-good ("this exact configuration is banned") removes one point of a
    # combinatorially large family and converged far too slowly. A separator inequality bans a
    # whole family at once: if u and v are both occupied but every cell of the separator between
    # them is empty, no path can join them, so x[u] + x[v] - sum(separator) <= 1.
    for (u, v, sep) in forbidden:
        inside = [c for c in sep if c in cellset]
        if u not in cellset or v not in cellset:
            continue
        for t in range(T + 1):
            add([(X(u, t), 1.0), (X(v, t), 1.0)]
                + [(X(c, t), -1.0) for c in inside], -np.inf, 1.0)
    for skel, mvs in skeleton_cuts:
        inside = [c for c in skel if c in cellset]
        pres = [uv for uv in mvs if uv in mi]
        for t in range(T):
            terms = [(X(c, t), 1.0) for c in inside] + [(MV(mi[uv], t), 1.0) for uv in pres]
            if terms:
                add(terms, -np.inf, len(terms) - 1.0)

    A = sparse.csr_matrix((vals, (rows, cols)), shape=(len(lo), total))
    obj = np.zeros(total)
    if objective == "moves":
        obj[NX:NX + NMV] = 1.0                                # fewest moves for this horizon
    opts = {"time_limit": time_limit, "disp": False, "presolve": True}
    if node_limit:
        opts["node_limit"] = node_limit
    if gap:
        opts["mip_rel_gap"] = gap
    res = milp(c=obj, constraints=LinearConstraint(A, np.array(lo), np.array(hi)),
               integrality=integrality, bounds=Bounds(lb, ub), options=opts)
    if res.x is None:
        # status 2 is a proven infeasibility; anything else means the search simply stopped
        return ("infeasible" if getattr(res, "status", None) == 2 else "unknown", None, None, None)
    sol = res.x
    configs = [{c for c in cells if sol[X(c, t)] > 0.5} for t in range(T + 1)]
    per_step = [[uv for uv in moves if sol[MV(mi[uv], t)] > 0.5] for t in range(T)]
    return "ok", configs, per_step, moves


def solve_exact(a: Set[Cell], b: Set[Cell], spacing: int = 1, t_max: int = 10, t_min: int = 1,
                margin: int = 1, time_limit: int = 600, verbose: bool = True,
                tight: bool = True, connect: bool = True,
                backend: str = "scipy", objective: str = "moves",
                node_limit: int = 0, gap: float = 0.0,
                cuts_file: Optional[str] = None, flow: bool = True,
                root: Optional[Cell] = None, max_ways: int = 0,
                mode: str = "moves") -> Optional[Dict]:
    """Iterative deepening on T: the first feasible horizon is the minimum number of turns.

    `t_min` skips shorter horizons to save the cost of proving them infeasible. That trades away
    the optimality guarantee, so the result records `proven_minimum` accordingly -- use it only
    when a shorter plan is already known to be impossible.
    """
    cells = workspace(a, b, margin=margin)
    variants = rotation_variants(cells, max_ways=max_ways)
    nmoves = len({(u, v) for (u, v, _, _) in variants})
    if verbose:
        print(f"exact ILP: N={len(a)} cells={len(cells)} rotations={nmoves} "
              f"ways={len(variants)} spacing={spacing}")
    forbidden: List[Tuple[Cell, Cell, frozenset]] = []
    skel_cuts: List[Tuple[frozenset, tuple]] = []
    # Each connectivity cut costs a full re-solve, so on a memory-constrained machine a run can be
    # killed mid-loop. Persisting the cuts means the next run resumes instead of starting over.
    if cuts_file and os.path.exists(cuts_file):
        with open(cuts_file, encoding="utf-8") as f:
            saved = json.load(f)
        forbidden = [(tuple(u), tuple(v), frozenset(tuple(c) for c in sep))
                     for u, v, sep in saved.get("forbidden", [])]
        skel_cuts = [(frozenset(tuple(c) for c in sk),
                      tuple((tuple(u), tuple(v)) for u, v in mvs))
                     for sk, mvs in saved.get("skeleton", [])]
        if verbose and (forbidden or skel_cuts):
            print(f"  resuming with {len(forbidden)} connectivity and {len(skel_cuts)} "
                  f"skeleton cut(s) from {cuts_file}")

    def _save_cuts():
        if not cuts_file:
            return
        with open(cuts_file, "w", encoding="utf-8") as f:
            json.dump({"forbidden": [[list(u), list(v), [list(c) for c in sep]]
                                     for u, v, sep in forbidden],
                       "skeleton": [[[list(c) for c in sk],
                                     [[list(u), list(v)] for u, v in mvs]]
                                    for sk, mvs in skel_cuts]}, f)

    t0 = time.time()
    lb = moves_lower_bound(a, b, cells) if mode == "moves" else 0
    if verbose and mode == "moves":
        print(f"  lower bound on total rotations (assignment relaxation): {lb}")
    best: Optional[Dict] = None

    for T in range(max(1, t_min), t_max + 1):
        for attempt in range(60):                      # lazy connectivity cut loop
            if backend == "pulp":
                prob, x, mv, moves = _build(a, b, cells, variants, T, spacing, forbidden,
                                            skel_cuts, tight)
                status = prob.solve(pulp.HiGHS(msg=False, timeLimit=time_limit))
                if pulp.LpStatus[status] != "Optimal":
                    if verbose:
                        print(f"  T={T}: {pulp.LpStatus[status]}")
                    del prob, x, mv
                    gc.collect()
                    break
                configs = [{c for c in cells if x[(c, t)].value() > 0.5} for t in range(T + 1)]
                per_step = [[uv for uv in moves if mv[(uv, t)].value() > 0.5] for t in range(T)]
                del prob, x, mv
                gc.collect()
            else:
                kind, configs, per_step, moves = _solve_horizon(
                    a, b, cells, variants, T, spacing, forbidden, skel_cuts, tight,
                    time_limit, objective=objective, node_limit=node_limit, gap=gap,
                    flow=flow, root=root)
                if kind == "infeasible":
                    if verbose:
                        print(f"  T={T}: Infeasible")
                    gc.collect()
                    break                              # infeasible for this T -> try T+1
                if kind == "unknown":
                    if verbose:
                        print(f"  T={T}: gave up (time/node limit) -- cannot conclude either way")
                    gc.collect()
                    return None
            bad = (next((cfg for cfg in configs if not is_connected(cfg)), None)
                   if connect else None)
            # the movers detach during a step, so the modules left behind must still hold together
            split = None
            if connect and bad is None:
                for t in range(T):
                    skel = configs[t] - {u for (u, _) in per_step[t]}
                    if skel and not is_connected(skel):
                        split = (frozenset(skel), tuple(per_step[t]))
                        break
            if bad is not None:
                comps = _components(bad)
                comps.sort(key=len)
                C = comps[0]
                boundary = {n for c in C for n in neighbors(c)} - C
                rep = min(C)
                outside = {c for comp in comps[1:] for c in comp} - boundary
                new = [(rep, w, frozenset(boundary)) for w in sorted(outside)]
                forbidden.extend(new)
                _save_cuts()
                if verbose:
                    print(f"  T={T}: disconnected -- added {len(new)} separator cut(s) "
                          f"({len(forbidden)} total)")
                continue
            if split is not None:
                skel_cuts.append(split)
                _save_cuts()
                if verbose:
                    print(f"  T={T}: structure would split mid-step, cut "
                          f"({len(skel_cuts)} skeleton cut(s))")
                continue
            if bad is None:
                steps = []
                for t in range(T):
                    steps.append([{"id": 0, "from": list(u), "to": list(v)}
                                  for (u, v) in per_step[t]])
                total = sum(len(s) for s in steps)
                dt = time.time() - t0
                if verbose:
                    print(f"  T={T}: OPTIMAL -- {total} moves in {T} turns "
                          f"({attempt + 1} solve(s), {dt:.1f}s)")
                plan = {"n": len(a), "spacing": spacing, "reached": True,
                        "steps_count": T, "moves_count": total, "seconds": round(dt, 2),
                        "A": [list(c) for c in sorted(a)], "B": [list(c) for c in sorted(b)],
                        "steps": steps, "optimal_turns": T,
                        "move_optimal": objective == "moves" and not gap,
                        "complete_move_set": not max_ways,
                        # only a proven minimum when every shorter horizon was actually tested
                        "proven_minimum": t_min <= 1, "t_min_searched": max(1, t_min)}
                if mode == "turns":
                    if verbose and t_min > 1:
                        print(f"  NOTE: horizons below T={t_min} were skipped (--tmin), so {T} "
                              f"turns is optimal only if no shorter plan exists")
                    return plan
                # mode == "moves": keep the fewest-move plan seen so far and decide whether any
                # longer horizon could still beat it
                if best is None or total < best["moves_count"]:
                    best = plan
                best["turns_used"] = sum(1 for st in best["steps"] if st)
                best["moves_lower_bound"] = lb
                if total <= lb:
                    best["proven_move_optimal"] = True
                    if verbose:
                        print(f"  reached the lower bound -- {total} rotations is optimal")
                    return best
                if best["moves_count"] <= T:
                    # any plan with fewer moves would fit in this horizon, so none exists
                    best["proven_move_optimal"] = True
                    if verbose:
                        print(f"  no plan with fewer than {best['moves_count']} rotations can "
                              f"exist (it would fit in {T} turns) -- optimal")
                    return best
                if verbose:
                    print(f"  best so far {best['moves_count']} rotations; extending horizon")
                break                                   # next T
    if best is not None:
        best["proven_move_optimal"] = False
        if verbose:
            print(f"  horizon limit reached: {best['moves_count']} rotations is the best found "
                  f"(lower bound {lb}), not proven optimal")
        return best
    if verbose:
        print(f"no plan within T<={t_max}")
    return None


def verify_rotations(plan: Dict, verbose: bool = True) -> bool:
    """Replay the plan against the exact simulator rule: every move must be a genuine rotation.

    Also checks that simultaneous moves cannot interfere -- each one's clearance must stay clear of
    the others' sources and destinations -- since the ILP evaluates clearance at the start of a step.
    """
    cfg = {tuple(c) for c in plan["A"]}
    ok = True
    for t, step in enumerate(plan["steps"]):
        mvs = [(tuple(m["from"]), tuple(m["to"])) for m in step]
        for (u, v) in mvs:
            if not can_move_to(u, v, cfg):
                ok = False
                if verbose:
                    print(f"  step {t}: {u} -> {v} is NOT a legal rotation")
        for i, (u, v) in enumerate(mvs):
            need = set()
            for p, nd in move_variants(u, v):
                if p in cfg and not (nd & cfg):
                    need = set(nd)
                    break
            for j, (u2, v2) in enumerate(mvs):
                if i != j and ({u2, v2} & (need | {u, v})):
                    ok = False
                    if verbose:
                        print(f"  step {t}: {u}->{v} and {u2}->{v2} interfere")
        for (u, v) in mvs:
            cfg.discard(u)
        cfg |= {v for (_, v) in mvs}
    target = {tuple(c) for c in plan["B"]}
    if cfg != target:
        ok = False
        if verbose:
            print(f"  final configuration differs from B by {len(cfg ^ target)} cell(s)")
    if verbose:
        print("every move is a genuine Catoms3D rotation" if ok else "PLAN INVALID")
    return ok


def main() -> None:
    ap = argparse.ArgumentParser(description="Exact minimum-turn ILP shape morphing")
    ap.add_argument("--a", default="slab")
    ap.add_argument("--b", default="slab2")
    ap.add_argument("--n", type=int, default=6)
    ap.add_argument("--spacing", type=int, default=1)
    ap.add_argument("--tmax", type=int, default=8)
    ap.add_argument("--tmin", type=int, default=1,
                    help="skip horizons already known to be too short")
    ap.add_argument("--margin", type=int, default=1)
    ap.add_argument("--time-limit", type=int, default=600)
    ap.add_argument("--out", default=None)
    ap.add_argument("--mode", choices=["moves", "turns"], default="moves",
                    help="minimise total rotations (default) or the number of turns")
    ap.add_argument("--no-tight", action="store_true",
                    help="drop the tight-space rule, to show that it binds")
    ap.add_argument("--no-connect", action="store_true",
                    help="drop the connectivity rule, to show that it binds")
    args = ap.parse_args()

    A = shapes.make(args.a, args.n)
    B = shapes.make(args.b, args.n)
    print(f"exact morph {args.a} -> {args.b}, N={args.n}")
    p = solve_exact(A, B, spacing=args.spacing, t_max=args.tmax, t_min=args.tmin,
                    margin=args.margin,
                    time_limit=args.time_limit, tight=not args.no_tight,
                    connect=not args.no_connect, mode=args.mode)
    if p:
        verify_rotations(p)
        if args.out:
            with open(args.out, "w", encoding="utf-8") as f:
                json.dump(p, f)
            print(f"  wrote {args.out}")


if __name__ == "__main__":
    main()
