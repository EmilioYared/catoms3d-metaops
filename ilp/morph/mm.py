"""Exact meta-module reconfiguration planning for rePoSt.

`morph.routes` plans individual catom rotations on the FCC lattice. This plans one level up, for
rePoSt's meta-modules, and the problem is a different shape:

  * meta-modules sit on a 6-neighbour CUBIC lattice, not FCC;
  * you do not schedule their moves. You declare a FLOW -- which MMs are dismantled, which build
    new cells, and the `next` hop each MM hands modules to -- and rePoSt's own machinery works out
    the ordering and the underlying catom motion;
  * so the quantity we minimise is the total number of META-MODULE TRANSFER HOPS, not catom
    rotations. One MM hop is a whole operation of many catom rotations. Calling this "minimum
    rotations" would be claiming a theorem we have not proved.

WHAT IS BEING DECIDED

Given the initial shape A and the goal shape B, the MMs in A\\B must be dismantled (sources) and
the cells in B\\A must be built. Modules flow from each source, through existing MMs, to a cell
that needs building. Choosing the plan means choosing one `next` per MM.

The single structural constraint that makes this interesting is that rePoSt allows at most ONE
`next` per MM, so flows may MERGE at a shared MM but can never SPLIT there: the chosen edges form
a forest oriented at the cells being built. That rules out the obvious "route each source
independently along its own shortest path" answer whenever two shortest paths cross and then
diverge.

THE MODEL

    e[u,v] in {0,1}   MM u hands modules to adjacent v
    f[u,v] >= 0       how many meta-modules' worth of material crosses that edge

    sum_v e[u,v] <= 1                     at most one next per MM -- the merge-not-split rule
    sum_v e[s,v] == 1    for a source     every source must send its modules somewhere
    f[u,v] <= |S| * e[u,v]                material only flows along a declared edge
    outflow - inflow == +1  at a source   it contributes itself
    inflow - outflow == +1  at a build cell   it consumes one meta-module's worth
    inflow == outflow       elsewhere     transfer MMs just relay

    minimise sum f                        total transfer hops

Summing f counts, for every source, the number of edges its material crosses, so minimising it
minimises total transport. The result is a global optimum for that objective, subject to the
build-direction restrictions below.

BUILD DIRECTIONS

rePoSt does not implement every direction: its USAGE.md says build UP/DOWN/BACK work broadly
while LEFT/RIGHT (the +-x directions) only have movement rules for odd z. A plan that asks for an
unimplemented operation aborts at run time with "Not implemented", so those edges are excluded
from the model rather than discovered the hard way. `allow_front` and `strict_lr` expose the
policy; the defaults are the conservative reading of that document.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

import pulp

from .bridges.repost import MM, Plan, adjacent, mm_neighbours, parse, validate, write

Edge = Tuple[MM, MM]


# ---------------------------------------------------------------- geometry and legality

def direction(a: MM, b: MM) -> str:
    """rePoSt's name for the step from a to b (see Init::getNeighborMMSeedPos)."""
    d = (b[0] - a[0], b[1] - a[1], b[2] - a[2])
    return {(1, 0, 0): "RIGHT", (-1, 0, 0): "LEFT", (0, 1, 0): "BACK",
            (0, -1, 0): "FRONT", (0, 0, 1): "UP", (0, 0, -1): "DOWN"}.get(d, "?")


def build_allowed(builder: MM, cell: MM, allow_front: bool = False,
                  lr_policy: str = "never") -> bool:
    """Can `builder` actually create `cell`, given which operations rePoSt implements?

    Every direction below was tested against rePoSt rather than taken from USAGE.md, because the
    document turned out to be optimistic in one direction and pessimistic in none:

        UP, DOWN   used by all five of his examples; verified reaching the target shape
        BACK (+y)  verified: a forced BACK build completes and lands on the target (40/40 catoms)
        FRONT (-y) NOT implemented. setOperation handles LEFT/BACK/UP/DOWN/RIGHT for a source
                   and asserts on anything else, so a FRONT build dies at
                   rePoStBlockCode.cpp:305. Hence `allow_front=False` by default.
        LEFT (-x)  BROKEN at both parities, and worst at odd z. At even z the run produces no
                   final configuration at all. At odd z it COMPLETES and prints "End of
                   simulation" while landing on the wrong shape: in the minimal test it also
                   dismantled (2,0,0) and built (0,0,0), neither of which the plan asked for.
                   In larger configurations it instead hangs -- configLineMove and
                   configManualMulti both ran past 300s with no progress. A silent wrong answer
                   is the worst of those outcomes, so LEFT is never allowed.
        RIGHT (+x) WORKS at odd z, and USAGE.md was right about it: the minimal test reaches
                   the target shape exactly, 50 catoms, 0 missing and 0 unexpected. At even z
                   it hangs. We had assumed it behaved like LEFT and refused it without ever
                   checking; that was our gap, not the supplied code's.

    So `lr_policy` defaults to "never". "odd_z" now means RIGHT at odd z ONLY -- it used to
    follow USAGE.md and permit LEFT there too, which the measurements above show produces a
    silently wrong shape. "always" ignores every restriction and exists for experiments. Both
    are opt-in, because the failure modes are a hang or a wrong answer rather than a clean
    error, and either is far more expensive to diagnose than a refusal.
    """
    d = direction(builder, cell)
    if d == "?":
        return False
    if d in ("UP", "DOWN", "BACK"):
        return True
    if d == "FRONT":
        return allow_front
    if lr_policy == "always":
        return True
    if lr_policy == "odd_z":
        # RIGHT only: LEFT at odd z completes and lands on the wrong shape (see above).
        return d == "RIGHT" and builder[2] % 2 != 0
    return False


def connected(cells: Iterable[MM]) -> bool:
    cells = set(cells)
    if not cells:
        return True
    seen = {next(iter(cells))}
    stack = list(seen)
    while stack:
        for n in mm_neighbours(stack.pop()):
            if n in cells and n not in seen:
                seen.add(n)
                stack.append(n)
    return seen == cells


def n_components(cells: Iterable[MM]) -> int:
    """How many separate pieces a shape is in."""
    cells, count = set(cells), 0
    while cells:
        seed = cells.pop()
        count += 1
        stack = [seed]
        while stack:
            for nb in mm_neighbours(stack.pop()):
                if nb in cells:
                    cells.discard(nb)
                    stack.append(nb)
    return count


def peel_order(shape: Set[MM], remove: Sequence[MM]) -> Optional[List[MM]]:
    """An order to remove `remove` from `shape` that never disconnects what is left.

    rePoSt works this out for itself -- an inner source carries the flow of the sources behind it,
    so it only activates once they have passed -- but a plan that admits no such order at all is
    one we should not hand over. Greedy is exact here: if any removable MM exists, taking it can
    never make a later step impossible, because removing a non-cut vertex cannot create one among
    the remaining candidates that was not already there.
    """
    left, order, todo = set(shape), [], list(remove)
    pieces = n_components(left)
    while todo:
        for m in todo:
            if n_components(left - {m}) <= pieces:
                left.discard(m)
                order.append(m)
                todo.remove(m)
                break
        else:
            return None
    return order


def build_order(shape: Set[MM], add: Sequence[MM]) -> Optional[List[MM]]:
    """An order to add `add` to `shape` so each new cell touches what already exists."""
    have, order, todo = set(shape), [], list(add)
    while todo:
        for m in todo:
            if any(n in have for n in mm_neighbours(m)):
                have.add(m)
                order.append(m)
                todo.remove(m)
                break
        else:
            return None
    return order


# ---------------------------------------------------------------- the solver

@dataclass
class Result:
    plan: Plan
    hops: int                       #: total meta-module transfer hops (the objective)
    lower_bound: int                #: shortest-path bound, ignoring the merge-not-split rule
    proven_optimal: bool
    removal_order: Optional[List[MM]]
    creation_order: Optional[List[MM]]

    @property
    def tight(self) -> bool:
        return self.hops == self.lower_bound


def _shortest_hops(src: MM, allowed: Set[MM]) -> Dict[MM, int]:
    from collections import deque
    dist, q = {src: 0}, deque([src])
    while q:
        u = q.popleft()
        for v in mm_neighbours(u):
            if v in allowed and v not in dist:
                dist[v] = dist[u] + 1
                q.append(v)
    return dist


def solve(initial: Iterable[MM], target: Iterable[MM], allow_front: bool = False,
          lr_policy: str = "never", time_limit: int = 120,
          verbose: bool = True) -> Optional[Result]:
    """Plan the reconfiguration from `initial` to `target`, minimising total transfer hops."""
    A, B = set(initial), set(target)
    sources = sorted(A - B)
    build_cells = sorted(B - A)
    if len(sources) != len(build_cells):
        if verbose:
            print(f"cannot plan: {len(sources)} source(s) but {len(build_cells)} cell(s) to "
                  f"build -- meta-modules are conserved, so these must match")
        return None
    if not sources:
        if verbose:
            print("initial and target shapes are identical; nothing to do")
        return Result(Plan(list(dict.fromkeys(initial)), list(dict.fromkeys(target))),
                      0, 0, True, [], [])
    # A shape may legitimately be several pieces -- his configManualMulti is two independent
    # chains three cells apart -- so what matters is not that it is connected but that the plan
    # never breaks a piece into more pieces.
    if n_components(A) != n_components(B):
        if verbose:
            print(f"warning: initial has {n_components(A)} component(s), target has "
                  f"{n_components(B)}; the reconfiguration changes the piece count")

    # material may sit on any existing MM or on a cell being built
    nodes = sorted(A | B)
    node_set = set(nodes)

    # Edges. A transfer edge goes between two cells that both exist (or will); an edge INTO a
    # cell that must be built is a build operation, and only some directions are implemented.
    edges: List[Edge] = []
    for u in nodes:
        for v in mm_neighbours(u):
            if v not in node_set or u == v:
                continue
            if v in build_cells and not build_allowed(u, v, allow_front, lr_policy):
                continue
            edges.append((u, v))
    if verbose:
        print(f"meta-module plan: {len(A)} -> {len(B)} MMs, {len(sources)} source(s), "
              f"{len(build_cells)} cell(s) to build, {len(edges)} candidate edge(s)")

    n = len(sources)
    prob = pulp.LpProblem("mm_reconfiguration", pulp.LpMinimize)
    e = {uv: pulp.LpVariable(f"e_{i}", cat="Binary") for i, uv in enumerate(edges)}
    f = {uv: pulp.LpVariable(f"f_{i}", lowBound=0, upBound=n) for i, uv in enumerate(edges)}

    out_of: Dict[MM, List[Edge]] = {m: [] for m in nodes}
    into: Dict[MM, List[Edge]] = {m: [] for m in nodes}
    for uv in edges:
        out_of[uv[0]].append(uv)
        into[uv[1]].append(uv)

    prob += pulp.lpSum(f.values())                      # total transfer hops

    for m in nodes:
        # at most one next per MM: flows merge but never split
        prob += pulp.lpSum(e[uv] for uv in out_of[m]) <= 1
        if m in sources:
            prob += pulp.lpSum(e[uv] for uv in out_of[m]) == 1
        supply = (1 if m in sources else 0) - (1 if m in build_cells else 0)
        prob += (pulp.lpSum(f[uv] for uv in out_of[m])
                 - pulp.lpSum(f[uv] for uv in into[m])) == supply
    for uv in edges:
        prob += f[uv] <= n * e[uv]
        # ...and an edge that carries nothing must not be declared: zero-flow edges cost nothing
        # in the objective, so without this the solver is free to add junk next-hops, including
        # ones that form cycles
        prob += e[uv] <= f[uv]
    for c in build_cells:
        # something has to build it
        prob += pulp.lpSum(e[uv] for uv in into[c]) >= 1

    status = prob.solve(pulp.HiGHS(msg=False, timeLimit=time_limit))
    if pulp.LpStatus[status] != "Optimal":
        if verbose:
            print(f"no plan found ({pulp.LpStatus[status]})")
        return None

    next_hop = {uv[0]: uv[1] for uv in edges if e[uv].value() > 0.5}
    hops = int(round(sum(f[uv].value() for uv in edges)))

    # Lower bound. Meta-modules are conserved, so the sources fill DISTINCT build cells: the
    # cheapest conceivable total is a minimum-cost assignment of sources to cells over
    # shortest-path distances. It ignores only the merge-not-split rule, so matching it proves
    # that constraint cost nothing on this instance. (Summing each source's distance to its own
    # nearest cell would be a bound too, but a loose one -- it lets every source claim the same
    # cell, which conservation forbids.)
    import numpy as np
    from scipy.optimize import linear_sum_assignment
    BIG = 10 ** 6
    dist = [_shortest_hops(s, node_set) for s in sources]
    cost = np.array([[d.get(c, BIG) for c in build_cells] for d in dist], dtype=float)
    ri, ci = linear_sum_assignment(cost)
    lb = int(cost[ri, ci].sum()) if cost[ri, ci].max() < BIG else 0

    # ORDER MATTERS in MMBlockList: Init::buildInitialMap treats map[0] specially -- the first
    # entry becomes the origin meta-module, placed at the bootstrap seed from <blockList>, and the
    # loop that places the rest starts at index 1. Sorting the list hands the origin to a
    # different MM, and the one that should have been there collides with the seed cell
    # (DoubleInsertionException at the seed position). So preserve the caller's order and only
    # append anything new.
    ordered_initial = list(dict.fromkeys(initial))
    ordered_target = list(dict.fromkeys(target))
    plan = Plan(initial=ordered_initial, target=ordered_target, next_hop=next_hop)
    for s in sources:
        plan.role[s] = "source"
    for u, v in next_hop.items():
        if u in A and v in build_cells:
            plan.role[u] = "destination"

    result = Result(plan=plan, hops=hops, lower_bound=lb, proven_optimal=True,
                    removal_order=peel_order(A, sources),
                    creation_order=build_order(A - set(sources), build_cells))
    if verbose:
        print(f"  {hops} transfer hop(s) -- PROVEN minimum"
              f"{' (matches the shortest-path bound)' if result.tight else f'; bound {lb}'}")
        if result.removal_order is None:
            print("  WARNING: no order removes the sources without disconnecting the structure")
        if result.creation_order is None:
            print("  WARNING: some cell to build never touches the structure")
    return result


# ---------------------------------------------------------------- CLI

def main() -> None:
    ap = argparse.ArgumentParser(
        description="Plan a rePoSt meta-module reconfiguration with fewest transfer hops")
    ap.add_argument("config", help="a rePoSt world file; its two MM lists are the problem")
    ap.add_argument("--out", help="write the planned config here")
    ap.add_argument("--allow-front", action="store_true",
                    help="permit building in the FRONT (-y) direction")
    ap.add_argument("--lr", choices=["never", "odd_z", "always"], default="never",
                    help="sideways builds: never (default, matches his examples), odd_z "
                         "(what USAGE.md claims), or always. Measured: LEFT builds HANG even "
                         "at odd z, so changing this risks a run that never finishes")
    ap.add_argument("--time-limit", type=int, default=120)
    args = ap.parse_args()

    given = parse(args.config)
    print(f"read {args.config}")
    res = solve(given.initial, given.target, allow_front=args.allow_front,
                lr_policy=args.lr, time_limit=args.time_limit)
    if res is None:
        raise SystemExit(1)
    errs = validate(res.plan)
    print(f"  plan {'satisfies every rule in USAGE.md' if not errs else 'HAS PROBLEMS'}")
    for x in errs:
        print("   -", x)
    if args.out:
        write(res.plan, args.out, template=args.config)
        print(f"  wrote {args.out}")


if __name__ == "__main__":
    main()
