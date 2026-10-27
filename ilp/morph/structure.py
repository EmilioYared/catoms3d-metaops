#!/usr/bin/env python3
"""Meta-structure scheduling: run the saved meta-module operations in the fewest ticks.

This is the layer above `mm_ops`. By the time we get here, each meta-module operation --
dismantle a ring, carry it across the structure, build a new ring -- has already been derived
and SAVED (see `oplib`), together with how many ticks it takes. What remains is a scheduling
question: in what order, and with how much overlap, do those operations run so that the whole
reconfiguration finishes as early as possible?

That is a different objective from the one `mm.py` optimises. `mm.py` minimises total TRANSPORT
(meta-module hops) and has no notion of time at all; its plan is then executed one operation
after another, so two operations never overlap even when they cannot possibly interfere. On
configManualMulti the two chains are not even connected to each other, yet the current driver
takes 148 ticks where 86 would do.

THE MODEL
---------
One job per operation, with a known duration. Minimise the makespan.

    minimise  C
    s.t.      C >= start(o) + duration(o)                     for every operation o
              start(b) >= start(a) + duration(a)              for every precedence a -> b
              operations that interfere never overlap in time

Precedences come from the structure, not from a chosen order: a source that would strand
another source has to wait for it, and a cell can only be built once something it touches
exists. Interference is geometric -- two operations may overlap only if every cell either one
touches stays more than `separation` hops from every cell the other touches, which is R1
applied between operations rather than within one.

WHY A PRE-COMPUTED SCHEDULE STAYS VALID UNDER OVERLAP
-----------------------------------------------------
Each operation's tick-by-tick schedule was derived against the structure as that operation
found it. Overlapping two operations would normally invalidate both, for exactly the reason
compaction failed inside a single operation: moving catoms changes what other catoms can do.
It is safe here only because the interference test excludes any pair whose cells come near each
other -- a far-away operation cannot change the local neighbourhood that rotation legality
depends on, which was measured to be a ball of radius 3. The merged schedule is re-verified
move by move regardless.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

from . import mm_ops
from . import schedule as sched_mod

Cell = Tuple[int, int, int]
MM = Tuple[int, int, int]


@dataclass
class Operation:
    """One saved meta-module operation, with what it costs and where it happens."""
    source: MM
    build: MM
    duration: int                                   #: ticks, from its own schedule
    footprint: Set[Cell] = field(default_factory=set)
    ticks: List[sched_mod.Tick] = field(default_factory=list)
    rotations: int = 0

    def __repr__(self) -> str:                      # keeps the solver logs readable
        return f"{self.source}->{self.build}({self.duration}t)"


@dataclass
class StructureSchedule:
    starts: Dict[int, int] = field(default_factory=dict)      #: operation index -> start tick
    operations: List[Operation] = field(default_factory=list)
    makespan: int = 0
    sequential: int = 0                             #: what running them back to back would cost
    lower_bound: int = 0
    proven_optimal: bool = False
    feasible: bool = True
    reason: str = ""

    @property
    def saving(self) -> float:
        return 1.0 - self.makespan / self.sequential if self.sequential else 0.0


# ---------------------------------------------------------------- structure of the problem

def offset_conflicts(a: Operation, b: Operation, separation: int,
                     lo: Optional[int] = None, hi: Optional[int] = None) -> Set[int]:
    """Relative start offsets at which these two operations may NOT be run.

    The blanket test below asks whether the two operations come near each other ANYWHERE, which
    conflates sharing a corridor with using it at the same moment. Two operations can pass
    through the same cells minutes apart and never interact. This asks the sharper question:
    for each possible offset `d = start(b) - start(a)`, is there any single tick at which the
    two put catoms into the same cell, or within `separation` hops of each other?

    Only offsets that actually clash are forbidden, so operations sharing a corridor can still
    overlap wherever their traffic does not coincide. Clearance effects -- one operation's
    catom removing a pivot the other needed -- are not visible here; those are caught by
    verifying the merged schedule, and a failure is fed back as another forbidden offset.
    """
    lo = -len(b.ticks) if lo is None else lo
    hi = len(a.ticks) if hi is None else hi
    # Radius 3, not the separation: whether a rotation is legal depends on the occupancy in a
    # ball of that size around the mover, so two operations whose catoms come within 3 cells at
    # the same tick can break each other's clearance even when R1 itself is satisfied. Using
    # the separation alone here let an illegal overlap through, caught by the merged verify.
    reach = max(separation, 3)
    # cells each operation touches at each of its own ticks
    at_a = [set(c for _, f, t in tk.moves for c in (f, t)) for tk in a.ticks]
    at_b = [set(c for _, f, t in tk.moves for c in (f, t)) for tk in b.ticks]
    bad: Set[int] = set()
    for d in range(lo, hi + 1):
        for ka, ca in enumerate(at_a):
            kb = ka - d
            if not (0 <= kb < len(at_b)):
                continue
            cb = at_b[kb]
            if any(mm_ops.hop_distance(p, q) <= reach for p in ca for q in cb):
                bad.add(d)
                break
    return bad


def interferes(a: Operation, b: Operation, separation: int) -> bool:
    """True if these two operations are too close to run at the same time.

    R1 between operations. Rotation legality depends on a ball of radius 3 around the mover, so
    keeping every cell of one operation more than `separation` hops from every cell of the
    other leaves each one's pre-computed schedule untouched by the other.
    """
    reach = max(separation, 3)
    for p in a.footprint:
        for q in b.footprint:
            if mm_ops.hop_distance(p, q) <= reach:
                return True
    return False


def precedences(ops: Sequence[Operation], initial: Iterable[MM],
                target: Iterable[MM]) -> List[Tuple[int, int]]:
    """Pairs (i, j) meaning operation i must finish before operation j starts.

    Two kinds, both read off the structure rather than imposed by a chosen order:

      peeling   dismantling j's source while i's source is still present would strand it, so
                i goes first. Tested directly by counting connected pieces.
      building  j's new cell touches nothing that exists until i has built its own, so i first.
    """
    from . import mm as _mm

    init, tgt = set(initial), set(target)
    sources = {o.source for o in ops}
    out: List[Tuple[int, int]] = []

    for i, a in enumerate(ops):
        for j, b in enumerate(ops):
            if i == j:
                continue
            # Peeling: is removing b.source a problem while a.source is still there, but fine
            # once a.source has gone?
            with_a = init - {b.source}
            without_a = init - {a.source} - {b.source}
            if (_mm.n_components(with_a) > _mm.n_components(init)
                    and _mm.n_components(without_a) <= _mm.n_components(init - {a.source})):
                out.append((i, j))
                continue
            # Building: does b's cell touch anything that exists before a has built?
            standing = (init - sources) | set()
            if not any(n in standing for n in _mm.mm_neighbours(b.build)):
                if a.build in _mm.mm_neighbours(b.build):
                    out.append((i, j))

    # Two cells can each be the other's only support, which reads as "i before j" AND "j before
    # i" and makes the model infeasible -- it showed up as a schedule of length zero. Either
    # order actually works in that case, so keep one, chosen deterministically. A genuine
    # ordering requirement is never symmetric, so nothing real is discarded.
    pairs = set(out)
    resolved = {(i, j) for (i, j) in pairs if (j, i) not in pairs or i < j}
    return sorted(resolved)


# ---------------------------------------------------------------- the schedule

def solve(ops: Sequence[Operation], initial: Iterable[MM], target: Iterable[MM],
          separation: int = 1, time_limit: float = 120.0,
          per_tick: bool = True,
          forbidden: Optional[Dict[Tuple[int, int], Set[int]]] = None) -> StructureSchedule:
    """Least-makespan schedule of the given operations.

    Formulated time-indexed and solved exactly: `x[o][t]` says operation o starts at tick t,
    an operation is active for `duration` ticks after that, interfering pairs may never be
    active together, and the makespan bounds every completion. The horizon is the sequential
    cost, which is always feasible, so the model never is not.
    """
    ops = list(ops)
    n = len(ops)
    res = StructureSchedule(operations=ops)
    if n == 0:
        return res
    res.sequential = sum(o.duration for o in ops)
    prec = precedences(ops, initial, target)
    # Per-tick conflicts by default: forbid only the relative offsets that actually put the two
    # operations' catoms together, instead of forbidding overlap outright.
    clash: List[Tuple[int, int]] = []
    offsets: Dict[Tuple[int, int], Set[int]] = {}
    for i in range(n):
        for j in range(i + 1, n):
            if not interferes(ops[i], ops[j], separation):
                continue                                # nowhere near each other at all
            if per_tick:
                offsets[(i, j)] = offset_conflicts(ops[i], ops[j], separation)
            else:
                clash.append((i, j))
    if forbidden:
        for key, extra in forbidden.items():
            offsets.setdefault(key, set()).update(extra)

    # No schedule beats the longest chain of things that must happen in order, nor the longest
    # single operation.
    chain = {i: ops[i].duration for i in range(n)}
    for _ in range(n):
        for i, j in prec:
            chain[j] = max(chain[j], chain[i] + ops[j].duration)
    res.lower_bound = max(chain.values())

    if n == 1:
        res.starts = {0: 0}
        res.makespan = ops[0].duration
        res.proven_optimal = True
        return res

    try:
        import numpy as np
        from scipy.optimize import milp, LinearConstraint, Bounds
    except ImportError:                                        # pragma: no cover
        res.feasible = False
        res.reason = "scipy is required for the meta-structure schedule"
        return res

    H = res.sequential                                         # horizon: sequential always fits
    # variables: x[o][t] for o in 0..n-1, t in 0..H-1   then C
    def xi(o: int, t: int) -> int:
        return o * H + t
    NC = n * H                                                 # index of the makespan variable
    nvars = NC + 1

    A_eq, b_eq = [], []
    A_ub, b_ub = [], []

    for o in range(n):                                         # starts exactly once
        row = np.zeros(nvars)
        for t in range(H - ops[o].duration + 1):
            row[xi(o, t)] = 1.0
        A_eq.append(row)
        b_eq.append(1.0)
        for t in range(H - ops[o].duration + 1, H):            # cannot start so late it overruns
            r = np.zeros(nvars)
            r[xi(o, t)] = 1.0
            A_eq.append(r)
            b_eq.append(0.0)

    for o in range(n):                                         # C >= start + duration
        row = np.zeros(nvars)
        for t in range(H):
            row[xi(o, t)] = float(t + ops[o].duration)
        row[NC] = -1.0
        A_ub.append(row)
        b_ub.append(0.0)

    for i, j in prec:                                          # start_j - start_i >= dur_i
        row = np.zeros(nvars)
        for t in range(H):
            row[xi(i, t)] = float(t)
            row[xi(j, t)] = -float(t)
        A_ub.append(row)
        b_ub.append(-float(ops[i].duration))

    for (i, j), bad in offsets.items():                        # forbid only clashing offsets
        for t in range(H):
            for d in bad:
                u = t + d
                if 0 <= u < H:
                    row = np.zeros(nvars)
                    row[xi(i, t)] = 1.0
                    row[xi(j, u)] = 1.0
                    A_ub.append(row)
                    b_ub.append(1.0)

    for i, j in clash:                                         # never active at the same tick
        for t in range(H):
            row = np.zeros(nvars)
            for s in range(max(0, t - ops[i].duration + 1), t + 1):
                row[xi(i, s)] = 1.0
            for s in range(max(0, t - ops[j].duration + 1), t + 1):
                row[xi(j, s)] = 1.0
            A_ub.append(row)
            b_ub.append(1.0)

    c = np.zeros(nvars)
    c[NC] = 1.0
    integrality = np.ones(nvars)
    integrality[NC] = 1
    lb = np.zeros(nvars)
    ub = np.ones(nvars)
    ub[NC] = float(H)

    cons = []
    if A_eq:
        cons.append(LinearConstraint(np.array(A_eq), np.array(b_eq), np.array(b_eq)))
    if A_ub:
        cons.append(LinearConstraint(np.array(A_ub), -np.inf, np.array(b_ub)))

    sol = milp(c=c, constraints=cons, integrality=integrality,
               bounds=Bounds(lb, ub), options={"time_limit": time_limit})
    if not sol.success or sol.x is None:
        res.feasible = False
        res.reason = f"no schedule found: {sol.message}"
        return res

    x = sol.x
    for o in range(n):
        t = max(range(H), key=lambda t: x[xi(o, t)])
        res.starts[o] = int(t)
    res.makespan = max(res.starts[o] + ops[o].duration for o in range(n))
    res.proven_optimal = (sol.status == 0 and res.makespan == res.lower_bound) or \
                         (sol.status == 0 and bool(getattr(sol, "mip_gap", 1.0) == 0.0))
    return res


def merge(res: StructureSchedule) -> List[sched_mod.Tick]:
    """The whole reconfiguration as one tick list, operations laid out at their start times."""
    if not res.operations:
        return []
    total = res.makespan
    merged = [sched_mod.Tick() for _ in range(total)]
    for o, op in enumerate(res.operations):
        s = res.starts.get(o, 0)
        for k, tick in enumerate(op.ticks):
            merged[s + k].moves.extend(tick.moves)
    return merged


__all__ = ["Operation", "StructureSchedule", "interferes", "precedences", "solve", "merge"]
