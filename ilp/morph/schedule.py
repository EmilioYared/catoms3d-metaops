#!/usr/bin/env python3
"""Compress a choreography into the fewest ticks, with catoms moving concurrently.

`mm_ops` minimises TOTAL ROTATIONS, and that objective is indifferent to when the rotations
happen -- so its choreography is sequential, one catom crawling from the source ring to the
build site before the next sets off. The rotation count is right and provably minimal, but the
makespan is terrible: 148 rotations means 148 ticks, when the longest single journey is only 16.
It also means rule R1, which limits how close two SIMULTANEOUSLY moving catoms may be, never
binds and is never demonstrated.

This module schedules the same rotations into the fewest ticks it can, moving as many catoms at
once as the rules permit.

WHY THIS IS NOT JUST BIN-PACKING
--------------------------------
The paths cannot simply be slid around in time. Each one was derived against a particular
occupancy, and moving a catom earlier changes what the others see:

  - a catom that leaves early removes a PIVOT another rotation needed;
  - a catom that arrives early BLOCKS clearance another rotation needed;
  - two catoms can want the same cell at the same tick.

So legality is re-derived from `catoms_rules` at every tick against the occupancy as it actually
is, and a move is only scheduled if it is legal right then. Nothing is assumed to survive being
rescheduled. A catom that cannot move this tick simply waits.

WHAT IS CLAIMED
---------------
The schedule is feasible: every rotation in it is legal at the moment it is performed, R1 holds
between everything moving together, and the structure never breaks. The makespan is reported
against a lower bound -- no schedule of these paths can finish before the longest path is walked
-- so the gap, when there is one, is visible rather than hidden.

This does not re-derive the paths. Minimising ticks from scratch could prefer different, longer
routes, which would cost rotations; here the rotation count stays at the proven minimum and the
ticks are squeezed within it. That is a lexicographic optimum -- rotations first, then time --
not a joint one.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, Iterable, List, Optional, Sequence, Set, Tuple

from . import catoms_rules as cr
from . import mm_ops

Cell = Tuple[int, int, int]


@dataclass
class Tick:
    """One time step: the moves performed simultaneously."""
    moves: List[Tuple[int, Cell, Cell]] = field(default_factory=list)   # (leg, from, to)


@dataclass
class Schedule:
    ticks: List[Tick] = field(default_factory=list)
    rotations: int = 0
    makespan: int = 0
    lower_bound: int = 0
    proven_optimal: bool = False
    spacing: int = 1
    max_concurrent: int = 0
    feasible: bool = True
    reason: str = ""
    sequential_tail: int = 0             #: rotations finished one-at-a-time after a jam

    @property
    def speedup(self) -> float:
        return self.rotations / self.makespan if self.makespan else 0.0


def _separated(a_from: Cell, a_to: Cell, b_from: Cell, b_to: Cell, spacing: int) -> bool:
    """R1: two catoms moving at the same tick stay more than `spacing` hops apart.

    Measured over every cell either one touches during the tick, not just where they start.
    Constraining only the source cells was wrong once 90 degree rolls -- which span two hops --
    entered the picture.
    """
    for p in (a_from, a_to):
        for q in (b_from, b_to):
            if mm_ops.hop_distance(p, q) <= spacing:
                return False
    return True


def compress(legs: Sequence[mm_ops.Leg], base_occ: Iterable[Cell],
             spacing: int = 1, max_ticks: int = 4000) -> Schedule:
    """Schedule the rotations of fixed `legs` into as few ticks as the rules allow.

    KEPT FOR THE RECORD, AND IT DOES NOT WORK. Sliding pre-computed paths around in time
    deadlocks within twenty ticks with every catom stuck, because each path was derived against
    a different occupancy: a catom that leaves early takes away a pivot a later rotation needed.
    Use `plan_concurrent`, which re-derives routes against the live structure instead.
    """
    occ = set(base_occ)
    pos = [leg.path[0] for leg in legs]
    idx = [0] * len(legs)
    done = [len(leg.path) - 1 == 0 for leg in legs]
    total = sum(len(leg.path) - 1 for leg in legs)
    bound = max((len(leg.path) - 1 for leg in legs), default=0)
    sched = Schedule(rotations=total, lower_bound=bound, spacing=spacing)
    base_comp = mm_ops.n_components(occ)

    while not all(done) and len(sched.ticks) < max_ticks:
        tick = Tick()
        moving: List[Tuple[Cell, Cell]] = []
        order = sorted((i for i in range(len(legs)) if not done[i]),
                       key=lambda i: -(len(legs[i].path) - 1 - idx[i]))
        for i in order:
            nxt = legs[i].path[idx[i] + 1]
            if nxt in occ:
                continue
            if any(not _separated(pos[i], nxt, f, t, spacing) for f, t in moving):
                continue
            rest = occ - {pos[i]}
            if mm_ops.n_components(rest) > base_comp or not cr.can_move_to(pos[i], nxt, rest):
                continue
            occ = rest | {nxt}
            tick.moves.append((i, pos[i], nxt))
            moving.append((pos[i], nxt))
            pos[i] = nxt
            idx[i] += 1
            if idx[i] == len(legs[i].path) - 1:
                done[i] = True
        if not tick.moves:
            sched.feasible = False
            sched.reason = (f"deadlock after {len(sched.ticks)} tick(s): "
                            f"{sum(1 for d in done if not d)} catom(s) stuck")
            return sched
        sched.ticks.append(tick)
        sched.max_concurrent = max(sched.max_concurrent, len(tick.moves))
    sched.makespan = len(sched.ticks)
    sched.proven_optimal = sched.makespan == sched.lower_bound
    return sched


def plan_concurrent(base_occ: Iterable[Cell], source_ring: Iterable[Cell],
                    build_ring: Iterable[Cell], spacing: int = 1,
                    max_ticks: int = 400,
                    build_order: Optional[Sequence[Cell]] = None,
                    max_in_flight: int = 0,
                    starts: Optional[Sequence[Cell]] = None) -> Schedule:
    """Move a meta-module with as many catoms travelling at once as the rules allow.

    Routes are re-derived against the LIVE occupancy every tick rather than fixed in advance,
    which is what makes concurrency possible at all: when a neighbour departs and takes a pivot
    with it, the catom simply re-routes instead of deadlocking.

    Each tick, every catom still in transit is offered a move, longest remaining journey first.
    A move is taken only if the cell is free, the rotation is legal right now, removing the
    catom does not break the structure, and R1 holds against everything else moving this tick.
    A catom with nowhere to go waits.

    `build_order` fixes the order the new ring is filled in, and it matters: of the ten cells
    in a ring only three can be filled last, so letting each catom take whichever cell is
    nearest seals the final one and strands the tenth catom. Passing the order that the
    sequential solve proved workable avoids that. Travel still overlaps freely -- only the
    arrivals are ordered.

    The makespan is reported against a floor: no schedule can finish faster than the longest
    single journey, measured at the start.
    """
    occ = set(base_occ)
    source = sorted(source_ring)
    build = set(build_ring)
    base_comp = mm_ops.n_components(occ)

    # Pipelined release. Sending everyone at once jams the destination -- only one cell of the
    # ring accepts an arrival at a time, so ten catoms converging on it block each other and
    # the run stalls with most of them still in transit. Releasing a few at a time keeps the
    # corridor flowing, and is also what makes R1 bind on something real.
    order = list(build_order) if build_order else sorted(build)
    # Pair each catom with its own target, in the order the sequential solve used. Sending
    # everyone at the single open cell jams the destination; giving each its own target keeps
    # the traffic spread out, and the order still protects against sealing the ring.
    waiting = list(starts) if starts else list(source)
    if max_in_flight <= 0:
        max_in_flight = len(waiting)
    travelling: Dict[Cell, int] = {}                # catom cell -> index of its target
    placed: Set[Cell] = set()
    assigned = 0
    sched = Schedule(spacing=spacing)

    # Floor: the longest journey anyone has to make from the starting structure.
    floor = 0
    for c in source:
        paths = mm_ops._rotation_paths(c, occ - {c}, set(build))
        if paths:
            floor = max(floor, min(len(p) - 1 for p in paths.values()))
    sched.lower_bound = floor

    rotations = 0
    while (waiting or travelling) and len(sched.ticks) < max_ticks:
        while waiting and len(travelling) < max_in_flight and assigned < len(order):
            travelling[waiting.pop(0)] = assigned
            assigned += 1

        tick = Tick()
        moving: List[Tuple[Cell, Cell]] = []
        plans: Dict[Cell, List[Cell]] = {}
        for c, tgt_i in list(travelling.items()):
            tgt = order[tgt_i]
            # A catom may only enter its own cell once every earlier one is filled; until then
            # it approaches but holds off, which is what keeps the ring from sealing itself.
            if tgt in placed:
                continue
            paths = mm_ops._rotation_paths(c, occ - {c}, {tgt})
            if tgt not in paths:
                continue
            path = paths[tgt]
            ready = all(order[k] in placed for k in range(tgt_i))
            if not ready:
                path = path[:-1]            # approach, but hold off entering until it is time
            if len(path) >= 2:
                plans[c] = path
        for c in sorted(plans, key=lambda c: -len(plans[c])):
            path = plans[c]
            if len(path) < 2:
                continue
            nxt = path[1]
            if nxt in occ:
                continue
            if any(not _separated(c, nxt, f, t, spacing) for f, t in moving):
                continue
            rest = occ - {c}
            if mm_ops.n_components(rest) > base_comp:
                continue
            if not cr.can_move_to(c, nxt, rest):
                continue
            occ = rest | {nxt}
            tgt_i = travelling.pop(c)
            tick.moves.append((tgt_i, c, nxt))
            moving.append((c, nxt))
            rotations += 1
            if nxt == order[tgt_i]:
                placed.add(nxt)
            else:
                travelling[nxt] = tgt_i
        if not tick.moves:
            # The greedy has jammed: everything in transit is blocked by something else in
            # transit. Rather than fail, finish the remainder the way we know always works --
            # one catom at a time, re-planned from the structure as it stands. The result is a
            # concurrent opening and a sequential tail, which is still far shorter than moving
            # everything sequentially, and it can always be completed.
            # A catom in transit may be standing on a ring cell it was only passing through.
            # It is in the right place, so count it as arrived rather than asking the fallback
            # to move a catom onto a cell that catom already occupies.
            for c in list(travelling):
                if c in set(order) - placed:
                    placed.add(c)
                    del travelling[c]
            left_src = set(travelling) | set(waiting)
            left_bld = set(order) - placed
            if not left_src and not left_bld:
                break
            tail = mm_ops.plan_transfer(occ, left_src, left_bld, budget_s=600)
            if not tail.feasible:
                sched.feasible = False
                sched.reason = (f"jammed at tick {len(sched.ticks)} with "
                                f"{len(placed)}/{len(order)} placed, and the sequential "
                                f"fallback also failed: {tail.reason}")
                sched.makespan = len(sched.ticks)
                sched.rotations = rotations
                return sched
            for leg in tail.legs:
                for a, b in zip(leg.path, leg.path[1:]):
                    sched.ticks.append(Tick(moves=[(-1, a, b)]))
                    rotations += 1
            sched.sequential_tail = tail.rotations
            travelling.clear()
            waiting.clear()
            break
        sched.ticks.append(tick)
        sched.max_concurrent = max(sched.max_concurrent, len(tick.moves))

    sched.rotations = rotations
    sched.makespan = len(sched.ticks)
    sched.proven_optimal = sched.makespan == sched.lower_bound
    if travelling or waiting:
        sched.feasible = False
        sched.reason = (f"{len(travelling) + len(waiting)} catom(s) never arrived "
                        f"within {max_ticks} ticks")
    return sched


def verify(sched: Schedule, base_occ: Iterable[Cell], spacing: int = 1) -> Tuple[bool, str]:
    """Re-derive every rule from the lattice primitives, independently of the scheduler."""
    occ = set(base_occ)
    base_comp = mm_ops.n_components(occ)
    for k, tick in enumerate(sched.ticks):
        # R1 across everything moving this tick
        for a in range(len(tick.moves)):
            for b in range(a + 1, len(tick.moves)):
                _, af, at = tick.moves[a]
                _, bf, bt = tick.moves[b]
                if not _separated(af, at, bf, bt, spacing):
                    return False, (f"tick {k}: {af}->{at} and {bf}->{bt} are within "
                                   f"{spacing} hop(s) of each other")
        # each move legal against the occupancy as that tick found it
        start = set(occ)
        for _, f, t in tick.moves:
            if f not in occ:
                return False, f"tick {k}: no catom at {f}"
            rest = occ - {f}
            if mm_ops.n_components(rest) > base_comp:
                return False, f"tick {k}: removing {f} breaks the structure apart"
            if t in rest:
                return False, f"tick {k}: {t} is already occupied"
            if not cr.can_move_to(f, t, rest):
                return False, f"tick {k}: {f} -> {t} is not a legal rotation"
            occ = rest | {t}
        if occ == start and tick.moves:
            return False, f"tick {k}: moves changed nothing"
    return True, "ok"


def sequential_schedule(legs: Sequence[mm_ops.Leg], spacing: int = 1) -> Schedule:
    """The proven choreography as a schedule: one rotation per tick, nothing overlapping.

    The safety net for `plan_concurrent`. Patching a jammed state is fragile -- a catom left
    standing on a ring cell can seal the ring out of order, and then even the sequential
    fallback has nowhere to go. Discarding the attempt and replaying the choreography that was
    already proven minimal always works, because it was derived against this exact structure.
    """
    ticks = [Tick(moves=[(i, a, b)])
             for i, leg in enumerate(legs)
             for a, b in zip(leg.path, leg.path[1:])]
    total = len(ticks)
    return Schedule(ticks=ticks, rotations=total, makespan=total,
                    lower_bound=max((len(l.path) - 1 for l in legs), default=0),
                    spacing=spacing, max_concurrent=1 if total else 0)


def to_plan_steps(sched: Schedule) -> List[List[dict]]:
    """The schedule in the form the morphILP replayer consumes: one list per tick."""
    return [[{"from": list(f), "to": list(t)} for _, f, t in tick.moves]
            for tick in sched.ticks]


__all__ = ["Tick", "Schedule", "compress", "plan_concurrent", "sequential_schedule",
           "verify", "to_plan_steps"]
