#!/usr/bin/env python3
"""Move a meta-module across a structure by composing stored operations.

Once each one-cell operation is derived and priced, a meta-module travelling from one place in
the structure to another is a shortest path over the coarse meta-module lattice, weighted by
those costs. Nothing has to be re-derived: the catalogue is consulted, not recomputed, which is
the entire reason for storing operations relative to the meta-module's own seed.

WHY THIS PRODUCES WHAT A STRUCTURE-LEVEL PLANNER NEEDS
------------------------------------------------------
A time-expanded network or a flow formulation cannot let two movements occupy the same space at
the same moment. A cost alone does not let it check that. So a traversal here returns a
RESERVATION: for each step, the window of ticks it runs for and the cells it needs during them,
placed at the meta-module actually performing it. Two traversals can then be checked for
conflict directly, and a scheduler can stagger or reroute them.

The volume matters more than it might seem. Moving rePoSt's ten-catom ring one cell upward
sweeps 35 cells -- three and a half times the meta-module's own size -- and the region a
rotation READS is larger still, because legality depends on the occupancy within a ball of
radius 3 of the mover. Two movements whose swept volumes merely fail to overlap can still break
each other, one removing a pivot the other was about to turn around, so `clearance` rather than
`footprint` is what must be kept apart.
"""
from __future__ import annotations

import heapq
from dataclasses import dataclass, field
from typing import Dict, FrozenSet, Iterable, List, Optional, Sequence, Set, Tuple

import operations as ops
from metamodule import DIRECTIONS, Cell, MMCell, MetaModule


@dataclass
class Step:
    """One stored operation, placed at a position and a time."""
    frm: MMCell
    to: MMCell
    direction: str
    rotations: int
    start_tick: int
    end_tick: int
    cells: FrozenSet[Cell] = frozenset()        #: what it occupies, in lattice coordinates
    reads: FrozenSet[Cell] = frozenset()        #: what it reads, which is what must be kept clear


@dataclass
class Traversal:
    """A meta-module's journey across the structure, as a space-time reservation."""
    start: MMCell
    goal: MMCell
    steps: List[Step] = field(default_factory=list)
    rotations: int = 0
    ticks: int = 0
    feasible: bool = True
    reason: str = ""

    def occupied_at(self, tick: int) -> FrozenSet[Cell]:
        """Cells this traversal needs kept clear at a given tick."""
        out: Set[Cell] = set()
        for s in self.steps:
            if s.start_tick <= tick < s.end_tick:
                out |= s.reads
        return frozenset(out)

    def conflicts_with(self, other: "Traversal") -> List[Tuple[int, int]]:
        """Ticks at which the two traversals want the same space.

        Returned as (tick, number of shared cells) so a scheduler can see where the pressure is
        rather than only that there is some.
        """
        out = []
        for t in range(max(self.ticks, other.ticks)):
            shared = self.occupied_at(t) & other.occupied_at(t)
            if shared:
                out.append((t, len(shared)))
        return out


def costs(design: MetaModule, catalogue: Sequence[ops.OperationPlan]
          ) -> Dict[Tuple[str, int], ops.OperationPlan]:
    """Index a catalogue by (direction, z parity) for lookup during pathfinding."""
    return {(p.direction, p.z_parity): p for p in catalogue if p.feasible}


def plan(design: MetaModule, catalogue: Sequence[ops.OperationPlan],
         occupied: Iterable[MMCell], start: MMCell, goal: MMCell,
         origin: Cell = (10, 6, 4)) -> Traversal:
    """Cheapest route for one meta-module from `start` to `goal`, in rotations.

    `occupied` is the rest of the structure: cells the travelling meta-module may not pass
    through. The route is a shortest path weighted by the stored operation costs, so a direction
    the design is bad at is avoided automatically rather than by instruction -- for rePoSt's ring
    a sideways step costs 50 rotations against 30 for a vertical one, and the path bends to
    prefer vertical travel without anyone saying so.
    """
    table = costs(design, catalogue)
    blocked = set(occupied) - {start}
    res = Traversal(start=start, goal=goal)
    if not table:
        res.feasible, res.reason = False, "no usable operations in the catalogue"
        return res

    # Dijkstra over meta-module cells, weighted by what each step actually costs.
    dist: Dict[MMCell, int] = {start: 0}
    prev: Dict[MMCell, Tuple[MMCell, str]] = {}
    heap: List[Tuple[int, MMCell]] = [(0, start)]
    while heap:
        d, cur = heapq.heappop(heap)
        if cur == goal:
            break
        if d > dist.get(cur, 1 << 30):
            continue
        for name in DIRECTIONS:
            nxt = design.neighbour(cur, name)
            if nxt in blocked:
                continue
            op = table.get((name, nxt[2] % 2)) or table.get((name, 0))
            if op is None:
                continue
            nd = d + op.rotations
            if nd < dist.get(nxt, 1 << 30):
                dist[nxt] = nd
                prev[nxt] = (cur, name)
                heapq.heappush(heap, (nd, nxt))

    if goal not in dist:
        res.feasible, res.reason = False, f"no route from {start} to {goal} through this structure"
        return res

    # Walk the route back, placing each stored operation at the position performing it.
    route: List[Tuple[MMCell, MMCell, str]] = []
    node = goal
    while node != start:
        p, name = prev[node]
        route.append((p, node, name))
        node = p
    route.reverse()

    tick = 0
    for frm, to, name in route:
        op = table.get((name, to[2] % 2)) or table[(name, 0)]
        seed = design.seed_of(frm, origin)
        place = lambda s: frozenset((c[0] + seed[0], c[1] + seed[1], c[2] + seed[2]) for c in s)
        # One tick per rotation: the operation's own schedule is sequential, and a structure
        # planner that wants them overlapped can compress later with its own model.
        step = Step(frm=frm, to=to, direction=name, rotations=op.rotations,
                    start_tick=tick, end_tick=tick + op.rotations,
                    cells=place(op.footprint), reads=place(op.clearance))
        res.steps.append(step)
        tick += op.rotations

    res.rotations = dist[goal]
    res.ticks = tick
    return res


__all__ = ["Step", "Traversal", "costs", "plan"]
