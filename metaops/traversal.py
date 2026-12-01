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

    # Bound the search. Every cell outside the structure is traversable, so without a limit the
    # Dijkstra wanders an unbounded lattice -- asked to cross a wall it simply never returned.
    # A margin of two around everything of interest is ample for going round an obstruction.
    region = list(blocked) + [start, goal]
    lo = tuple(min(c[i] for c in region) - 2 for i in range(3))
    hi = tuple(max(c[i] for c in region) + 2 for i in range(3))

    def inside(c: MMCell) -> bool:
        return all(lo[i] <= c[i] <= hi[i] for i in range(3))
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
            if nxt in blocked or not inside(nxt):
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


OPPOSITE = {"UP": "DOWN", "DOWN": "UP", "LEFT": "RIGHT", "RIGHT": "LEFT",
            "BACK": "FRONT", "FRONT": "BACK"}


def relay(design: MetaModule, bridges: Sequence[ops.OperationPlan],
          occupied: Iterable[MMCell], source: MMCell, sink: MMCell,
          origin: Cell = (10, 6, 4)) -> Traversal:
    """Route material THROUGH the structure, from a source meta-module to a sink.

    This is what a flow formulation needs and what `plan` cannot do. `plan` relocates a whole
    meta-module into adjacent free space, so it goes AROUND an obstruction -- asked to cross a
    wall of twelve meta-modules it went down, along and back up for 220 rotations. Material in
    rePoSt does not go around: it is handed through the occupied meta-modules, which is what the
    crossings derived by `operations.derive_bridge` describe.

    The cost of a crossing depends on which side the material arrives from as well as where it
    leaves, so the search runs over (meta-module, arrival side) rather than meta-module alone.
    For rePoSt's ring the asymmetry is large: entering from below and leaving above costs one
    rotation, straight through the hole, while entering left and leaving right costs seven,
    because that has to go around.
    """
    table = {(p.direction.split("2")[0], p.direction.split("2")[1], p.z_parity): p
             for p in bridges if p.feasible and "2" in p.direction}
    occ = set(occupied)
    res = Traversal(start=source, goal=sink)
    if not table:
        res.feasible, res.reason = False, "no crossings available"
        return res
    if source not in occ or sink not in occ:
        res.feasible, res.reason = False, "source and sink must both be in the structure"
        return res

    # (cell, side the material arrived from) -> cost. The start has no arrival side.
    start_state = (source, None)
    dist: Dict[Tuple[MMCell, Optional[str]], int] = {start_state: 0}
    prev: Dict[Tuple[MMCell, Optional[str]], Tuple] = {}
    heap: List[Tuple[int, MMCell, Optional[str]]] = [(0, source, None)]
    goal_state = None
    while heap:
        d, cur, came = heapq.heappop(heap)
        if d > dist.get((cur, came), 1 << 30):
            continue
        if cur == sink and came is not None:
            goal_state = (cur, came)
            break
        for name in DIRECTIONS:
            nxt = design.neighbour(cur, name)
            if nxt not in occ:
                continue                    # material travels through the structure, not beside it
            if came is None:
                step = 0                    # leaving the source: its own destruct pays for that
            else:
                op = table.get((came, name, cur[2] % 2)) or table.get((came, name, 0))
                if op is None:
                    continue
                # A derived cost of zero means the entry and exit boundary regions OVERLAP --
                # the two neighbours effectively touch, so no transit through this meta-module
                # is needed. It does not mean a catom crosses for nothing. Left at zero the
                # router chains such crossings and wanders: it found a six-hop route costing
                # three rotations for a two-hop straight line. A catom cannot traverse a
                # meta-module without moving, so one rotation is the floor.
                step = max(op.rotations, 1)
            ns = (nxt, OPPOSITE[name])
            nd = d + step
            if nd < dist.get(ns, 1 << 30):
                dist[ns] = nd
                prev[ns] = ((cur, came), name, step)
                heapq.heappush(heap, (nd, nxt, OPPOSITE[name]))

    if goal_state is None:
        res.feasible, res.reason = False, f"no route through the structure from {source} to {sink}"
        return res

    chain = []
    st = goal_state
    while st in prev:
        back, name, step = prev[st]
        chain.append((back[0], st[0], name, step))
        st = back
    chain.reverse()

    tick = 0
    for frm, to, name, step in chain:
        seed = design.seed_of(frm, origin)
        op = table.get((OPPOSITE[name], name, frm[2] % 2))
        place = lambda s: frozenset((c[0] + seed[0], c[1] + seed[1], c[2] + seed[2]) for c in s)
        res.steps.append(Step(frm=frm, to=to, direction=name, rotations=step,
                              start_tick=tick, end_tick=tick + max(step, 1),
                              cells=place(op.footprint) if op else frozenset(),
                              reads=place(op.clearance) if op else frozenset()))
        tick += max(step, 1)
    res.rotations = dist[goal_state]
    res.ticks = tick
    return res


__all__ = ["Step", "Traversal", "costs", "plan", "relay", "OPPOSITE"]
