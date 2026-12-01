#!/usr/bin/env python3
"""The foundational operations of a meta-module, derived rather than written by hand.

A meta-module design supports a small number of things: it can take itself apart so its catoms
go somewhere else, it can be built from catoms arriving from somewhere, and it can let catoms
pass through on their way between neighbours. rePoSt calls these Dismantle, Build and Transfer,
and ships 87 hand-written tables covering them for every combination of shape, direction and
parity. This derives them instead.

The point of deriving them is that they are *reusable*. An operation is expressed relative to
the meta-module's own seed, so it is the same piece of geometry wherever the meta-module sits.
Derive once, store, and a structure-level planner -- MaxFlow, a time-expanded network, anything
-- can then treat each operation as a primitive with a known cost.

WHAT AN OPERATION IS, PRECISELY
-------------------------------
Each is defined only by the meta-module design and a direction, never by the structure it ends
up in:

  DESTRUCT   The meta-module is full. Its catoms leave, one at a time, through the cells it
             shares with its neighbour in direction D. Read off rePoSt's own tables, this is
             what Dismantle means: all ten journeys in Dismantle_Up_Zeven end at a single
             gateway cell, each catom routing there from its own position in the ring.

  CONSTRUCT  The inverse. The cells are empty and catoms arrive through the gateway, each
             routing from there to a position in the ring.

  BRIDGE     The meta-module stays full and a catom crosses it, entering from one neighbour and
             leaving toward another. This is Transfer, and it is the one whose table holds a
             sequence of successive arrivals rather than a fixed set of catoms.

The environment is the smallest one containing the operation: the meta-module plus the
neighbours the material comes from or goes to. Nothing further matters, because whether a
rotation is legal depends only on cells within a ball of radius 3 of the mover.

ORDER IS THE WHOLE DIFFICULTY
-----------------------------
A ring does not come apart in any order. Measured on rePoSt's ring, only 6 of its 10 catoms can
rotate at all while the ring is intact; the other 4 are enclosed and become free only once their
neighbours have gone. Construction has the mirror problem: fill the ring in the wrong order and
the last cell is walled in and cannot be entered. Choosing the order is what the search is for.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, FrozenSet, Iterable, List, Optional, Sequence, Set, Tuple

import plan
import rotation as cr
from metamodule import DIRECTIONS, Cell, MMCell, MetaModule

DESTRUCT, CONSTRUCT, BRIDGE = "destruct", "construct", "bridge"


@dataclass
class Journey:
    """One catom's route, in coordinates relative to the meta-module's seed."""
    path: List[Cell]

    @property
    def rotations(self) -> int:
        return len(self.path) - 1


@dataclass
class OperationPlan:
    """A derived operation: what each catom does, what it cost, and the space it needs.

    `footprint` is the point of storing these. A structure-level planner cannot schedule two
    operations that want the same space at the same time, so a cost alone is not enough to
    compose with -- it needs to know the volume each one sweeps. Every cell any catom occupies
    at any point during the operation is in the footprint, in seed-relative coordinates, so it
    can be placed at whichever meta-module is performing the operation and compared against
    another operation's footprint placed elsewhere.
    """
    kind: str
    design: str
    variant: str
    direction: str
    z_parity: int
    journeys: List[Journey] = field(default_factory=list)
    rotations: int = 0
    proven_minimal: bool = False
    feasible: bool = True
    reason: str = ""
    seconds: float = 0.0
    footprint: FrozenSet[Cell] = frozenset()     #: every cell touched, seed-relative
    clearance: FrozenSet[Cell] = frozenset()     #: footprint plus the ball a rotation reads

    @property
    def key(self) -> str:
        """A stable name, in the spirit of rePoSt's own table names."""
        return (f"{self.design}_{self.variant}_{self.kind}_{self.direction}"
                f"_Z{'odd' if self.z_parity else 'even'}")


def gateway_cells(design: MetaModule, mm: MMCell, origin: Cell, direction: str) -> Set[Cell]:
    """Where catoms cross between this meta-module and its neighbour in `direction`.

    Not a hand-picked cell: it is derived as those cells of the neighbour that a catom in this
    meta-module could rotate into, which is what "crossing" means operationally.
    """
    here = design.cells_of(mm, origin)
    there = design.cells_of(design.neighbour(mm, direction), origin)
    env = here | there
    out = set()
    for c in here:
        for n in cr.reachable(c, env - {c}):
            if n in there:
                out.add(n)
    # If the two do not touch closely enough for a direct rotation, fall back to the
    # neighbour's cells nearest to us -- material still has to arrive somewhere.
    if not out and there:
        d = min(plan.hop_distance(a, b) for a in here for b in there)
        out = {b for b in there if min(plan.hop_distance(a, b) for a in here) == d}
    return out


def surface_cells(design: MetaModule, mm: MMCell, origin: Cell, occ: Set[Cell],
                  toward: str) -> Set[Cell]:
    """Free cells on one side of a meta-module, where travelling catoms actually are.

    In a porous structure catoms move across the SURFACE: the meta-modules are rings with gaps,
    so the useful cells are the empty ones touching the structure, not the structure itself. A
    cell belongs to the `toward` side if it is nearer that neighbour than the meta-module's own
    centre -- which is what "arriving from" and "leaving toward" mean operationally.
    """
    here = design.cells_of(mm, origin)
    there = design.cells_of(design.neighbour(mm, toward), origin)
    # A crossing cell is free, touches THIS meta-module, and touches the neighbour in that
    # direction. Earlier attempts classified by direction from the centroid, which was far too
    # loose: a cell just below centre and one just above are adjacent, so a "crossing" collapsed
    # to a single rotation, and perpendicular pairs shared cells outright. Requiring contact with
    # the neighbour is what "arriving from there" actually means, and the sides cannot overlap
    # unless the two neighbours touch each other.
    out = set()
    for c in here:
        for con in range(12):
            n = cr.neighbor_pos(c, con)
            if n in occ:
                continue
            if any(plan.hop_distance(n, t) <= 1 for t in there):
                out.add(n)
    return out


def derive_bridge(design: MetaModule, entry: str, exit_: str, *, z_parity: int = 0,
                  origin: Cell = (10, 6, 4)) -> OperationPlan:
    """One catom crossing a full meta-module, entering from one side and leaving by another.

    This is rePoSt's Transfer, and it is what makes a flow possible at all: without it material
    can only move into an adjacent gap, never be relayed through the structure. A flow
    formulation needs the cost and the footprint of ONE crossing; many catoms crossing is that,
    repeated and overlapped.

    Cheaper than destruct rather than harder, despite the 23 hand-written tables it corresponds
    to -- a single catom's shortest rotation path over an occupied surface, not an ordering
    problem over ten of them.
    """
    mm: MMCell = (0, 0, z_parity)
    res = OperationPlan(kind=BRIDGE, design=design.name.split()[0], variant=design.variant(mm),
                        direction=f"{entry}2{exit_}", z_parity=z_parity)
    if entry == exit_:
        res.feasible, res.reason = False, "entry and exit are the same side"
        return res

    occ = design.neighbourhood(design, mm, origin, (entry, exit_)) if False else         design.neighbourhood(mm, origin, (entry, exit_))
    starts = surface_cells(design, mm, origin, occ, entry)
    goals = surface_cells(design, mm, origin, occ, exit_)
    if not starts or not goals:
        res.feasible, res.reason = False, (
            f"no surface on the {'entry' if not starts else 'exit'} side")
        return res

    best = None
    for st in sorted(starts):
        paths = plan._rotation_paths(st, occ, set(goals))
        for g, path in paths.items():
            if best is None or len(path) < len(best):
                best = path
    if best is None:
        res.feasible, res.reason = False, f"no route across from {entry} to {exit_}"
        return res

    res.journeys = [Journey([design.relative(mm, origin, c) for c in best])]
    res.rotations = len(best) - 1
    res.proven_minimal = True          # a shortest path in the rotation graph is exactly minimal
    touched = set(best)
    res.footprint = frozenset(design.relative(mm, origin, c) for c in touched)
    ball = set(touched)
    for c in touched:
        for con in range(12):
            ball.add(cr.neighbor_pos(c, con))
    res.clearance = frozenset(design.relative(mm, origin, c) for c in ball)
    return res


def derive(design: MetaModule, kind: str, direction: str, *, z_parity: int = 0,
           origin: Cell = (10, 6, 4), budget_s: float = 600.0) -> OperationPlan:
    """Derive one foundational operation for this design, in the fewest rotations.

    The meta-module is placed at a position with the requested z parity, since the FCC
    neighbourhood depends on it and an operation at odd z is genuinely a different problem from
    its even-z twin rather than a translation of it.
    """
    mm: MMCell = (0, 0, z_parity)
    variant = design.variant(mm)
    here = design.cells_of(mm, origin)
    gate = gateway_cells(design, mm, origin, direction)
    res = OperationPlan(kind=kind, design=design.name.split()[0], variant=variant,
                        direction=direction, z_parity=z_parity)
    if not gate:
        res.feasible, res.reason = False, f"no crossing cells toward {direction}"
        return res

    # The neighbour is present: it provides the pivots the crossing rotations turn around.
    neighbour = design.cells_of(design.neighbour(mm, direction), origin)

    # Destruct and construct are the SAME motion seen from two ends. rePoSt's
    # Dismantle_Up_Zeven sends all ten journeys to (1,-1,5), which is a cell of the meta-module
    # ABOVE -- so dismantling upward means moving into the space above, and that space is the
    # meta-module being built. The two tables exist because the emptying meta-module and the
    # filling one each express the motion relative to their own seed, not because the catoms do
    # anything different. So one derivation serves both, and the counts match: as many catoms as
    # there are cells to put them in.
    if kind in (DESTRUCT, CONSTRUCT):
        occ, source, target = set(here), set(here), set(neighbour)
    elif kind == BRIDGE:
        res.feasible, res.reason = False, "bridge is a pipeline of arrivals, not yet modelled"
        return res
    else:
        raise ValueError(f"unknown operation {kind!r}")

    t = plan.plan_transfer(occ, source, target, budget_s=budget_s)
    res.seconds = t.seconds
    if not t.feasible:
        res.feasible, res.reason = False, t.reason
        return res
    # DESTRUCT is expressed relative to the meta-module losing its catoms, CONSTRUCT relative
    # to the one gaining them -- the same motion in the frame of whichever one is acting.
    frame = mm if kind == DESTRUCT else design.neighbour(mm, direction)
    res.journeys = [Journey([design.relative(frame, origin, c) for c in leg.path])
                    for leg in t.legs]
    res.rotations = t.rotations
    res.proven_minimal = t.proven_optimal

    # The swept volume, and the slightly larger volume a rotation actually READS. Legality
    # depends on the occupancy within a ball of radius 3 of the mover, so two operations whose
    # footprints merely fail to overlap can still interfere -- one can remove a pivot the other
    # was about to turn around. Clearance is what a scheduler must keep apart; footprint is what
    # is physically occupied.
    touched = {c for j in res.journeys for c in j.path}
    res.footprint = frozenset(touched)
    ball = set(touched)
    for c in touched:
        for con in range(12):
            ball.add(cr.neighbor_pos(c, con))
    res.clearance = frozenset(ball)
    return res


def catalogue(design: MetaModule, kinds: Sequence[str] = (DESTRUCT, CONSTRUCT),
              directions: Sequence[str] = ("UP", "DOWN", "BACK", "FRONT", "LEFT", "RIGHT"),
              parities: Sequence[int] = (0, 1), budget_s: float = 600.0,
              verbose: bool = True) -> List[OperationPlan]:
    """Every foundational operation of a design, derived.

    This is the deliverable: a design goes in, its operations come out, each with a cost and
    whether that cost is proven minimal. Cases that cannot be done at all are reported rather
    than omitted -- an operation missing without explanation is how rePoSt's hand-written set
    ends up with silent gaps.
    """
    out = []
    for kind in kinds:
        for direction in directions:
            for parity in parities:
                p = derive(design, kind, direction, z_parity=parity, budget_s=budget_s)
                out.append(p)
                if verbose:
                    status = (f"{p.rotations:>4} rotations"
                              f"{'  (proven minimal)' if p.proven_minimal else '  (not proven)'}"
                              if p.feasible else f"  --  {p.reason}")
                    print(f"  {p.key:<44}{status}")
    return out


__all__ = ["DESTRUCT", "CONSTRUCT", "BRIDGE", "Journey", "OperationPlan",
           "gateway_cells", "derive", "catalogue"]
