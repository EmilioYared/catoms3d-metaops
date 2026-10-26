"""Read and write rePoSt manual-mode configurations.

rePoSt (the professor's meta-module reconfiguration code) can run without its own planner: you
hand it the plan in the config file. This module is the data layer for that format -- parsing it,
writing it, and checking a plan against the rules its USAGE.md states. The planning itself lives
in `morph.mm`; keeping them apart means the solver never has to know about XML.

THE FORMAT

A world file carries two lists of META-MODULE positions (not catom positions):

    <MMBlockList>    the initial shape
    <MMTargetList>   the goal shape

and two optional attributes on any block:

    role="source"        this MM is dismantled; its modules flow away. Must NOT be in the target.
    role="destination"   this existing MM builds the cell its `next` points at.
    next="x,y,z"         the neighbouring MM this one hands modules to. One unit step in x, y or
                         z: meta-modules sit on a 6-neighbour cubic lattice (they are 4 catom
                         cells apart in x and z and 3 in y, but that is rePoSt's business).

An MM with neither attribute relays if a flow passes through it, and otherwise stays put. A cell
that appears only in MMTargetList may also carry `next`, which chains building: once it is built
it keeps building the next cell behind it.

WHAT THE RULES ACTUALLY ARE

  source      in MMBlockList, absent from MMTargetList, tagged, with a next
  build cell  in MMTargetList, absent from MMBlockList; reached by a destination's next, or by
              build-through from another build cell
  next        must be adjacent, and there is at most ONE per MM -- so flows may MERGE at a
              shared MM but can never SPLIT there. The set of next edges is therefore a forest
              oriented towards the destinations.
"""
from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

MM = Tuple[int, int, int]

#: meta-modules are adjacent along the six axis directions
MM_NEIGHBOURS: Tuple[MM, ...] = ((1, 0, 0), (-1, 0, 0), (0, 1, 0),
                                 (0, -1, 0), (0, 0, 1), (0, 0, -1))


def mm_neighbours(p: MM):
    for d in MM_NEIGHBOURS:
        yield (p[0] + d[0], p[1] + d[1], p[2] + d[2])


def adjacent(a: MM, b: MM) -> bool:
    delta = (abs(a[0] - b[0]), abs(a[1] - b[1]), abs(a[2] - b[2]))
    return delta in {(1, 0, 0), (0, 1, 0), (0, 0, 1)}


@dataclass
class Plan:
    """A rePoSt manual-mode plan: the two shapes plus the per-MM role and next-hop."""
    initial: List[MM] = field(default_factory=list)
    target: List[MM] = field(default_factory=list)
    role: Dict[MM, str] = field(default_factory=dict)       # MM -> "source" | "destination"
    next_hop: Dict[MM, MM] = field(default_factory=dict)    # MM -> the MM it hands modules to

    @property
    def sources(self) -> List[MM]:
        """Dismantled MMs: tagged, present initially, absent from the goal."""
        init, tgt = set(self.initial), set(self.target)
        return sorted(m for m in init - tgt if self.role.get(m) == "source")

    @property
    def build_cells(self) -> List[MM]:
        """Cells that must be created: in the goal, absent initially."""
        return sorted(set(self.target) - set(self.initial))

    @property
    def destinations(self) -> List[MM]:
        return sorted(m for m, r in self.role.items() if r == "destination")


_BLOCK = re.compile(
    r'<block\s+position="(?P<pos>[^"]+)"'
    r'(?:[^>]*?\brole="(?P<role>[^"]+)")?'
    r'(?:[^>]*?\bnext="(?P<next>[^"]+)")?[^>]*/>')


def _cell(text: str) -> MM:
    x, y, z = (int(v) for v in text.split(","))
    return (x, y, z)


def _section(xml: str, tag: str) -> str:
    m = re.search(rf"<{tag}>(.*?)</{tag}>", xml, re.DOTALL)
    return m.group(1) if m else ""


def parse(path: str | Path) -> Plan:
    """Read a rePoSt world file into a Plan."""
    xml = Path(path).read_text(encoding="utf-8", errors="surrogateescape")
    plan = Plan()
    for tag, into in (("MMBlockList", plan.initial), ("MMTargetList", plan.target)):
        for m in _BLOCK.finditer(_section(xml, tag)):
            pos = _cell(m.group("pos"))
            into.append(pos)
            if m.group("role"):
                plan.role[pos] = m.group("role")
            if m.group("next"):
                plan.next_hop[pos] = _cell(m.group("next"))
    return plan


def validate(plan: Plan) -> List[str]:
    """Check a plan against the rules in rePoSt's USAGE.md. Returns the problems found."""
    errs: List[str] = []
    init, tgt = set(plan.initial), set(plan.target)

    if len(plan.initial) != len(init):
        errs.append("MMBlockList contains duplicate positions")
    if len(plan.target) != len(tgt):
        errs.append("MMTargetList contains duplicate positions")

    for m, nxt in plan.next_hop.items():
        if not adjacent(m, nxt):
            errs.append(f"next of {m} is {nxt}, which is not one unit step away")

    for m, role in plan.role.items():
        if role == "source":
            if m in tgt:
                errs.append(f"{m} is tagged source but also appears in MMTargetList")
            if m not in init:
                errs.append(f"{m} is tagged source but is not in MMBlockList")
            if m not in plan.next_hop:
                errs.append(f"source {m} has no next")
        elif role == "destination":
            if m not in init:
                errs.append(f"{m} is tagged destination but is not in MMBlockList")
            if m not in plan.next_hop:
                errs.append(f"destination {m} has no next")
        else:
            errs.append(f"{m} has unknown role {role!r}")

    # every cell that must be built has to be reachable: either a destination points at it, or
    # another build cell chains into it (build-through)
    pointed: Set[MM] = set(plan.next_hop.values())
    for cell in plan.build_cells:
        if cell not in pointed:
            errs.append(f"build cell {cell} is not the next of any MM: nothing will build it")

    # each MM has at most one next by construction (a dict), but the flow must still terminate
    for start in plan.sources:
        seen, cur = [start], plan.next_hop.get(start)
        while cur is not None and cur not in seen:
            seen.append(cur)
            cur = plan.next_hop.get(cur)
        if cur is not None:
            errs.append(f"the next chain from source {start} loops at {cur}")
    return errs


def summary(plan: Plan) -> str:
    return (f"{len(plan.initial)} MMs -> {len(plan.target)} MMs | "
            f"{len(plan.sources)} source(s), {len(plan.destinations)} destination(s), "
            f"{len(plan.build_cells)} cell(s) to build, {len(plan.next_hop)} next edge(s)")


def write(plan: Plan, path: str | Path, template: Optional[str | Path] = None,
          grid: str = "40,40,40") -> Path:
    """Write a Plan as a rePoSt world file.

    `parseUserElements` finds the lists by POSITION among the <world> children, not by tag name,
    so the camera, spotlight and bootstrap blockList must come first and in that order. Passing a
    `template` copies an existing file's preamble verbatim, which is the safest way to stay
    compatible with whatever rePoSt expects.
    """
    initial_set = set(plan.initial)

    def block(pos: MM, in_initial: bool) -> str:
        attrs = f'position="{pos[0]},{pos[1]},{pos[2]}"'
        if in_initial and pos in plan.role:
            attrs += f' role="{plan.role[pos]}"'
        # rePoSt collects next-edges from BOTH lists, so writing `next` on a cell present in both
        # would declare the same edge twice and inflate its capacity. An existing MM carries its
        # next in MMBlockList; only a cell that does not exist yet carries one in MMTargetList,
        # which is the build-through case.
        emit_next = in_initial or pos not in initial_set
        if emit_next and pos in plan.next_hop:
            nxt = plan.next_hop[pos]
            attrs += f' next="{nxt[0]},{nxt[1]},{nxt[2]}"'
        return f"\t\t<block {attrs} />\n"

    if template is not None:
        head = Path(template).read_text(encoding="utf-8", errors="surrogateescape")
        preamble = head[:head.index("<MMBlockList>")].rstrip() + "\n\n\t"
    else:
        preamble = (
            '<?xml version="1.0" standalone="no" ?>\n'
            '<visuals enableShadows="false" showGrid="false" windowSize="1800,1000"\n'
            '         backgroundColor="#ffffff" backgroundGradientColor="#32a8a2" />\n'
            f'<world gridSize="{grid}" windowSize="1800,900">\n'
            '\t<camera target="99.7739,207.101,45.0787" '
            'directionSpherical="-1.35211,1.35211,380" angle="35.000000" '
            'near="75.000000" far="1500.000000" />\n'
            '\t<spotlight target="200,200,100" directionSpherical="60,30,900" '
            'angle="33.690068" />\n'
            '\t<blockList color="0,255,0" size="1,1,1" blockSize="40,40,41" >\n'
            '\t\t<block position="10,6,4"/>\n'
            '\t</blockList>\n\n\t')

    body = ["<MMBlockList>\n"]
    body += [block(p, True) for p in plan.initial]
    body += ["\t</MMBlockList>\n\n\t", "<MMTargetList>\n"]
    body += [block(p, False) for p in plan.target]
    body += ["\t</MMTargetList>\n\n</world>\n"]

    out = Path(path)
    out.write_text(preamble + "".join(body), encoding="utf-8", errors="surrogateescape")
    return out


# ---------------------------------------------------------------- what rePoSt actually built

#: the ten catoms of a meta-module, relative to its seed. Verbatim from rePoStBlockCode.hpp;
#: which of the two applies depends on the parity of (x + y) of the MM (see Init::buildInitialMap)
FRONTBACK_MM: Tuple[MM, ...] = ((0, 0, 0), (1, 0, 0), (1, 0, 1), (2, 1, 2), (1, 0, 3),
                                (1, 0, 4), (0, 0, 4), (-1, -1, 3), (-1, -1, 2), (-1, -1, 1))
BACKFRONT_MM: Tuple[MM, ...] = ((0, 0, 0), (1, 0, 0), (1, -1, 1), (2, -1, 2), (1, -1, 3),
                                (1, 0, 4), (0, 0, 4), (-1, 0, 3), (-1, 1, 2), (-1, 0, 1))

#: where rePoSt puts the origin meta-module, from <blockList> in every one of his configs
DEFAULT_SEED: MM = (10, 6, 4)


def seed_of(mm: MM, origin: MM = DEFAULT_SEED) -> MM:
    """The catom cell holding this meta-module's seed (Init::getSeedPositionFromMMPosition)."""
    x, y, z = mm
    cell = (origin[0] + 4 * x, origin[1] + 3 * y, origin[2] + 4 * z)
    return (cell[0], cell[1] - 1, cell[2]) if z % 2 else cell


def catoms_of(mm: MM, origin: MM = DEFAULT_SEED) -> Set[MM]:
    """The ten catom cells a meta-module occupies."""
    shape = FRONTBACK_MM if (mm[0] + mm[1]) % 2 == 0 else BACKFRONT_MM
    s = seed_of(mm, origin)
    return {(s[0] + o[0], s[1] + o[1], s[2] + o[2]) for o in shape}


def read_exported_catoms(path: str | Path) -> Set[MM]:
    """Catom positions from a configuration VisibleSim exported with -e."""
    text = Path(path).read_text(encoding="utf-8", errors="surrogateescape")
    return {(int(a), int(b), int(c))
            for a, b, c in re.findall(r'position="(-?\d+),(-?\d+),(-?\d+)"', text)}


def shape_reached(exported: Set[MM], target: Iterable[MM],
                  origin: MM = DEFAULT_SEED) -> Tuple[bool, Set[MM], Set[MM]]:
    """Did a finished run land on the goal shape?

    Compares the catoms VisibleSim exported against the catoms the target meta-modules should
    occupy. Returns (matched, missing, unexpected). This is the check that separates "the
    simulation terminated" from "the reconfiguration succeeded" -- they are not the same claim,
    and only the second one is worth anything.
    """
    want: Set[MM] = set()
    for mm in target:
        want |= catoms_of(mm, origin)
    return (want == exported, want - exported, exported - want)
