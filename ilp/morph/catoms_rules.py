"""An exact Python reimplementation of VisibleSim's `Catoms3DMotionEngine::canMoveTo`.

Learning the rule statistically got close but never exact, because legality is a disjunction over
(pivot x face type) and each term has its own set of cells that must be free -- a shape no single
fitted conjunction can take. So this ports the rule itself, from
`simulatorCore/src/robots/catoms3D/catoms3DMotionRules.cpp`.

A rotation of module `m` to `tPos` is legal when some module `pivot`, adjacent to both, offers a
connector path from the connector facing `m` to the connector facing `tPos`, AND `m` can itself
follow that path. Each side contributes its own free-space requirement:

  pivot side  (`getValidSurfaceLinksOnCatom`)  the destination cell must be in the grid and empty,
              and so must the cells at the connectors listed in tabConnectors3 / tabConnectors4
              for that link -- all cells adjacent to the PIVOT.
  mobile side (`Catoms3DMotionRulesLink::isValid`) the cell the module's own destination connector
              faces, plus its link's blocking connectors, must be empty -- cells adjacent to M.

Both sides are tried for a hexagonal-face and an octahedral-face link, and either suffices.

Connector indices are geometric: `getNeighborPos(i)` was dumped from the simulator (MORPH_DUMPRULES)
and is exactly `NCELLS_EVEN[i]` / `NCELLS_ODD[i]`, the neighbour table already in `lattice.py`.
Every module is treated as having orientation 0, which is sound because reachable POSITIONS were
measured to be orientation-independent: 1907 modules over three randomised trials produced
identical reach sets. Orientation cancels between the two mirror lookups, so it need not appear in
the planner's state at all.

`selftest()` checks this implementation against the simulator on random configurations.
"""
from __future__ import annotations

from functools import lru_cache
from typing import Callable, Dict, List, Optional, Sequence, Set, Tuple

from .lattice import Cell, antipodal_pairs, offsets_for

# ---------------------------------------------------------------- static tables (verbatim)

TAB_CONNECTORS3: Tuple[Tuple[int, ...], ...] = (
    (0, 2, 5), (0, 9, 10), (1, 2, 3), (1, 10, 11),
    (3, 4, 6), (6, 8, 11), (4, 5, 7), (7, 8, 9),
)
TAB_CONNECTORS4: Tuple[Tuple[int, ...], ...] = (
    (0, 1, 2, 10), (1, 3, 6, 11), (4, 6, 7, 8),
    (0, 5, 7, 9), (8, 9, 10, 11), (2, 3, 4, 5),
)
NEIGHBOR_CONNECTOR: Tuple[Tuple[int, ...], ...] = (
    (5, 2, 1, 10, 9, 7), (11, 10, 0, 2, 3, 6), (0, 5, 4, 3, 1, 10), (4, 6, 11, 1, 2, 5),
    (6, 3, 2, 5, 7, 8), (2, 0, 9, 7, 4, 3), (3, 4, 7, 8, 11, 1), (9, 8, 6, 4, 5, 0),
    (7, 9, 10, 11, 6, 4), (8, 7, 5, 0, 10, 11), (1, 11, 8, 9, 0, 2), (10, 1, 3, 6, 8, 9),
)
# ConnectorDirection: NORTH_WEST, NORTH_EAST, EAST, SOUTH_EAST, SOUTH_WEST, WEST
NW, NE, EAST, SE, SW, WEST = range(6)
#: getMirrorConnectorDirection with inverted == false (always, since orientations are all 0)
MIRROR_DIR = {NW: NE, NE: NW, SW: SE, SE: SW, EAST: WEST, WEST: EAST}

HEXA, OCTA = "hexa", "octa"


def _find_tab3(id1: int, id2: int) -> Tuple[int, ...]:
    for row in TAB_CONNECTORS3:
        if id1 in row and id2 in row:
            return row
    raise KeyError((id1, id2))


def _find_tab4(id1: int, id2: int) -> Tuple[int, ...]:
    for row in TAB_CONNECTORS4:
        if id1 in row and id2 in row:
            return row
    raise KeyError((id1, id2))


class Link:
    """One motion-rule link: a connector path conFrom -> conTo on a module."""
    __slots__ = ("frm", "to", "kind", "blocking")

    def __init__(self, frm: int, to: int, kind: str, blocking: Sequence[int]):
        self.frm, self.to, self.kind = frm, to, kind
        # addLink() drops the destination connector from the blocking list
        self.blocking = tuple(b for b in blocking if b != to)

    def __repr__(self) -> str:
        return f"Link({self.frm}->{self.to},{self.kind})"


def _build_links() -> Dict[int, List[Link]]:
    links: Dict[int, List[Link]] = {i: [] for i in range(12)}

    def add(frm: int, to: int, kind: str, bc: Sequence[int]) -> None:
        links[frm].append(Link(frm, to, kind, bc))

    def add_links3(id1: int, id2: int, id3: int) -> None:
        bc1 = list(_find_tab4(id2, id3)) + [(id1 + 6) % 12]
        bc2 = list(_find_tab4(id1, id3)) + [(id2 + 6) % 12]
        bc3 = list(_find_tab4(id1, id2)) + [(id3 + 6) % 12]
        for frm, to, bc in ((id1, id2, bc1), (id2, id1, bc2), (id1, id3, bc1),
                            (id3, id1, bc3), (id2, id3, bc2), (id3, id2, bc3)):
            add(frm, to, HEXA, bc)

    def add_links4(id1: int, id2: int, id3: int, id4: int) -> None:
        def bc(a: int, b: int, c: int, d: int, own: int) -> List[int]:
            # findTab3(a,b), then findTab3(b,c) minus b, then the connector opposite `own`
            return (list(_find_tab3(a, b))
                    + [x for x in _find_tab3(b, c) if x != b]
                    + [(own + 6) % 12])
        bc1 = bc(id2, id3, id4, 0, id1)
        bc2 = bc(id3, id4, id1, 0, id2)
        bc3 = bc(id4, id1, id2, 0, id3)
        bc4 = bc(id1, id2, id3, 0, id4)
        for frm, to, b in ((id1, id2, bc1), (id2, id1, bc2), (id1, id3, bc1), (id3, id1, bc3),
                           (id1, id4, bc1), (id4, id1, bc4), (id2, id3, bc2), (id3, id2, bc3),
                           (id2, id4, bc2), (id4, id2, bc4), (id3, id4, bc3), (id4, id3, bc4)):
            add(frm, to, OCTA, b)

    for t in ((1, 2, 3), (7, 4, 5), (0, 5, 2), (6, 3, 4),
              (1, 11, 10), (7, 9, 8), (0, 10, 9), (6, 8, 11)):
        add_links3(*t)
    for q in ((0, 2, 1, 10), (6, 4, 7, 8), (1, 3, 6, 11),
              (7, 5, 0, 9), (2, 5, 4, 3), (8, 9, 10, 11)):
        add_links4(*q)
    return links


LINKS = _build_links()

#: Catoms3DMotionEngine::relReachablePosition -- the candidate offsets canMoveTo is ever asked about
REL_REACHABLE: Tuple[Cell, ...] = (
    (-1, -1, 1), (-1, 1, 1), (-1, 0, 1), (0, 0, 1), (0, 1, 1), (0, -1, 1), (1, 0, 1), (1, 1, 1),
    (-1, -1, -1), (-1, 0, -1), (0, 0, -1), (0, 1, -1), (0, -1, -1), (1, 0, -1), (1, 1, -1),
    (-1, -1, 0), (-1, 0, 0), (-1, 1, 0), (0, -1, 0), (0, 0, -2), (0, 0, 2), (0, 1, 0),
    (1, -1, 0), (1, 0, 0), (1, 1, 0),
)


# ---------------------------------------------------------------- connector geometry

def neighbor_pos(cell: Cell, con: int) -> Cell:
    d = offsets_for(cell)[con]
    return (cell[0] + d[0], cell[1] + d[1], cell[2] + d[2])


@lru_cache(maxsize=None)
def _con_index(parity: int) -> Dict[Cell, int]:
    offs = offsets_for((0, 0, parity))
    return {d: i for i, d in enumerate(offs)}


def connector_id(cell: Cell, pos: Cell) -> int:
    """Which connector of the module at `cell` faces `pos` (-1 if not a neighbour)."""
    d = (pos[0] - cell[0], pos[1] - cell[1], pos[2] - cell[2])
    return _con_index(cell[2] % 2).get(d, -1)


def _connector_direction(anchor: int, con_to: int) -> int:
    row = NEIGHBOR_CONNECTOR[anchor]
    for d in range(6):
        if row[d] == con_to:
            return d
    return -1


# ---------------------------------------------------------------- the rule

InGrid = Callable[[Cell], bool]


def _surface_link_ok(pivot: Cell, link: Link, occ: Set[Cell], in_grid: InGrid) -> bool:
    """getValidSurfaceLinksOnCatom: this link is usable on this pivot given the occupancy."""
    dest = neighbor_pos(pivot, link.to)
    if not in_grid(dest) or dest in occ:
        return False
    tab = _find_tab4(link.frm, link.to) if link.kind == OCTA else _find_tab3(link.frm, link.to)
    for cid in tab:
        if cid != link.frm and cid != link.to and neighbor_pos(pivot, cid) in occ:
            return False
    return True


def _module_link_ok(m: Cell, link: Link, occ: Set[Cell]) -> bool:
    """Catoms3DMotionRulesLink::isValid -- destination and blocking connectors of M must be free."""
    if neighbor_pos(m, link.to) in occ:
        return False
    return all(neighbor_pos(m, b) not in occ for b in link.blocking)


def is_between_opposite_blocks(t_pos: Cell, occ: Set[Cell], mover: Optional[Cell] = None) -> bool:
    """Catoms3DMotionEngine::isBetweenOppositeOrDiagonalBlocks.

    A cell is unenterable when two OPPOSITE neighbours of it are both occupied -- the "three
    successive slots, first and third occupied" rule. The mover's own cell does not count: it is
    about to become empty.

    The opposite pairs come from `antipodal_pairs`, which derives them per z parity from world
    coordinates. Upstream hardcodes a single list (the odd-z one) for every cell; see
    ilp/patches/tight_space_parity.py, which this mirrors.
    """
    for p, q in antipodal_pairs(t_pos):
        if p != mover and q != mover and p in occ and q in occ:
            return True
    return False


def can_move_to(m: Cell, t_pos: Cell, occ: Set[Cell], in_grid: InGrid = lambda c: True) -> bool:
    """Exactly Catoms3DMotionEngine::canMoveTo(m, tPos, Any)."""
    if not in_grid(t_pos) or t_pos in occ:
        return False
    if is_between_opposite_blocks(t_pos, occ, mover=m):
        return False
    t_nbrs = set()
    for i in range(12):
        t_nbrs.add(neighbor_pos(t_pos, i))
    for i in range(12):
        pivot = neighbor_pos(m, i)
        if pivot not in occ or pivot not in t_nbrs:
            continue
        con_from = connector_id(pivot, m)
        con_to = connector_id(pivot, t_pos)
        if con_from < 0 or con_to < 0:
            continue
        m_con_from = connector_id(m, pivot)
        if m_con_from < 0:
            continue
        for piv_link in LINKS[con_from]:
            if piv_link.to != con_to:
                continue
            if not _surface_link_ok(pivot, piv_link, occ, in_grid):
                continue
            # the mobile module must be able to follow the mirrored path
            d = _connector_direction(piv_link.frm, piv_link.to)
            if d < 0:
                continue
            m_con_to = NEIGHBOR_CONNECTOR[m_con_from][MIRROR_DIR[d]]
            for link in LINKS[m_con_from]:
                if (link.to == m_con_to and link.kind == piv_link.kind
                        and _module_link_ok(m, link, occ)):
                    return True
    return False


@lru_cache(maxsize=None)
def move_variants(u: Cell, v: Cell) -> Tuple[Tuple[Cell, frozenset], ...]:
    """Every way the rotation u -> v could be carried: (pivot, cells that must be empty).

    This is `can_move_to` with the occupancy factored out, so the planner can turn each way into
    linear constraints: the pivot must be occupied and each listed cell empty. The move is legal
    exactly when at least one of these holds, which is a disjunction an ILP can express directly.
    """
    out: List[Tuple[Cell, frozenset]] = []
    for i in range(12):
        p = neighbor_pos(u, i)
        con_from, con_to = connector_id(p, u), connector_id(p, v)
        m_con_from = connector_id(u, p)
        if con_from < 0 or con_to < 0 or m_con_from < 0:
            continue
        for piv_link in LINKS[con_from]:
            if piv_link.to != con_to:
                continue
            d = _connector_direction(piv_link.frm, piv_link.to)
            if d < 0:
                continue
            m_con_to = NEIGHBOR_CONNECTOR[m_con_from][MIRROR_DIR[d]]
            for link in LINKS[m_con_from]:
                if link.to != m_con_to or link.kind != piv_link.kind:
                    continue
                need = {v, neighbor_pos(u, link.to)}
                tab = (_find_tab4(piv_link.frm, piv_link.to) if piv_link.kind == OCTA
                       else _find_tab3(piv_link.frm, piv_link.to))
                need |= {neighbor_pos(p, c) for c in tab
                         if c != piv_link.frm and c != piv_link.to}
                need |= {neighbor_pos(u, b) for b in link.blocking}
                if p in need:
                    continue         # would require its own pivot to be empty: never usable
                out.append((p, frozenset(need)))
    return tuple(out)


def reachable(m: Cell, occ: Set[Cell], in_grid: InGrid = lambda c: True) -> Set[Cell]:
    """Exactly Catoms3DMotionEngine::getAllReachablePositions."""
    out = set()
    for d in REL_REACHABLE:
        t = (m[0] + d[0], m[1] + d[1], m[2] + d[2])
        if can_move_to(m, t, occ, in_grid):
            out.add(t)
    return out


def selftest(n_configs: int = 200, seed: int = 11) -> bool:
    """Compare against the simulator itself on random configurations."""
    import random
    from .probe import random_blob, observe

    rng = random.Random(seed)
    obs, (gx, gy, gz) = observe(
        [random_blob(rng.randint(6, 26), rng) for _ in range(n_configs)], "selftest")
    in_grid = lambda c: 0 <= c[0] < gx and 0 <= c[1] < gy and 0 <= c[2] < gz
    bad = mods = total = 0
    for cfg, reach in obs:
        for u, got in reach.items():
            mods += 1
            want = reachable(u, cfg, in_grid)
            total += len(got)
            if want != got:
                bad += 1
                if bad <= 5:
                    print(f"  {u}: missing {sorted(want - got)} extra {sorted(got - want)}")
    print(f"{mods} modules, {total} reachable positions, {bad} disagreeing with VisibleSim")
    return bad == 0


if __name__ == "__main__":
    import sys
    ok = selftest(int(sys.argv[1]) if len(sys.argv) > 1 else 200)
    print("EXACT MATCH" if ok else "MISMATCH")
    sys.exit(0 if ok else 1)
