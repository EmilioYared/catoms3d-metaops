"""FCC lattice geometry for the shape-morphing planner.

Matches VisibleSim's `FCCLattice` exactly (simulatorCore/src/grid/lattice.h): 12 neighbours per
cell, with the neighbour offsets depending on the parity of z, and the same grid->world mapping.
Getting this right matters because the "tight space" rule is defined GEOMETRICALLY (three
successive slots along a direction), so we must know which neighbour offsets are true opposites.

Rather than hard-coding opposite pairs (they are NOT simply i and i+6 in grid coordinates,
because the lattice is parity-skewed), we derive them from world coordinates: two neighbour
offsets are antipodal iff their world displacements are exact negatives. `self_test()` asserts
that all 12 neighbours are equidistant and that they form exactly 6 antipodal pairs.
"""
from __future__ import annotations

import math
from collections import deque
from typing import Dict, Iterable, List, Sequence, Set, Tuple

Cell = Tuple[int, int, int]

SQRT2_2 = math.sqrt(2.0) / 2.0

# Neighbour offsets, verbatim from VisibleSim FCCLattice (nCellsEven / nCellsOdd).
NCELLS_EVEN: List[Cell] = [
    (1, 0, 0), (0, 1, 0), (0, 0, 1), (-1, 0, 1), (-1, -1, 1), (0, -1, 1),
    (-1, 0, 0), (0, -1, 0), (-1, -1, -1), (0, -1, -1), (0, 0, -1), (-1, 0, -1),
]
NCELLS_ODD: List[Cell] = [
    (1, 0, 0), (0, 1, 0), (1, 1, 1), (0, 1, 1), (0, 0, 1), (1, 0, 1),
    (-1, 0, 0), (0, -1, 0), (0, 0, -1), (1, 0, -1), (1, 1, -1), (0, 1, -1),
]


def offsets_for(cell: Cell) -> List[Cell]:
    """The 12 neighbour offsets valid at this cell (depends on z parity)."""
    return NCELLS_EVEN if cell[2] % 2 == 0 else NCELLS_ODD


def neighbors(cell: Cell) -> List[Cell]:
    x, y, z = cell
    return [(x + dx, y + dy, z + dz) for dx, dy, dz in offsets_for(cell)]


def grid_to_world(cell: Cell) -> Tuple[float, float, float]:
    """Grid cell -> physical position (VisibleSim FCCLattice::gridToUnscaledWorldPosition)."""
    x, y, z = cell
    wz = SQRT2_2 * (z + 0.5)
    if z % 2 == 0:
        return (x + 0.5, y + 0.5, wz)
    return (x + 1.0, y + 1.0, wz)


def antipodal_pairs(cell: Cell) -> List[Tuple[Cell, Cell]]:
    """The 6 pairs of neighbour CELLS that lie on exactly opposite sides of `cell`.

    A module may not enter `cell` if both members of any such pair are occupied (the
    "three successive slots, first and third occupied" rule).
    """
    origin = grid_to_world(cell)
    nbrs = neighbors(cell)
    deltas = [tuple(round(w - o, 9) for w, o in zip(grid_to_world(n), origin)) for n in nbrs]
    pairs: List[Tuple[Cell, Cell]] = []
    used: Set[int] = set()
    for i, di in enumerate(deltas):
        if i in used:
            continue
        neg = tuple(-v + 0.0 for v in di)
        for j in range(i + 1, len(deltas)):
            if j in used:
                continue
            if all(abs(a - b) < 1e-9 for a, b in zip(deltas[j], neg)):
                pairs.append((nbrs[i], nbrs[j]))
                used.add(i)
                used.add(j)
                break
    return pairs


# --- structure-level helpers -------------------------------------------------


def is_connected(cells: Iterable[Cell]) -> bool:
    """One connected component (adjacency = FCC neighbourhood)."""
    s = set(cells)
    if not s:
        return True
    start = next(iter(s))
    seen = {start}
    q = deque([start])
    while q:
        c = q.popleft()
        for n in neighbors(c):
            if n in s and n not in seen:
                seen.add(n)
                q.append(n)
    return len(seen) == len(s)


def components(cells: Iterable[Cell]) -> int:
    s = set(cells)
    seen: Set[Cell] = set()
    n = 0
    for start in s:
        if start in seen:
            continue
        n += 1
        seen.add(start)
        q = deque([start])
        while q:
            c = q.popleft()
            for nb in neighbors(c):
                if nb in s and nb not in seen:
                    seen.add(nb)
                    q.append(nb)
    return n


def articulation_points(cells: Iterable[Cell]) -> Set[Cell]:
    """Modules whose removal alone would split the structure (iterative Tarjan)."""
    s = list(set(cells))
    idx = {c: i for i, c in enumerate(s)}
    n = len(s)
    adj: List[List[int]] = [[] for _ in range(n)]
    for c in s:
        for nb in neighbors(c):
            j = idx.get(nb)
            if j is not None:
                adj[idx[c]].append(j)

    disc = [0] * n
    low = [0] * n
    is_ap = [False] * n
    timer = 1
    for root in range(n):
        if disc[root]:
            continue
        stack = [(root, -1, iter(adj[root]))]
        disc[root] = low[root] = timer
        timer += 1
        root_children = 0
        while stack:
            u, parent, it = stack[-1]
            advanced = False
            for v in it:
                if not disc[v]:
                    disc[v] = low[v] = timer
                    timer += 1
                    if u == root:
                        root_children += 1
                    stack.append((v, u, iter(adj[v])))
                    advanced = True
                    break
                if v != parent:
                    low[u] = min(low[u], disc[v])
            if not advanced:
                stack.pop()
                if stack:
                    p = stack[-1][0]
                    low[p] = min(low[p], low[u])
                    if p != root and low[u] >= disc[p]:
                        is_ap[p] = True
        if root_children > 1:
            is_ap[root] = True
    return {s[i] for i in range(n) if is_ap[i]}


def hop_distances(sources: Iterable[Cell], allowed: Set[Cell] | None = None,
                  limit: int | None = None) -> Dict[Cell, int]:
    """Multi-source BFS hop distance over the lattice (optionally restricted to `allowed`)."""
    dist: Dict[Cell, int] = {}
    q = deque()
    for s in sources:
        dist[s] = 0
        q.append(s)
    while q:
        c = q.popleft()
        d = dist[c]
        if limit is not None and d >= limit:
            continue
        for n in neighbors(c):
            if allowed is not None and n not in allowed:
                continue
            if n not in dist:
                dist[n] = d + 1
                q.append(n)
    return dist


def ball(cell: Cell, radius: int) -> Set[Cell]:
    """All cells within `radius` hops of `cell` (including itself)."""
    return set(hop_distances([cell], limit=radius).keys())


def is_tight(cell: Cell, occupied: Set[Cell]) -> bool:
    """True if `cell` is a tight space: some antipodal neighbour pair is both occupied."""
    for a, b in antipodal_pairs(cell):
        if a in occupied and b in occupied:
            return True
    return False


# --- self test ---------------------------------------------------------------


def self_test() -> None:
    """Verify the lattice geometry we depend on."""
    for cell in [(0, 0, 0), (3, 2, 1), (-2, 5, 4), (7, -3, 7)]:
        nbrs = neighbors(cell)
        assert len(nbrs) == 12, "FCC must have 12 neighbours"
        assert len(set(nbrs)) == 12, "neighbours must be distinct"
        o = grid_to_world(cell)
        d = [math.dist(grid_to_world(n), o) for n in nbrs]
        assert max(d) - min(d) < 1e-9, f"neighbours not equidistant at {cell}: {d}"
        pairs = antipodal_pairs(cell)
        assert len(pairs) == 6, f"expected 6 antipodal pairs at {cell}, got {len(pairs)}"
        flat = [c for p in pairs for c in p]
        assert sorted(flat) == sorted(nbrs), "antipodal pairs must cover all 12 neighbours"
        for a, b in pairs:
            wa, wb, wo = grid_to_world(a), grid_to_world(b), o
            mid = tuple((x + y) / 2 for x, y in zip(wa, wb))
            assert all(abs(m - c) < 1e-9 for m, c in zip(mid, wo)), "pair must straddle the cell"
        # adjacency is symmetric
        for n in nbrs:
            assert cell in neighbors(n), f"adjacency not symmetric {cell}<->{n}"
    print("lattice self-test: OK (12 equidistant neighbours, 6 antipodal pairs, symmetric)")


if __name__ == "__main__":
    self_test()
