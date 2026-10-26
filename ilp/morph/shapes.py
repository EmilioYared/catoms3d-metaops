"""Connected FCC shapes (A and B) for the morphing planner.

Every generator grows the shape by BFS from a seed, so the result is always CONNECTED and has
exactly N cells. Shapes are expressed in VisibleSim FCC grid coordinates, so they can be written
straight into a VisibleSim config.
"""
from __future__ import annotations

from collections import deque
from typing import Callable, List, Set

from .lattice import Cell, neighbors

Predicate = Callable[[Cell], bool]


def grow(seed: Cell, n: int, inside: Predicate) -> Set[Cell]:
    """BFS-grow a connected set of exactly `n` cells, all satisfying `inside`."""
    if not inside(seed):
        raise ValueError(f"seed {seed} not inside the region")
    out: Set[Cell] = {seed}
    q = deque([seed])
    while q and len(out) < n:
        c = q.popleft()
        for nb in sorted(neighbors(c)):          # sorted -> deterministic shapes
            if len(out) >= n:
                break
            if nb not in out and inside(nb):
                out.add(nb)
                q.append(nb)
    if len(out) < n:
        raise ValueError(f"region too small: got {len(out)} of {n} cells")
    return out


# --- region predicates -------------------------------------------------------


def slab(height: int = 1, z0: int = 0) -> Predicate:
    """A flat plate: a few layers thick, unlimited in x/y."""
    return lambda c: z0 <= c[2] < z0 + height and c[0] >= 0 and c[1] >= 0


def tower(footprint: int = 2, z0: int = 0) -> Predicate:
    """A tall column with a small square footprint."""
    return lambda c: c[2] >= z0 and 0 <= c[0] < footprint and 0 <= c[1] < footprint


def box(nx: int, ny: int, nz: int, z0: int = 0) -> Predicate:
    return lambda c: 0 <= c[0] < nx and 0 <= c[1] < ny and z0 <= c[2] < z0 + nz


def ell(arm: int = 6, thick: int = 2, z0: int = 0) -> Predicate:
    """An L: a horizontal arm along +x and a vertical arm up +z, sharing the corner."""
    def p(c: Cell) -> bool:
        x, y, z = c
        if not (0 <= y < thick):
            return False
        horizontal = z0 <= z < z0 + thick and 0 <= x < arm
        vertical = 0 <= x < thick and z0 <= z < z0 + arm
        return horizontal or vertical
    return p


def wall(length: int = 10, height: int = 6, z0: int = 0) -> Predicate:
    """A thin vertical wall in the x-z plane (1 cell thick in y)."""
    return lambda c: c[1] == 0 and 0 <= c[0] < length and z0 <= c[2] < z0 + height


SHAPES = {
    "slab": lambda n: grow((0, 0, 0), n, slab(height=1)),
    "slab2": lambda n: grow((0, 0, 0), n, slab(height=2)),
    "tower": lambda n: grow((0, 0, 0), n, tower(footprint=2)),
    "tower3": lambda n: grow((0, 0, 0), n, tower(footprint=3)),
    "box": lambda n: grow((0, 0, 0), n, box(6, 6, 6)),
    "ell": lambda n: grow((0, 0, 0), n, ell(arm=12, thick=3)),
    "wall": lambda n: grow((0, 0, 0), n, wall(length=20, height=10)),
}


def make(name: str, n: int, shift: Cell = (0, 0, 0)) -> Set[Cell]:
    """Build shape `name` with `n` modules, optionally translated by `shift`."""
    if name not in SHAPES:
        raise KeyError(f"unknown shape '{name}'; have {sorted(SHAPES)}")
    cells = SHAPES[name](n)
    if shift != (0, 0, 0):
        # translate by an EVEN number of z layers so the parity-dependent neighbourhood
        # (and hence the shape's connectivity) is preserved exactly.
        if shift[2] % 2 != 0:
            raise ValueError("z shift must be even to preserve FCC parity")
        cells = {(c[0] + shift[0], c[1] + shift[1], c[2] + shift[2]) for c in cells}
    return cells


def bounds(cells: Set[Cell]) -> tuple[Cell, Cell]:
    xs = [c[0] for c in cells]; ys = [c[1] for c in cells]; zs = [c[2] for c in cells]
    return (min(xs), min(ys), min(zs)), (max(xs), max(ys), max(zs))


if __name__ == "__main__":
    from .lattice import is_connected
    for name in sorted(SHAPES):
        for n in (10, 40, 100):
            s = make(name, n)
            assert len(s) == n, f"{name}/{n}: got {len(s)}"
            assert is_connected(s), f"{name}/{n}: not connected"
        lo, hi = bounds(make(name, 100))
        print(f"{name:7s} n=100 connected, bbox {lo} .. {hi}")
