#!/usr/bin/env python3
"""A meta-module design, and where its catoms sit on the lattice.

A meta-module is a fixed arrangement of catoms that behaves as one unit. rePoSt's is a
ten-catom ring, and the whole point of this package is that the ring is an INPUT: give it a
different design and it should derive that design's operations instead.

So nothing here is hard-coded to ten cells or to rePoSt's particular shape. A `MetaModule`
carries the cell offsets, how to choose between shape variants, and how to place the design at
a position on the coarse meta-module lattice. rePoSt's design is one instance of it, defined at
the bottom of this file.

THE TWO LATTICES
----------------
Catoms live on an FCC lattice whose neighbourhood depends on the parity of z. Meta-modules live
on a coarse six-neighbour cubic lattice above it, spaced four catom cells apart in x and z and
three in y. Converting between them is the only geometry in this module, and the z-parity skew
in `seed_of` is the part that is easy to get wrong -- it is why a meta-module at odd z is not
simply its even-z twin shifted.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Dict, FrozenSet, Iterable, List, Sequence, Set, Tuple

Cell = Tuple[int, int, int]          #: a catom cell, on the FCC lattice
MMCell = Tuple[int, int, int]        #: a meta-module cell, on the coarse cubic lattice

#: The six directions a meta-module can have a neighbour in, named as rePoSt names them.
DIRECTIONS: Dict[str, MMCell] = {
    "RIGHT": (1, 0, 0), "LEFT": (-1, 0, 0),
    "BACK": (0, 1, 0), "FRONT": (0, -1, 0),
    "UP": (0, 0, 1), "DOWN": (0, 0, -1),
}


@dataclass(frozen=True)
class MetaModule:
    """A meta-module design: which catom cells it occupies, relative to its seed."""

    name: str
    shapes: Dict[str, Tuple[Cell, ...]]      #: variant name -> cell offsets from the seed
    spacing: MMCell                          #: catom cells between adjacent meta-modules
    #: offsets applied to the seed when the meta-module sits at odd z
    odd_z_seed_offset: Cell = (0, -1, 0)

    def __post_init__(self) -> None:
        sizes = {len(v) for v in self.shapes.values()}
        if len(sizes) != 1:
            raise ValueError(f"{self.name}: shape variants differ in size: {sizes}")

    @property
    def size(self) -> int:
        """How many catoms one meta-module holds."""
        return len(next(iter(self.shapes.values())))

    def variant(self, mm: MMCell) -> str:
        """Which shape variant sits at this meta-module position.

        rePoSt alternates on `(x + y) % 2`, so neighbouring meta-modules interlock rather than
        stacking identically. A design with a single variant ignores the position entirely.
        """
        if len(self.shapes) == 1:
            return next(iter(self.shapes))
        return list(self.shapes)[(mm[0] + mm[1]) % len(self.shapes)]

    def seed_of(self, mm: MMCell, origin: Cell) -> Cell:
        """The catom cell holding this meta-module's seed."""
        x, y, z = mm
        c = (origin[0] + self.spacing[0] * x,
             origin[1] + self.spacing[1] * y,
             origin[2] + self.spacing[2] * z)
        if z % 2:
            o = self.odd_z_seed_offset
            return (c[0] + o[0], c[1] + o[1], c[2] + o[2])
        return c

    def cells_of(self, mm: MMCell, origin: Cell) -> Set[Cell]:
        """Every catom cell this meta-module occupies, in lattice coordinates."""
        s = self.seed_of(mm, origin)
        return {(s[0] + o[0], s[1] + o[1], s[2] + o[2])
                for o in self.shapes[self.variant(mm)]}

    def relative(self, mm: MMCell, origin: Cell, cell: Cell) -> Cell:
        """A lattice cell expressed relative to this meta-module's seed.

        This is rePoSt's own frame -- `relativePos()` is `position - seedPosition` -- so an
        operation expressed this way can be stored once and applied at any meta-module.
        """
        s = self.seed_of(mm, origin)
        return (cell[0] - s[0], cell[1] - s[1], cell[2] - s[2])

    def neighbour(self, mm: MMCell, direction: str) -> MMCell:
        d = DIRECTIONS[direction]
        return (mm[0] + d[0], mm[1] + d[1], mm[2] + d[2])

    def neighbourhood(self, mm: MMCell, origin: Cell,
                      directions: Iterable[str]) -> Set[Cell]:
        """The catoms of this meta-module together with the named neighbours.

        This is the local environment an operation happens in. It is deliberately the smallest
        one that contains the operation: the meta-module itself, plus whichever neighbours the
        material comes from or goes to. Anything further away cannot affect a rotation, since
        legality depends only on cells within a ball of radius 3 of the mover.
        """
        out = set(self.cells_of(mm, origin))
        for d in directions:
            out |= self.cells_of(self.neighbour(mm, d), origin)
        return out


#: rePoSt's ten-catom ring. Offsets and spacing read from Init::getSeedPositionFromMMPosition
#: and the shape tables; the variant alternates on (x + y) % 2.
REPOST = MetaModule(
    name="rePoSt ring",
    shapes={
        "FRONTBACK": ((0, 0, 0), (1, 0, 0), (1, 0, 1), (2, 1, 2), (1, 0, 3),
                      (1, 0, 4), (0, 0, 4), (-1, -1, 3), (-1, -1, 2), (-1, -1, 1)),
        "BACKFRONT": ((0, 0, 0), (1, 0, 0), (1, -1, 1), (2, -1, 2), (1, -1, 3),
                      (1, 0, 4), (0, 0, 4), (-1, 0, 3), (-1, 1, 2), (-1, 0, 1)),
    },
    spacing=(4, 3, 4),
)

#: Where rePoSt places the origin meta-module, from <blockList> in each of his configurations.
REPOST_ORIGIN: Cell = (10, 6, 4)


__all__ = ["Cell", "MMCell", "DIRECTIONS", "MetaModule", "REPOST", "REPOST_ORIGIN"]
