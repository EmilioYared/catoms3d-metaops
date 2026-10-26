#!/usr/bin/env python3
"""A library of meta-module operations, derived once and replayed thereafter.

Deriving the catom choreography for one meta-module operation costs around 100 seconds
(`mm_ops.plan_transfer`). But the same operation recurs constantly: dismantling a ring and
rebuilding it four cells away is the same piece of geometry wherever it happens. Measured over
the five supplied configurations, `(1,0,0) -> (-1,0,3)` appears in four of them and comes out
IDENTICAL leg for leg every time, and `(1,3,0) -> (-1,3,3)` -- the same operation shifted three
meta-modules in y -- costs exactly the same 148 rotations.

So derive it once, record it, and replay it.

THE SYMMETRY THIS RESTS ON
--------------------------
Translating a problem by (dx, dy, dz) gives an equivalent problem ONLY WHEN dz IS EVEN. The FCC
neighbourhood depends on the parity of z -- the lattice keeps two separate neighbour tables --
so an odd shift in z is not a symmetry at all. Measured on one transfer: shifts of (5,0,0),
(0,3,0), (-2,7,0), (0,0,2) and (0,0,-4) all reproduce the costs [12,13,14,15] exactly, while
(0,0,1) and (0,0,3) give [11,12,13]. Keys are therefore canonicalised with an even dz, which
preserves the parity of every cell.

WHAT A CACHE HIT GUARANTEES
---------------------------
Every replay is re-verified against the rotation rule in the structure it is being replayed
into, so a hit never yields an illegal choreography -- `Transfer.verify` re-derives legality
from `catoms_rules` with the full occupancy and a failed replay is discarded.

Optimality needs more care, which is why there are two scopes.

  scope="full"   The key is the WHOLE translated occupancy. Two problems with the same key are
                 the same problem up to a lattice symmetry, so the recorded choreography is
                 optimal here exactly as it was there. `proven_optimal` carries over. This is
                 the default.

  scope="window" The key covers only the box spanning the two rings plus a margin. Hits are far
                 more common, and the replay is still verified legal -- but a catom's corridor
                 may leave that box, so a shorter choreography could exist in the new structure.
                 Such a hit is returned with `proven_optimal = False` and `replayed = True`.

Claiming optimality from a window hit would be unfounded, so the code does not.
"""
from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Set, Tuple

from . import mm_ops

Cell = Tuple[int, int, int]

#: How far beyond the source and build rings the recorded window reaches. The catoms travel
#: between the two, so the box spanning both plus this margin contains the corridor they use.
MARGIN = 4

DEFAULT_PATH = Path(__file__).resolve().parents[1] / "docs" / "operations_library.json"


def _canonical_offset(source_ring: Set[Cell]) -> Cell:
    """Translation taking the source ring to a canonical place, with an EVEN z shift.

    x and y may be shifted freely. z may only be shifted by an even amount, so the canonical
    form keeps z's parity: the lowest cell lands on z = 0 or z = 1 and never crosses between.
    """
    x0 = min(c[0] for c in source_ring)
    y0 = min(c[1] for c in source_ring)
    z0 = min(c[2] for c in source_ring)
    return (-x0, -y0, -(z0 - (z0 % 2)))


def _shift(cells: Iterable[Cell], d: Cell) -> Set[Cell]:
    return {(c[0] + d[0], c[1] + d[1], c[2] + d[2]) for c in cells}


def _window(source_ring: Set[Cell], build_ring: Set[Cell]) -> Tuple[Cell, Cell]:
    both = source_ring | build_ring
    lo = tuple(min(c[i] for c in both) - MARGIN for i in range(3))
    hi = tuple(max(c[i] for c in both) + MARGIN for i in range(3))
    return lo, hi                                       # type: ignore[return-value]


def key_for(occ: Set[Cell], source_ring: Set[Cell], build_ring: Set[Cell],
            scope: str = "full") -> Tuple[str, Cell]:
    """A canonical key for this operation, and the offset that produced it.

    `scope="full"` keys on the entire translated occupancy, so a hit is the same problem up to
    a lattice symmetry. `scope="window"` keys only on the box spanning the two rings plus
    MARGIN, which hits far more often but does not preserve the optimality claim.
    """
    d = _canonical_offset(source_ring)
    if scope == "window":
        lo, hi = _window(source_ring, build_ring)
        cells = {c for c in occ if all(lo[i] <= c[i] <= hi[i] for i in range(3))}
    elif scope == "full":
        cells = set(occ)
    else:
        raise ValueError(f"scope must be 'full' or 'window', not {scope!r}")
    payload = {
        "scope": scope,
        "occ": sorted(_shift(cells, d)),
        "src": sorted(_shift(source_ring, d)),
        "bld": sorted(_shift(build_ring, d)),
    }
    return json.dumps(payload, separators=(",", ":")), d


@dataclass
class Library:
    path: Path = DEFAULT_PATH
    scope: str = "full"                                 #: "full" preserves optimality; see above
    entries: Dict[str, dict] = None                     # type: ignore[assignment]
    hits: int = 0
    misses: int = 0

    def __post_init__(self) -> None:
        if self.entries is None:
            self.entries = {}
        if self.path.exists():
            try:
                self.entries = json.loads(self.path.read_text(encoding="utf-8"))
            except (OSError, ValueError):
                self.entries = {}

    def save(self) -> None:
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(self.entries, indent=1), encoding="utf-8")

    # ------------------------------------------------------------------ lookup

    def get(self, occ: Set[Cell], source_ring: Set[Cell],
            build_ring: Set[Cell]) -> Optional[mm_ops.Transfer]:
        """A recorded choreography for this operation, re-verified, or None."""
        key, d = key_for(occ, source_ring, build_ring, self.scope)
        rec = self.entries.get(key)
        if rec is None:
            self.misses += 1
            return None
        back = (-d[0], -d[1], -d[2])
        legs = [mm_ops.Leg(start=tuple(l["path"][0]), end=tuple(l["path"][-1]),
                           path=[tuple(p) for p in l["path"]])
                for l in rec["legs"]]
        legs = [mm_ops.Leg(start=next(iter(_shift([l.start], back))),
                           end=next(iter(_shift([l.end], back))),
                           path=[(p[0] + back[0], p[1] + back[1], p[2] + back[2])
                                 for p in l.path])
                for l in legs]
        # A full-scope hit is the same problem up to a lattice symmetry, so optimality carries
        # over. A window-scope hit is only known to be legal here.
        proven = rec["proven"] and self.scope == "full"
        t = mm_ops.Transfer(legs=legs, rotations=rec["rotations"],
                            lower_bound=rec["rotations"] if proven else 0,
                            initial_bound=rec.get("initial_bound", 0),
                            proven_optimal=proven, replayed=True, seconds=0.0)
        ok, why = t.verify(occ)                          # never trust a recording blindly
        if not ok:
            self.misses += 1
            return None
        self.hits += 1
        return t

    def put(self, occ: Set[Cell], source_ring: Set[Cell], build_ring: Set[Cell],
            transfer: mm_ops.Transfer) -> None:
        key, d = key_for(occ, source_ring, build_ring, self.scope)
        self.entries[key] = {
            "rotations": transfer.rotations,
            "proven": transfer.proven_optimal,
            "initial_bound": transfer.initial_bound,
            "legs": [{"path": [list((p[0] + d[0], p[1] + d[1], p[2] + d[2])) for p in l.path]}
                     for l in transfer.legs],
        }


def plan_transfer_cached(lib: Library, occ: Set[Cell], source_ring: Set[Cell],
                         build_ring: Set[Cell], **kw) -> mm_ops.Transfer:
    """`mm_ops.plan_transfer`, consulting the library first and recording the result."""
    hit = lib.get(occ, source_ring, build_ring)
    if hit is not None:
        return hit
    t = mm_ops.plan_transfer(occ, source_ring, build_ring, **kw)
    if t.feasible:
        lib.put(occ, source_ring, build_ring, t)
    return t


__all__ = ["Library", "plan_transfer_cached", "key_for", "MARGIN"]
