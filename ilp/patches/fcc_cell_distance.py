#!/usr/bin/env python3
"""Implement FCCLattice::getCellDistance in simulatorCore.

VisibleSim declares `Lattice::getCellDistance` and overrides it for SkewFCCLattice, but the plain
FCCLattice inherits the base, which throws NotImplementedException. Anything that routes by
distance on an FCC world therefore dies at run time -- the professor's rePoSt does exactly that.

The distance itself: mapping the parity-skewed grid coordinates to

    u = x + y + (z mod 2),   v = x - y,   w = z

turns the 12 FCC neighbours into the standard set (every vector with two +-1 and one 0), for
which the hop count is the familiar closed form below. Verified against breadth-first search from
both an even-z and an odd-z origin over 1122 cells, with no disagreement
(ilp/morph/conformance.py re-checks this).

Idempotent: run it again and it reports "already applied".
"""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HDR = ROOT / "simulatorCore/src/grid/lattice.h"
SRC = ROOT / "simulatorCore/src/grid/lattice.cpp"
MARK = "// [ilp] FCCLattice::getCellDistance"

DECL_ANCHOR = """        /**
         * @brief FCCLattice constructor.
         */
        FCCLattice();"""

DECL = """        /**
         * @copydoc Lattice::getCellDistance
         * @note """ + MARK.replace("// [ilp] ", "") + """ -- the base class only throws.
         */
        virtual unsigned int getCellDistance(const Cell3DPosition &p1,
                                             const Cell3DPosition &p2) const override;

""" + DECL_ANCHOR

IMPL_ANCHOR = "void FCCLattice::glDraw() const {"

IMPL = MARK + """
// Exact hop count between two FCC cells. Mapping the parity-skewed grid coordinates to
//     u = x + y + (z mod 2),  v = x - y,  w = z
// turns the 12 neighbours into the standard FCC set (every vector with two +-1 and one 0), for
// which the hop count is the closed form below.
unsigned int
FCCLattice::getCellDistance(const Cell3DPosition &p1, const Cell3DPosition &p2) const {
    auto parity = [](int z) { return ((z % 2) + 2) % 2; };
    const int du = abs((p1[0] + p1[1] + parity(p1[2])) - (p2[0] + p2[1] + parity(p2[2])));
    const int dv = abs((p1[0] - p1[1]) - (p2[0] - p2[1]));
    const int dw = abs(p1[2] - p2[2]);
    return (unsigned int) max(max(du, max(dv, dw)), (du + dv + dw + 1) / 2);
}

""" + IMPL_ANCHOR


def main() -> int:
    for path in (HDR, SRC):
        if not path.exists():
            print(f"missing {path}", file=sys.stderr)
            return 1
    hdr = HDR.read_text(encoding="utf-8", errors="surrogateescape")
    src = SRC.read_text(encoding="utf-8", errors="surrogateescape")
    if MARK in src:
        print("already applied")
        return 0
    if hdr.count(DECL_ANCHOR) != 1 or src.count(IMPL_ANCHOR) != 1:
        print("anchors not found or ambiguous -- VisibleSim's lattice files have changed; "
              "re-check this patch by hand", file=sys.stderr)
        return 1
    HDR.write_text(hdr.replace(DECL_ANCHOR, DECL, 1), encoding="utf-8", errors="surrogateescape")
    SRC.write_text(src.replace(IMPL_ANCHOR, IMPL, 1), encoding="utf-8", errors="surrogateescape")
    print("applied FCCLattice::getCellDistance to simulatorCore/src/grid/lattice.{h,cpp}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
