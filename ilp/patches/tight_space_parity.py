#!/usr/bin/env python3
"""Make Catoms3DMotionEngine's tight-space test parity-correct.

visiblesim2 added `isBetweenOppositeOrDiagonalBlocks`, which refuses to move a module into a cell
that sits between two occupied opposite neighbours -- the "three successive slots, first and third
occupied" rule. The intent is right, but the six couples are hardcoded:

    (1,0,0)/(-1,0,0)  (0,1,0)/(0,-1,0)  (1,1,-1)/(0,0,1)
    (0,0,-1)/(1,1,1)  (1,0,-1)/(0,1,1)  (0,1,-1)/(1,0,1)

In an FCC lattice the neighbourhood depends on z parity, and those are the ODD-z offsets. For an
even-z target six of the twelve are not even adjacent to it, so on even layers the test inspects
the wrong cells: it can both miss a genuine trap and refuse a legal move. Checked against the
antipodal pairs derived from world coordinates (ilp/morph/lattice.py antipodal_pairs, which
asserts 12 equidistant neighbours and exactly 6 opposite pairs): the odd-z list matches exactly,
the even-z list does not.

This patch selects the couple list by `tPos[2] % 2`. Idempotent; `--restore` reverts.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "simulatorCore/src/robots/catoms3D/catoms3DMotionEngine.cpp"
MARK = "// [ilp] parity-correct couples"

OLD = """    vector<pair<Cell3DPosition, Cell3DPosition>> couples = {
            {Cell3DPosition(1, 0, 0),  Cell3DPosition(-1, 0, 0)},
            {Cell3DPosition(0, 1, 0),  Cell3DPosition(0, -1, 0)},
            {Cell3DPosition(1, 1, -1), Cell3DPosition(0, 0, 1)},
            {Cell3DPosition(0, 0, -1), Cell3DPosition(1, 1, 1)},
            {Cell3DPosition(1, 0, -1), Cell3DPosition(0, 1, 1)},
            {Cell3DPosition(0, 1, -1), Cell3DPosition(1, 0, 1)}
    };"""

NEW = MARK + """: the FCC neighbourhood is parity-dependent, so the
    // opposite pairs are too. The list below for odd z is upstream's; the even-z list is the
    // one derived from world coordinates. Using the odd list on even layers inspects cells that
    // are not adjacent to tPos at all.
    static const vector<pair<Cell3DPosition, Cell3DPosition>> couplesOdd = {
            {Cell3DPosition(1, 0, 0),  Cell3DPosition(-1, 0, 0)},
            {Cell3DPosition(0, 1, 0),  Cell3DPosition(0, -1, 0)},
            {Cell3DPosition(1, 1, -1), Cell3DPosition(0, 0, 1)},
            {Cell3DPosition(0, 0, -1), Cell3DPosition(1, 1, 1)},
            {Cell3DPosition(1, 0, -1), Cell3DPosition(0, 1, 1)},
            {Cell3DPosition(0, 1, -1), Cell3DPosition(1, 0, 1)}
    };
    static const vector<pair<Cell3DPosition, Cell3DPosition>> couplesEven = {
            {Cell3DPosition(1, 0, 0),   Cell3DPosition(-1, 0, 0)},
            {Cell3DPosition(0, 1, 0),   Cell3DPosition(0, -1, 0)},
            {Cell3DPosition(0, 0, 1),   Cell3DPosition(-1, -1, -1)},
            {Cell3DPosition(0, 0, -1),  Cell3DPosition(-1, -1, 1)},
            {Cell3DPosition(0, -1, 1),  Cell3DPosition(-1, 0, -1)},
            {Cell3DPosition(-1, 0, 1),  Cell3DPosition(0, -1, -1)}
    };
    const vector<pair<Cell3DPosition, Cell3DPosition>> &couples =
            (((tPos[2] % 2) + 2) % 2 == 0) ? couplesEven : couplesOdd;"""


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--restore", action="store_true")
    args = ap.parse_args()
    if not SRC.exists():
        print(f"missing {SRC}", file=sys.stderr)
        return 1
    text = SRC.read_text(encoding="utf-8", errors="surrogateescape")

    if args.restore:
        if MARK not in text:
            print("not applied")
            return 0
        SRC.write_text(text.replace(NEW, OLD, 1), encoding="utf-8", errors="surrogateescape")
        print("restored upstream couples")
        return 0

    if MARK in text:
        print("already applied")
        return 0
    if text.count(OLD) != 1:
        print("couple list not found verbatim -- upstream changed it; re-check this patch",
              file=sys.stderr)
        return 1
    SRC.write_text(text.replace(OLD, NEW, 1), encoding="utf-8", errors="surrogateescape")
    print("made isBetweenOppositeOrDiagonalBlocks parity-correct")
    return 0


if __name__ == "__main__":
    sys.exit(main())
