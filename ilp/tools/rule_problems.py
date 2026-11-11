#!/usr/bin/env python3
"""Recover, from each hand-written rule table, the problem it solves.

The professor's interest is in deriving the OPERATION-level plans by ILP -- the dismantle,
transfer, fill and build tables in localRules.hpp -- rather than the structure-level plan, for
which MaxFlow already serves. To derive a table we first need its specification: which cells
are occupied before the operation, and which after.

That specification is already in the table. Replaying its movements in order gives both: a cell
is part of the starting configuration if it is moved FROM before anything moves INTO it, and the
final configuration is whatever the replay leaves behind. So each table states its own problem,
and the ILP can be asked to solve the same one.

This also measures the problems: how many catoms move, over how many cells, and in what volume
-- which is what decides whether deriving them exactly is affordable.

    python tools/rule_problems.py              # every table
    python tools/rule_problems.py Transfer     # just the transfer tables
"""
from __future__ import annotations

import json
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from morph import paths                                          # noqa: E402

RULES = paths.ROOT / "applicationsSrc" / "rePoSt" / "localRules.hpp"
OUT = Path(__file__).resolve().parents[1] / "docs" / "rule_problems.json"


def tables() -> dict[str, list[tuple]]:
    src = RULES.read_text(encoding="utf-8", errors="surrogateescape")
    out = {}
    for name in re.findall(r"vector<LocalMovement>\s+(LocalRules_[A-Za-z_]+)\s*=", src):
        body = re.search(r"vector<LocalMovement>\s+" + name + r"\s*=\s*\{(.*?)\n\};", src, re.S)
        if not body:
            continue
        moves = []
        for line in body.group(1).splitlines():
            if "LocalMovement(" not in line or line.strip().startswith("//"):
                continue
            n = re.findall(r"Cell3DPosition\((-?\d+),\s*(-?\d+),\s*(-?\d+)\)", line)
            s = re.search(r",\s*(MOVING|WAITING|IN_POSITION)\s*\)", line)
            if len(n) >= 2:
                moves.append((tuple(map(int, n[0])), tuple(map(int, n[1])),
                              s.group(1) if s else "?"))
        out[name] = moves
    return out


def replay(moves):
    """Start and end occupancy implied by a table, plus whether it replays consistently.

    A cell belongs to the starting configuration if the table moves a catom out of it before
    anything has moved in. Anything else the table touches is produced by the operation itself.
    """
    occ, start = set(), set()
    inconsistent = 0
    for frm, to, _ in moves:
        if frm not in occ:
            start.add(frm)          # it must have been there all along
            occ.add(frm)
        if to in occ and to != frm:
            inconsistent += 1       # two catoms in one cell: the table is not a literal replay
        occ.discard(frm)
        occ.add(to)
    return start, occ, inconsistent


def main() -> int:
    want = sys.argv[1] if len(sys.argv) > 1 else None
    rows = []
    print(f"{'table':<48}{'moves':>6}{'start':>7}{'end':>6}{'odd':>5}  volume")
    for name, moves in sorted(tables().items()):
        if not moves or (want and want.lower() not in name.lower()):
            continue
        start, end, odd = replay(moves)
        cells = [c for m in moves for c in m[:2]]
        vol = tuple(max(c[i] for c in cells) - min(c[i] for c in cells) + 1 for i in range(3))
        rows.append({"table": name, "moves": len(moves), "start": len(start),
                     "end": len(end), "inconsistent": odd, "volume": list(vol),
                     "start_cells": sorted(map(list, start)),
                     "end_cells": sorted(map(list, end))})
        print(f"{name:<48}{len(moves):>6}{len(start):>7}{len(end):>6}{odd:>5}  {vol[0]}x{vol[1]}x{vol[2]}")

    if rows:
        OUT.write_text(json.dumps(rows, indent=1), encoding="utf-8")
        clean = sum(1 for r in rows if r["inconsistent"] == 0)
        print(f"\n{len(rows)} tables; {clean} replay as a literal move sequence")
        print(f"catoms moved: {min(r['start'] for r in rows)}-{max(r['start'] for r in rows)}, "
              f"movements: {min(r['moves'] for r in rows)}-{max(r['moves'] for r in rows)}")
        print(f"wrote {OUT}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
