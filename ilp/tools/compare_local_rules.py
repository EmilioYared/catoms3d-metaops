#!/usr/bin/env python3
"""Compare the hand-authored local rules against the choreography our ILP derives.

rePoSt carries its meta-module choreography as 87 hand-written tables in localRules.hpp --
about 5000 `LocalMovement(from, to, state)` entries, one table per combination of meta-module
shape, operation, direction, z-parity and the side material arrives from. `mm_ops` derives the
same thing by search. This puts the two in one frame and measures the difference.

THE FRAME
---------
His entries are meta-module-relative: `relativePos() = module->position - seedPosition`, and a
rule fires at the absolute cell `seedPosition + currentPosition`. Our legs are absolute lattice
cells. Subtracting the source meta-module's seed puts ours in his coordinates, so the two can
be compared movement for movement rather than only counted.

    python tools/compare_local_rules.py
"""
from __future__ import annotations

import contextlib
import io
import re
import sys
from collections import Counter
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from morph import mm, mm_ops, oplib, paths                     # noqa: E402
from morph.bridges import repost                               # noqa: E402

RULES = paths.ROOT / "applicationsSrc" / "rePoSt" / "localRules.hpp"
Cell = tuple


def his_tables() -> dict[str, list[tuple]]:
    """Parse localRules.hpp into {table name: [(from, to, state), ...]}, active entries only."""
    src = RULES.read_text(encoding="utf-8", errors="surrogateescape")
    out: dict[str, list[tuple]] = {}
    for name in re.findall(r"vector<LocalMovement>\s+(LocalRules_[A-Za-z_]+)\s*=", src):
        body = re.search(r"vector<LocalMovement>\s+" + name + r"\s*=\s*\{(.*?)\n\};", src, re.S)
        if not body:
            continue
        moves = []
        for line in body.group(1).splitlines():
            if "LocalMovement(" not in line or line.strip().startswith("//"):
                continue
            nums = re.findall(r"Cell3DPosition\((-?\d+),\s*(-?\d+),\s*(-?\d+)\)", line)
            state = re.search(r",\s*(MOVING|WAITING|IN_POSITION)\s*\)", line)
            if len(nums) >= 2:
                moves.append((tuple(map(int, nums[0])), tuple(map(int, nums[1])),
                              state.group(1) if state else "?"))
        out[name] = moves
    return out


def our_operation(initial, target):
    """Derive one meta-module operation, and return it in source-seed-relative coordinates."""
    with contextlib.redirect_stdout(io.StringIO()):
        r = mm.solve(initial, target)
        ops = mm_ops.plan_configuration(initial, target, r.plan.sources, r.plan.build_cells,
                                        budget_s=900, verbose=False, library=oplib.Library())
    if ops is None:
        return None
    src_mm, bld_mm, transfer = ops.transfers[0]
    seed = repost.seed_of(src_mm)
    rel = []
    for leg in transfer.legs:
        for a, b in zip(leg.path, leg.path[1:]):
            rel.append(((a[0] - seed[0], a[1] - seed[1], a[2] - seed[2]),
                        (b[0] - seed[0], b[1] - seed[1], b[2] - seed[2])))
    return src_mm, bld_mm, transfer, rel


def main() -> int:
    tables = his_tables()
    active = {k: v for k, v in tables.items() if v}
    print(f"HIS: {len(tables)} tables, {len(active)} non-empty, "
          f"{sum(len(v) for v in tables.values())} movements\n")

    # An UP operation: source dismantled, destination builds the cell above itself.
    initial = [(0, 0, 0), (0, 0, 1), (0, 0, 2), (0, 0, 3), (1, 0, 0)]
    target = [(0, 0, 0), (0, 0, 1), (0, 0, 2), (0, 0, 3), (0, 0, 4)]
    got = our_operation(initial, target)
    if got is None:
        print("our planner found no choreography for the comparison case")
        return 1
    src_mm, bld_mm, transfer, rel = got
    print(f"OURS: {src_mm} -> {bld_mm}, {transfer.rotations} rotations, "
          f"proven minimal = {transfer.proven_optimal}")

    # His cost for the same shape of operation, summed over its phases.
    phases = ["LocalRules_BF_Dismantle_Up_Zeven", "LocalRules_BF_Transfer_Up_Zeven",
              "LocalRules_BF_Build_Up"]
    print("\nHIS, same operation, summed over the phases he records separately:")
    tot = 0
    for p in phases:
        n = len(tables.get(p, []))
        tot += n
        print(f"   {p:<44} {n:>4}")
    print(f"   {'TOTAL':<44} {tot:>4}")
    print(f"\n   ours {transfer.rotations} rotations vs his {tot} movements")

    # Do any of our movements coincide with entries he wrote?
    his_moves = {(f, t) for v in active.values() for f, t, _ in v}
    ours = set(rel)
    shared = ours & his_moves
    print(f"\nMovements in common (same from->to in meta-module coordinates): "
          f"{len(shared)} of our {len(ours)}")
    if shared:
        for m in sorted(shared)[:6]:
            print(f"   {m[0]} -> {m[1]}")

    # What his tables encode that ours does not, and the reverse.
    print("\nWhat each representation carries:")
    states = Counter(s for v in active.values() for _, _, s in v)
    print(f"   his:  explicit states {dict(states)}")
    print(f"   ours: {len(transfer.legs)} per-catom paths, waiting derived by the scheduler")
    covered = Counter()
    for name, v in tables.items():
        if v:
            parts = name.split("_")
            covered[parts[2]] += 1
    print(f"   his:  tables per operation {dict(covered)}")
    print(f"   ours: one rule (canMoveTo), every operation derived from it")
    return 0


if __name__ == "__main__":
    sys.exit(main())
