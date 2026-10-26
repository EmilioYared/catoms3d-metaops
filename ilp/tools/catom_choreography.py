#!/usr/bin/env python3
"""Derive the catom-level choreography for each supplied configuration and record it.

`mm.py` plans at the meta-module level and treats one transfer as atomic. This opens that box:
for every operation in the plan it derives what the individual catoms do -- peel off the source
ring, travel across the structure, assemble into the new ring -- with the fewest rotations, and
checks the result by replaying it against the rotation rule.

    python tools/catom_choreography.py                 # all five, writes docs/choreography.json
    python tools/catom_choreography.py configManual    # just one
"""
from __future__ import annotations

import contextlib
import io
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from morph import mm, mm_ops, oplib                                 # noqa: E402
from morph.bridges import repost                                    # noqa: E402

CONFIGS = Path(__file__).resolve().parents[3] / "pofessor requests"
OUT = Path(__file__).resolve().parents[1] / "docs" / "choreography.json"
ALL = ["configManual", "configLineMove", "configManualMulti",
       "configTwoSrcTwoDst", "configBehindLine"]


LIB = oplib.Library()


def run(name: str) -> dict:
    given = repost.parse(CONFIGS / f"{name}.xml")
    with contextlib.redirect_stdout(io.StringIO()):
        r = mm.solve(given.initial, given.target)
    if r is None:
        return {"config": name, "ok": False, "why": "no meta-module plan"}

    occ = set()
    for m in given.initial:
        occ |= repost.catoms_of(m)

    print(f"\n{name}: {len(given.initial)} meta-modules, {len(occ)} catoms, "
          f"{mm_ops.n_components(occ)} component(s), {r.hops} meta-module hops")
    t0 = time.time()
    ops = mm_ops.plan_configuration(given.initial, given.target,
                                    r.plan.sources, r.plan.build_cells, budget_s=900,
                                    library=LIB)
    if ops is None:
        return {"config": name, "ok": False, "why": "no catom choreography"}

    # Replay every transfer against the rules, from the structure as that transfer found it.
    occ_now = set(occ)
    checks = []
    for src_mm, bld_mm, t in ops.transfers:
        ok, why = t.verify(occ_now)
        checks.append(ok)
        if not ok:
            print(f"   REPLAY FAILED for {src_mm} -> {bld_mm}: {why}")
        occ_now = (occ_now - repost.catoms_of(src_mm)) | repost.catoms_of(bld_mm)

    # And confirm the catoms end up exactly where the target meta-modules say they should.
    want = set()
    for m in given.target:
        want |= repost.catoms_of(m)
    shape_ok = occ_now == want

    print(f"   TOTAL {ops.rotations} rotations over {len(ops.transfers)} transfer(s); "
          f"every transfer proven minimal: {ops.all_proven}; "
          f"replay {'OK' if all(checks) else 'FAILED'}; "
          f"final shape {'matches target' if shape_ok else 'WRONG'}; {time.time() - t0:.0f}s")

    return {
        "config": name,
        "ok": all(checks) and shape_ok and ops.all_proven,
        "catoms": len(occ),
        "components": mm_ops.n_components(occ),
        "mm_hops": r.hops,
        "rotations": ops.rotations,
        "all_proven": ops.all_proven,
        "replay_ok": all(checks),
        "shape_ok": shape_ok,
        "seconds": round(time.time() - t0, 1),
        "transfers": [
            {"source": list(s), "build": list(b), "rotations": t.rotations,
             "initial_bound": t.initial_bound, "proven": t.proven_optimal,
             "states": t.states_expanded, "seconds": round(t.seconds, 1),
             "legs": [{"from": list(l.start), "to": list(l.end), "rotations": l.rotations}
                      for l in t.legs]}
            for s, b, t in ops.transfers
        ],
    }


def main() -> int:
    names = sys.argv[1:] or ALL
    results = [run(n) for n in names]
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(results, indent=2), encoding="utf-8")
    LIB.save()
    print(f"operation library: {LIB.hits} replayed, {LIB.misses} derived, "
          f"{len(LIB.entries)} distinct operation(s) recorded in {LIB.path.name}")
    print(f"\nwrote {OUT}")
    good = sum(1 for r in results if r.get("ok"))
    total = sum(r.get("rotations", 0) for r in results)
    print(f"{good}/{len(results)} configurations fully verified, {total} rotations in all")
    return 0 if good == len(results) else 1


if __name__ == "__main__":
    sys.exit(main())
