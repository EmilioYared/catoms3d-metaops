#!/usr/bin/env python3
"""Schedule each configuration's meta-module operations for the shortest time horizon.

Three layers, each with its own objective, and this drives the top one:

    mm.py        meta-structure, minimise TRANSPORT (meta-module hops)   -- no time in it
    mm_ops.py    one operation, minimise ROTATIONS                       -- proven minimal
    schedule.py  one operation, minimise TICKS                           -- concurrency within
    structure.py meta-structure, minimise TICKS                          -- concurrency across

Until now the operations ran strictly one after another, so two that cannot possibly interfere
still waited for each other. This solves for their start times and reports what that buys.

    python tools/structure_schedule.py                 # all five -> docs/structure_schedule.json
    python tools/structure_schedule.py configManualMulti
"""
from __future__ import annotations

import contextlib
import io
import json
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from morph import mm, mm_ops, oplib, schedule, structure          # noqa: E402
from morph.bridges import repost                                  # noqa: E402

CONFIGS = Path(__file__).resolve().parents[3] / "pofessor requests"
OUT = Path(__file__).resolve().parents[1] / "docs" / "structure_schedule.json"
ALL = ["configManual", "configLineMove", "configManualMulti",
       "configTwoSrcTwoDst", "configBehindLine"]
LIB = oplib.Library()


def operations(name: str, spacing: int):
    """The saved operations for one configuration, each with its own tick schedule."""
    given = repost.parse(CONFIGS / f"{name}.xml")
    with contextlib.redirect_stdout(io.StringIO()):
        r = mm.solve(given.initial, given.target)
        plan = mm_ops.plan_configuration(given.initial, given.target, r.plan.sources,
                                         r.plan.build_cells, budget_s=900, verbose=False,
                                         library=LIB)
    if plan is None:
        return given, None, None, None

    occ = set()
    for m in given.initial:
        occ |= repost.catoms_of(m)

    ops, cur, rot_seq = [], set(occ), 0
    for src, bld, t in plan.transfers:
        ring, site = repost.catoms_of(src), repost.catoms_of(bld)
        sc = schedule.plan_concurrent(cur, ring, site, spacing=spacing,
                                      build_order=[l.end for l in t.legs],
                                      starts=[l.start for l in t.legs])
        if not sc.feasible:
            # Concurrency jammed for this operation. Fall back to the choreography that was
            # already proven minimal for this structure -- slower, but certain, and it keeps
            # the configuration in the results instead of dropping it.
            sc = schedule.sequential_schedule(t.legs, spacing=spacing)
            print(f"   {src} -> {bld}: concurrency jammed, using the sequential "
                  f"choreography ({sc.makespan} ticks)")
        fp = set(ring) | set(site)
        for tick in sc.ticks:
            for _, f, to in tick.moves:
                fp.add(f)
                fp.add(to)
        ops.append(structure.Operation(source=src, build=bld, duration=sc.makespan,
                                       footprint=fp, ticks=sc.ticks, rotations=sc.rotations))
        cur = (cur - ring) | site
        rot_seq += t.rotations
    return given, occ, ops, rot_seq


def run(name: str, spacing: int = 1) -> dict:
    t0 = time.time()
    given, occ, ops, extra = operations(name, spacing)
    if ops is None:
        print(f"{name}: {extra or 'no plan'}")
        return {"config": name, "ok": False, "why": extra or "no plan"}
    rot_sequential = extra

    # Overlapping two operations can break a rotation that the per-tick conflict test cannot
    # see: one operation's catom may remove a pivot the other relied on. So solve, verify the
    # merged result against the real rules, and if it fails forbid that exact arrangement and
    # solve again. The loop ends because each pass removes one arrangement, and the
    # no-overlap-at-all arrangement always verifies.
    forbidden: dict = {}
    attempts = 0
    seen_failures: dict = {}
    while True:
        attempts += 1
        res = structure.solve(ops, given.initial, given.target, separation=spacing,
                              forbidden=forbidden)
        if not res.feasible:
            print(f"{name}: {res.reason}")
            return {"config": name, "ok": False, "why": res.reason}
        merged = structure.merge(res)
        ms = schedule.Schedule(ticks=merged, rotations=sum(len(t.moves) for t in merged),
                               makespan=len(merged), spacing=spacing)
        ok, why = schedule.verify(ms, occ, spacing=spacing)
        if ok or attempts > 12:
            break
        # When the SAME rotation fails at every offset, it is a bottleneck move rather than a
        # timing clash -- usually the last entry into the new ring, whose clearance any nearby
        # traffic disturbs. Re-solving cannot help, so stop paying for it.
        seen_failures[why] = seen_failures.get(why, 0) + 1
        if seen_failures[why] >= 3:
            print(f"   the same rotation fails at every offset ({why}); no overlap is possible")
            break
        worst = None
        for i in range(len(ops)):
            for j in range(i + 1, len(ops)):
                d = res.starts[j] - res.starts[i]
                if abs(d) < max(ops[i].duration, ops[j].duration):
                    worst = (i, j, d)
        if worst is None:
            break
        i, j, d = worst
        forbidden.setdefault((i, j), set()).add(d)
        print(f"   overlap at offset {d} broke a rotation ({why}); forbidding and re-solving")

    if not ok:
        # Never ship a schedule that does not verify. Fall back to forbidding overlap between
        # near operations outright -- the model this layer started with, which always verifies
        # because each operation then runs against the structure it was planned for.
        print("   per-tick overlap could not be made to verify; using no-overlap instead")
        res = structure.solve(ops, given.initial, given.target, separation=spacing,
                              per_tick=False)
        merged = structure.merge(res)
        ms = schedule.Schedule(ticks=merged, rotations=sum(len(t.moves) for t in merged),
                               makespan=len(merged), spacing=spacing)
        ok, why = schedule.verify(ms, occ, spacing=spacing)

    final = set(occ)
    for tick in merged:
        for _, f, to in tick.moves:
            final.discard(f)
            final.add(to)
    want = set()
    for m in given.target:
        want |= repost.catoms_of(m)
    shape_ok = final == want

    overlap = sum(o.duration for o in ops) - res.makespan
    print(f"{name}: {len(ops)} operation(s), {len(occ)} catoms")
    for i, o in enumerate(ops):
        print(f"   {o.source} -> {o.build}: {o.duration} ticks, starts at {res.starts[i]}")
    print(f"   one rotation at a time      {rot_sequential} ticks")
    print(f"   concurrent within operations {sum(o.duration for o in ops)} ticks")
    print(f"   concurrent across as well    {res.makespan} ticks"
          + (f"  ({overlap} saved by overlap)" if overlap else "  (no overlap possible)"))
    print(f"   {ms.rotations} rotations, up to {max((len(t.moves) for t in merged), default=0)}"
          f" catoms moving at once; verified {ok}; final shape {'matches' if shape_ok else 'WRONG'}")

    return {
        "config": name, "ok": ok and shape_ok, "catoms": len(occ),
        "operations": len(ops), "spacing": spacing,
        "ticks_one_rotation_at_a_time": rot_sequential,
        "ticks_concurrent_within": sum(o.duration for o in ops),
        "ticks_concurrent_across": res.makespan,
        "relaxation_bound": res.lower_bound,
        "solver_optimal": res.proven_optimal,
        "rotations": ms.rotations,
        "max_concurrent": max((len(t.moves) for t in merged), default=0),
        "verified": ok, "shape_ok": shape_ok,
        "starts": {str(ops[i].source): res.starts[i] for i in range(len(ops))},
        "seconds": round(time.time() - t0, 1),
    }


def main() -> int:
    names = [a for a in sys.argv[1:] if not a.startswith("-")] or ALL
    rows = [run(n) for n in names]
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(rows, indent=2), encoding="utf-8")
    LIB.save()
    good = sum(1 for r in rows if r.get("ok"))
    saved = sum(r.get("ticks_concurrent_within", 0) - r.get("ticks_concurrent_across", 0)
                for r in rows if r.get("ok"))
    print(f"\nwrote {OUT}")
    print(f"{good}/{len(rows)} verified; overlapping operations saved {saved} ticks in total")
    return 0 if good == len(rows) else 1


if __name__ == "__main__":
    sys.exit(main())
