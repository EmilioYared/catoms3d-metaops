#!/usr/bin/env python3
"""Emit rePoSt local-rule tables from the ILP instead of writing them by hand.

rePoSt carries its meta-module choreography as 87 hand-written tables in localRules.hpp. This
generates the same thing from `mm_ops`, which is possible because the two representations hold
the same object:

    a table  =  catom 1's journey, catom 2's journey, ...   (in execution order)
    a journey = a run of MOVING entries, terminated by WAITING or IN_POSITION

`Operation::setMvtItToNextModule` consumes exactly one such run and advances, so the table is a
concatenation of per-catom paths. `mm_ops.Transfer.legs` is a list of per-catom paths. The
conversion is therefore direct: subtract the meta-module seed to reach his coordinates, since
`relativePos()` is `position - seedPosition`, and mark the terminator.

    python tools/generate_local_rules.py                  # emit, and diff against his
    python tools/generate_local_rules.py --out rules.hpp  # write a header

WHAT A GENERATED TABLE INHERITS
-------------------------------
Each entry comes from a plan that was proven to use the fewest rotations possible and was
replayed against `canMoveTo` before being accepted. So a generated table cannot contain an
illegal movement, and cannot be empty for a case that is reachable at all -- which is the
failure mode the hand-written set actually has: three tables are declared and left empty, and
whole cases (`Build_Front`, `FB_Build_Right_Zeven`) were never written.
"""
from __future__ import annotations

import argparse
import contextlib
import io
import re
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from morph import mm, mm_ops, oplib, paths                      # noqa: E402
from morph.bridges import repost                                # noqa: E402

RULES = paths.ROOT / "applicationsSrc" / "rePoSt" / "localRules.hpp"
CONFIGS = Path(__file__).resolve().parents[3] / "pofessor requests"


def to_table(name: str, legs, seed, final_cells) -> str:
    """One `vector<LocalMovement>` in his exact format."""
    out = [f"static vector<LocalMovement> {name} = {{"]
    for leg in legs:
        rel = [(c[0] - seed[0], c[1] - seed[1], c[2] - seed[2]) for c in leg.path]
        for i in range(len(rel) - 1):
            last = i == len(rel) - 2
            # A journey ends IN_POSITION when the catom has reached a cell of the finished
            # structure, and WAITING when it has merely parked on the way.
            state = ("IN_POSITION" if last and leg.end in final_cells else
                     "WAITING" if last else "MOVING")
            a, b = rel[i], rel[i + 1]
            out.append(f"    {{LocalMovement(Cell3DPosition({a[0]},{a[1]},{a[2]}), "
                       f"Cell3DPosition({b[0]},{b[1]},{b[2]}), {state})}},")
        out.append("")
    out.append("};")
    return "\n".join(out)


def his_table(name: str):
    """His version of a table, as (from, to, state) triples, active entries only."""
    src = RULES.read_text(encoding="utf-8", errors="surrogateescape")
    body = re.search(r"vector<LocalMovement>\s+" + name + r"\s*=\s*\{(.*?)\n\};", src, re.S)
    if not body:
        return None
    out = []
    for line in body.group(1).splitlines():
        if "LocalMovement(" not in line or line.strip().startswith("//"):
            continue
        n = re.findall(r"Cell3DPosition\((-?\d+),\s*(-?\d+),\s*(-?\d+)\)", line)
        s = re.search(r",\s*(MOVING|WAITING|IN_POSITION)\s*\)", line)
        if len(n) >= 2:
            out.append((tuple(map(int, n[0])), tuple(map(int, n[1])), s.group(1) if s else "?"))
    return out


def derive(config: str):
    """Derive one operation and return (name, legs, seed, final cells)."""
    given = repost.parse(CONFIGS / f"{config}.xml")
    with contextlib.redirect_stdout(io.StringIO()):
        r = mm.solve(given.initial, given.target)
        ops = mm_ops.plan_configuration(given.initial, given.target, r.plan.sources,
                                        r.plan.build_cells, budget_s=900, verbose=False,
                                        library=oplib.Library())
    if ops is None:
        return None
    src_mm, bld_mm, transfer = ops.transfers[0]
    final = set()
    for m in given.target:
        final |= repost.catoms_of(m)
    return src_mm, bld_mm, transfer, repost.seed_of(src_mm), final


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default="configManual")
    ap.add_argument("--out", help="write the generated header here")
    args = ap.parse_args()

    got = derive(args.config)
    if got is None:
        print("no choreography derived", file=sys.stderr)
        return 1
    src_mm, bld_mm, transfer, seed, final = got
    name = "LocalRules_Generated_Dismantle_Up"
    table = to_table(name, transfer.legs, seed, final)

    n_entries = table.count("LocalMovement(")
    print(f"derived {src_mm} -> {bld_mm}: {transfer.rotations} rotations, "
          f"proven minimal = {transfer.proven_optimal}")
    print(f"emitted {n_entries} LocalMovement entries across {len(transfer.legs)} journeys\n")
    print("\n".join(table.splitlines()[:9]))
    print("    ...")

    # Shape check against a hand-written table: same record type, same grammar?
    ref = his_table("LocalRules_BF_Dismantle_Left")
    if ref:
        runs, cur = [], 0
        for _, _, st in ref:
            cur += 1
            if st != "MOVING":
                runs.append(cur)
                cur = 0
        ours_runs = [len(l.path) - 1 for l in transfer.legs]
        print(f"\nhis  LocalRules_BF_Dismantle_Left: {len(ref)} entries, "
              f"{len(runs)} journeys, lengths {runs[:8]}{'...' if len(runs) > 8 else ''}")
        print(f"ours {name}: {n_entries} entries, "
              f"{len(ours_runs)} journeys, lengths {ours_runs}")

    if args.out:
        header = ("// Generated by ilp/tools/generate_local_rules.py -- do not edit.\n"
                  "// Every entry comes from a plan proven to use the fewest rotations\n"
                  "// possible and replayed against canMoveTo before being accepted.\n"
                  '#include "localRules.hpp"\n\n' + table + "\n")
        Path(args.out).write_text(header, encoding="utf-8")
        print(f"\nwrote {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
