#!/usr/bin/env python3
"""Exercise the RIGHT (+x) build direction, which nothing had ever tested.

The build-direction table in the report had one cell reading "handled in code, never
exercised". That gap was ours, not the supplied code's: `setOperation` has a RIGHT branch
(rePoStBlockCode.cpp:299), our planner simply refused sideways builds by default after LEFT was
found to hang, and RIGHT was assumed to behave like LEFT without anyone checking.

This builds the smallest configuration that forces a RIGHT build and runs it, at both z
parities, because USAGE.md claims the sideways rules depend on the parity of z.

    python tools/test_right_build.py
"""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from morph import mm, paths                                    # noqa: E402
from morph.bridges import repost                               # noqa: E402

CONFIGS = Path(__file__).resolve().parents[3] / "pofessor requests"
TEMPLATE = CONFIGS / "configManual.xml"
TIMEOUT = 240


def case(z: int, sideways: str):
    """A chain plus a neighbour that must build one cell further along x.

    The source is the far end of the chain; the destination sits beside it and has to create
    the cell one step to its RIGHT (+x) or LEFT (-x).
    """
    if sideways == "RIGHT":
        initial = [(0, 0, 0), (0, 0, 1), (0, 0, 2), (0, 0, 3), (1, 0, z)]
        target = [(0, 0, 0), (0, 0, 1), (0, 0, 2), (1, 0, z), (2, 0, z)]
    else:
        initial = [(2, 0, 0), (2, 0, 1), (2, 0, 2), (2, 0, 3), (1, 0, z)]
        target = [(2, 0, 0), (2, 0, 1), (2, 0, 2), (1, 0, z), (0, 0, z)]
    return initial, target


def run(name: str, initial, target) -> None:
    res = mm.solve(initial, target, lr_policy="always", verbose=False)
    if res is None:
        print(f"{name}: planner found no plan even with sideways builds allowed")
        return
    print(f"{name}: {res.hops} hop(s); builds {res.plan.build_cells}; "
          f"sources {res.plan.sources}")

    gen = paths.BUILD / f"test_right_{name}.xml"
    repost.write(res.plan, gen, template=TEMPLATE)
    for old in paths.BUILD.glob(f"export_{gen.stem}_*.xml"):
        old.unlink()
    try:
        out = subprocess.run([str(paths.BUILD / "rePoSt.exe"), "-c", gen.name,
                              "-t", "-x", "-e"],
                             cwd=paths.BUILD, capture_output=True, text=True,
                             timeout=TIMEOUT, stdin=subprocess.DEVNULL,
                             env=paths.run_env())
        text = out.stdout + out.stderr
    except subprocess.TimeoutExpired:
        print(f"   HANGS -- no result within {TIMEOUT}s (the LEFT failure mode)")
        return

    exports = sorted(paths.BUILD.glob(f"export_{gen.stem}_*.xml"))
    if not exports:
        bad = [l for l in text.splitlines() if "assert" in l.lower() or "Assertion" in l]
        print(f"   NO EXPORT -- {'; '.join(bad[:2]) if bad else 'run produced no final shape'}")
        return
    got = repost.read_exported_catoms(exports[-1])
    ok, missing, extra = repost.shape_reached(got, target)
    print(f"   {'REACHES THE TARGET SHAPE' if ok else 'WRONG SHAPE'}"
          f" -- {len(got)} catoms, {len(missing)} missing, {len(extra)} unexpected")


def main() -> int:
    if not (paths.BUILD / "rePoSt.exe").exists():
        print("rePoSt.exe not built", file=sys.stderr)
        return 1
    for sideways in ("RIGHT", "LEFT"):
        for z, label in ((0, "even_z"), (1, "odd_z")):
            initial, target = case(z, sideways)
            run(f"{sideways}_{label}", initial, target)
    return 0


if __name__ == "__main__":
    sys.exit(main())
