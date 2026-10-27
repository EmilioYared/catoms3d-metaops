#!/usr/bin/env python3
"""Replay an ILP-derived catom choreography in VisibleSim, and record it.

The five demo recordings show rePoSt executing our META-MODULE plan; the catoms move under
rePoSt's own local rules. This shows the other thing: the catom-level choreography that our ILP
derives -- peeling a meta-module apart, carrying it across the structure, and assembling it into
a new ring -- replayed move by move in the simulator.

The `morphILP` application already replays a move list (`step,fx,fy,fz,tx,ty,tz` via
MORPH_PLAN), so this converts an `mm_ops` choreography into that form and drives it.

    python tools/record_choreography.py --check          # headless, verify it replays
    python tools/record_choreography.py --record         # record it

MORPH_PERIOD defaults to five seconds per step, which would make a 148-rotation choreography
twelve minutes long. It only has to exceed one rotation's animation, so this uses a much shorter
period -- see PERIOD_US.
"""
from __future__ import annotations

import argparse
import contextlib
import io
import os
import subprocess
import sys
from pathlib import Path
from typing import Optional

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from morph import mm, mm_ops, oplib, paths, schedule            # noqa: E402
from morph.bridges import repost                                # noqa: E402
from morph.bridges.visiblesim import export                     # noqa: E402

CONFIGS = Path(__file__).resolve().parents[3] / "pofessor requests"
# Per planned step. The realtime scheduler does not pace this app to wall clock -- it runs as
# fast as it can -- so at 450ms a 56-tick schedule is over in about five seconds and the
# recording is mostly a still picture. A longer period stretches the animation out enough to
# watch; it has no effect on the plan, only on how long it takes to play.
PERIOD_US = 2_500_000


def choreography_plan(name: str, which: int = 0, spacing: Optional[int] = None) -> dict:
    """One meta-module operation, as a plan the morphILP replayer understands."""
    given = repost.parse(CONFIGS / f"{name}.xml")
    with contextlib.redirect_stdout(io.StringIO()):
        r = mm.solve(given.initial, given.target)
        ops = mm_ops.plan_configuration(given.initial, given.target, r.plan.sources,
                                        r.plan.build_cells, budget_s=900, verbose=False,
                                        library=oplib.Library())
    if ops is None:
        raise SystemExit(f"{name}: no choreography")

    occ = set()
    for m in given.initial:
        occ |= repost.catoms_of(m)

    # Replay just the chosen operation, against the structure as it finds it.
    for i, (src_mm, bld_mm, transfer) in enumerate(ops.transfers):
        ring, site = repost.catoms_of(src_mm), repost.catoms_of(bld_mm)
        if i == which:
            break
        occ = (occ - ring) | site
    else:
        raise SystemExit(f"{name}: no operation #{which}")

    if spacing is None:
        # Sequential: one rotation per tick. Fewest rotations, worst makespan.
        steps = [[{"from": list(a), "to": list(b)}]
                 for leg in transfer.legs for a, b in zip(leg.path, leg.path[1:])]
        print(f"{name} operation {which}: {src_mm} -> {bld_mm}, "
              f"{transfer.rotations} rotations in {len(steps)} ticks (sequential, "
              f"proven fewest rotations)")
    else:
        sch = schedule.plan_concurrent(occ, ring, site, spacing=spacing,
                                       build_order=[l.end for l in transfer.legs],
                                       starts=[l.start for l in transfer.legs])
        if not sch.feasible:
            raise SystemExit(f"{name}: {sch.reason}")
        ok, why = schedule.verify(sch, occ, spacing=spacing)
        if not ok:
            raise SystemExit(f"{name}: schedule failed verification -- {why}")
        steps = schedule.to_plan_steps(sch)
        print(f"{name} operation {which}: {src_mm} -> {bld_mm}, "
              f"{sch.rotations} rotations in {sch.makespan} ticks "
              f"(concurrent, spacing {spacing}, up to {sch.max_concurrent} moving at once; "
              f"sequential would be {transfer.rotations} rotations in {transfer.rotations} ticks)")

    final = (occ - ring) | site
    return {
        "A": [list(c) for c in sorted(occ)],
        "B": [list(c) for c in sorted(final)],
        "steps": steps,
        "n": len(occ),
        "spacing": 1,
        "steps_count": len(steps),
        "moves_count": len(steps),
        "label": f"{name}: {src_mm} -> {bld_mm}, {transfer.rotations} rotations",
    }


def write_files(plan: dict, prefix: str, distance: float = 380.0) -> tuple[Path, Path]:
    cfg, csvp = export(plan, str(paths.BUILD), prefix)
    # The exporter's own camera distance is too close for a tall structure; set_camera keeps
    # its (correct) target and only pulls the viewpoint back.
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from set_camera import set_distance
    text = Path(cfg).read_text(encoding="utf-8")
    text, n = set_distance(text, distance)
    if n == 1:
        Path(cfg).write_text(text, encoding="utf-8")
    return Path(cfg), Path(csvp)


def run(prefix: str, record: bool, window: str, seconds: int,
        period: int = PERIOD_US) -> int:
    app = paths.require_app()
    env = paths.run_env({**os.environ,
                         "MORPH_PLAN": f"{prefix}_plan.csv",
                         "MORPH_PERIOD": str(period)})
    if record:
        env["VS_CAPTURE"] = "1"
        args = [str(app), "-c", f"{prefix}_config.xml", "-r"]
    else:
        args = [str(app), "-c", f"{prefix}_config.xml", "-t", "-x"]
    try:
        p = subprocess.run(args, cwd=paths.BUILD, env=env, timeout=seconds,
                           stdin=subprocess.DEVNULL, capture_output=True, text=True)
        out = p.stdout + p.stderr
    except subprocess.TimeoutExpired as e:
        out = (e.stdout or "") + (e.stderr or "") if isinstance(e.stdout, str) else ""
    for line in out.splitlines():
        if any(k in line for k in ("refused", "Refused", "rotation", "End of simulation",
                                   "cannot", "ERROR")):
            print("   ", line.strip())
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default="configManual")
    ap.add_argument("--which", type=int, default=0, help="which operation of the plan")
    ap.add_argument("--spacing", type=int, default=None,
                    help="R1 separation; omit for the sequential choreography")
    ap.add_argument("--check", action="store_true", help="headless replay, no recording")
    ap.add_argument("--record", action="store_true")
    ap.add_argument("--window", default="760,540")
    ap.add_argument("--distance", type=float, default=380.0)
    ap.add_argument("--period", type=int, default=PERIOD_US)
    ap.add_argument("--seconds", type=int, default=150)
    args = ap.parse_args()

    plan = choreography_plan(args.config, args.which, args.spacing)
    tag = "seq" if args.spacing is None else f"sp{args.spacing}"
    prefix = f"choreo_{args.config}_{args.which}_{tag}"
    cfg, csvp = write_files(plan, prefix, distance=args.distance)
    # the exporter writes its own window size; override it for recording
    text = cfg.read_text(encoding="utf-8").replace('windowSize="1280,720"',
                                                   f'windowSize="{args.window}"')
    cfg.write_text(text, encoding="utf-8")
    print(f"   wrote {cfg.name} ({plan['n']} catoms) and {csvp.name} ({plan['steps_count']} steps)")

    if args.check or not args.record:
        run(prefix, record=False, window=args.window, seconds=args.seconds,
            period=args.period)
    if args.record:
        run(prefix, record=True, window=args.window, seconds=args.seconds,
            period=args.period)
    return 0


if __name__ == "__main__":
    sys.exit(main())
