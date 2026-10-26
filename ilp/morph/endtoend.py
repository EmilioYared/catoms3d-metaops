"""Solve, export, replay in VisibleSim, and check the result -- one command, no manual steps.

The claim this makes is a strong one, so it is checked three ways rather than asserted:
  1. the ILP only ever emits moves its exact rotation model allows;
  2. `verify_rotations` independently replays the plan against that model;
  3. VisibleSim itself performs the plan, with the teleport fallback removed from the executor, so
     any move the simulator will not rotate is reported instead of silently faked -- and the final
     positions the modules report are compared against the target shape.

    python -m morph.endtoend --a slab --b slab2 --n 12 --spacing 1
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import time
from pathlib import Path
from typing import Dict, Optional, Set, Tuple

from . import shapes
from .exact import solve_exact, verify_rotations
from .routes import solve_routes, solve_turns
from .bridges.visiblesim import export
from .lattice import Cell
from .paths import BUILD, require_app, run_env
from .verify import verify


def replay(plan_dir: Path, prefix: str = "morph") -> Tuple[int, int, int, Set[Cell]]:
    """Run the plan headless; return (rotations, refused, never executed, final configuration)."""
    out = subprocess.run(
        [str(require_app()), "-c", f"{prefix}_config.xml", "-t", "-x"],
        cwd=plan_dir, capture_output=True, text=True, timeout=1800,
        env=run_env({**__import__("os").environ, "MORPH_PLAN": f"{prefix}_plan.csv"}))
    text = out.stdout + out.stderr
    m = re.search(r"plan complete: (\d+) rotation\(s\), (\d+) refused, (\d+) move", text)
    final = {tuple(int(v) for v in g)
             for g in re.findall(r"\[morph\] final \((-?\d+),(-?\d+),(-?\d+)\)", text)}
    if not m:
        print(text[-2000:])
        raise RuntimeError("replay did not report completion")
    return int(m.group(1)), int(m.group(2)), int(m.group(3)), final


def run(a_name: str, b_name: str, n: int, spacing: int = 1, t_max: int = 8,
        margin: int = 1, time_limit: int = 900, out: Optional[str] = None,
        t_min: int = 1, mode: str = "moves", solver: str = "routes") -> Optional[Dict]:
    A, B = shapes.make(a_name, n), shapes.make(b_name, n)
    print(f"=== {a_name} -> {b_name}, N={n}, spacing={spacing} ===")
    if solver == "routes" and mode == "turns":
        plan = solve_turns(A, B, spacing=spacing, time_limit=time_limit)
    elif solver == "routes":
        plan = solve_routes(A, B, spacing=spacing, time_limit=time_limit)
    else:
        plan = solve_exact(A, B, spacing=spacing, t_max=t_max, t_min=t_min, margin=margin,
                           time_limit=time_limit, mode=mode)
    if not plan:
        return None
    if plan.get("proven_turn_optimal"):
        print(f"objective: {plan['turns_used']} turns is the PROVEN minimum; "
              f"fewest rotations in that many turns: {plan['moves_count']}")
    elif mode == "moves" or solver == "routes":
        print(f"objective: {plan['moves_count']} total rotations over "
              f"{plan.get('turns_used', plan['steps_count'])} turns "
              f"(lower bound {plan.get('moves_lower_bound')}; "
              f"{'PROVEN optimal' if plan.get('proven_move_optimal') else 'not proven optimal'})")
    if not verify_rotations(plan):
        return plan
    # independent re-derivation of all four rules from the lattice primitives, so a bug in the
    # planner cannot hide itself
    ok, errs = verify(plan)
    print(f"independent verifier: {'all four rules satisfied' if ok else str(len(errs)) + ' violation(s)'}")
    for e in errs[:8]:
        print("  -", e)
    if not ok:
        return plan
    export_path = Path(BUILD)
    export(plan, str(export_path), "morph")
    rot, refused, pending, final = replay(export_path)

    # the exported world is shifted, so compare shapes up to that translation
    target = {tuple(c) for c in plan["B"]}
    shift = None
    if final and target:
        f0, t0 = min(final), min(target)
        shift = (f0[0] - t0[0], f0[1] - t0[1], f0[2] - t0[2])
        target = {(c[0] + shift[0], c[1] + shift[1], c[2] + shift[2]) for c in target}
    ok = final == target
    print(f"VisibleSim replay: {rot} rotation(s), {refused} refused, {pending} never executed")
    print(f"final configuration {'MATCHES' if ok else 'DIFFERS FROM'} target B "
          f"({len(final)} modules, {len(final ^ target)} cell(s) different)")
    plan["replay"] = {"rotations": rot, "refused": refused, "pending": pending, "matches_B": ok}
    if out:
        Path(out).write_text(json.dumps(plan), encoding="utf-8")
        print(f"  wrote {out}")
    return plan


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--a", default="slab")
    ap.add_argument("--b", default="slab2")
    ap.add_argument("--n", type=int, default=12)
    ap.add_argument("--spacing", type=int, default=1)
    ap.add_argument("--tmax", type=int, default=8)
    ap.add_argument("--tmin", type=int, default=1)
    ap.add_argument("--mode", choices=["moves", "turns"], default="moves",
                    help="fewest total rotations, then fewest steps (default); or the reverse")
    ap.add_argument("--solver", choices=["routes", "monolithic"], default="routes",
                    help="route-restricted exact solver (default) or the monolithic ILP")
    ap.add_argument("--margin", type=int, default=1)
    ap.add_argument("--time-limit", type=int, default=900)
    ap.add_argument("--out", default=None)
    args = ap.parse_args()
    run(args.a, args.b, args.n, args.spacing, args.tmax, args.margin, args.time_limit,
        args.out, args.tmin, args.mode, args.solver)


if __name__ == "__main__":
    main()
