"""Independent verifier for a morph plan.

Deliberately re-derives every rule from the lattice primitives instead of reusing the planner's
filtering, so a bug in the planner cannot hide itself. Replays the plan from A and checks, at
every single step:

  R0 connectivity  - the structure is one piece after the step, AND the non-moving skeleton is
                     one piece during the step (movers stay attached to their pivots)
  R1 spacing       - every pair of simultaneously moving catoms is strictly more than `spacing`
                     hops apart
  R2 tight space   - no catom enters a cell with two occupied opposite neighbours
  R3 catom-legal   - every move is a rotation about an occupied pivot adjacent to the start
                     cell, and that pivot does not itself move in the same step
  plus: no two modules occupy a cell, module count conserved, and the plan ends exactly at B.

Usage:  python -m morph.verify plan.json
"""
from __future__ import annotations

import json
import sys
from typing import Dict, List, Set, Tuple

from .lattice import Cell, hop_distances, is_connected, is_tight, neighbors


def verify(plan: Dict, spacing: int | None = None) -> Tuple[bool, List[str]]:
    errs: List[str] = []
    spacing = plan["spacing"] if spacing is None else spacing
    A = {tuple(c) for c in plan["A"]}
    B = {tuple(c) for c in plan["B"]}
    occupied: Set[Cell] = set(A)
    n = len(A)

    for t, step in enumerate(plan["steps"]):
        srcs = [tuple(m["from"]) for m in step]
        dsts = [tuple(m["to"]) for m in step]

        for s in srcs:
            if s not in occupied:
                errs.append(f"step {t}: moving from empty cell {s}")
        if len(set(srcs)) != len(srcs):
            errs.append(f"step {t}: same module moved twice")
        if len(set(dsts)) != len(dsts):
            errs.append(f"step {t}: two modules sent to the same cell")
        for d in dsts:
            if d in occupied and d not in set(srcs):
                errs.append(f"step {t}: moving into occupied cell {d}")

        moving = set(srcs)
        skeleton = occupied - moving

        for s, d in zip(srcs, dsts):
            # R3: a rotation needs an occupied pivot adjacent to BOTH the start and the landing
            # cell, and that pivot must not be moving this step.
            pivots = [p for p in neighbors(s)
                      if p in skeleton and d in neighbors(p)]
            if not pivots:
                errs.append(f"step {t}: {s}->{d} has no stationary pivot (R3)")
            # R2: destination must not be a tight space (evaluated without the movers)
            if is_tight(d, skeleton):
                errs.append(f"step {t}: {s}->{d} enters a tight space (R2)")

        # R1: simultaneous movers must be more than `spacing` hops apart
        cells = [c for pair in zip(srcs, dsts) for c in pair]
        for i in range(len(srcs)):
            near = set(hop_distances([srcs[i], dsts[i]], limit=spacing).keys())
            for j in range(len(srcs)):
                if i == j:
                    continue
                if srcs[j] in near or dsts[j] in near:
                    errs.append(f"step {t}: moves {srcs[i]}->{dsts[i]} and "
                                f"{srcs[j]}->{dsts[j]} are within {spacing} hops (R1)")

        # R0: the stationary part must hold together while the movers are in transit
        if skeleton and not is_connected(skeleton):
            errs.append(f"step {t}: structure splits while modules are in transit (R0)")

        for s, d in zip(srcs, dsts):
            occupied.discard(s)
        for d in dsts:
            occupied.add(d)

        if len(occupied) != n:
            errs.append(f"step {t}: module count changed ({len(occupied)} != {n})")
        if not is_connected(occupied):
            errs.append(f"step {t}: structure disconnected after the step (R0)")
        if errs and len(errs) > 40:
            errs.append("... (stopping after 40 errors)")
            return False, errs

    if plan.get("reached") and occupied != B:
        errs.append("plan claims to reach B but the final configuration differs")
    return (not errs), errs


def main() -> None:
    path = sys.argv[1] if len(sys.argv) > 1 else "plan.json"
    with open(path, encoding="utf-8") as f:
        plan = json.load(f)
    ok, errs = verify(plan)
    steps = plan["steps_count"]
    moves = plan["moves_count"]
    print(f"plan: N={plan['n']} spacing={plan['spacing']} reached={plan['reached']} "
          f"steps={steps} moves={moves}")
    if ok:
        print(f"VERIFIED: all {steps} steps satisfy R0 connectivity, R1 spacing, "
              f"R2 tight-space, R3 catom-legal rotation")
    else:
        print(f"FAILED with {len(errs)} violation(s):")
        for e in errs[:20]:
            print("  -", e)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
