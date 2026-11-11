#!/usr/bin/env python3
"""Verify the planner's optimality by brute force, sharing none of its assumptions.

Every other check in this work tests the planner against something that shares part of its
model. The conformance canary checks the rotation rule, the replay re-derives legality, the
simulator executes the plan -- but all of them take the plan as given. None asks the question
this does: *is there any shorter way at all?*

So this ignores the planner completely. The state is the set of occupied cells; a move is any
single legal rotation of any catom; and a breadth-first search from the initial occupancy to
the target occupancy returns the least number of rotations that can possibly connect them.
There is no assignment of catoms to targets, no per-catom path, no heuristic, no ordering
assumption, no notion of "legs" -- nothing the planner believes. If the two numbers agree, the
planner's answer is optimal in a sense that does not depend on the planner being right about
anything.

The price is that the state space is the powerset of the cells, so this only runs on instances
small enough to enumerate. That is the point: it is a cross-check on cases where truth is
computable, not a replacement planner.

    python tools/exhaustive_check.py
"""
from __future__ import annotations

import sys
import time
from collections import deque
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from morph import catoms_rules as cr, mm_ops                    # noqa: E402

Cell = tuple


def exhaustive_min(start: frozenset, goal: frozenset, cap: int = 2_000_000):
    """Fewest rotations from `start` to `goal`, by exhaustive search over occupancy sets.

    Returns (rotations, states_explored) or (None, states_explored) if the cap is hit.
    Connectivity is enforced the same way the planner does -- the number of connected pieces
    may not increase -- because that is a rule of the problem, not an assumption of the model.
    """
    if start == goal:
        return 0, 0
    base_comp = mm_ops.n_components(set(start))
    seen = {start}
    q = deque([(start, 0)])
    while q:
        occ, d = q.popleft()
        if len(seen) > cap:
            return None, len(seen)
        occ_set = set(occ)
        for c in occ_set:
            rest = occ_set - {c}
            if mm_ops.n_components(rest) > base_comp:
                continue
            for nxt in cr.reachable(c, rest):
                nocc = frozenset(rest | {nxt})
                if nocc in seen:
                    continue
                if nocc == goal:
                    return d + 1, len(seen)
                seen.add(nocc)
                q.append((nocc, d + 1))
    return None, len(seen)


def case(name: str, occ, source, build):
    """Compare the planner against exhaustive search on one small instance."""
    occ, source, build = set(occ), set(source), set(build)
    goal = frozenset((occ - source) | build)

    t0 = time.time()
    plan = mm_ops.plan_transfer(occ, source, build, budget_s=300)
    t_plan = time.time() - t0
    if not plan.feasible:
        print(f"{name:<22} planner: {plan.reason}")
        return None

    t0 = time.time()
    truth, states = exhaustive_min(frozenset(occ), goal)
    t_ex = time.time() - t0

    verdict = ("AGREE" if truth == plan.rotations else
               f"DISAGREE (truth {truth})" if truth is not None else "exhaustive hit the cap")
    print(f"{name:<22} planner {plan.rotations:>3} rot ({t_plan:>5.1f}s, proven={plan.proven_optimal})"
          f"   exhaustive {str(truth):>4} ({t_ex:>5.1f}s, {states} states)   {verdict}")
    return {"case": name, "planner": plan.rotations, "exhaustive": truth,
            "agree": truth == plan.rotations, "states": states,
            "plan_seconds": round(t_plan, 1), "exhaustive_seconds": round(t_ex, 1),
            "movers": len(source)}


def main() -> int:
    print("Brute-force cross-check: does ANY shorter sequence of rotations exist?\n")
    results = []

    # A short bar of catoms; move the end ones one cell along. Small enough that the whole
    # occupancy space can be enumerated, which is what makes the answer ground truth.
    bar = {(x, 0, 0) for x in range(6)}
    results.append(case("bar, 1 catom", bar, {(5, 0, 0)}, {(0, 0, 1)}))
    results.append(case("bar, 2 catoms", bar, {(5, 0, 0), (4, 0, 0)}, {(0, 0, 1), (1, 0, 1)}))

    plate = {(x, y, 0) for x in range(4) for y in range(2)}
    results.append(case("plate, 1 catom", plate, {(3, 1, 0)}, {(0, 0, 1)}))
    results.append(case("plate, 2 catoms", plate, {(3, 1, 0), (3, 0, 0)},
                        {(0, 0, 1), (1, 0, 1)}))

    ok = [r for r in results if r]
    agree = sum(1 for r in ok if r["agree"])
    print(f"\n{agree}/{len(ok)} instances: the planner's answer is the true minimum")
    import json
    out = Path(__file__).resolve().parents[1] / "docs" / "exhaustive_check.json"
    out.write_text(json.dumps(ok, indent=2), encoding="utf-8")
    print(f"wrote {out}")
    return 0 if agree == len(ok) else 1


if __name__ == "__main__":
    sys.exit(main())
