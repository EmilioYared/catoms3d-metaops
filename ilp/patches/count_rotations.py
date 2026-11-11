#!/usr/bin/env python3
"""Count Catoms3D rotations in VisibleSim's motion statistics, which it does not do.

`StatsCollector::incMotionCount()` is called from `translationEvents.cpp` and
`teleportationEvents.cpp`, but NOT from `catoms3DRotationEvents.cpp`. A Catoms3D module moves
only by rotating, so every Catoms3D run reports zero motions -- the statistic silently measures
nothing for the one robot whose whole repertoire is rotation.

That matters beyond tidiness. Without it there is no way to ask what an algorithm actually
costs: our planner proves a given reconfiguration needs at least N rotations, but comparing
rePoSt's hand-authored local rules against that bound needs rePoSt's real count, and the
simulator was not keeping one.

This adds the two calls the other motion types already make, at the end of a rotation.
Idempotent; `--restore` reverts.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "simulatorCore/src/robots/catoms3D/catoms3DRotationEvents.cpp"
MARK = "// [ilp] count rotations"

OLD = """void Catoms3DRotationEndEvent::consume() {"""

NEW = """void Catoms3DRotationEndEvent::consume() {
    // [ilp] count rotations: VisibleSim counts translations and teleportations but not
    // rotations, so a Catoms3D run reported zero motions. A Catoms3D module moves ONLY by
    // rotating, so this is the only motion statistic that means anything for it.
    StatsCollector::getInstance().incMotionCount();
    StatsIndividual::incMotionCount(concernedBlock->stats);"""


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--restore", action="store_true")
    args = ap.parse_args()
    if not SRC.exists():
        print(f"missing {SRC}", file=sys.stderr)
        return 1
    text = SRC.read_text(encoding="utf-8", errors="surrogateescape")

    if args.restore:
        if MARK not in text:
            print("not applied")
            return 0
        SRC.write_text(text.replace(NEW, OLD, 1), encoding="utf-8", errors="surrogateescape")
        print("restored")
        return 0

    if MARK in text:
        print("already applied")
        return 0
    if text.count(OLD) != 1:
        print(f"anchor found {text.count(OLD)} times, expected 1", file=sys.stderr)
        return 1
    if "stats.h" not in text and "statsCollector" not in text.lower():
        # the header the other motion events use for these two calls
        text = text.replace('#include "catoms3DRotationEvents.h"',
                            '#include "catoms3DRotationEvents.h"\n#include "stats/statsCollector.h"'
                            '\n#include "stats/statsIndividual.h"', 1)
    SRC.write_text(text.replace(OLD, NEW, 1), encoding="utf-8", errors="surrogateescape")
    print("Catoms3D rotations are now counted in the motion statistics")
    return 0


if __name__ == "__main__":
    sys.exit(main())
