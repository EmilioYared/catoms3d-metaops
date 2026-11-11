#!/usr/bin/env python3
"""Print the end-of-simulation statistics before the teardown that can kill the process.

`CppScheduler` ends a run like this:

    if (willAutoStop() && !terminate.load()) {
        glutLeaveMainLoop();
    }
    printStats();

In headless mode (`-t`) there is no GLUT context, so `glutLeaveMainLoop()` raises
"Function <glutLeaveMainLoop> called without first calling 'glutInit'" and the process dies --
BEFORE `printStats()` runs. The statistics are computed and then thrown away.

We had written that crash off as cosmetic because it happens after the configuration is
exported. It is not cosmetic: it is the reason every headless run reports no statistics at all,
and the reason there was no way to ask what an algorithm actually costs.

Swapping the two lines prints the statistics first, so they survive whatever the teardown does.
Idempotent; `--restore` reverts.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "simulatorCore/src/events/cppScheduler.cpp"
MARK = "// [ilp] stats before teardown"

OLD = """        // if autoStop is enabled, terminate simulation
        if (willAutoStop() && !terminate.load()) {
            glutLeaveMainLoop();
        }

        printStats();"""

NEW = """        // [ilp] stats before teardown: in headless mode there is no GLUT context, so
        // glutLeaveMainLoop() aborts the process and printStats() below never ran. The
        // statistics were being computed and then discarded on every headless run.
        printStats();

        // if autoStop is enabled, terminate simulation
        if (willAutoStop() && !terminate.load()) {
            glutLeaveMainLoop();
        }"""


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
    SRC.write_text(text.replace(OLD, NEW, 1), encoding="utf-8", errors="surrogateescape")
    print("statistics now print before the teardown")
    return 0


if __name__ == "__main__":
    sys.exit(main())
