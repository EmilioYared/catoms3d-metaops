#!/usr/bin/env python3
"""Make rePoSt's message routing follow the structure instead of straight-line space.

THE BUG

`RePoStBlockCode::nearestPositionTo` picks which neighbour to forward a message to by

    int d = lattice->getCellDistance(neighPos, targetPosition);

which is the distance through EMPTY SPACE. It says nothing about whether a path to the target
exists through the catoms that are actually there. While a source meta-module is being
dismantled its 10-catom ring develops gaps, and then the geometrically nearest neighbour is
routinely a dead end.

Measured on configManual, at the catom (13,6,7) forwarding towards (15,5,7):

    neighbour (14,6,8): straight-line distance 2  <- chosen, and UNREACHABLE
    neighbour (13,7,6): straight-line distance 4, path through the structure 6

So the message is handed to (14,6,8), whose only other ring neighbour (15,6,8) has already
departed. It has nowhere to forward to, and the function hits `VS_ASSERT(false)`. Every one of
the five example configs dies this way, on two different VisibleSim versions.

Softening the assert does not help: the fallback hands the message back to the sender and the
run livelocks (measured: 240s, 6777 lines, zero motions). The dead end is real, so the routing
metric has to change.

THE FIX

Breadth-first search outward from the target through occupied, non-moving cells, and forward to
the neighbour with the smallest distance IN THAT SEARCH. Unreachable neighbours are never
chosen, so the dead end cannot be entered. Where a path exists through space and through the
structure alike the two metrics agree, so well-formed structures behave exactly as before.

Cost is one BFS per routing decision over a structure of tens of catoms, which is nothing next
to the event traffic it replaces.

Idempotent; `--restore` reverts.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "applicationsSrc/rePoSt/rePoStBlockCode.cpp"
MARK = "// [ilp] route through the structure"

HELPER_ANCHOR = """Cell3DPosition RePoStBlockCode::nearestPositionTo(Cell3DPosition& targetPosition,
                                                  P2PNetworkInterface* except) {
    int distance = INT32_MAX;
    Cell3DPosition nearest;"""

HELPER = MARK + """, not through empty space.
// Distances outward from the target, walking only cells that are occupied and not in motion.
// getCellDistance() measures through space and happily points at a neighbour with no path to
// the target, which is a dead end once a meta-module ring has been partly dismantled.
static std::map<Cell3DPosition, int> distancesThroughStructure(const Cell3DPosition &target) {
    Lattice *lat = BaseSimulator::getWorld()->lattice;
    std::map<Cell3DPosition, int> dist;
    std::deque<Cell3DPosition> queue;
    dist[target] = 0;
    queue.push_back(target);
    while (not queue.empty()) {
        const Cell3DPosition here = queue.front();
        queue.pop_front();
        for (const Cell3DPosition &next : lat->getActiveNeighborCells(here)) {
            if (dist.count(next)) continue;
            BuildingBlock *blk = BaseSimulator::getWorld()->getBlockByPosition(next);
            if (blk == nullptr or blk->getState() == BuildingBlock::State::MOVING) continue;
            dist[next] = dist[here] + 1;
            queue.push_back(next);
        }
    }
    return dist;
}

""" + HELPER_ANCHOR + """
    const std::map<Cell3DPosition, int> reach = distancesThroughStructure(targetPosition);"""

OLD_METRIC = """        int d = BaseSimulator::getWorld()->lattice->getCellDistance(neighPos, targetPosition);
        if (d < distance) {"""

NEW_METRIC = """        // [ilp] how far through the structure, not through space; skip the unreachable
        const auto found = reach.find(neighPos);
        if (found == reach.end()) continue;
        int d = found->second;
        if (d < distance) {"""

INCLUDES_ANCHOR = "#include <fstream>"
INCLUDES = "#include <fstream>\n#include <deque>\n#include <map>   // [ilp] for the routing BFS"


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
        text = text.replace(HELPER, HELPER_ANCHOR, 1)
        text = text.replace(NEW_METRIC, OLD_METRIC, 1)
        text = text.replace(INCLUDES, INCLUDES_ANCHOR, 1)
        SRC.write_text(text, encoding="utf-8", errors="surrogateescape")
        print("restored upstream routing")
        return 0

    if MARK in text:
        print("already applied")
        return 0
    for name, anchor in (("helper", HELPER_ANCHOR), ("metric", OLD_METRIC),
                         ("includes", INCLUDES_ANCHOR)):
        if text.count(anchor) != 1:
            print(f"{name} anchor found {text.count(anchor)} times, expected 1 -- rePoSt has "
                  f"changed; re-check this patch by hand", file=sys.stderr)
            return 1
    text = text.replace(INCLUDES_ANCHOR, INCLUDES, 1)
    text = text.replace(HELPER_ANCHOR, HELPER, 1)
    text = text.replace(OLD_METRIC, NEW_METRIC, 1)
    SRC.write_text(text, encoding="utf-8", errors="surrogateescape")
    print("nearestPositionTo now routes through the structure")
    return 0


if __name__ == "__main__":
    sys.exit(main())
