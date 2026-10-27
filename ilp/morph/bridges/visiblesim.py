"""Export a morph plan to VisibleSim: an initial Catoms3D config + the move list.

Produces two files that the `morphILP` VisibleSim application consumes:
  <name>_config.xml : the world holding shape A (one <block> per module)
  <name>_plan.csv   : step,fromX,fromY,fromZ,toX,toY,toZ

Moves are indexed by POSITION, not by module id, so we never have to guess how VisibleSim
numbers its blocks -- each module simply asks "is there a move leaving my current cell at this
step?".

Usage:
    python -m morph.export_visiblesim plan.json out_dir name
"""
from __future__ import annotations

import colorsys
import json
import os
import sys
from typing import Dict, List, Sequence, Tuple

Cell = Tuple[int, int, int]
SHIFT = (3, 3, 0)          # keep the shape off the grid border (z shift must stay even)
MARGIN = 5                 # free cells around the workspace for modules in transit


def _color(i: int, n: int) -> str:
    r, g, b = colorsys.hsv_to_rgb((i / max(1, n)) * 0.85, 0.65, 0.95)
    return f"{int(r*255)},{int(g*255)},{int(b*255)}"


def export(plan: Dict, out_dir: str, name: str) -> Tuple[str, str]:
    shift = SHIFT
    def sh(c: Sequence[int]) -> Cell:
        return (c[0] + shift[0], c[1] + shift[1], c[2] + shift[2])

    A = [sh(c) for c in plan["A"]]
    B = [sh(c) for c in plan["B"]]
    allc = A + B
    for st in plan["steps"]:
        for m in st:
            allc.append(sh(m["to"]))
    gx = max(c[0] for c in allc) + MARGIN
    gy = max(c[1] for c in allc) + MARGIN
    gz = max(c[2] for c in allc) + MARGIN

    # The camera works in WORLD coordinates, not grid cells. Writing cell indices here aimed it
    # a few units from the origin and cut most of the structure out of frame -- invisible for a
    # long time because the replays all ran headless. One block is BLOCK units across, and FCC
    # layers are sqrt(2)/2 of that apart in z.
    BLOCK = 10.0
    ZSTEP = BLOCK * 2 ** -0.5
    # Aim at the middle of the modules themselves, not the middle of the grid: the grid has a
    # margin of free cells all round, so halving it points the camera low and clips the top.
    def world(c):
        off = 1.0 if c[2] % 2 else 0.5
        return ((c[0] + off) * BLOCK, (c[1] + off) * BLOCK, (c[2] + 0.5) * ZSTEP)

    pts = [world(c) for c in allc]
    cx, cy, cz = (sum(sorted(p[i] for p in pts)[k] for k in (0, -1)) / 2 for i in range(3))
    span = max(max(p[i] for p in pts) - min(p[i] for p in pts) for i in range(3))
    dist = span * 2.4
    os.makedirs(out_dir, exist_ok=True)

    cfg = os.path.join(out_dir, f"{name}_config.xml")
    with open(cfg, "w", encoding="utf-8") as f:
        f.write('<?xml version="1.0" standalone="no" ?>\n')
        f.write(f"<!-- morph plan: N={plan['n']} spacing={plan['spacing']} "
                f"steps={plan['steps_count']} moves={plan['moves_count']} -->\n")
        f.write(f'<world gridSize="{gx},{gy},{gz}" windowSize="1280,720">\n')
        f.write(f'\t<camera target="{cx:.1f},{cy:.1f},{cz:.1f}" '
                f'directionSpherical="-30,25,{max(gx, gz) * 6}" angle="45"/>\n')
        f.write(f'\t<spotlight target="{cx:.1f},{cy:.1f},{cz:.1f}" '
                f'directionSpherical="-30,40,{max(gx, gz) * 9}" angle="50"/>\n')
        f.write('\t<blockList color="128,128,128" blockSize="10,10,10">\n')
        for i, c in enumerate(A):
            f.write(f'\t\t<block position="{c[0]},{c[1]},{c[2]}" color="{_color(i, len(A))}"/>\n')
        f.write("\t</blockList>\n</world>\n")

    csvp = os.path.join(out_dir, f"{name}_plan.csv")
    with open(csvp, "w", encoding="utf-8") as f:
        f.write("step,fx,fy,fz,tx,ty,tz\n")
        for k, st in enumerate(plan["steps"]):
            for m in st:
                a, b = sh(m["from"]), sh(m["to"])
                f.write(f"{k},{a[0]},{a[1]},{a[2]},{b[0]},{b[1]},{b[2]}\n")
    return cfg, csvp


def main() -> None:
    plan_path = sys.argv[1]
    out_dir = sys.argv[2] if len(sys.argv) > 2 else "."
    name = sys.argv[3] if len(sys.argv) > 3 else "morph"
    with open(plan_path, encoding="utf-8") as f:
        plan = json.load(f)
    cfg, csvp = export(plan, out_dir, name)
    print(f"wrote {cfg}")
    print(f"wrote {csvp}  ({plan['steps_count']} steps, {plan['moves_count']} moves)")


if __name__ == "__main__":
    main()
