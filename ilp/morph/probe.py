"""Ground truth from VisibleSim itself: build tiny worlds, run them, read back what the simulator
says a module can do.

This is the harness the rotation model is checked against. `catoms_rules` reimplements
`Catoms3DMotionEngine::canMoveTo`; the only way to know the reimplementation is faithful is to ask
the simulator, so everything here exists to make that cheap: many independent configurations are
packed into one world, spaced far enough apart that they cannot interact, and a single run of the
`morphILP` app with MORPH_PROBE=1 dumps `getAllReachablePositions` for every module in it.

`probe_table()` additionally records the unobstructed rule -- a lone mover beside a lone pivot --
which is what first showed that a rotation lands on a neighbour of the pivot at 60 or 90 degrees
from the mover and never at 120 or 180.
"""
from __future__ import annotations

import json
import os
import random
import re
import subprocess
import sys
from pathlib import Path
from typing import Dict, Iterable, List, Sequence, Set, Tuple

from .lattice import Cell, neighbors

from .paths import BUILD, MORPH_APP, run_env   # noqa: E402  (paths in one place)
CLUSTER_PITCH = 8          # grid cells between neighbouring probe clusters
BASE_Z = 4                 # z of the mover; high enough that no landing falls below the floor


def _write_world(path: Path, blocks: Iterable[Cell], gx: int, gy: int, gz: int) -> None:
    body = "".join(f'\t\t<block position="{c[0]},{c[1]},{c[2]}"/>\n' for c in sorted(set(blocks)))
    path.write_text(
        '<?xml version="1.0" standalone="no" ?>\n'
        f'<world gridSize="{gx},{gy},{gz}" windowSize="800,600">\n'
        '\t<camera target="10,10,5" directionSpherical="-30,25,120" angle="45"/>\n'
        '\t<spotlight target="10,10,5" directionSpherical="-30,40,150" angle="50"/>\n'
        '\t<blockList color="128,128,128" blockSize="10,10,10">\n'
        f'{body}'
        '\t</blockList>\n</world>\n', encoding="utf-8")


def _run(world: Path) -> Dict[Cell, List[Cell]]:
    """Run the probe build and return {module position: positions it can rotate to}."""
    env = run_env({**os.environ, "MORPH_PROBE": "1"})
    out = subprocess.run([str(MORPH_APP), "-c", world.name, "-t", "-x"],
                         cwd=BUILD, capture_output=True, text=True, timeout=1800, env=env).stdout
    reach: Dict[Cell, List[Cell]] = {}
    for line in out.splitlines():
        m = re.match(r"\[probe\] pos=\((-?\d+),(-?\d+),(-?\d+)\).*reach=(.*)$", line)
        if m:
            pos = (int(m.group(1)), int(m.group(2)), int(m.group(3)))
            reach[pos] = [tuple(int(v) for v in c.strip("()").split(","))
                          for c in m.group(4).split(";") if c.strip()]
    return reach


def _layout(n: int) -> List[Tuple[int, int]]:
    """Origins for n mutually non-interacting clusters, packed into a squarish grid."""
    side = max(1, int(n ** 0.5) + 1)
    return [(CLUSTER_PITCH * (i % side) + 3, CLUSTER_PITCH * (i // side) + 3) for i in range(n)]


def random_blob(size: int, rng: random.Random, origin: Cell = (0, 0, 0)) -> Set[Cell]:
    """A random connected clump, small enough to sit inside one cluster slot."""
    cur = {origin}
    while len(cur) < size:
        c = rng.choice(sorted(cur))
        cand = [x for x in neighbors(c) if x not in cur and x[2] >= 0
                and 0 <= x[0] < CLUSTER_PITCH - 2 and 0 <= x[1] < CLUSTER_PITCH - 2]
        if cand:
            cur.add(rng.choice(cand))
    return cur


def observe(configs: Sequence[Set[Cell]], tag: str):
    """Run many configurations at once and return [(config, {cell: reach})], plus the grid size."""
    origins = _layout(len(configs))
    blocks: List[Cell] = []
    placed: List[Set[Cell]] = []
    for (ox, oy), cfg in zip(origins, configs):
        moved = {(c[0] + ox, c[1] + oy, c[2]) for c in cfg}
        placed.append(moved)
        blocks += sorted(moved)
    gx = max(c[0] for c in blocks) + 5
    gy = max(c[1] for c in blocks) + 5
    gz = max(c[2] for c in blocks) + 5
    world = BUILD / f"probe_{tag}.xml"
    _write_world(world, blocks, gx, gy, gz)
    reach = _run(world)
    world.unlink(missing_ok=True)
    return [(cfg, {u: set(reach.get(u, [])) for u in cfg}) for cfg in placed], (gx, gy, gz)


def probe_table() -> Dict[str, Dict[str, List[Cell]]]:
    """Unobstructed landings for every pivot direction, for both z parities."""
    table: Dict[str, Dict[str, List[Cell]]] = {}
    for parity, zc in (("even", BASE_Z), ("odd", BASE_Z + 1)):
        U = (0, 0, zc)
        dirs = [(p[0] - U[0], p[1] - U[1], p[2] - U[2]) for p in neighbors(U)]
        clusters = [{U, (U[0] + d[0], U[1] + d[1], U[2] + d[2])} for d in dirs]
        res, _ = observe(clusters, f"tbl_{parity}")
        table[parity] = {}
        for d, (cfg, reach) in zip(dirs, res):
            mover = min(cfg) if len(cfg) == 1 else None
            # the mover is the cluster cell at relative (0,0,zc); recover it from the offset
            for cell in cfg:
                if (cell[2] == zc and (cell[0] - 3) % CLUSTER_PITCH == 0
                        and (cell[1] - 3) % CLUSTER_PITCH == 0):
                    mover = cell
                    break
            got = reach.get(mover, set())
            table[parity][str(d)] = sorted((c[0] - mover[0], c[1] - mover[1], c[2] - mover[2])
                                           for c in got)
    return table


def main() -> None:
    t = probe_table()
    out = Path(__file__).resolve().parent / "rotation_table.json"
    out.write_text(json.dumps(t, indent=1), encoding="utf-8")
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
