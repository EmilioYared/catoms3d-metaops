#!/usr/bin/env python3
"""Record a GIF of each of the professor's examples being driven by our ILP plan.

For every config: solve it, write the plan into a rePoSt world file, run that in the GUI with
frame capture on, convert the frames to a GIF, and delete the frames.

Deleting matters. VisibleSim writes one uncompressed PPM per rendered frame, so a single
60-second run at the default window size produces about 1.6 GB. Recording five without cleaning
up fills a disk -- it filled this one. So each recording is converted and deleted before the
next begins, the window is shrunk to cut the frame size, and there is a free-space check in
front of every run.

    python tools/record_demos.py              # all five
    python tools/record_demos.py configManual # just one
    python tools/record_demos.py --seconds 40 --window 900x600
"""
from __future__ import annotations

import argparse
import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

ILP = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ILP))

from morph import paths                      # noqa: E402
from morph import mm                         # noqa: E402
from morph.bridges import repost             # noqa: E402

CONFIGS = ILP.parent.parent / "pofessor requests"
def needed_gb(window: str, seconds: int) -> float:
    """Room for the raw frames. Measured on this machine: VisibleSim renders about 17 frames a
    second, each an uncompressed width x height x 3 PPM. The 1.3 factor is headroom. `seconds`
    is the ceiling, so this is deliberately pessimistic -- a run that finishes early uses less."""
    w, h = (int(v) for v in window.replace("x", ",").split(","))
    return (w * h * 3 * 17 * seconds) / 1e9 * 1.3


def free_gb(path: Path) -> float:
    return shutil.disk_usage(path).free / 1e9


def frame_everything(xml: Path, cells, margin: float = 1.15) -> None:
    """Point the camera at the middle of the structure and pull back far enough to see it all.

    The configs ship with a camera aimed at one chain; configManualMulti has two, three cells
    apart in y, so the default view cuts half the scene off. Catom grid cells map to world
    coordinates the way FCCLattice does -- x and y offset by half a cell (a whole cell on odd z,
    which is the lattice's parity skew) and z spaced by sqrt(2)/2 -- scaled by the block size
    from the config.
    """
    import math
    import re
    text = xml.read_text(encoding="utf-8", errors="surrogateescape")
    bs = re.search(r'blockSize="(\d+),(\d+),(\d+)"', text)
    bx, by, bz = (float(v) for v in bs.groups()) if bs else (40.0, 40.0, 41.0)

    pts = []
    for (x, y, z) in cells:
        off = 1.0 if z % 2 else 0.5
        pts.append(((x + off) * bx, (y + off) * by, math.sqrt(2) / 2 * (z + 0.5) * bz))
    cx = (min(p[0] for p in pts) + max(p[0] for p in pts)) / 2
    cy = (min(p[1] for p in pts) + max(p[1] for p in pts)) / 2
    cz = (min(p[2] for p in pts) + max(p[2] for p in pts)) / 2
    extent = max(max(p[i] for p in pts) - min(p[i] for p in pts) for i in range(3))
    dist = max(400.0, extent * margin)

    # Rewrite the whole <camera .../> element rather than patching attributes in place: a
    # group reference in a replacement string is one backslash away from being written as a
    # control character instead, which silently deletes the tag name and takes the viewpoint
    # with it. That happened; a function replacement cannot go wrong that way.
    def new_camera(m):
        az, ele = "-1.35211", "1.35211"
        d = re.search(r'directionSpherical="([^,]+),([^,]+),', m.group(0))
        if d:
            az, ele = d.group(1), d.group(2)
        return ('<camera target="%.1f,%.1f,%.1f" directionSpherical="%s,%s,%.0f" '
                'angle="35.0" near="10.0" far="%.0f" />' %
                (cx, cy, cz, az, ele, dist, dist * 3))

    text, n = re.subn('<camera[^>]*/>', new_camera, text, count=1)
    if n != 1:
        print('    WARNING: no <camera .../> element found; view not adjusted')
        return
    xml.write_text(text, encoding="utf-8", errors="surrogateescape")
    print(f"    camera at ({cx:.0f},{cy:.0f},{cz:.0f}), distance {dist:.0f} "
          f"(structure spans {extent:.0f})")


def shrink_window(xml: Path, window: str) -> None:
    """Smaller window, smaller frames. A 1540x845 frame is 3.9 MB; 900x600 is 1.6 MB."""
    text = xml.read_text(encoding="utf-8", errors="surrogateescape")
    import re
    text = re.sub(r'windowSize="\d+,\d+"', f'windowSize="{window}"', text)
    xml.write_text(text, encoding="utf-8", errors="surrogateescape")


def record(name: str, seconds: int, window: str, fps: int, stride: int,
           scale: float) -> bool:
    src = CONFIGS / f"{name}.xml"
    if not src.exists():
        print(f"  {name}: no such config")
        return False
    need = needed_gb(window, seconds)
    if free_gb(paths.BUILD) < need:
        print(f"  {name}: only {free_gb(paths.BUILD):.1f} GB free, this run needs about "
              f"{need:.1f} GB of raw frames -- skipped")
        return False

    given = repost.parse(src)
    res = mm.solve(given.initial, given.target, verbose=False)
    if res is None:
        print(f"  {name}: no plan")
        return False
    cfg = paths.BUILD / f"demo_{name}.xml"
    repost.write(res.plan, cfg, template=src)
    shrink_window(cfg, window)
    cells = set()
    for m in set(given.initial) | set(given.target):
        cells |= repost.catoms_of(m)
    frame_everything(cfg, cells)

    before = {p.name for p in paths.BUILD.glob("animation_*") if p.is_dir()}
    env = paths.run_env({**os.environ, "VS_CAPTURE": "1"})
    t0 = time.time()
    # Run until the simulation reports it has finished, not for a fixed time: a fixed timeout
    # either cuts the end off or wastes gigabytes of frames after it. The GUI window does not
    # close itself, so we watch the output and stop it, with a short grace period so the final
    # state is actually on screen for a moment.
    proc = subprocess.Popen(
        [str(paths.BUILD / ("rePoSt.exe" if sys.platform == "win32" else "rePoSt")),
         "-c", cfg.name, "-r"],
        cwd=paths.BUILD, env=env, stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
    import threading
    done = threading.Event()

    def watch():
        for line in proc.stdout:
            if "End of simulation" in line:
                done.set()
                return
    threading.Thread(target=watch, daemon=True).start()
    # "End of simulation" fires when the event queue empties, which is well before the GUI has
    # finished animating, so it is not a stop signal -- just a note. Record the whole window and
    # let the converter trim the still tail.
    if done.wait(timeout=seconds):
        print(f"    scheduler drained after {time.time() - t0:.0f}s; "
              f"recording the animation for the remaining time")
        time.sleep(max(0, seconds - (time.time() - t0)))
    proc.kill()
    proc.wait(timeout=10)
    made = [p for p in paths.BUILD.glob("animation_*") if p.is_dir() and p.name not in before]
    if not made:
        print(f"  {name}: no frames captured")
        return False
    folder = made[0]
    n_raw = len(list(folder.glob("*.ppm")))

    out = paths.BUILD / f"demo_{name}.gif"
    rc = subprocess.run([sys.executable, str(ILP / "tools/make_video.py"), folder.name,
                         "--fps", str(fps), "--stride", str(stride), "--scale", str(scale)],
                        capture_output=True, text=True, cwd=ILP)
    gif = folder.parent / f"{folder.name}.gif"
    if gif.exists():
        gif.replace(out)
    shutil.rmtree(folder, ignore_errors=True)   # before anything else runs

    if not out.exists():
        print(f"  {name}: conversion failed\n{rc.stdout}{rc.stderr}")
        return False
    print(f"  {name}: {res.hops} hops, {n_raw} frames captured in {time.time() - t0:.0f}s "
          f"-> {out.name} ({out.stat().st_size / 1e6:.1f} MB), frames deleted")
    return True


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("names", nargs="*", help="config names (default: all five)")
    ap.add_argument("--seconds", type=int, default=45, help="how long to let each run record")
    ap.add_argument("--window", default="900x600")
    ap.add_argument("--fps", type=int, default=15)
    ap.add_argument("--stride", type=int, default=3, help="keep every Nth frame")
    ap.add_argument("--scale", type=float, default=0.75)
    args = ap.parse_args()

    names = args.names or [p.stem for p in sorted(CONFIGS.glob("config*.xml"))]
    window = args.window.replace("x", ",")
    print(f"recording {len(names)} demo(s) into {paths.BUILD}")
    print(f"free space: {free_gb(paths.BUILD):.1f} GB\n")
    ok = sum(record(n, args.seconds, window, args.fps, args.stride, args.scale) for n in names)
    print(f"\n{ok}/{len(names)} recorded; free space now {free_gb(paths.BUILD):.1f} GB")
    return 0 if ok == len(names) else 1


if __name__ == "__main__":
    sys.exit(main())
