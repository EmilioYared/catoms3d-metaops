#!/usr/bin/env python3
"""Set the camera distance in a VisibleSim config, keeping the direction and target.

    python tools/set_camera.py <in.xml> <out.xml> <distance> [window]

The camera element is rewritten whole rather than patched attribute by attribute. Group
references in a regex replacement have to survive being typed through a shell, and more than
once here they arrived as control characters instead, silently deleting the tag name and
sending the view off into empty space. A function replacement cannot be mangled that way.

The target is deliberately left alone. Computing one from the module positions looked
straightforward and was wrong: the camera works in a different frame from the lattice grid, so
a derived target pointed the camera at nothing. The configs already carry a target that frames
the scene; only the distance needs changing to fit a wider structure.
"""
from __future__ import annotations

import re
import sys
from pathlib import Path


def set_distance(text: str, distance: float) -> tuple[str, int]:
    def rewrite(m: re.Match) -> str:
        tag = m.group(0)
        tgt = re.search(r'target="([^"]*)"', tag)
        dir_ = re.search(r'directionSpherical="([^,]+),([^,]+),', tag)
        ang = re.search(r'angle="([^"]*)"', tag)
        target = tgt.group(1) if tgt else "0,0,0"
        az = dir_.group(1) if dir_ else "-1.35211"
        ele = dir_.group(2) if dir_ else "1.35211"
        angle = ang.group(1) if ang else "35.0"
        return (f'<camera target="{target}" '
                f'directionSpherical="{az},{ele},{distance:.0f}" '
                f'angle="{angle}" near="10.0" far="{distance * 4:.0f}" />')

    return re.subn(r"<camera[^>]*/>", rewrite, text, count=1)


def main() -> int:
    if len(sys.argv) < 4:
        print(__doc__)
        return 2
    src, dst, dist = Path(sys.argv[1]), Path(sys.argv[2]), float(sys.argv[3])
    text = src.read_text(encoding="utf-8", errors="surrogateescape")
    text, n = set_distance(text, dist)
    if n != 1:
        print(f"no <camera .../> element in {src}", file=sys.stderr)
        return 1
    if len(sys.argv) > 4:
        text = re.sub(r'windowSize="\d+,\d+"', f'windowSize="{sys.argv[4]}"', text)
    dst.write_text(text, encoding="utf-8", errors="surrogateescape")
    print(re.search(r"<camera[^>]*/>", text).group(0))
    return 0


if __name__ == "__main__":
    sys.exit(main())
