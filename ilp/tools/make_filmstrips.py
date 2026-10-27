#!/usr/bin/env python3
"""Turn each recording into a filmstrip the report can show.

A PDF cannot play video. The format does define rich-media annotations, but Typst emits no such
thing, so the report instead carries a strip of stills from each clip, captioned with the exact
filename -- enough to see what a clip contains and to find it on the drive it is shared from.

    python tools/make_filmstrips.py            # -> docs/figures/strip_<name>.png
"""
from __future__ import annotations

import sys
from pathlib import Path

from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
DEMOS = ROOT / "demos"
OUT = ROOT / "docs" / "figures"
FRAMES = 5
#: The two recordings use different cameras, so a fixed crop that suits one cuts the other in
#: half. The content box is found per clip instead, from the pixels that are not window
#: background, with the bottom strip dropped because that is where the stats overlay sits.
OVERLAY_H = 80
#: The GUI's buttons sit in the right margin and are not background, so they stretch the
#: detected box across the whole window and leave the structure small inside it.
BUTTONS_W = 80
GAP = 6


def content_box(im: Image.Image, samples: int = 6) -> tuple:
    """Union of the non-background area over a few frames, minus the stats overlay."""
    n = im.n_frames
    box = None
    for k in (round(i * (n - 1) / max(1, samples - 1)) for i in range(samples)):
        im.seek(k)
        f = im.convert("RGB").crop((0, 0, max(1, im.size[0] - BUTTONS_W),
                                    max(1, im.size[1] - OVERLAY_H)))
        bg = f.getpixel((0, 0))
        diff = Image.new("L", f.size, 0)
        px, dp = f.load(), diff.load()
        for y in range(0, f.size[1], 2):         # every other row is plenty and twice as fast
            for x in range(0, f.size[0], 2):
                r, g, b = px[x, y]
                if abs(r - bg[0]) + abs(g - bg[1]) + abs(b - bg[2]) > 40:
                    dp[x, y] = 255
        bb = diff.getbbox()
        if bb:
            box = bb if box is None else (min(box[0], bb[0]), min(box[1], bb[1]),
                                          max(box[2], bb[2]), max(box[3], bb[3]))
    if box is None:
        return (0, 0, im.size[0] - BUTTONS_W, im.size[1] - OVERLAY_H)
    pad = 8
    return (max(0, box[0] - pad), max(0, box[1] - pad),
            min(im.size[0] - BUTTONS_W, box[2] + pad),
            min(im.size[1] - OVERLAY_H, box[3] + pad))


def strip(path: Path, frames: int = FRAMES) -> Image.Image:
    im = Image.open(path)
    n = im.n_frames
    box = content_box(im)
    # Skip the very first and last: one is the untouched start, the other the finished shape,
    # and taken evenly the middle ones show the motion rather than two near-identical ends.
    picks = [max(0, min(n - 1, round(i * (n - 1) / (frames - 1)))) for i in range(frames)]
    tiles = []
    for k in picks:
        im.seek(k)
        tiles.append(im.convert("RGB").crop(box))
    w, h = tiles[0].size
    out = Image.new("RGB", (w * len(tiles) + GAP * (len(tiles) - 1), h), (255, 255, 255))
    for i, t in enumerate(tiles):
        out.paste(t.resize((w, h), Image.LANCZOS), (i * (w + GAP), 0))
    return out


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    gifs = sorted(DEMOS.glob("demo_*.gif"))
    if not gifs:
        print(f"no recordings in {DEMOS}", file=sys.stderr)
        return 1
    for g in gifs:
        img = strip(g)
        dst = OUT / f"strip_{g.stem.replace('demo_', '')}.png"
        img.save(dst)
        print(f"  {dst.name:<34} {img.size[0]}x{img.size[1]}  from {g.name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
