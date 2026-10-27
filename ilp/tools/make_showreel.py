#!/usr/bin/env python3
"""Stitch the demo recordings into one MP4 that can be sent in a chat.

Six separate GIFs totalling about 16 MB are awkward to share; WhatsApp in particular re-encodes
GIFs badly and caps video at roughly 16 MB. This writes a single H.264 MP4 -- far smaller than
the GIFs, plays inline everywhere, and carries a title card before each clip saying what is
being shown.

ffmpeg does not need to be installed: `imageio-ffmpeg` ships a binary and imageio uses it.

    python tools/make_showreel.py                    # -> docs/showreel.mp4
    python tools/make_showreel.py --out D:/reel.mp4
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[1]
DEMOS = ROOT / "demos"
FPS = 12
SIZE = (760, 540)

#: clip file -> (title, subtitle). Order is the order they play in.
CLIPS = [
    ("demo_configManual.gif",
     "configManual",
     "8 meta-modules | plan: 5 hops, proven minimum"),
    ("demo_configLineMove.gif",
     "configLineMove",
     "10 meta-modules | plan: 12 hops, proven minimum"),
    ("demo_configTwoSrcTwoDst.gif",
     "configTwoSrcTwoDst",
     "two sources, two destinations | 8 hops, proven minimum"),
    ("demo_configBehindLine.gif",
     "configBehindLine",
     "building behind a line | 8 hops, proven minimum"),
    ("demo_configManualMulti.gif",
     "configManualMulti",
     "two chains at once | 10 hops, proven minimum"),
    ("demo_ILP_choreography.gif",
     "Catom choreography from the ILP",
     "one meta-module moved: 56 ticks, up to 6 catoms at once"),
]


def _font(size: int):
    for name in ("segoeui.ttf", "arial.ttf", "DejaVuSans.ttf"):
        try:
            return ImageFont.truetype(name, size)
        except OSError:
            continue
    return ImageFont.load_default()


def title_card(title: str, subtitle: str, seconds: float = 1.8) -> list[Image.Image]:
    img = Image.new("RGB", SIZE, (16, 32, 40))
    d = ImageDraw.Draw(img)
    big, small = _font(40), _font(21)
    d.text((SIZE[0] // 2, SIZE[1] // 2 - 26), title, font=big, fill=(236, 244, 248), anchor="mm")
    d.text((SIZE[0] // 2, SIZE[1] // 2 + 26), subtitle, font=small, fill=(126, 178, 196),
           anchor="mm")
    d.line([(SIZE[0] // 2 - 150, SIZE[1] // 2), (SIZE[0] // 2 + 150, SIZE[1] // 2)],
           fill=(40, 86, 104), width=1)
    return [img] * int(FPS * seconds)


def frames_of(path: Path, hold_last: float = 0.8) -> list[Image.Image]:
    im = Image.open(path)
    out = []
    for i in range(im.n_frames):
        im.seek(i)
        f = im.convert("RGB")
        if f.size != SIZE:
            f = f.resize(SIZE, Image.LANCZOS)
        out.append(f)
    if out:
        out += [out[-1]] * int(FPS * hold_last)       # let the final shape register
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", default=str(ROOT / "docs" / "showreel.mp4"))
    ap.add_argument("--quality", type=int, default=7, help="imageio quality, 1-10")
    args = ap.parse_args()

    try:
        import imageio.v2 as imageio
    except ImportError:
        print("imageio is required: pip install imageio imageio-ffmpeg", file=sys.stderr)
        return 1

    missing = [c for c, _, _ in CLIPS if not (DEMOS / c).exists()]
    if missing:
        print(f"missing recordings in {DEMOS}: {', '.join(missing)}", file=sys.stderr)
        return 1

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    writer = imageio.get_writer(str(out), fps=FPS, codec="libx264", quality=args.quality,
                                macro_block_size=1, ffmpeg_params=["-pix_fmt", "yuv420p"])
    total = 0
    try:
        for name, title, subtitle in CLIPS:
            fs = title_card(title, subtitle) + frames_of(DEMOS / name)
            for f in fs:
                writer.append_data(__import__("numpy").asarray(f))
            total += len(fs)
            print(f"  {name:<34} {len(fs):>5} frames")
    finally:
        writer.close()

    mb = out.stat().st_size / 1e6
    print(f"\n{out}  {total} frames, {total / FPS:.0f}s, {mb:.1f} MB")
    if mb > 15:
        print("  (over ~15 MB -- WhatsApp may re-encode; lower --quality to shrink)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
