#!/usr/bin/env python3
"""Turn VisibleSim's captured frames into something you can put in a slide.

VisibleSim writes animation_<timestamp>/save0000.ppm, save0001.ppm, ... while capture is on, and
converts them to a video itself -- but only on Linux, where it shells out to ffmpeg. On Windows
that step is compiled out, so this does it instead, with Pillow rather than an external tool.

GIF is the default because it drops straight into slides, chat and documents with nothing to
install and no codec to go wrong in a meeting room. Pass --mp4 if ffmpeg is on PATH and you want
a smaller file.

    python tools/make_video.py                      # convert every animation_* directory found
    python tools/make_video.py animation_12_30_01   # just one
    python tools/make_video.py --fps 20 --scale 0.6 # smaller, faster
"""
from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
from pathlib import Path

from PIL import Image, ImageFile

# VisibleSim writes a "# time: ..." comment into the PPM header, whose length varies from frame
# to frame; Pillow's size check then reports perfectly good frames as truncated.
ImageFile.LOAD_TRUNCATED_IMAGES = True

BUILD = Path(__file__).resolve().parents[2] / "build"


def load_frames(folder: Path, scale: float, stride: int) -> list[Image.Image]:
    files = sorted(folder.glob("save*.ppm"))[::stride]
    frames, skipped = [], 0
    for f in files:
        try:
            img = Image.open(f).convert("RGB")
        except (OSError, SyntaxError, ValueError) as e:
            # the last frame is usually half-written: capture stops when the process does
            if skipped == 0:
                print(f"  (first skip: {f.name}: {e})")
            skipped += 1
            continue
        if scale != 1.0:
            img = img.resize((max(1, int(img.width * scale)), max(1, int(img.height * scale))),
                             Image.LANCZOS)
        frames.append(img)
    if skipped:
        print(f"  ({skipped} unreadable frame(s) skipped)")
    # Capture starts before the first paint, so the run begins with black frames. They are not
    # just ugly: the GIF palette is built from the frames, and a palette derived from solid
    # black flattens the whole animation to one colour.
    def is_blank(img: Image.Image) -> bool:
        # getcolors returns None when the image has MORE colours than the cap, so None means
        # "rich", not "empty" -- getting that backwards silently discards every good frame.
        cols = img.getcolors(maxcolors=16)
        return cols is not None and len(cols) <= 2

    blank = 0
    while blank < len(frames) - 1 and is_blank(frames[blank]):
        blank += 1
    if blank:
        print(f"  ({blank} blank frame(s) at the start dropped)")
    frames = frames[blank:]

    # Trim the dead tail. VisibleSim's scheduler reports "End of simulation" as soon as its
    # event queue empties, which is long before the GUI has finished animating the motions, so
    # stopping on that message cuts the animation short. Recording generously and cutting where
    # the picture stops changing is reliable instead of guessing a duration.
    tail = len(frames)
    while tail > 2 and frames[tail - 1].tobytes() == frames[tail - 2].tobytes():
        tail -= 1
    if tail < len(frames):
        print(f"  ({len(frames) - tail} still frame(s) at the end trimmed)")
    return frames[:max(tail + 6, 2)]      # keep a few so the final shape is readable


def write_gif(frames: list[Image.Image], out: Path, fps: int) -> None:
    # One shared palette keeps colours stable instead of flickering frame to frame -- but it has
    # to come from a frame that actually has content, so pick the most colourful one rather than
    # simply the first.
    richest = max(frames, key=lambda f: len(f.getcolors(maxcolors=65536) or [0]))
    pal = richest.quantize(colors=255, method=Image.MEDIANCUT)
    conv = [f.quantize(palette=pal, dither=Image.FLOYDSTEINBERG) for f in frames]
    conv[0].save(out, save_all=True, append_images=conv[1:],
                 duration=max(20, int(1000 / fps)), loop=0, optimize=True)


def write_mp4(folder: Path, out: Path, fps: int) -> bool:
    if shutil.which("ffmpeg") is None:
        return False
    cmd = ["ffmpeg", "-y", "-framerate", str(fps), "-i", str(folder / "save%04d.ppm"),
           "-pix_fmt", "yuv420p", "-vf", "scale=trunc(iw/2)*2:trunc(ih/2)*2", str(out)]
    return subprocess.run(cmd, capture_output=True).returncode == 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("folders", nargs="*", help="animation directories (default: all in build/)")
    ap.add_argument("--fps", type=int, default=12)
    ap.add_argument("--scale", type=float, default=0.5, help="resize factor (default 0.5)")
    ap.add_argument("--stride", type=int, default=1, help="keep every Nth frame")
    ap.add_argument("--distinct", action="store_true",
                    help="keep only frames that differ from the one before. The simulator "
                         "renders roughly one frame per planned step, so a fast schedule "
                         "yields a handful of real states buried in hundreds of copies; "
                         "this keeps the states and drops the duplicates.")
    ap.add_argument("--mp4", action="store_true", help="also write an mp4 if ffmpeg is present")
    args = ap.parse_args()

    folders = ([Path(f) if Path(f).is_absolute() else BUILD / f for f in args.folders]
               or sorted(BUILD.glob("animation_*")))
    if not folders:
        print(f"no animation_* directories in {BUILD}\n"
              f"record one first:  $env:VS_CAPTURE=1 ; .\\rePoSt.exe -c <config>.xml -r",
              file=sys.stderr)
        return 1

    made = 0
    for folder in folders:
        if not folder.is_dir():
            print(f"  skip {folder.name}: not a directory")
            continue
        frames = load_frames(folder, args.scale, args.stride)
        if args.distinct and frames:
            kept, prev = [], None
            for f in frames:
                b = f.tobytes()
                if b != prev:
                    kept.append(f)
                    prev = b
            print(f"  ({len(frames) - len(kept)} duplicate frame(s) dropped, "
                  f"{len(kept)} distinct state(s) kept)")
            frames = kept
        if not frames:
            print(f"  skip {folder.name}: no frames")
            continue
        out = folder.parent / f"{folder.name}.gif"
        write_gif(frames, out, args.fps)
        size = out.stat().st_size / 1e6
        print(f"  {out.name}  {len(frames)} frames, {frames[0].width}x{frames[0].height}, "
              f"{size:.1f} MB")
        if args.mp4:
            mp4 = out.with_suffix(".mp4")
            print(f"  {mp4.name}  " + ("written" if write_mp4(folder, mp4, args.fps)
                                       else "skipped (ffmpeg not on PATH)"))
        made += 1
    if made and args.scale == 0.5:
        print("\n(--scale 1.0 for full resolution, --fps 20 for a faster playback)")
    return 0 if made else 1


if __name__ == "__main__":
    sys.exit(main())
