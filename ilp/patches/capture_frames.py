#!/usr/bin/env python3
"""Let VisibleSim start recording frames without a keypress, so demos can be scripted.

VisibleSim already records animation frames: pressing 'S' in the GUI creates an
animation_<timestamp> directory and writes save0000.ppm, save0001.ppm, ... one per rendered
frame. On Linux it then shells out to ffmpeg to make a video; on Windows that step is compiled
out, so you get the frames and nothing else.

Two problems for making a recording of a demo:

  1. capture only starts on a keypress, so it cannot be scripted, and you cannot reliably catch
     the first moments of a run by hand;
  2. nothing turns the frames into a video on Windows.

This patch fixes (1): if the environment variable VS_CAPTURE is set, capture is on from the
first frame. `ilp/tools/make_video.py` fixes (2).

Idempotent; `--restore` reverts.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SRC = ROOT / "simulatorCore/src/gui/openglViewer.cpp"
MARK = "// [ilp] VS_CAPTURE"

OLD = "bool GlutContext::saveScreenMode = false;"

NEW = """// [ilp] VS_CAPTURE=1 starts animation capture from the first frame, so a demo recording can
// be scripted instead of depending on someone pressing 'S' at the right moment. The frames land
// in animation_<timestamp>/ exactly as the keypress path produces them; ilp/tools/make_video.py
// turns them into a GIF or MP4 (VisibleSim only does that itself on non-Windows).
static bool ilpCaptureRequested() {
    const char *e = getenv("VS_CAPTURE");
    return e != nullptr and *e != '\\0' and *e != '0';
}
bool GlutContext::saveScreenMode = ilpCaptureRequested();"""

# the directory name is only set when 'S' is pressed; with VS_CAPTURE it has to exist up front
DIR_OLD = """void GlutContext::init(int argc, char **argv) {"""

DIR_NEW = """void GlutContext::init(int argc, char **argv) {
    if (saveScreenMode and animationDirName.empty()) {   // [ilp] VS_CAPTURE: prepare the directory
        animationDirName = generateTimestampedDirName("animation");
#ifdef WIN32
        mkdir(animationDirName.c_str());
#else
        mkdir(animationDirName.c_str(), S_IRWXU);
#endif
        cerr << "[ilp] VS_CAPTURE: recording frames into " << animationDirName << endl;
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
        text = text.replace(NEW, OLD, 1).replace(DIR_NEW, DIR_OLD, 1)
        SRC.write_text(text, encoding="utf-8", errors="surrogateescape")
        print("restored")
        return 0

    if MARK in text:
        print("already applied")
        return 0
    for name, anchor in (("saveScreenMode", OLD), ("init", DIR_OLD)):
        if text.count(anchor) != 1:
            print(f"{name} anchor found {text.count(anchor)} times, expected 1", file=sys.stderr)
            return 1
    text = text.replace(OLD, NEW, 1).replace(DIR_OLD, DIR_NEW, 1)
    SRC.write_text(text, encoding="utf-8", errors="surrogateescape")
    print("VS_CAPTURE=1 now starts frame capture automatically")
    return 0


if __name__ == "__main__":
    sys.exit(main())
