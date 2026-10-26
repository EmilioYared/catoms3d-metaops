#!/usr/bin/env python3
"""Comment out VisibleSim application targets whose sources are not in the checkout.

Upstream's CMakeLists declares more applications than the repository actually ships, so CMake
fails at generate time with "No SOURCES given to target: ...". That blocks the whole build,
including ours. This finds every add_executable whose files are missing and comments out that
target's three lines (add_executable / target_link_libraries / install), leaving a note saying
why. Our own targets, which integrate.py appends inside its markers, are never touched.

Reversible: each disabled line is prefixed with the marker below, so `--restore` brings them back
if a later checkout does ship the sources.
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CML = ROOT / "CMakeLists.txt"
MARK = "#[ilp-missing] "
ILP_BEGIN = "# >>> ilp:"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--restore", action="store_true")
    args = ap.parse_args()
    if not CML.exists():
        print(f"missing {CML}", file=sys.stderr)
        return 1
    lines = CML.read_text(encoding="utf-8", errors="surrogateescape").splitlines(keepends=True)

    if args.restore:
        out = [ln.replace(MARK, "", 1) if ln.lstrip().startswith(MARK) else ln for ln in lines]
        CML.write_text("".join(out), encoding="utf-8", errors="surrogateescape")
        print(f"restored {sum(1 for ln in lines if MARK in ln)} line(s)")
        return 0

    disabled, in_ours = [], False
    for i, line in enumerate(lines):
        if ILP_BEGIN in line:
            in_ours = True
        if in_ours:
            if line.startswith("# <<< ilp:"):
                in_ours = False
            continue
        m = re.match(r"\s*add_executable\((\w+)\s+(.*?)\)\s*$", line)
        if not m or MARK in line:
            continue
        target, srcs = m.group(1), m.group(2).split()
        missing = [s for s in srcs if not (ROOT / s).exists()]
        if not missing:
            continue
        disabled.append((target, len(missing), len(srcs)))
        for j in range(i, min(i + 3, len(lines))):
            if j > i and not re.match(r"\s*(target_link_libraries|install)\(", lines[j]):
                break
            lines[j] = MARK + lines[j]

    CML.write_text("".join(lines), encoding="utf-8", errors="surrogateescape")
    if disabled:
        print(f"disabled {len(disabled)} target(s) with missing sources:")
        for t, miss, tot in disabled:
            print(f"    {t:<28} {miss}/{tot} source file(s) absent")
        print("re-enable later with: python patches/prune_missing_apps.py --restore")
    else:
        print("every declared target has its sources; nothing to do")
    return 0


if __name__ == "__main__":
    sys.exit(main())
