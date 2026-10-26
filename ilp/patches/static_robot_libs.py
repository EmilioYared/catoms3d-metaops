#!/usr/bin/env python3
"""Build the robot libraries as static archives on Windows/MinGW.

Upstream declares them SHARED. With a statically built GLEW, linking the DLL fails on
`__imp_wglGetProcAddress` and friends: a shared library must resolve every symbol at its own link
time, and the library's link line does not carry the Windows GL/GDI libraries. A static archive
defers resolution to the executable, where those libraries are already present.

The marker is a WHOLE LINE above the call, never a trailing comment on it: `#` comments out the
rest of the line in CMake, so a trailing marker on `add_library(X STATIC ${COMMON_SRC_FILES}`
silently drops the common sources and the archive builds with only the robot objects.

Idempotent; `--restore` puts SHARED back.
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CML = ROOT / "CMakeLists.txt"
MARK = "# [ilp] was SHARED -- see ilp/patches/static_robot_libs.py"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--restore", action="store_true")
    args = ap.parse_args()
    if not CML.exists():
        print(f"missing {CML}", file=sys.stderr)
        return 1
    text = CML.read_text(encoding="utf-8", errors="surrogateescape")
    pattern_restore = re.escape(MARK) + r"\n(add_library\(\w+\s+)STATIC"

    if args.restore:
        n = len(re.findall(pattern_restore, text))
        out = re.sub(pattern_restore, r"\g<1>SHARED", text)
        CML.write_text(out, encoding="utf-8", errors="surrogateescape")
        print(f"restored {n} librar(y/ies) to SHARED")
        return 0

    if MARK in text:
        print("already applied")
        return 0
    names = re.findall(r"^add_library\((\w+)\s+SHARED", text, flags=re.MULTILINE)
    out = re.sub(r"^(add_library\(\w+\s+)SHARED", MARK + r"\n\g<1>STATIC", text,
                 flags=re.MULTILINE)
    CML.write_text(out, encoding="utf-8", errors="surrogateescape")
    print(f"made {len(names)} librar(y/ies) static: {', '.join(names)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
