#!/usr/bin/env python3
"""Point VisibleSim's MinGW build at the OpenGL/muparser libraries actually installed here.

Upstream's CMakeLists hardcodes one developer's paths (C:/VisibleSim/... and F:/freeglut-...).
Ours were built from source and live on D:. This rewrites only the MINGW block's dependency
paths and adds the two static-linking definitions those builds need; everything else in the file
is untouched.

Override the location with  VS_DEPS=<dir>  if the libraries move. Idempotent.
"""
from __future__ import annotations

import os
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CML = ROOT / "CMakeLists.txt"
DEPS = os.environ.get("VS_DEPS", "D:/VisibleSim/deps")
MARK = "# [ilp] local dependency paths"

REPLACEMENTS = {
    "FREEGLUT_INCLUDE_DIRS": f"{DEPS}/freeglut/include",
    "FREEGLUT_LIBRARY_DIRS": f"{DEPS}/freeglut/lib",
    "GLEW_INCLUDE_DIRS": f"{DEPS}/glew/include",
    "GLEW_LIBRARY_DIRS": f"{DEPS}/glew/lib",
    "muparser_INCLUDE_DIRS": f"{DEPS}/muparser/include",
    "muparser_LIBRARY_DIRS": f"{DEPS}/muparser/lib",
}


def main() -> int:
    if not CML.exists():
        print(f"missing {CML}", file=sys.stderr)
        return 1
    text = CML.read_text(encoding="utf-8", errors="surrogateescape")
    if MARK in text:
        print("already applied")
        return 0
    missing = [k for k, v in REPLACEMENTS.items() if not Path(v).exists()]
    if missing:
        print(f"warning: these dependency directories do not exist: "
              f"{[REPLACEMENTS[k] for k in missing]}\n"
              f"         set VS_DEPS to where freeglut/glew/muparser are installed",
              file=sys.stderr)
    out = text
    for var, path in REPLACEMENTS.items():
        # only the MinGW block sets these with a bare path; rewrite each one in place
        out = re.sub(rf"^(\s*)set\({var}\s+[^)]*\)",
                     rf"\g<1>set({var} {path})", out, flags=re.MULTILINE)
    # these two are needed when freeglut/muparser are linked statically, as ours are
    out = out.replace("        add_compile_definitions(GLEW_STATIC)",
                      "        add_compile_definitions(GLEW_STATIC)\n"
                      "        add_compile_definitions(FREEGLUT_STATIC)\n"
                      "        add_compile_definitions(MUPARSER_STATIC)", 1)
    out = out.replace("    IF (MINGW)", f"    IF (MINGW)\n        {MARK}", 1)
    CML.write_text(out, encoding="utf-8", errors="surrogateescape")
    print(f"pointed MinGW dependency paths at {DEPS}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
