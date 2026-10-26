"""Every filesystem location the planner needs, resolved in one place.

Nothing else in the package hardcodes a path. That matters because the planner has to find a
*built simulator* to probe and to replay against, and where that lives changes with the build
directory, the platform and the VisibleSim checkout. Override with environment variables rather
than editing code:

    VS_ROOT    the VisibleSim tree            (default: two levels above this package)
    VS_BUILD   the build output directory     (default: $VS_ROOT/build_mingw, else $VS_ROOT/build)
"""
from __future__ import annotations

import os
from pathlib import Path

#: the VisibleSim checkout this package lives inside (ilp/morph/paths.py -> ilp -> VisibleSim)
ROOT = Path(os.environ.get("VS_ROOT", Path(__file__).resolve().parents[2]))

ILP = ROOT / "ilp"


def _default_build() -> Path:
    for name in ("build_mingw", "build"):
        if (ROOT / name).is_dir():
            return ROOT / name
    return ROOT / "build"


#: where the compiled simulator binaries are
BUILD = Path(os.environ.get("VS_BUILD", _default_build()))

#: the replay application; the planner probes it for ground truth and replays plans through it
MORPH_APP = BUILD / ("morphILP.exe" if os.name == "nt" else "morphILP")


def run_env(base: dict | None = None) -> dict:
    """Environment for running a VisibleSim binary.

    The MinGW build links libstdc++/libgcc dynamically, so the compiler's bin directory has to be
    on PATH or Windows fails to start the process -- silently, with no output and a zero exit
    code, which is a confusing way to spend an afternoon. Set VS_RUNTIME_PATH to override.
    """
    env = dict(base if base is not None else os.environ)
    extra = os.environ.get("VS_RUNTIME_PATH")
    if not extra:
        guess = Path.home() / "scoop/apps/mingw/current/bin"
        extra = str(guess) if guess.is_dir() else ""
    if extra:
        env["PATH"] = extra + os.pathsep + env.get("PATH", "")
    return env


def require_app() -> Path:
    """The replay binary, with an error that says how to get one rather than a bare ENOENT."""
    if not MORPH_APP.exists():
        raise FileNotFoundError(
            f"{MORPH_APP} not found. Build it with:\n"
            f"    cmake --build {BUILD} --target morphILP\n"
            f"or point VS_BUILD at an existing build directory.")
    return MORPH_APP
