"""Does this VisibleSim checkout still behave the way the planner assumes?

The planner's foundation is `catoms_rules`, a reimplementation of
`Catoms3DMotionEngine::canMoveTo`. If the simulator's motion semantics change, that port silently
starts predicting moves the simulator will refuse -- and the first symptom is a plan that fails
halfway through a replay, which is a bad way to find out.

So this is the check to run FIRST after changing VisibleSim version, applying a patch, or pulling
upstream. It reports three things:

  build        is there a simulator binary to talk to, and does it start
  port surface the APIs we depend on, each present or missing
  rules        the port's predictions against the simulator's own answers, on random shapes

    python -m morph.conformance          # quick
    python -m morph.conformance 200      # thorough
"""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

from . import paths

#: what we need from VisibleSim: (description, file, symbol that must appear in it)
PORT_SURFACE = [
    ("rotation legality", "simulatorCore/src/robots/catoms3D/catoms3DMotionEngine.h",
     "getAllReachablePositions"),
    ("rotation legality", "simulatorCore/src/robots/catoms3D/catoms3DMotionEngine.h",
     "canMoveTo"),
    ("tight-space rule", "simulatorCore/src/robots/catoms3D/catoms3DMotionEngine.cpp",
     "isBetweenOppositeOrDiagonalBlocks"),
    ("motion rule tables", "simulatorCore/src/robots/catoms3D/catoms3DMotionRules.cpp",
     "tabConnectors3"),
    ("FCC neighbourhood", "simulatorCore/src/grid/lattice.h", "class FCCLattice"),
    ("FCC cell distance", "simulatorCore/src/grid/lattice.cpp", "FCCLattice::getCellDistance"),
    ("interruption events", "simulatorCore/src/events/events.h", "class InterruptionEvent"),
]


def check_build() -> bool:
    print("build")
    if not paths.MORPH_APP.exists():
        print(f"  FAIL  no binary at {paths.MORPH_APP}")
        print(f"        cmake --build {paths.BUILD} --target morphILP")
        return False
    try:
        subprocess.run([str(paths.MORPH_APP)], capture_output=True, timeout=60,
                       env=paths.run_env(), cwd=paths.BUILD)
    except OSError as e:
        print(f"  FAIL  cannot start it ({e}); is the MinGW runtime on PATH?")
        return False
    print(f"  ok    {paths.MORPH_APP.name} starts")
    return True


def check_port_surface() -> bool:
    print("port surface")
    ok = True
    for what, rel, symbol in PORT_SURFACE:
        f = paths.ROOT / rel
        present = f.exists() and symbol in f.read_text(encoding="utf-8", errors="ignore")
        # FCCLattice::getCellDistance also matches SkewFCCLattice::..., so require a real one
        if symbol == "FCCLattice::getCellDistance" and present:
            text = f.read_text(encoding="utf-8", errors="ignore")
            present = any(ln.startswith("FCCLattice::getCellDistance")
                          or ln.startswith("unsigned int\nFCCLattice::getCellDistance")
                          for ln in text.split("\n")) or "\nFCCLattice::getCellDistance" in text
        print(f"  {'ok  ' if present else 'MISS'}  {what:<22} {symbol}")
        ok = ok and present
    if not ok:
        print("        a MISS usually means a patch in ilp/patches/ has not been applied")
    return ok


def check_rules(n_configs: int) -> bool:
    print(f"rules  (comparing the port against the simulator on {n_configs} random shapes)")
    from .catoms_rules import selftest
    return selftest(n_configs)


def main() -> int:
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 60
    print(f"VisibleSim at {paths.ROOT}\n")
    results = [check_build()]
    print()
    results.append(check_port_surface())
    print()
    if results[0] and results[1]:
        results.append(check_rules(n))
    else:
        print("rules  skipped (fix the above first)")
        results.append(False)
    ok = all(results)
    print("\n" + ("CONFORMANT -- the planner's assumptions hold" if ok
                  else "NOT CONFORMANT -- see above"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
