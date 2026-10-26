#!/usr/bin/env python3
"""Adapt the professor's rePoSt drop to this fork of VisibleSim.

rePoSt is written against a newer VisibleSim than the one in this tree. Rather than hand-editing
his sources (which would have to be redone on every drop), this applies the adaptations
mechanically: unzip a new rePoSt over visible_sim/applicationsSrc/rePoSt and re-run this.

FORK DIFFERENCES (cosmetic; none change the reconfiguration itself)

  grid/cell3DPosition.h   their layout, ours is math/. Handled by a shim header in compat/, so
                          the sources are not touched at all for this one.
  InterruptionEvent       a plain class there, a template InterruptionEvent<T> here, with the
                          payload in `data` rather than `mode`. Purely mechanical.
  Message::mustSendAck()  does not exist in this fork's Message. Dropping `override` compiles,
                          but NOTE the base never calls it here, so BFSMessage acks fall back to
                          this fork's default behaviour rather than rePoSt's intent.
  prevColor,
  exportMatrixCount       replay-export bookkeeping added after our fork. Commented out; affects
                          only VisibleSim's replay file.

A REAL BUG IN rePoSt (worth sending upstream, not just patching)

  setGreenLight()         declared `bool`, but no path returns a value. Falling off the end of a
                          non-void function is undefined behaviour, and GCC plants a trap
                          instruction there -- so every manual-mode run died silently inside
                          startup(), before a single operation, with no message and no assert.
                          Callers ignore the result, so returning greenLightIsOn restores intent.
                          This is not a fork difference: any optimising build hits it.
"""
import re
import sys
from pathlib import Path

SRC = Path(__file__).resolve().parents[2] / "applicationsSrc" / "rePoSt"
RET = "    return greenLightIsOn;   // [adapted] was falling off a non-void function"


def patch(path, subs, tag):
    if not path.exists():
        return 0
    text = original = path.read_text(encoding="utf-8", errors="surrogateescape")
    for pattern, repl in subs:
        text = re.sub(pattern, repl, text, flags=re.MULTILINE)
    if text != original:
        path.write_text(text, encoding="utf-8", errors="surrogateescape")
        print(f"  patched {path.relative_to(SRC)}  [{tag}]")
        return 1
    return 0


def fix_green_light(path):
    """Give setGreenLight() the return it is missing."""
    lines = path.read_text(encoding="utf-8", errors="surrogateescape").splitlines(keepends=True)
    out, inside, done = [], False, 0
    for line in lines:
        if "bool RePoStBlockCode::setGreenLight" in line:
            inside = True
        elif inside and line.startswith("}"):
            if not any("return greenLightIsOn" in prev for prev in out[-4:]):
                out.append(RET + "\n")
                done = 1
            inside = False
        out.append(line)
    if done:
        path.write_text("".join(out), encoding="utf-8", errors="surrogateescape")
        print("  patched rePoStBlockCode.cpp  [setGreenLight missing return]")
    return done


def main():
    if not SRC.is_dir():
        print(f"no rePoSt sources at {SRC}", file=sys.stderr)
        return 1
    n = 0
    for p in list(SRC.rglob("*.cpp")) + list(SRC.rglob("*.hpp")):
        n += patch(p, [(r"\bInterruptionEvent\b(?!\s*<)", "InterruptionEvent<int>"),
                       (r"\bitev->mode\b", "itev->data")], "InterruptionEvent")
    for p in SRC.rglob("*.hpp"):
        n += patch(p, [(r"(virtual bool mustSendAck\(\) const) override", r"\1")], "mustSendAck")
    for p in SRC.rglob("*.cpp"):
        n += patch(p, [(r"^(?!\s*//)(\s*)(block->module->prevColor\s*=.*)$", r"\1// [adapted] \2"),
                       (r"^(?!\s*//)(\s*)(.*Catoms3DRotation::exportMatrixCount.*)$",
                        r"\1// [adapted] \2")], "replay bookkeeping")
    n += fix_green_light(SRC / "rePoStBlockCode.cpp")
    print(f"{n} file edit(s); the grid/ shim in compat/ needs no source edit")
    return 0


if __name__ == "__main__":
    sys.exit(main())
