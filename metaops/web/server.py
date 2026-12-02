#!/usr/bin/env python3
"""A local server for exploring a meta-module design and its derived operations.

Serves the page beside it and a small API over the package. Everything runs on this machine --
nothing is published anywhere, and there are no external dependencies, so it works with the
network off.

    python web/server.py            # then open http://127.0.0.1:8765

Endpoints
    /api/design              the meta-module design: cells, variants, spacing
    /api/catalogue           the derived operations, from catalogue.json
    /api/derive?dir=UP&z=0   derive one operation now (slow: seconds, not milliseconds)
    /api/structure?...       a structure's meta-modules and their catoms
    /api/traverse?...        route one meta-module across a structure, with its reservation
    /api/recordings          the VisibleSim recordings on disk, served from /media/
"""
from __future__ import annotations

import json
import sys
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
PKG = HERE.parent
sys.path.insert(0, str(PKG))

import operations as ops                                        # noqa: E402
import rotation as cr                                           # noqa: E402
import traversal as tv                                          # noqa: E402
from metamodule import DIRECTIONS, REPOST, REPOST_ORIGIN, MetaModule   # noqa: E402

#: where the recordings live, if they have been made
MEDIA = [PKG.parent / "ilp" / "demos", PKG.parent / "ilp" / "docs"]


def _load(name: str) -> list[ops.OperationPlan]:
    """Stored operations, rebuilt from a JSON file rather than re-derived."""
    f = PKG / name
    if not f.exists():
        return []
    out = []
    for r in json.loads(f.read_text(encoding="utf-8")):
        p = ops.OperationPlan(kind=r["kind"], design=r.get("design", "rePoSt"),
                              variant=r["variant"], direction=r["direction"],
                              z_parity=r["z_parity"], rotations=r["rotations"],
                              proven_minimal=r["proven"], feasible=r["feasible"],
                              reason=r.get("reason", ""),
                              journeys=[ops.Journey([tuple(c) for c in j])
                                        for j in r.get("journeys", [])])
        touched = {c for j in p.journeys for c in j.path}
        p.footprint = frozenset(touched)
        ball = set(touched)
        for c in touched:
            for k in range(12):
                ball.add(cr.neighbor_pos(c, k))
        p.clearance = frozenset(ball)
        out.append(p)
    return out


def _catalogue():
    return _load("catalogue.json")


def _bridges():
    return _load("bridges.json")


def _mm_list(q) -> list[tuple]:
    """A structure from the query string: 'cells=0,0,0;0,0,1;1,0,0'."""
    raw = q.get("cells", [""])[0]
    out = []
    for part in raw.split(";"):
        if not part.strip():
            continue
        try:
            x, y, z = (int(v) for v in part.split(","))
            out.append((x, y, z))
        except ValueError:
            continue
    return out


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *a, **kw):
        super().__init__(*a, directory=str(HERE), **kw)

    def log_message(self, fmt, *args):            # quiet: the page polls while you drag
        pass

    def _json(self, payload, status=200):
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):                              # noqa: N802
        url = urlparse(self.path)
        q = parse_qs(url.query)
        route = url.path

        if route == "/api/design":
            d: MetaModule = REPOST
            return self._json({
                "name": d.name, "size": d.size, "spacing": list(d.spacing),
                "origin": list(REPOST_ORIGIN),
                "shapes": {k: [list(c) for c in v] for k, v in d.shapes.items()},
                "directions": {k: list(v) for k, v in DIRECTIONS.items()},
            })

        if route == "/api/catalogue":
            return self._json([{
                "key": p.key, "kind": p.kind, "direction": p.direction,
                "variant": p.variant, "z_parity": p.z_parity,
                "rotations": p.rotations, "proven": p.proven_minimal,
                "feasible": p.feasible, "reason": p.reason,
                "footprint": len(p.footprint), "clearance": len(p.clearance),
                "journeys": [[list(c) for c in j.path] for j in p.journeys],
            } for p in _catalogue()])

        if route == "/api/derive":
            direction = q.get("dir", ["UP"])[0]
            z = int(q.get("z", ["0"])[0])
            kind = q.get("kind", [ops.DESTRUCT])[0]
            if direction not in DIRECTIONS:
                return self._json({"error": f"unknown direction {direction}"}, 400)
            p = ops.derive(REPOST, kind, direction, z_parity=z, budget_s=120)
            return self._json({
                "key": p.key, "rotations": p.rotations, "proven": p.proven_minimal,
                "feasible": p.feasible, "reason": p.reason, "seconds": round(p.seconds, 1),
                "footprint": len(p.footprint), "clearance": len(p.clearance),
                "journeys": [[list(c) for c in j.path] for j in p.journeys],
            })

        if route == "/api/structure":
            cells = _mm_list(q) or [(0, 0, z) for z in range(5)] + [(1, 0, 0), (1, 0, 1)]
            return self._json([{
                "mm": list(m), "variant": REPOST.variant(m),
                "seed": list(REPOST.seed_of(m, REPOST_ORIGIN)),
                "catoms": [list(c) for c in sorted(REPOST.cells_of(m, REPOST_ORIGIN))],
            } for m in cells])

        if route == "/api/traverse":
            cells = _mm_list(q) or [(0, 0, z) for z in range(5)] + [(1, 0, 0), (1, 0, 1)]
            def one(key, default):
                raw = q.get(key, [default])[0]
                return tuple(int(v) for v in raw.split(","))
            try:
                start, goal = one("from", "1,0,1"), one("to", "0,0,6")
            except ValueError:
                return self._json({"error": "from/to must be x,y,z"}, 400)
            t = tv.plan(REPOST, _catalogue(), cells, start, goal)
            return self._json({
                "feasible": t.feasible, "reason": t.reason,
                "rotations": t.rotations, "ticks": t.ticks,
                "steps": [{"from": list(s.frm), "to": list(s.to), "direction": s.direction,
                           "rotations": s.rotations, "start_tick": s.start_tick,
                           "end_tick": s.end_tick, "reserved": len(s.reads),
                           "cells": [list(c) for c in sorted(s.cells)]}
                          for s in t.steps],
            })

        if route == "/api/bridges":
            return self._json([{
                "key": p.key, "direction": p.direction, "z_parity": p.z_parity,
                "rotations": p.rotations, "proven": p.proven_minimal,
                "feasible": p.feasible, "reason": p.reason,
                "footprint": len(p.footprint),
            } for p in _bridges()])

        if route == "/api/relay":
            cells = _mm_list(q) or [(0, y, z) for y in range(-1, 2) for z in range(4)]
            def one(key, default):
                return tuple(int(v) for v in q.get(key, [default])[0].split(","))
            try:
                src, snk = one("from", "-1,0,1"), one("to", "1,0,1")
            except ValueError:
                return self._json({"error": "from/to must be x,y,z"}, 400)
            t = tv.relay(REPOST, _bridges(), cells, src, snk)
            return self._json({
                "feasible": t.feasible, "reason": t.reason,
                "rotations": t.rotations, "ticks": t.ticks,
                "steps": [{"from": list(s.frm), "to": list(s.to), "direction": s.direction,
                           "rotations": s.rotations} for s in t.steps],
            })

        if route == "/api/plan3d":
            # One operation's journeys placed on the lattice, for a three-dimensional view:
            # the structure it happens in, and the cells each catom passes through in order.
            kind = q.get("kind", ["relocate"])[0]
            z = int(q.get("z", ["0"])[0])
            mm = (0, 0, z)
            if kind == "bridge":
                entry, exit_ = q.get("entry", ["DOWN"])[0], q.get("exit", ["UP"])[0]
                direction = f"{entry}2{exit_}"
                p = {(b.direction, b.z_parity): b for b in _bridges()}.get((direction, z))
                # A crossing happens with both neighbours in place: the material arrives from
                # one and leaves toward the other, so they are part of the structure it moves
                # over, not empty space it moves into.
                env = REPOST.neighbourhood(mm, REPOST_ORIGIN, (entry, exit_))
                tgt = REPOST.cells_of(REPOST.neighbour(mm, exit_), REPOST_ORIGIN)
            else:
                direction = q.get("dir", ["UP"])[0]
                p = {(c.direction, c.z_parity): c for c in _catalogue()}.get((direction, z))
                env = REPOST.cells_of(mm, REPOST_ORIGIN)
                tgt = REPOST.cells_of(REPOST.neighbour(mm, direction), REPOST_ORIGIN)
            if p is None:
                return self._json({"error": f"{direction} at z={z} is not in the catalogue"}, 404)
            seed = REPOST.seed_of(mm, REPOST_ORIGIN)
            place = lambda c: [c[0] + seed[0], c[1] + seed[1], c[2] + seed[2]]
            return self._json({
                "key": p.key, "rotations": p.rotations, "proven": p.proven_minimal,
                "kind": kind,
                "structure": [list(c) for c in sorted(env)],
                "source": [list(c) for c in sorted(env)],
                "target": [list(c) for c in sorted(tgt)],
                "journeys": [[place(c) for c in j.path] for j in p.journeys],
            })

        if route == "/api/stepcheck":
            # The rule evidence for one step: for every catom moving, which pivot it turns
            # around, which cells that rotation needs empty, and whether the lattice agrees it
            # is legal. This is canMoveTo's own disjunction, surfaced rather than summarised --
            # the point is to be able to see that a move obeys the rule, not to be told it does.
            kind = q.get("kind", ["relocate"])[0]
            z = int(q.get("z", ["0"])[0])
            step = int(q.get("step", ["0"])[0])
            mm = (0, 0, z)
            if kind == "bridge":
                entry, exit_ = q.get("entry", ["DOWN"])[0], q.get("exit", ["UP"])[0]
                plan_ = {(b.direction, b.z_parity): b
                         for b in _bridges()}.get((f"{entry}2{exit_}", z))
                base = set(REPOST.neighbourhood(mm, REPOST_ORIGIN, (entry, exit_)))
            else:
                direction = q.get("dir", ["UP"])[0]
                plan_ = {(c.direction, c.z_parity): c
                         for c in _catalogue()}.get((direction, z))
                base = set(REPOST.cells_of(mm, REPOST_ORIGIN))
            if plan_ is None:
                return self._json({"error": "not in the catalogue"}, 404)
            seed = REPOST.seed_of(mm, REPOST_ORIGIN)
            place = lambda c: (c[0] + seed[0], c[1] + seed[1], c[2] + seed[2])
            paths = [[place(c) for c in j.path] for j in plan_.journeys]

            # The plan is SEQUENTIAL: catom 0 completes its whole journey, then catom 1 sets
            # off. Treating "step k" as every catom's k-th move -- which an earlier version did
            # -- replays something the planner never intended, and it showed: moves came back
            # illegal because each catom was being asked to rotate around pivots that, in the
            # real order, had not moved yet. A step is therefore one move of the whole plan.
            order = [(i, path[k], path[k + 1])
                     for i, path in enumerate(paths) for k in range(len(path) - 1)]
            # Start from the occupancy the plan was DERIVED against, which for a relocation is
            # this meta-module alone: the destination is empty, because that is the space being
            # built into. Replaying against the full neighbourhood instead -- as a first version
            # did -- reported the arrival move of every catom as illegal, since the cells they
            # land in were shown as already occupied by a neighbour that is not there.
            occ = set(base)
            for i, frm, to in order[:step]:
                occ.discard(frm)
                occ.add(to)

            moves = []
            if step < len(order):
                i, frm, to = order[step]
                rest = occ - {frm}
                ways = []
                for pivot, clear in cr.move_variants(frm, to):
                    blocked = sorted(c for c in clear if c in rest)
                    ways.append({"pivot": list(pivot), "pivot_present": pivot in rest,
                                 "must_be_empty": [list(c) for c in sorted(clear)],
                                 "blocked_by": [list(c) for c in blocked],
                                 "usable": pivot in rest and not blocked})
                moves.append({"catom": i, "from": list(frm), "to": list(to),
                              "legal": cr.can_move_to(frm, to, rest), "ways": ways,
                              "neighbours": [list(cr.neighbor_pos(frm, k)) for k in range(12)],
                              "occupied_neighbours": [list(cr.neighbor_pos(frm, k))
                                                      for k in range(12)
                                                      if cr.neighbor_pos(frm, k) in rest]})
            return self._json({"step": step, "total": len(order),
                               "occupancy": [list(c) for c in sorted(occ)],
                               "moves": moves,
                               "all_legal": all(m["legal"] for m in moves) if moves else True})

        if route == "/api/recordings":
            found = []
            for d in MEDIA:
                if d.is_dir():
                    for f in sorted(d.iterdir()):
                        if f.suffix.lower() in (".gif", ".mp4", ".pdf"):
                            found.append({"name": f.name, "kind": f.suffix.lstrip("."),
                                          "size_mb": round(f.stat().st_size / 1e6, 1),
                                          "url": f"/media/{d.name}/{f.name}"})
            return self._json(found)

        if route.startswith("/media/"):
            rel = route[len("/media/"):]
            for d in MEDIA:
                cand = d / rel[len(d.name) + 1:] if rel.startswith(d.name + "/") else None
                if cand and cand.is_file():
                    self.path = "/" + cand.name
                    return self._serve_file(cand)
            return self._json({"error": "not found"}, 404)

        return super().do_GET()

    def _serve_file(self, path: Path):
        types = {".gif": "image/gif", ".mp4": "video/mp4", ".pdf": "application/pdf"}
        data = path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", types.get(path.suffix.lower(), "application/octet-stream"))
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)


def main() -> int:
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8765
    n = len(_catalogue())
    print(f"metaops server on http://127.0.0.1:{port}")
    print(f"  catalogue: {n} stored operation(s)" if n else
          "  catalogue: empty -- derive one from the page, or run operations.catalogue() first")
    print("  ctrl-c to stop")
    ThreadingHTTPServer(("127.0.0.1", port), Handler).serve_forever()
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("\nstopped")
