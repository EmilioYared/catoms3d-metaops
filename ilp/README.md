# ilp/ — exact shape morphing for Catoms3D

Everything of ours lives in this one directory. VisibleSim itself, around it, stays pristine:
the only things that reach outside are `integrate.py` and the scripts in `patches/`, and both are
idempotent and reversible. Upgrading VisibleSim therefore means dropping in the new version and
re-running two commands, not rediscovering a dozen hand edits.

## What this does

Given a start shape A and a goal shape B, it finds **the provably fewest total rotations** that
turn A into B, and every move it emits is a rotation VisibleSim actually performs. Four rules hold
at every instant:

| | rule |
|---|---|
| R0 | the structure never splits — including while movers are detached mid-step |
| R1 | two catoms moving at once stay strictly more than `spacing` hops apart (default 1) |
| R2 | no catom enters a cell whose two opposite neighbours are both occupied |
| R3 | every move is a real Catoms3D rotation about an occupied pivot |

## Layout

```
ilp/
├── morph/              the planner (Python). Knows nothing about file formats.
│   ├── lattice.py          FCC geometry: neighbours, distances, opposite pairs
│   ├── shapes.py           shape generators (slab, tower, box, wall, ell...)
│   ├── catoms_rules.py     EXACT port of Catoms3DMotionEngine::canMoveTo  <- the foundation
│   ├── routes.py           the solver you want: route-restricted, exact, fast
│   ├── exact.py            the monolithic ILP: simpler, slower, used to cross-check routes.py
│   ├── verify.py           independent re-derivation of R0-R3, so planner bugs cannot hide
│   ├── mm.py               META-MODULE planning for rePoSt (cubic lattice, fewest transfer hops)
│   ├── probe.py            asks the simulator for ground truth
│   ├── conformance.py      "do the planner's assumptions still hold?"  <- run after any upgrade
│   ├── paths.py            every filesystem location, in one place
│   └── bridges/            plan -> something executable (one file per target)
│       ├── visiblesim.py       plan -> config.xml + plan.csv for the morphILP app
│       └── repost.py           read/write the professor's rePoSt manual-mode configs

Two levels, deliberately separate. `routes.py` plans individual catom rotations on the FCC
lattice and proves the fewest ROTATIONS. `mm.py` plans one level up, for rePoSt's meta-modules on
their 6-neighbour cubic lattice, and proves the fewest meta-module TRANSFER HOPS -- a different
quantity, because one MM hop is a whole operation of many catom rotations.
├── apps/morphILP/      the VisibleSim application that replays a plan
├── core_ext/           headers added to simulatorCore (structural integrity)
├── patches/            scripted, reversible modifications to VisibleSim
└── integrate.py        wires our targets into VisibleSim's CMakeLists
```

## Setup

```bash
python integrate.py                      # add our CMake targets
python patches/fcc_cell_distance.py      # FCCLattice::getCellDistance (upstream only throws)
python patches/tight_space_parity.py     # make the tight-space rule parity-correct
python patches/windows_deps.py           # point MinGW at the local freeglut/glew/muparser
python patches/prune_missing_apps.py     # disable upstream targets whose sources are absent
python patches/static_robot_libs.py      # static robot libs (a shared one cannot link here)

cmake -S .. -B ../build -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release
cmake --build ../build --target morphILP
```

`-DCMAKE_BUILD_TYPE=Release` is not optional on this toolchain: without it, libstdc++ assertions
are live and VisibleSim dies at startup in `Catoms3DRotation::randomAnimationDelay`, which is
built as an *unsigned* `uniform_int_distribution` with a negative lower bound. Release masks it.
The bug is upstream's and predates visiblesim2.

## Use

```bash
python -m morph.conformance              # FIRST after any VisibleSim change
python -m morph.endtoend --a slab --b slab2 --n 12
```

`endtoend` solves, checks every move is a genuine rotation, runs the independent verifier,
exports, replays headless in VisibleSim, and compares the final shape to B. A healthy run ends:

```
objective: 10 total rotations over 4 turns (lower bound 10; PROVEN optimal)
every move is a genuine Catoms3D rotation
independent verifier: all four rules satisfied
VisibleSim replay: 10 rotation(s), 0 refused, 0 never executed
final configuration MATCHES target B
```

## How the solver reaches a provable optimum

A plan of cost M splits into one trajectory per module, each at least as long as the shortest path
between its endpoints. Those endpoints form a matching of A onto B, so the total is at least the
assignment optimum LB. That leaves a single shared slack, M − LB, to pay for both a suboptimal
matching and every detour — which bounds *which rotations can appear at all* in a plan of cost M.
Restricting the ILP to those loses nothing. Solve for M = LB, LB+1, …: the first feasible M is the
global minimum, and every infeasible one is a proof rather than a guess.

In practice the assignment bound has been tight on every instance tried, so the first model is
already the smallest and the proof is free.

## Scale

Proven-optimal, replayed with zero refusals:

| N | rotations | steps | solve |
|---|---|---|---|
| 12 | 10 | 4 | 0.7s |
| 16 | 14 | 5 | 4s |
| 24 | 26 | 7 | 17s |
| 32 | 40 | 9 | 50s |

Cost is driven by how far each module must travel, not by N alone: a compact-to-compact morph at
N=32 takes about a minute, while a tall tower at the same N does not finish in ten.


## Meta-module planning (rePoSt)

```bash
python -m morph.mm ../../"pofessor requests"/configManual.xml --out ../build/ilp_plan.xml
```

Takes the two MM lists out of a rePoSt world file, works out which MMs to dismantle and which
cells to build, and chooses the `next` hop for every MM so the total transfer is as small as
possible. The one constraint that makes it non-trivial is that rePoSt allows a single `next` per
MM, so flows may merge but never split -- routing each source down its own shortest path is
generally not available.

Validated against all five of the professor's hand-written configs: the solver independently
derives plans with exactly his hop counts (5, 12, 5, 10, 8), every one satisfying the rules in his
USAGE.md, and every one matching the assignment lower bound -- so his plans were optimal and ours
proves it. On new problems the bound is not always tight; a 7-MM case needs 12 hops where the
bound says 10, which is the merge-not-split rule costing two hops.

## Catom-level planning and scheduling

| module | what it does |
|---|---|
| `morph/catoms_rules.py` | exact port of `Catoms3DMotionEngine::canMoveTo` -- the rule everything rests on |
| `morph/mm.py` | meta-module flow planner; minimises transfer hops, generates rePoSt manual-mode plans |
| `morph/mm_ops.py` | the catom choreography inside one operation: peel, traverse, assemble, in the fewest rotations |
| `morph/oplib.py` | records each derived operation and replays it (0.012 s instead of ~100 s) |
| `morph/schedule.py` | moves several catoms at once, minimising ticks rather than rotations |

```
python prove.py                            # every claim, re-derived
python tools/catom_choreography.py         # choreography for all five configs -> docs/choreography.json
python tools/record_choreography.py --config configManual --spacing 0 --record
python tools/make_showreel.py              # all recordings -> docs/showreel.mp4
```

Two objectives, and they trade against each other: `mm_ops` gives the provably fewest rotations
(148 for one operation, but 148 ticks), `schedule` gives a far shorter makespan (56 ticks) at
about 16% more rotations. Pick per the robot, not per the solver.
