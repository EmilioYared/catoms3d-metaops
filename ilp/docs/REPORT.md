# rePoSt manual mode — integration, exact planning, and findings

Everything here is reproduced by `python prove.py`, which re-derives each result and prints PASS
or FAIL. **Last run: 56/56 checks passed in 305 seconds.**

---

## 1. Headline

You asked us to compile rePoSt, and to drive its new manual mode by specifying the operations in
the config files. That works — and it did not at first, because of two defects in rePoSt that
stopped every run, including all five of your own examples. Both are now fixed.

On top of that, the manual-mode plan is no longer hand-written: an integer program computes it,
and the plans it produces are **provably the cheapest possible**.

| | |
|---|---|
| rePoSt compiles | yes, in visiblesim2 |
| your five example configs run | **yes — all five, to the target shape** (they did not before) |
| plans specified in config files | yes, and now **generated** rather than written by hand |
| plans are optimal | yes, proven, and they match your hand-written plans exactly |

---

## 2. Two defects that stopped rePoSt running at all

### 2.1 `setGreenLight()` never returns a value

`RePoStBlockCode::setGreenLight` is declared `bool`, but no path returns one. Falling off the end
of a non-void function is undefined behaviour, and GCC plants an illegal-instruction trap there.

The effect: **every manual-mode run died silently inside `startup()`** — before a single
operation, with no message, no assert, no stack trace. Only "Number of Meta-Modules: 8", then
nothing. It is invisible in an unoptimised build, which is presumably why it had not surfaced.

Fix: `return greenLightIsOn;`. No caller reads the value, so nothing else changes.

### 2.2 Message routing measured distance through empty space

`nearestPositionTo` chose the next hop using `lattice->getCellDistance(neighPos, targetPosition)`
— the distance **through space**, which says nothing about whether a path exists through the
catoms that are actually present. While a source meta-module is dismantled, its ten-catom ring
develops gaps, and the geometrically nearest neighbour becomes a dead end.

Measured on `configManual`, at catom (13,6,7) routing toward (15,5,7):

| neighbour | straight-line | through the structure |
|---|---|---|
| (14,6,8) | **2** ← chosen | **unreachable** |
| (13,7,6) | 4 | 6 |

The message went to (14,6,8), whose other ring neighbour had already departed, leaving nowhere to
forward and triggering `VS_ASSERT(false)` at line 995. **All five example configs died this way,
on two different VisibleSim versions.**

Worth noting: softening that assert does not help. The fallback hands the message back to the
sender and the run livelocks — measured at 240 s, 6777 lines of output, zero motions. The dead
end is real, so the metric had to change.

Fix: breadth-first search outward from the target through occupied, non-moving cells, and forward
to the neighbour nearest *in that search*. Unreachable neighbours are never chosen. Where a path
exists both ways the two metrics agree, so well-formed structures behave exactly as before.

---

## 3. Three things in the documentation that do not match the code

**The build-direction table in USAGE.md needs correcting, and so did ours.** Every direction was
tested against rePoSt, the sideways ones at BOTH parities of z:

| direction | USAGE.md | measured |
|---|---|---|
| UP, DOWN | work broadly | confirmed — all five examples |
| BACK (+y) | works broadly | confirmed — forced BACK build reaches target (40/40 catoms) |
| FRONT (−y) | — | **not implemented.** `setOperation` handles LEFT/BACK/UP/DOWN/RIGHT for a source and asserts on the rest, so a FRONT build dies at rePoStBlockCode.cpp:305 |
| RIGHT (+x) | "rules for odd z" | **works at odd z** — reaches the target shape, 50 catoms, 0 missing, 0 unexpected. **Hangs at even z.** |
| LEFT (−x) | "rules for odd z" | **broken at both.** No final configuration at even z; at odd z it **completes with the WRONG shape** |

Three conclusions:

- **RIGHT works, and we had been wrongly refusing it.** It is implemented at line 299 and
  USAGE.md was right. We assumed it behaved like LEFT and disabled it without testing — our own
  comment said "treated as LEFT until tested". That gap was ours, not the supplied code's.
- **LEFT at odd z is the worst failure found in this work.** It does not hang or abort: it runs
  to completion, prints `End of simulation`, and lands on the wrong shape — in the minimal test
  it also dismantled (2,0,0) and built (0,0,0), neither of which the plan asked for. This is why
  every execution here is judged by the exported final shape, not the farewell message.
- **LEFT and RIGHT are not one rule.** USAGE.md groups them, but at the same parity RIGHT
  reaches the target where LEFT corrupts it. The parity condition is not symmetric in x.

Our `lr_policy` defaults to `never`; `odd_z` now means RIGHT at odd z ONLY (it used to follow
USAGE.md and allow LEFT there too); `always` waives everything and is for experiments.

**The order of `MMBlockList` is significant.** `Init::buildInitialMap` treats `map[0]` specially:
the first entry becomes the origin meta-module placed at the bootstrap seed, and the placement
loop starts at index 1. Reordering the list makes two meta-modules collide:

```
terminate called after throwing an instance of 'Lattice::DoubleInsertionException'
  what():  Trying to insert a block on non-empty cell at (10,6,4)
```

USAGE.md notes that element order matters for the `<world>` children, but not for the entries
inside `MMBlockList`.

**Two example configs are the same file.** `configBehindLine.xml` and `configTwoSrcTwoDst.xml`
are byte-for-byte identical, although USAGE.md lists them as different demonstrations.

---

## 4. The planner

Given only the two shape lists from a config, it computes `role` and `next` for every
meta-module, minimising **total meta-module transfer hops**.

The constraint that makes it non-trivial is that rePoSt permits one `next` per MM, so flows may
merge but never split — routing each source along its own shortest path is generally unavailable.
As an integer program: `e[u,v]` declares the next-hop, `f[u,v]` carries the material, sources emit
one unit and build cells consume one, and the objective is total flow. The lower bound is a
minimum-cost assignment of sources to build cells; where the plan matches it, the plan is optimal.

### Validated against your own five configs

We discard your hand-written plans, keep only the shape lists, and re-derive from scratch:

| config | your plan | ours | lower bound | rules | runs to target shape |
|---|---|---|---|---|---|
| configManual | 5 hops | **5** | 5 | satisfied | 80/80 catoms |
| configLineMove | 12 | **12** | 12 | satisfied | 100/100 |
| configManualMulti | 10 | **10** | 10 | satisfied | 160/160 |
| configTwoSrcTwoDst | 8 | **8** | 8 | satisfied | 100/100 |
| configBehindLine | 8 | **8** | 8 | satisfied | 100/100 |

Every one matches the lower bound, so **your hand-written plans were already optimal, and this
proves it independently.** Every one then runs in rePoSt to exactly the target shape — zero
missing cells, zero unexpected.

The final-shape check matters: "End of simulation" only means the run ended. We export the final
configuration with VisibleSim's `-e` flag and compare the catoms actually present against the
catoms the target meta-modules should occupy.

### Scale

Because this is a flow problem rather than a time-expanded schedule, it scales well:

| problem | meta-modules | catoms | hops | bound | solve time |
|---|---|---|---|---|---|
| 4x4x4 -> 2x2x16 | 64 | 640 | 512 | 512 | 1.1 s |
| 5x5x6 -> 3x5x10 | 150 | 1 500 | 450 | 450 | 15.5 s |
| 8x5x6 -> 6x5x8 | **240** | **2 400** | 480 | 480 | **2.1 s** |

The 240-module problem solving faster than the 150-module one is not an error:
solve time tracks how constrained the routing is, not the module count alone.

All proven optimal and matching the bound. Branching topologies behave the same (a 5×5 slab
reconfigured into a column: 37 MMs, 96 hops, tight).

---

## 4b. Inside one operation: the catom choreography

Section 4 treats a meta-module transfer as atomic. `morph/mm_ops.py` opens it and derives what
the ten catoms actually do -- peel off the source ring, travel across the structure, assemble
into the new ring -- with every motion a real rotation and the fewest rotations possible.

| configuration | catoms | operations | rotations | every operation proven minimal | replay | final shape |
|---|---|---|---|---|---|---|
| configManual | 80 | 1 | **148** | yes | OK | matches target |
| configTwoSrcTwoDst | 100 | 2 | **256** | yes | OK | matches target |
| configBehindLine | 100 | 2 | **256** | yes | OK | matches target |
| configManualMulti | 160 | 2 | **296** | yes | OK | matches target |
| configLineMove | 100 | 2 | **381** | yes | OK | matches target |

1337 rotations in all, each transfer proven to be the cheapest possible.

Three things make this harder than it looks. **Most catoms cannot move**: of 80 catoms only 40
can rotate at all, and only 6 of the 10 on a source ring can leave -- the rest are enclosed and
become mobile only as their neighbours go. **The destination can seal itself**: filling the
cheapest reachable build cell first works nine times and strands the tenth, because only 3 of
the 10 ring cells can be filled last. **Order at the meta-module level matters**: in
configLineMove, dismantling source (1,0,0) before (2,0,0) strands the outer one, and the search
then correctly reports that no choreography exists -- for an order that was never going to work.

Two findings came out of it:

- **R0 must be "the number of connected pieces must not increase", not "the structure is
  connected".** configManualMulti's initial structure is already **two separate bodies**:
  meta-modules are spaced three cells apart in y, which does not touch.
- **Rotation legality is local.** Restricting the occupancy to a ball of radius 3 around the
  mover never changes the answer (0 wrong in 300 random configurations; radius 2 is wrong about
  1 in 300 and is not safe). Caching on that gives a 26x speedup and is what makes the search
  affordable.

The word *minimum* is earned by the A* bound being **consistent**, not merely admissible: the
optimal assignment for a successor state, extended by the pair just moved, is an assignment for
the current state, so `h(s) <= ceil(hops/2) + h(s') <= rot + h(s')`. That is what licenses
stopping when the goal is first popped.

### Deriving once and replaying

The same operation recurs, so `morph/oplib.py` records each derived choreography and replays it
(0.012 s instead of ~100 s). Two things make this sound:

- **Translation is a symmetry only when dz is EVEN.** FCC keeps two neighbour tables by z
  parity. Measured: shifts (5,0,0), (0,3,0), (-2,7,0), (0,0,2), (0,0,-4) all reproduce the costs
  [12,13,14,15]; (0,0,1) and (0,0,3) give [11,12,13]. Keys canonicalise with an even dz.
- **Every replay is re-verified** against the rotation rule in the structure it lands in.

Optimality needs the stricter key. Keying on a window around the two rings hits more often, but
a corridor can leave the window, so the replay is legal without being minimal. Keying on the
whole translated occupancy makes a hit the same problem up to a lattice symmetry, and optimality
carries over. Over the nine transfers: 9 derivations without a library, **7** with the strict key
(optimality kept), 6 with the loose one (optimality not claimed). The loose key buys one
derivation out of nine and costs the guarantee, so the strict key is the default.
`configBehindLine`, being byte-identical to `configTwoSrcTwoDst`, replays in full: 110 s to 0 s.

### Moving several catoms at once

Minimising total rotations says nothing about WHEN they happen, so the choreography above is
sequential: 148 rotations means 148 ticks, when the longest single journey is only 16. It also
means R1 -- which limits how close two SIMULTANEOUSLY moving catoms may be -- never binds.

`morph/schedule.py` targets the time horizon instead. Two things had to be got right:

- **Pre-computed paths cannot just be slid around in time.** Compacting the proven choreography
  deadlocked within twenty ticks with every catom stuck: each path was derived against a
  different occupancy, so moving a catom earlier removes a pivot a later rotation needed.
  Routes are re-derived against the live structure every tick.
- **The ring still seals.** Letting each catom take the nearest target strands the tenth; sending
  them all at the single open cell jams the destination. Each catom gets its own target in the
  order the sequential solve proved workable, and approaches but does not enter until its turn.

Measured on configManual's operation, every schedule verified move by move:

| separation x | rotations | ticks | most moving at once | verified |
|---|---|---|---|---|
| sequential | **148** (proven fewest) | 148 | 1 | yes |
| 0 | 172 | **56** | 6 | yes |
| 1 | 191 | 86 | 5 | yes |
| 2 | 178 | 90 | 4 | yes |
| 3 | 190 | 127 | 3 | yes |

No schedule can finish under 16 ticks, so 56 is not optimal, but it is 2.6x shorter than moving
one catom at a time. R1 now does visible work: widening it from 0 to 3 drops the most that can
move together from six to three and stretches the schedule from 56 to 127 ticks. The cost is
rotations -- 172 against 148, about 16% more. The two objectives trade against each other.

Every move is re-derived from the rules at the moment it is performed, so a schedule cannot
contain an impossible rotation. If the greedy jams, the remainder is finished one catom at a
time, which always works; at separation 1 that fallback handled the last 18 rotations.

**What is not claimed:** optimality is per operation. The order of operations and the pairing of
sources to build cells are chosen for feasibility, not searched, so the totals are sums of
provably minimal transfers rather than a joint optimum across both levels.

## 4c. The meta-structure: running operations at the same time

`morph/structure.py` schedules the saved meta-module operations against each other, minimising
the TIME HORIZON. Until it existed they simply queued, even when they could not interfere.

| layer | minimises | guarantee |
|---|---|---|
| `mm.py` | transport (hops), no time in it | proven optimal |
| `mm_ops.py` | rotations within one operation | proven minimal |
| `schedule.py` | ticks within one operation | verified, floored |
| `structure.py` | ticks across operations | solved to optimality |

| configuration | one rotation at a time | concurrent within | concurrent across | max at once |
|---|---|---|---|---|
| configManual | 148 | 86 | **86** | 5 |
| configManualMulti | 296 | 148 | **86** | 10 |
| configTwoSrcTwoDst | 256 | 212 | **212** | 3 |
| configBehindLine | 256 | 212 | **212** | 3 |
| configLineMove | 381 | 354 | **354** | 3 |

All five verified move by move and checked to finish on the target cells. configManualMulti is
the case this layer is for: two chains that never touch, both starting at tick 0.

Interference is tested PER TICK, not per operation: for each relative start offset, do the two
operations actually put catoms together at the same moment? Only clashing offsets are forbidden,
so operations sharing a corridor can still overlap where their traffic does not coincide.

**Reach is radius 3, not the separation, and getting that wrong hid a bug.** Measuring at the
separation distance made configTwoSrcTwoDst schedule in 113 ticks instead of 212 -- which looked
like a big win and was not: the merged schedule failed verification at tick 56. Two operations
can satisfy R1 perfectly and still break each other's CLEARANCE, since rotation legality depends
on the occupancy in a ball of radius 3 around the mover. With the correct reach the overlap
disappears and the schedule verifies.

So three of five gain nothing, now established by TEST rather than by a conservative rule: every
offset was tried and each breaks the same rotation -- the last entry into the new ring, whose
clearance any nearby traffic disturbs. Anything that slips past the offset test is caught by
verifying the merged schedule, which forbids that arrangement and re-solves; if nothing
verifies, it falls back to no overlap. An unverified schedule is never returned. That is the
argument for the remaining step: if time is what matters, `mm.py` choosing pairings by transport
leaves value on the table. Costing its edges in ticks rather than hops is not yet done.

## 4d. Every approach tried, and which to keep

Nine formulations, three levels, three objectives. Two were dead ends.

| | formulation | minimises | guarantee | verdict |
|---|---|---|---|---|
| 1 | monolithic time-expanded ILP (`exact.py`) | rotations | proven optimal | superseded |
| 2 | route-restricted ILP (`routes.py`) | rotations | proven optimal | keep |
| 3 | learning the move rule from observation | -- | 6.4% accurate | abandoned |
| 4 | flow ILP over meta-modules (`mm.py`) | transport | proven optimal | keep |
| 5 | state-space A* (`mm_ops.py`) | rotations | proven minimal | keep |
| 6 | operation library (`oplib.py`) | -- | replay re-verified | keep |
| 7 | compaction of fixed paths (`schedule.compress`) | ticks | deadlocks | abandoned |
| 8 | live re-routing, pipelined (`schedule.plan_concurrent`) | ticks | verified, heuristic | keep |
| 9 | time-indexed job scheduling (`structure.py`) | ticks | solved to optimality | keep |

**The two failures taught more than some successes.** (3) plateaued because the hypothesis class
was wrong -- legality is a disjunction over (pivot, face) pairs, not a property of the target
cell -- so no amount of data would have fixed it; reading `canMoveTo` gave 0 disagreements over
2936 positions. (7) deadlocked because a plan here is a sequence of STATES, not independent
moves that can be rearranged.

**Recommendation: keep 5 + 6 + 9 -- derive each operation exactly once, save it, schedule the
saved operations.** Exactness at the catom level costs ~100 s and a joint time-expanded program
over a whole meta-structure is out of reach (formulation 1 stalls at 24 modules). But the
expensive part is reusable: an operation is the same geometry wherever it occurs, so paying once
and replaying turns a per-instance cost into a one-off, and what remains at the top is a small
scheduling ILP that solves instantly.

The weakness is that the guarantees are per layer, not global: `mm.py` chooses WHICH operations
by transport, `structure.py` only WHEN. If the time horizon is the real objective, costing
`mm.py`'s edges in ticks rather than hops is the remaining step.

## 4e. What the hand-authored rules cost, measured

rePoSt already carries a choreography for every meta-module operation: `localRules.hpp` is 481 KB
of **87 hand-written tables, ~5000 `LocalMovement(from, to, state)` entries**, in meta-module
relative coordinates (`relativePos() = position - seedPosition`). That is the same object
`mm_ops` derives, so the two compare directly.

Both run the SAME plan (ours are identical to his, edge for edge) from the same start to the
same verified final shape. Only the catom motion differs:

| configuration | rePoSt's local rules | ours | above the floor |
|---|---|---|---|
| configManual | 528 | **148** | 3.57x |
| configLineMove | 1248 | **381** | 3.28x |
| configManualMulti | 1034 | **296** | 3.49x |
| configTwoSrcTwoDst | 834 | **256** | 3.26x |
| configBehindLine | 834 | **256** | 3.26x |

Ours are proven minimal, so the honest claim is not "three times better" but **the hand-authored
rules run 3.3-3.6x above the theoretical floor**, consistently enough to be systematic.

**Why, and why it isn't a criticism.** His modules know only their neighbourhood, so catoms are
RELAYED -- handed from one meta-module to the next, each intermediate's own catoms moving too
(the `Transfer_*` tables). Ours ROUTES: the same ten catoms travel the whole way, because the
planner sees the whole structure. The factor is **the measured price of locality**, which is the
trade rePoSt makes deliberately and correctly for hardware with no central planner.

Hand-authored vs derived, and distributed vs centralised, are independent axes. His is
hand-authored + distributed; ours is derived + centralised. **Derived + distributed** is
unoccupied: generate the tables by search, ship them to run as his do. Keeps his runtime
properties, removes the gaps, proves each entry minimal.

**Two VisibleSim defects found in the process** (neither is rePoSt's; both patched):

- **Catoms3D rotations were never counted.** `incMotionCount()` is called from
  translationEvents and teleportationEvents but not from catoms3DRotationEvents. A Catoms3D
  module moves only by rotating, so every run reported zero motions.
- **The statistics were discarded.** `printStats()` runs AFTER `glutLeaveMainLoop()`, which
  aborts in headless mode. This report previously called that teardown crash cosmetic; it was
  not -- it threw away the statistics on every headless run.

## 5. Two changes inside VisibleSim

Both applied by scripts in `ilp/patches/`, idempotent and reversible.

**`FCCLattice::getCellDistance` was unimplemented** — the base class only throws, so anything
routing by distance on an FCC world dies at run time, as rePoSt does. Implemented: mapping the
parity-skewed grid to `u = x+y+(z mod 2)`, `v = x−y`, `w = z` turns the twelve FCC neighbours into
the standard set, giving `hops = max(|du|,|dv|,|dw|, ⌈(|du|+|dv|+|dw|)/2⌉)`. Verified against
breadth-first search over 1122 cells. Offered back if useful.

**`isBetweenOppositeOrDiagonalBlocks` is parity-incorrect.** visiblesim2's new tight-space test
hardcodes one list of opposite pairs, and those are the odd-z offsets. In FCC the neighbourhood
depends on z parity, so on even layers six of the twelve offsets it inspects are not adjacent to
the target cell — it can both miss a genuine trap and refuse a legal move. Patched to select by
`tPos[2] % 2`.

---

## 6. Reproducing it

```powershell
cd "...\visiblesim2\ilp"
python prove.py
```

Eight sections: conformance, catom planner, meta-module planner, format compatibility, each
finding demonstrated, execution to the target shape, the catom choreography inside each
meta-module operation, and the meta-structure schedule across operations. Exit status is 0 only if every check passes.

To watch a run:

```powershell
cd "...\visiblesim2\build"
$env:PATH = "$HOME\scoop\apps\mingw\current\bin;$env:PATH"
.\rePoSt.exe -c ilp_configManual.xml -r
```
