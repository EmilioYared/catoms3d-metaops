# metaops — deriving a meta-module's foundational operations

Give this a meta-module **design** and it derives, by search, the operations that design
supports: how it comes apart, how it is built, and what each costs in rotations. The operations
are expressed relative to the meta-module's own seed, so they are the same piece of geometry
wherever the meta-module sits — derive once, store, reuse.

The structure-level plan is deliberately **not** this package's problem. MaxFlow or a
time-expanded network decides which meta-module feeds which; this supplies the primitives they
compose, with a cost attached to each.

```
rotation.py     when a catom may rotate — canMoveTo, copied verbatim, 0 disagreements / 2936 positions
lattice.py      FCC geometry
plan.py         least-rotation search, carried over (consistent heuristic; confirmed vs brute force)
metamodule.py   the DESIGN as an input: cells, shape variants, placement, neighbours
operations.py   the foundational operations, derived
catalogue.json  the derived operations for rePoSt's ring
```

Only the first three are carried over from `../ilp`, and only because they are validated.
Rewriting the rotation rule to suit a new folder would be reckless.

## The catalogue for rePoSt's ten-catom ring

Every operation below is a whole meta-module relocating one cell, derived from the shape alone.

| direction | rotations | proven minimal |
|---|---|---|
| UP, DOWN | **30** | yes |
| BACK, FRONT | **42** | yes |
| LEFT, RIGHT | **50** | yes |

12 operations, all proven minimal, 58 seconds to derive the set.

Read as a design evaluation, that says vertical motion is this ring's cheapest direction and
sideways its most expensive, by a factor of 1.7. A structure-level planner costing its edges in
rotations rather than hops would prefer to route material vertically — which is a conclusion
about the *design*, available before any structure is planned.

```powershell
python -c "import operations, metamodule; operations.catalogue(metamodule.REPOST)"
```

## Two things that fell out, and one that did not

**Destruct and construct are the same motion.** rePoSt's `Dismantle_Up_Zeven` sends all ten
journeys to `(1,-1,5)`, which is a cell of the meta-module *above* — so dismantling upward means
moving into the space above, and that space is the meta-module being built. His two tables exist
because the emptying module and the filling one each express the motion relative to their own
seed, not because the catoms do anything different. One derivation serves both.

**The crossing cells are derivable.** Asking the rotation rule which of a neighbour's cells a
catom could rotate into gives, for UP at even z, a set containing exactly the `(1,-1,5)` his
table uses. The gateway was never an arbitrary choice.

**A discrepancy we have not resolved.** Whether an operation depends on z parity is decidable
from the geometry: the (meta-module, neighbour) pair changes with parity for UP and DOWN —
the seed offset flips the y relationship, `(0,-1,4)` against `(0,1,4)` — and is *identical* at
both parities for BACK, FRONT, LEFT and RIGHT, whose neighbours sit at the same z.

His table names agree for the vertical and back directions: `Dismantle_Up` is split into
`_Zeven` and `_Zodd`, and `Dismantle_Back` carries no parity suffix at all. But he also splits
LEFT and RIGHT by parity, where the geometry says he need not, and the two tables are not the
same: `BF_Dismantle_Left` and `BF_Dismantle_Left_Zodd` share 6 of 12 journeys, and
`BF_Dismantle_Right_Zeven` and `_Zodd` share none.

Two readings, and we cannot currently tell them apart:

- the split is unnecessary, and the two tables are different hand-written solutions to the same
  problem — plausible, since many valid choreographies exist and partial overlap is what two
  independent hand solutions would look like;
- or the operation is not determined by the pair alone, and this package's environment is
  missing something the real structure supplies.

It is worth settling, because a measured bug sits next to it: a LEFT build at odd z completes
and lands on the **wrong shape**. If LEFT is genuinely parity-independent, one of those two
tables is describing a problem that does not exist.

## Composing them: journeys across a structure

`traversal.py` turns the catalogue into journeys. A meta-module travelling from one place in the
structure to another is a shortest path over the coarse lattice weighted by the stored costs --
nothing is re-derived, which is the whole reason for storing operations in the meta-module's own
frame.

```
(1,0,1) -> (0,0,6) through a 7-module structure
  6 steps, 200 rotations, 200 ticks
  (1,0,1) -> (1,0,2)  UP     30 rot, ticks   0-30,  146 cells reserved
  ...
  (1,0,6) -> (0,0,6)  LEFT   50 rot, ticks 150-200, 181 cells reserved
```

The route bends to prefer vertical travel without being told to: the costs do it.

**Why each step carries a reservation.** A flow or time-expanded formulation cannot let two
movements occupy the same space at once, and a cost alone does not let it check that. So each
step records the ticks it runs for and the cells it needs during them, placed at the meta-module
performing it. Two journeys can then be compared directly -- a second journey across the same
structure conflicted with the first at 96 ticks, sharing up to 27 cells at the worst of them.

Moving rePoSt's ring one cell sweeps 35 cells, three and a half times the meta-module's own
size, and the region a rotation *reads* is larger still, because legality depends on the
occupancy within a ball of radius 3 of the mover. Two movements whose swept volumes merely fail
to overlap can still break each other, one removing a pivot the other was about to turn around.
`clearance` is therefore what a scheduler must keep apart; `footprint` is only what is
physically occupied.

## A local page for exploring it

```powershell
python web/server.py          # then open http://127.0.0.1:8765
```

Serves the design, the catalogue, a journey planner with conflict detection, and whatever
VisibleSim recordings are on disk. Everything runs on this machine, with no external
dependencies, so it works with the network off. `Derive now` re-runs the search for a single
case live, which takes seconds rather than milliseconds -- worth watching once, to see a stored
cost reproduced rather than trusted.

## What is not done

- **Bridge (Transfer)** is not derived. Its tables hold a pipeline of *successive arrivals* at a
  shared entry cell rather than a fixed set of catoms — `BF_Transfer_Left` has 7 journeys but
  only 5 distinct entry cells, 3 of them starting at the same place. That needs a different
  model, not a parameter change.
- **Emitting `localRules.hpp`** from the catalogue. The format is understood and a converter
  exists in `../ilp/tools/generate_local_rules.py`, but it has not been joined to this.
- **Designs other than rePoSt's ring.** The code takes a design as input and nothing is
  hard-coded to ten cells, but only one design has been run through it.
