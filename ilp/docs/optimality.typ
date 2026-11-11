// Can the optimality claim be checked? Build: typst compile optimality.typ
#let accent  = rgb("#1c5d73")
#let accent2 = rgb("#9c4221")
#let muted   = rgb("#5a6570")
#let rule    = rgb("#d6dce1")
#let good    = rgb("#1a7f4b")

#set document(title: "Is it actually optimal?")
#set page(
  paper: "a4",
  margin: (x: 2.2cm, top: 2.2cm, bottom: 2cm),
  header: context {
    if counter(page).get().first() > 1 [
      #set text(8.5pt, fill: muted)
      #grid(columns: (1fr, auto), [Is it actually optimal?], [rePoSt #sym.dot.c VisibleSim #sym.dot.c ILP])
      #v(-6pt) #line(length: 100%, stroke: 0.4pt + rule)
    ]
  },
  footer: context {
    if counter(page).get().first() > 1 [
      #set text(8.5pt, fill: muted)
      #align(center)[#counter(page).display()]
    ]
  },
)
#set par(justify: true, leading: 0.62em, spacing: 1.05em)
#set text(font: ("Libertinus Serif", "Georgia"), size: 10.5pt, lang: "en")
#show raw: set text(font: ("Consolas", "DejaVu Sans Mono"), size: 8.8pt)
#set heading(numbering: "1.")

#show heading.where(level: 1): it => {
  v(4pt)
  block[
    #set text(14.5pt, fill: accent, weight: "bold")
    #if it.numbering != none [
      #text(fill: accent.lighten(35%))[#counter(heading).display()] #h(4pt)
    ]
    #it.body
  ]
  v(-5pt)
  line(length: 100%, stroke: 0.8pt + accent.lighten(55%))
  v(3pt)
}
#show heading.where(level: 2): it => block(above: 13pt, below: 6pt)[
  #set text(11.2pt, fill: accent.darken(10%), weight: "bold")
  #it.body
]

#set table(stroke: none, inset: (x: 7pt, y: 4.5pt))
#show table.cell.where(y: 0): set text(weight: "bold", size: 9.3pt)
#let tbl(..args) = block(above: 9pt, below: 9pt)[
  #set text(9.5pt)
  #table(..args)
]
#let note(title, body, color: accent) = block(
  width: 100%, inset: (x: 11pt, y: 9pt), above: 11pt, below: 11pt,
  fill: color.lighten(94%), stroke: (left: 2.4pt + color), radius: (right: 3pt),
)[
  #set text(9.7pt)
  #text(weight: "bold", fill: color.darken(12%))[#title] \
  #body
]
#let yes = text(fill: good, weight: "bold")[✓]
#let no = text(fill: accent2, weight: "bold")[✗]

// ─────────────────────────────────────────────────────── title
#block[
  #v(1.2cm)
  #text(9.5pt, fill: muted, tracking: 1.6pt)[VERIFICATION NOTE]
  #v(8pt)
  #line(length: 100%, stroke: 1.2pt + accent)
  #v(12pt)
  #text(26pt, weight: "bold", fill: accent.darken(18%))[Is it actually optimal?]
  #v(6pt)
  #text(12.5pt, fill: muted)[
    Five independent ways to check the claim, and what each one can and cannot establish
  ]
  #v(10pt)
  #line(length: 100%, stroke: 0.6pt + rule)
]

#v(10pt)

A planner that says "this is the fewest possible" is making a claim about *everything it did
not output* — about all the plans that do not exist. That is not something a reader can take on
trust, and it is not something a single test can establish.

This note sets out five checks. They are deliberately redundant, and more importantly they
*share as little as possible*: the last one knows nothing about the planner at all.

#tbl(
  columns: (auto, 1fr, auto),
  table.hline(stroke: 0.7pt + accent.lighten(40%)),
  [], [Check], [Establishes],
  table.hline(stroke: 0.5pt + rule),
  [1], [Every move is one the simulator will actually perform], [the moves are real],
  [2], [The search closes on its own lower bound], [nothing shorter exists *in the model*],
  [3], [A second algorithm, with no heuristic, agrees], [the heuristic is not lying],
  [4], [The plan is replayed against the rules, from the full state], [the plan is legal],
  [5], [*Exhaustive search finds the same number*], [*nothing shorter exists at all*],
  table.hline(stroke: 0.7pt + accent.lighten(40%)),
)

= The moves are real, not geometric approximations

Everything rests on one thing: what counts as a legal move. The planner uses a reimplementation
of `Catoms3DMotionEngine::canMoveTo`, the simulator's own rule, and a canary compares the two
directly on every run:

#tbl(
  columns: (1fr, auto, auto, auto),
  table.hline(stroke: 0.7pt + accent.lighten(40%)),
  [Check], [Modules], [Positions tested], [Disagreements],
  table.hline(stroke: 0.5pt + rule),
  [Ported rule vs. VisibleSim], [822], [2 936], [#text(fill: good, weight: "bold")[0]],
  table.hline(stroke: 0.7pt + accent.lighten(40%)),
)

This matters more than it looks. A planner with a slightly generous movement rule produces
beautiful short plans full of motions the robot cannot make — and they are *shorter* precisely
because they are impossible. Optimality against a wrong rule is worse than no claim at all.

= The search closes on its own bound

The planner is A\* over the states of a reconfiguration, guided by a lower bound: a minimum-cost
assignment of the remaining catoms to the remaining targets, each pair costed at $ceil(h\/2)$
where $h$ is the lattice hop distance. A rotation advances one hop, or two for a 90° roll, so no
catom covers $h$ hops in fewer than $ceil(h\/2)$ rotations.

#figure(
  image("figures/fig_bounds.png", width: 100%),
  caption: [Every case lands exactly on its lower bound. When the plan found equals the bound,
    the gap is closed and no shorter plan exists within the model.],
)

#note[The bound is *consistent*, not merely admissible — and that is the whole argument][
  Stopping when the goal is first reached is only valid if the heuristic never overestimates
  *and* never improves faster than the real cost. For a move taking catom $c$ to target $b$ at a
  true cost of $r$ rotations, the optimal assignment for the successor state, extended by the
  pair just moved, is an assignment for the current state. So
  $ h(s) <= ceil("hops"(c,b)\/2) + h(s') <= r + h(s') $
  With an admissible-but-inconsistent bound, A\* can reach the goal before its optimal cost is
  known, and the claim would be unfounded. This is the step most easily got wrong.
]

= A second algorithm agrees

A bound one has reasoned about is still a bound one has reasoned about. So the same search runs
with the heuristic switched off entirely — `plan_transfer(use_heuristic=False)` — which degrades
A\* to plain Dijkstra. Slower, no guidance, different exploration order, same answer.

This does not prove optimality by itself. It rules out one specific way of being wrong: a
heuristic that quietly prunes the better plan.

= The plan is legal when replayed from scratch

The search only ever generates moves it believes are legal, so "the search produced it"
is not evidence. Every plan is therefore replayed by `Transfer.verify`, which walks it move by
move and re-derives legality from `catoms_rules` using the *full* occupancy — not the cached
local view the search uses for speed.

That the replay agrees also validates the optimisation underneath it: the search only consults a
ball of radius 3 around each mover, on the measured basis that nothing outside it affects a
rotation (0 wrong in 300 random configurations; radius 2 is wrong about 1 in 300). The replay
does not take that shortcut, so if the locality assumption were wrong, the replay would fail.

And finally VisibleSim itself executes the plan:

#tbl(
  columns: (1fr, auto, auto),
  table.hline(stroke: 0.7pt + accent.lighten(40%)),
  [Configuration], [Moves refused by the simulator], [Final shape],
  table.hline(stroke: 0.5pt + rule),
  [`configManual`], [#text(fill: good, weight: "bold")[0]], [#yes matches target],
  [`configLineMove`], [#text(fill: good, weight: "bold")[0]], [#yes matches target],
  [`configManualMulti`], [#text(fill: good, weight: "bold")[0]], [#yes matches target],
  [`configTwoSrcTwoDst`], [#text(fill: good, weight: "bold")[0]], [#yes matches target],
  [`configBehindLine`], [#text(fill: good, weight: "bold")[0]], [#yes matches target],
  table.hline(stroke: 0.7pt + accent.lighten(40%)),
)

"Final shape matches target" is checked by exporting the finished configuration and comparing it
cell by cell. The simulator printing `End of simulation` is not evidence of anything — a run
that completes having built the wrong structure prints exactly the same thing, and we have one
that does.

= The check that assumes nothing <exhaustive>

The four checks above all take the plan as given. None of them asks the question that actually
matters: *is there any shorter way at all?*

So this one ignores the planner completely. The state is the set of occupied cells. A move is
any legal rotation of any catom. A breadth-first search from the initial occupancy to the target
occupancy returns the least number of rotations that can connect them — with no assignment of
catoms to targets, no per-catom paths, no heuristic, no ordering, nothing the planner believes.

#figure(
  image("figures/fig_truth.png", width: 100%),
  caption: [Left: the planner's answer equals the true minimum on every instance. Right: why
    this is a cross-check and not a method — the state space is the powerset of the cells.],
)

#tbl(
  columns: (1fr, auto, auto, auto, auto),
  table.hline(stroke: 0.7pt + accent.lighten(40%)),
  [Instance], [Planner], [True minimum], [States enumerated], [],
  table.hline(stroke: 0.5pt + rule),
  [bar, 1 catom], [5], [5], [1 074], [#yes],
  [bar, 2 catoms], [8], [8], [30 152], [#yes],
  [plate, 1 catom], [3], [3], [10 394], [#yes],
  [plate, 2 catoms], [5], [5], [122 867], [#yes],
  table.hline(stroke: 0.7pt + accent.lighten(40%)),
)

Four out of four. Where ground truth is computable, the planner returns it.

#note(color: accent2)[What this does and does not establish][
  It establishes that the planner is correct on instances small enough to enumerate — which is
  the only place "correct" can be checked without trusting the planner. It does *not* extend
  that guarantee to large instances by itself. What carries the claim upward is the argument in
  section 2, and this section's role is to confirm that the argument has no hole in it that
  shows up the moment it is tested against reality.
]

= What it is worth

The planner's numbers are a proven floor, so they turn into a measuring stick for anything else.
rePoSt's hand-authored local rules execute the *same plan*, from the same start to the same
verified final shape:

#figure(
  image("figures/fig_cost.png", width: 100%),
  caption: [The hand-authored rules run 3.3–3.6× above the proven floor, consistently enough
    to be systematic rather than incidental.],
)

That factor is not waste, and it should not be presented as a defect. rePoSt's modules know only
their own neighbourhood, so catoms are *relayed* — handed from one meta-module to the next, each
intermediate's own catoms moving too. The planner *routes*, because it can see the whole
structure. The factor is the measured price of locality: what distributed operation costs when
global knowledge is refused, which is the trade rePoSt makes deliberately and correctly for
hardware that has no central planner.

Without a proven floor, that number could not be stated at all — only "ours used fewer", which
is a comparison between two implementations rather than a measurement of either.

= Where the claim stops

Stated plainly, because a verification note that only lists successes is not a verification note.

#tbl(
  columns: (auto, 1fr),
  table.hline(stroke: 0.7pt + accent.lighten(40%)),
  [], [Claim],
  table.hline(stroke: 0.5pt + rule),
  [#yes], [*Fewest rotations* for one meta-module operation, given the structure as it stands],
  [#yes], [*Fewest transfer hops* for a meta-module plan],
  [#yes], [*Fewest ticks* across operations, for the operations it is given],
  [#no], [A *joint* optimum across levels. The layers are lexicographic: the meta-module planner
     chooses which operations happen, by transport, and only then does the scheduler choose
     when. A time-optimal plan might pick different operations entirely],
  [#no], [Fewest ticks *within* one operation — that scheduler is a verified heuristic reported
     against a floor it does not always reach],
  [#no], [Anything about hardware. Every number here is VisibleSim],
  table.hline(stroke: 0.7pt + accent.lighten(40%)),
)

#v(4pt)

== Reproducing all of it

```powershell
cd visiblesim2\ilp
python prove.py                      # 59 checks, every claim re-derived
python tools\exhaustive_check.py     # section 5, brute force vs the planner
python tools\make_proof_figures.py   # the figures in this note
```

`prove.py` exits non-zero if any check fails. Last run: *59 of 59 passed in 301 seconds.*
