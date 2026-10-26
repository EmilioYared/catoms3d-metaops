# rePoSt — Manual (planner-free) mode

Manual mode lets you drive a rePoSt reconfiguration **without the global planner**
(`MaxFlow` / `GoalCover`). Instead of computing the plan, you hand-specify it in the
configuration file: for each meta-module (MM) you give a **role** and a **next-hop**, and the
existing operation/execution machinery does the rest.

The planner code stays in the tree; it is simply not called when the config provides a
manual plan.

## When manual mode turns on

It is auto-detected. As soon as **any** `<block>` in `MMBlockList` or `MMTargetList` carries a
`role` or `next` attribute, the run switches to manual mode and prints:

```
Manual plan mode enabled: <N> edge(s), <S> source(s), <D> destination(s)
```

A config with no `role`/`next` attributes behaves exactly as before (the planner runs).

## The two attributes

| Attribute | Where | Meaning |
|-----------|-------|---------|
| `role="source"` | on an `MMBlockList` block | This MM is dismantled; its modules flow to a destination. Must **not** appear in `MMTargetList`. |
| `role="destination"` | on an `MMBlockList` block | This existing MM builds/fills the cell named by its `next`. |
| `next="x,y,z"` | on any block | The neighbour MM this one hands modules to. Defines the operation **direction** (`next − position`), so `next` must be an MM one unit away in x, y, or z. |

You can also put `next` on a cell that only appears in `MMTargetList` (a cell that will be
built). That chains **build-through**: once that cell is built it keeps building the next
cell behind it.

A meta-module with neither attribute is an ordinary **transfer** MM if a flow passes through
it, or just stays in place otherwise.

## Required config skeleton

`parseUserElements` finds the lists by position, not by tag name, so the element order inside
`<world>` matters. Keep this layout:

```xml
<?xml version="1.0" standalone="no" ?>
<visuals .../>
<world gridSize="40,40,40" windowSize="1800,900">
    <camera   .../>                 <!-- 1st child  -->
    <spotlight .../>                <!-- 2nd child  -->
    <blockList color="0,255,0" size="1,1,1" blockSize="40,40,41">
        <block position="10,6,4"/>  <!-- 3rd child: the bootstrap seed module -->
    </blockList>

    <MMBlockList>                    <!-- 4th child: the INITIAL meta-modules -->
        <block position="0,0,0" .../>
        ...
    </MMBlockList>

    <MMTargetList>                   <!-- immediately after: the GOAL meta-modules -->
        <block position="0,0,0"/>
        ...
    </MMTargetList>
</world>
```

`MMBlockList` is the initial shape, `MMTargetList` is the goal shape. Positions are
**meta-module** coordinates, not catom coordinates.

## Rules to write a valid plan

1. **Source** = in `MMBlockList`, **absent from `MMTargetList`**, tagged `role="source"`, with a
   `next`. (A source is removed, so it can't be part of the goal. The `role` tag alone is not
   enough — an MM that is also in the target is never treated as a source.)
2. **Build cell** = in `MMTargetList`, **absent from `MMBlockList`**. It is created by an existing
   `role="destination"` neighbour whose `next` points at it.
3. **`next` must be adjacent** (one unit step). The direction is read from `next − position`.
4. **Two build cells in a line:**
   - Either give each its own existing builder on opposite sides (a "pincer"), or
   - chain them: the first is built by a destination, and that first cell carries a `next` to
     the second (build-through).
5. **Operation directions are not all implemented.** Build UP/DOWN/BACK work broadly;
   Build LEFT/RIGHT only have rules for **odd z**. A combination without rules aborts with
   `VS_ASSERT_MSG(... "Not implemented")`, so choose axes/parities accordingly (vertical
   moves via UP/DOWN are the safest).

You do **not** need to order sources or balance flow by hand — see below.

## What happens under the hood

Manual mode fills the same `MaxFlow::graph` the planner would, then reuses every downstream
mechanism unchanged:

- **Connectivity / tip-first ordering is automatic.** Each `next`-edge is given a capacity
  equal to its *through-flow* — the number of sources whose chain passes through it. An inner
  source (one with modules flowing through it from sources further out) therefore carries a
  capacity > 1 and is *not* yet seen as a leaf source; it only activates after the modules
  behind it have passed and the count drops to 1. So when two sources sit at one end of a
  line, the true tip peels off first and the structure never disconnects. This mirrors how
  max-flow capacities encode the order.
- **Build-through is automatic.** When a build finishes, the builder MM relocates into the new
  cell and re-checks `isPotentialDestination()` (a map-based test). If an empty target cell is
  still adjacent, it re-arms and builds it. Adding a `next` on the interior target cell gives
  it the routing edge it needs to continue.

## Running

```bash
cmake --build build --target rePoSt -j8
./applicationsBin/rePoSt/rePoSt -c applicationsBin/rePoSt/<config>.xml        # GUI
./applicationsBin/rePoSt/rePoSt -c applicationsBin/rePoSt/<config>.xml -t     # text mode, no GUI
```

A healthy run prints `Manual plan mode enabled: ...`, executes operations, and ends with the
global statistics block and a clean exit. Watch for `VS_ASSERT` / `Not implemented` — those
mean the geometry asked for an operation that has no movement rules.

## Worked examples (in `applicationsBin/rePoSt/`)

| File | Demonstrates |
|------|--------------|
| `configManual.xml` | One source → one destination (the minimal chain). |
| `configManualMulti.xml` | Two independent chains running concurrently (2 sources, 2 destinations). |
| `configTwoSrcTwoDst.xml` | Two sources feeding two adjacent build cells, pincer-style (each built from its own neighbour). |
| `configBehindLine.xml` | Two destination cells one behind the other, built UP and DOWN. |
| `configLineMove.xml` | Two modules at one end of a line, assembled in a line at the other end. Shows tip-first ordering (no disconnection) and build-through. |

### Minimal example (single chain, from `configManual.xml`)

Source `(1,0,0)` is dismantled and sent up a column; the wall MM `(-1,0,2)` fills the gap
cell `(-1,0,3)`:

```xml
<MMBlockList>
    <block position="0,0,0" next="0,0,1"/>
    <block position="0,0,1" next="0,0,2"/>
    <block position="0,0,2" next="-1,0,2"/>
    <block position="0,0,3"/>
    <block position="0,0,4"/>
    <block position="-1,0,2" role="destination" next="-1,0,3"/>
    <block position="-1,0,4"/>
    <block position="1,0,0" role="source" next="0,0,0"/>
</MMBlockList>

<MMTargetList>
    <block position="0,0,0"/><block position="0,0,1"/><block position="0,0,2"/>
    <block position="0,0,3"/><block position="0,0,4"/>
    <block position="-1,0,2"/><block position="-1,0,4"/>
    <block position="-1,0,3"/>   <!-- the new cell -->
</MMTargetList>
```

The source `(1,0,0)` is in the initial list but not the target; the new cell `(-1,0,3)` is in
the target but not the initial; the destination `(-1,0,2)` exists in both and builds the gap.

### Line move (two modules, no disconnection)

From `configLineMove.xml`: sources `(2,0,0)` behind `(1,0,0)` send modules down a column to a
wall that builds `(-1,0,3)` then `(-1,0,4)`:

```xml
<MMBlockList>
    <block position="0,0,0" next="0,0,1"/>
    <block position="0,0,1" next="0,0,2"/>
    <block position="0,0,2" next="-1,0,2"/>
    <block position="0,0,3"/>
    <block position="0,0,4"/>
    <block position="0,0,5"/>
    <block position="-1,0,2" role="destination" next="-1,0,3"/>
    <block position="-1,0,5"/>
    <block position="1,0,0" role="source" next="0,0,0"/>
    <block position="2,0,0" role="source" next="1,0,0"/>
</MMBlockList>

<MMTargetList>
    <block position="0,0,0"/><block position="0,0,1"/><block position="0,0,2"/>
    <block position="0,0,3"/><block position="0,0,4"/><block position="0,0,5"/>
    <block position="-1,0,2"/><block position="-1,0,5"/>
    <block position="-1,0,3" next="-1,0,4"/>   <!-- build-through to the next cell -->
    <block position="-1,0,4"/>
</MMTargetList>
```

## Limitations

- One `next` per MM: flows can **merge** at a shared MM but cannot **split** there.
- Build directions are limited by which movement rules exist (notably Build LEFT/RIGHT are
  odd-z only); pick coordinates that land on supported operations.
- This is a hand-authored plan: it carries out exactly what you specify. It does not verify
  that your goal shape is reachable or that every step has a rule — an impossible step shows
  up as a `Not implemented` assert at run time.
