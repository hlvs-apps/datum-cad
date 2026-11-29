# Mechanism assemblies: printed screws, pivots, slides, rests, poses, mounting proof

Status: design, 2026-11-27. The motivating design is the user's formwork
(`hardware/hochhaus-verschalung`). It was modelled as a `union` of solids moved into the field
frame because datum's assembly could not express it, and nobody said so. This plan closes the gaps
so that machine can be (and is) written the datum way: parts in their own frames, joined by
connectors, composed with `assembly(...)`. Datum then places every part, proves the mechanism
moves, proves it can be mounted, and writes the mounting instructions and one global STEP.

## Goal

For an emitted `assembly(...)`, datum must:

1. **Place every part** from connectors, including mechanisms with closed loops (a parallelogram
   linkage) at a stated pose (guide / release).
2. **Prove it is held:** no part has a free motion that nobody declared; screwed, pinned and slid
   parts cannot come off.
3. **Prove it moves:** over every declared motion range, no two parts collide and no joint leaves
   its range.
4. **Prove it can be mounted:** there is an order in which every part goes in along a straight
   path (a screw turning in along its axis), each screw can be turned, and the instruction text is
   generated from that verified order, not from the connector graph.
5. **Export it globally:** one assembled STEP with every part at its solved pose, real threads
   included, plus the print parts (one file per distinct part).

## What exists and stays

- The located-connector solver (`assembly::solve`): a breadth-first walk from ground; each
  connector's two mate frames coincide. Redundant (loop-closing) connectors are only checked for
  agreement (`E0365`).
- No-loose-parts (`loose_parts`): a rank test per part over the connectors whose partner reaches
  ground without it.
- Collision (pairwise common volume with a bounding-box prefilter), retention proofs for `nest`,
  the insertion-order search (disassembly greedy, both directions of every mate axis, per-pair
  memo), fastener access for `bolt`, the assembled STEP (`datum assembly -o`).

Every existing design keeps byte-identical output (golden snapshots, D9). The new machinery runs
only when a design uses one of the new connectors.

## Gaps (what the formwork needs and datum lacks)

| # | Need in the formwork | Today |
|---|---|---|
| G1 | 64 printed M6 shoulder screws, 16 hanging screws, 3 legs screwed in with M12 | `bolt` takes only bought norm screws (`E0351`); `printed_thread` is bare geometry |
| G2 | 32 links turning on screw shoulders between two cheeks | `hinge_joint` only builds keyed/snap features; no hinge with a separate pin |
| G3 | yoke sliding on 3 legs; motor adjustable in a dovetail groove | no sliding connector |
| G4 | boards hanging on a screw that rests on the head; frame standing on the field | no gravity contact |
| G5 | parallelogram loops (yoke, two links, board) | loops are not solved, only checked at the drawn pose |
| G6 | guide and release states; collision over the whole lift | a joint sits at its neutral pose only; no pose, no motion sweep |
| G7 | mounting instructions that are guaranteed | instructions come from the connector BFS, not from the verified insertion order; no sub-assemblies |
| G8 | field and cube towers in the overview; one file per distinct printed part | every member is a print part; 32 identical links would export as 32 files |

## Language additions

All new connectors are statements that return `Unit`, take positional arguments only, and use
LOCATED operands: a mate frame on each side, as in `glue` / `nest`. The pose of a part is never a
coordinate; it comes from frames and joint coordinates.

### `screw(hole, thread)`: a printed screw in a printed thread (G1)

- `hole` is a PLACED `printed_thread_hole(d, p, depth)` cutter, the solid that was cut from the
  receiving part. `thread` is a PLACED `printed_thread(d, p, length)`, the solid fused into the
  screwed part. Like `joint(...)`, both are traced through `move` / `rotate` to their builder.
  The builder records its parameters (`Design::threads`).
- **Placement:** the two builder frames coincide. That is the seated pose the builders already
  define: thread `z = 0` at the hole entry, same helix phase.
- **DOF:** removes all six, because a tightened thread holds by preload.
- **Proofs at `datum check` (kernel-free):**
  - same nominal size and pitch, internal + external (`E0771`);
  - engaged length `min(length, depth) ≥ 3 × pitch` (`E0772`);
  - the screw thread is no longer than the hole (`length ≤ depth`), otherwise it bottoms out
    before it seats (`E0772`).
- **Collision:** the pair's overlap is allowed ONLY inside the thread zone. The check cuts a
  zone cylinder (screw major Ø plus margin, from one pitch outside the entry to `depth`) out of
  each side in turn; neither remainder may overlap the other part. So a shoulder too long for
  its cheek, or a head sunk into the part, is a collision.
- **Turn:** the screw's final angle is not controlled (a hex head stops anywhere). Every check
  of the screwed part against OTHER members uses its TURN ENVELOPE: the solid of revolution that
  bounds it about the thread axis, traced from the IR (coaxial cylinders, cones, prisms by their
  circumradius, `cut` → its base, `fuse` → union). If it cannot be traced, the turn checks are
  INDETERMINATE, never passed.

### `pivot(axle, hub [, lo, hi [, at]])`: a hub turning on a pin (G2)

- `axle`: the pin or shoulder face, located (its locator's `+Z` is the axis). `hub`: the bore
  face of the turning part. The frames coincide at angle 0, the drawn pose. The hub's part turns
  by θ about the axle's `+Z`.
- **DOF:** removes five; the turn θ is the joint coordinate. Without a range it turns freely;
  with `lo, hi` (angles, `lo < hi`, `0` inside the range unless `at` is given) it is limited.
- **Fit:** when both locators trace to cylinders, the hub bore must be larger than the axle
  (`E0774`). A radial play below the process `running_clearance` is `W0770`, with the numbers.
- **Retention (assembly):** the hub's part, swept along ±axis, must hit members that are anchored
  without it (the cheeks, the screw head). Otherwise it slides off its pin (`E0780`). This reuses
  the nest lift machinery; the pin's own part may retain (a shoulder screw's head does).

### `slide(guide, carriage, lo, hi [, at])` and `rail(...)`: linear joints (G3)

- `guide` is located with `+Z` along the motion; the carriage's frame coincides at `s = 0`. The
  carriage moves by `s ∈ [lo, hi]` along the guide's `+Z`.
- `slide` is a ROUND guide in a bore: it removes Tx Ty Rx Ry, so the spin stays free unless other
  connectors remove it (three legs do). `rail` is keyed (a dovetail, a groove): it removes Tx Ty
  Rx Ry Rz. Both have the travel `s` as their coordinate.
- **Fit and retention:** as `pivot`. The carriage swept along ±axis must be stopped by anchored
  members, so the yoke cannot leave its legs.

### `rest(support, part)`: set down, held by gravity (G4)

- `support`: a located face whose `+Z` points out of its material toward the part and must face
  UP in the assembly, within 45° of the ground's `+Z` (`E0775`). `part`: the resting face.
- **DOF:** removes Tz Rx Ry. The in-plane x, y and turn are its coordinates. If nothing else
  constrains them, they are reported as `SET DOWN (free in-plane)`, not loose: a part only set
  down is a real, legitimate state, and the report says so.
- Datum assumes the part's weight keeps the contact closed; forces from the mechanism are not
  analysed (stated in the proof table).

### Poses, ranges and mechanism coordinates (G5, G6)

- Every `pivot`, `slide`, `rail` and `rest` brings joint coordinates. The modeled pose (all frames
  coincident) is coordinate 0.
- `at` fixes a coordinate, so it is a DRIVER. A design function takes the pose as a parameter,
  for example `fn maschine(lift: Length)` with `slide(bein1.fuehrung, joch.buchse1, 0mm, travel,
  lift)`, and two emits give guide and release.
- Coordinates in a closed loop and without `at` are SOLVED. A tree coordinate without `at` stays
  at 0 (or `lo` if 0 lies outside its range).

## Solver: joint coordinates and loop closure (G5)

- **Unknowns:** the coordinates of the spanning-tree joints that are not fixed by `at`.
  **Equations:** every loop-closing connector's residual in the directions it constrains
  (rigid: 6; pivot: point plus axis, 5; slide: lateral plus axis, 4; rail: 5; rest: 3).
- **Method:** damped Gauss-Newton (Levenberg-Marquardt) from the modeled pose. The driver is
  ramped in a fixed number of steps; there is a fixed iteration cap and a small dense solver
  written in-crate.
  - It is deterministic, with a fixed operation order and no `HashMap`.
  - It is total: a bounded loop, never a hang.
  - No convergence (residual above 1e-6 mm or 1e-8 rad) is `E0776`, naming the connector that
    will not close and its residual.
- **Mobility:** the rank of the constraint Jacobian with the drivers fixed. A free motion that is
  not a ranged coordinate and not a rest's in-plane freedom is `E0778`, naming the joints that
  move.
- **Consistency:** a design with only rigid connectors never enters the solver. Its loops keep
  `E0365` exactly as today.

## Motion check (G6)

- For every ranged coordinate (each driver, and each free ranged joint), datum sweeps the range.
  Two or more coordinates are swept on a product grid, but only for pairs that depend on more
  than one coordinate.
- Pairs whose relative pose never changes are skipped. A member's motion box (the union of its
  boxes over the sweep) prefilters pairs.
- **Certified sampling:** at each sample, the clearance between the pair (`distance`) is compared
  with the largest relative displacement of the moving body's box corners to the next sample,
  times a 1.5 curvature margin. Where it does not cover the interval, the interval is bisected,
  down to 0.01 mm of displacement.
  - Contact at a sample is `E0779` (the two parts and the coordinate value).
  - A gap that cannot be certified at the finest step is INDETERMINATE.
- Every solved coordinate is checked against its range along the sweep (`E0777`).

## Collision and motion geometry: printed-thread proxies

The checks (collision, retention, motion, insertion, access) run on a PROXY lowering:

- every `printed_thread` lowers as its major-diameter cylinder;
- every `printed_thread_hole` cutter lowers as its minor-diameter cylinder.

Both are SUPERSETS of the real material, so every verdict is conservative. They are also orders
of magnitude cheaper than helical B-splines, which matters for 80 screws over a motion sweep.
Thread engagement itself is proven analytically by `screw`. The assembled STEP and the print
files always use the real threads.

## Mounting proof and instructions (G7)

- **Insertion candidates:** both directions of each connector frame's X, Y and Z axes, plus the
  six world axes. Each is certified by the existing sweep. A screw goes in along its thread axis
  with its turn envelope; a hub leaves its pivot sideways once its pin is out.
- **Sub-assemblies:** a nested `assembly(...)` is built first, on its own ground, and is then
  inserted as one rigid unit. The formwork is built head-down and then set onto the field.
- **Access:** each screw must be turnable. Either a key cylinder along its axis is free from
  outside, or a grip ring around its head is free (`E0781` otherwise). Its turn envelope must be
  clear (part of collision).
- **Instructions:** generated from the VERIFIED order. Each step names:
  - the motion ("from below, along −Z");
  - the connector action ("screw in about 5 turns until the shoulder seats", "lay on its pin",
    "slide onto");
  - the tool;
  - whether the part is still unsupported until a later step ("hold until step 7").

## Export (G8)

- `datum export` of an assembly writes the assembled STEP (`<deliverable>.step`, every member at
  its solved pose, named, real threads) and one print file pair per DISTINCT part. Identical
  geometry is grouped by its content digest, and the summary prints counts (`hebel × 32`).
- `x.process = reference;` marks environment geometry (the field, the cube towers). It is
  assembled, checked and exported in the assembled STEP, but it is not printed and not in the
  BOM. Imported geometry is a reference by default.

## Error codes (as built)

`E0770` a `screw` operand is not a placed printed-thread feature · `E0771` thread mismatch ·
`E0772` engagement short · `E0773` bad range / pose · `E0774` bore not larger than its pin /
guide · `E0775` rest support not facing up · `E0776` loop does not close · `E0777` joint pushed
out of range · `E0782` `attach` to a non-reference · `W0770` play below `running_clearance` ·
`W0771` turn envelope not traceable.

Not built (yet):
- A hub / carriage that slides off its pin / guide reuses the nest code `E0366`.
- A collision during the motion is a FAIL line of `datum assembly`, with no E-code.
- `E0778` (undeclared free motion) was not needed: every coordinate is declared by its joint.
- `E0781` (screw tool access) is open.

## Phases

1. IR and eval for the five connectors and the thread records; typeck; kernel-free proofs; DOF
   kinds; instruction text.
2. Thread proxies, the screw-pair zone rule, turn envelopes.
3. Joint coordinates, `at`, the loop solver, mobility.
4. The motion sweep.
5. Insertion for the new kinds, sub-assemblies, instructions from the verified order, screw
   access.
6. Export: assembled STEP from `datum export`, distinct print parts, `reference`.
7. The formwork rewritten as an assembly. Anything datum still cannot express is fixed in
   datum, not worked around.
8. Docs: LANGUAGE.md, AUTHORING.md (§6.13 is replaced: machines are assemblies), ERRORS.md,
   CHANGELOG. Tests and gates.

## Tests

- **Kernel-free:** placement and solver unit tests (four-bar, slider-crank, the parallelogram
  hanging board), mobility, every new E-code, and determinism (same source, byte-identical dump).
- **OCCT:** the screw zone rule (a shoulder too long is caught), the turn envelope (a hex head next
  to a wall), pivot and slide retention, the motion sweep finding a mid-range collision, the
  insertion order with sub-assemblies, and the export.
- **Golden:** the new example designs; every existing snapshot unchanged.

## Out of scope (stated in the proof tables, not hidden)

- Forces: whether a rest lifts off under the mechanism's load, and thread strength (use FEM).
- Curved insertion paths beyond straight moves and screw turns.
- More than three coordinates on one grid (`E0778` asks to declare fewer free motions).

## Golden snapshot changes (D9)

Every existing snapshot is byte-identical except two NEGATIVE fixtures whose source changed with
the language: `typeck__list_of_unit_rejected` and `typeck__tuple_of_unit_rejected` used
`provide(...)` as their example of a unit-valued expression. `provide` now returns the interface
it registers, so both fixtures use `require(...)` instead; they still test the same rule (a unit
list / tuple element is `E0114`), only the quoted source line and the stderr hash changed. The
new IR fields (`threads`, `screws`, `mech_joints`, `references`) and the solver's `coords` are
rendered only when non-empty; spread member names live in an unrendered table.
