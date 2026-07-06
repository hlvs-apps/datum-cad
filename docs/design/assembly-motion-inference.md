# Design brief: automatic assembly-motion inference (from mounted geometry)

**Status:** NOT STARTED — scoped 2026-07-06. Research-grade feature; do not confuse with
the shipped *declared* path (`bayonet(a,b,angle)` + `datum robot-plan`).

## The goal

Given **two or more separate solids in their MOUNTED (assembled) positions** — e.g. a
multi-body imported STEP/STL — automatically DERIVE the assembly instructions (the
insertion direction and any twist/screw motion) **without the author declaring the
connector or the motion**. Reverse the disassembly: figure out how the parts come apart,
and the assembly path is that, played backwards.

Test case: a re-exported bayonet STEP with two objects + clearance
(`~/Downloads/simple_trash_bajonette.stp`). Expected output: `[Insert, Twist ~θ]`, the
same manifest `datum robot-plan` already emits for the *authored* bayonet.

## Why it does not exist today (verified in source, 2026-07-06)

- **Connectors are declared-only.** `ConnectorKind` (`ir.rs:1128`) is created solely by the
  explicit verbs `connect`/`bolt`/`mesh`/`bayonet`. There is ZERO geometry→connector
  inference (the only "infer" in the tree is type inference in `typeck.rs`).
- **The insertion solver is +Z straight-line only.** `insertion.rs:284` bails to
  `Indeterminate` on ANY non-identity solved rotation — it cannot represent a twist. The
  twist in the robot-plan comes entirely from the *declared* `Bayonet.lock_angle`, not from
  geometry.
- **`measure_mate` only recognizes a dominant cylinder/plane for FIT checking**, not motion.
- **`import_geometry` brings a multi-body STEP in as ONE `Solid`** — the assembly graph sees
  one part, so there is nothing to sequence (confirmed: an imported mounted bayonet →
  `robot-plan` emits `[Insert]` for one part, no twist).

## The two hard sub-problems

1. **Mating-feature recognition** — inspect the two mounted B-reps, find the shared contact
   interface + common axis, and classify the joint (coaxial slip / press-fit / threaded /
   bayonet / snap). Heuristic; must be honest (return `Indeterminate` when unsure, never a
   confident wrong answer).
2. **Disassembly motion planning** — find a collision-free path that separates the parts.
   - Straight pull along the axis clears → coaxial/slip → path `[Insert]`.
   - Straight pull COLLIDES (bayonet: lugs trapped under the roof) → search
     rotate-about-axis-then-translate: find the twist angle θ that unlocks (lugs realign
     with the entry slots), after which a straight pull clears. Path `[Insert, Twist(θ)]`.
   - The angular search must be BOUNDED + DETERMINISTIC (sample θ in fixed steps; no
     unbounded loop — this is the fuel-limited-total-evaluator sandbox property).

## What to build on (reuse, do not reinvent)

- **Measurement primitives** (`datum-occt`, OCCT-only): `measure_bbox`, `measure_mate`
  (dominant cylinder/plane axis), `common_volume` (interference), `distance`,
  `bounding_extent`. These are your feature-recognition inputs.
- **`straight_path_is_clear(backend, moving, statics, axis, retraction)`**
  (`insertion.rs:~600`) — an arbitrary-axis SWEPT-clearance primitive. This is the core
  motion-feasibility test for both the straight pull and the post-de-rotation pull.
- **`align_z_to(target_unit)`** (`insertion.rs:~647`) — shortest-arc axis alignment.
- **`assembly::solve` / `Transform`** — per-part solved poses (here, the mounted poses come
  straight from the import, not a connector solve).
- **`robot_plan` manifest + `MotionStep{Insert,Twist}`** — the OUTPUT format ALREADY EXISTS.
  The new algorithm POPULATES it from geometry instead of from a declared connector, so the
  images/manifest/CLI all come for free.
- **The declared `Bayonet` connector** — the ground truth the inference must reproduce.

## Invariants (hard constraints)

- **Determinism** — `Vec`/`BTreeMap`, fixed search order; same input ⇒ same path.
- **Total + fuel-limited** — motion planning is a SEARCH; it MUST be bounded and cannot
  hang. A search that finds no path is a localized `Indeterminate` diagnostic, never a loop.
- **No silent failures** — every give-up is an E-code with a span/reason.
- **Measurement is OCCT-only** — the inference is build/measure-time (like obligation
  discharge); on the no-OCCT check path it is `Indeterminate`.
- **Same IR / same output** — emit the existing `robot_plan` manifest; do not fork it.

## Suggested milestones

- **M0 Prereq — multi-body import.** Make a multi-solid STEP expose its solids as SEPARATE
  assembly parts (today `import_geometry` = one solid). Either a new `import_assembly` that
  splits `TopAbs_SOLID`s into graph members, or a shell/solid-splitter. WITHOUT this the
  graph never sees two parts. (Gate the rest on this.)
- **M1 Contact/axis detection** — for a part pair, find the shared axis + contact interface
  (`measure_mate` + `distance`/`common_volume`).
- **M2 Straight-separation test** — reverse `straight_path_is_clear` along the axis → slip
  mate → `[Insert]`.
- **M3 Bayonet detection + twist recovery** — straight pull collides ⇒ bounded angular
  search for the θ that unlocks; emit `[Insert, Twist(θ)]`.
- **M4 Emit** — populate the `robot_plan` manifest + step images from the inferred motion.
- Start with the bayonet (M3, the test case); generalize (threads/snaps) later.

## Risks

- M0 (multi-body import) may be the real work; scope it first.
- Feature recognition is heuristic — keep it conservative (Indeterminate over wrong).
- The angular search must stay bounded/deterministic to hold the sandbox invariant.

## Prior context

Two Explore passes (2026-07-06) mapped the assembly/insertion internals in depth — re-read
`insertion.rs`, `assembly.rs`, `accessibility.rs`, `robot_plan.rs`, and the `datum-occt`
measure FFI before starting. The declared-path shipped this session (commits for `fuse()`,
the authored `bayonet_mount.datum`, `datum robot-plan` with grasp + step + grab images).
