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

---

## Approved implementation plan (`/plan-eng-review` + codex outside voice, 2026-07-07)

Full scope (M0→M4), 2-body slip/bayonet vertical slice first. Everything experimental; N-body
sequencing, full swept-solid clearance, and threaded/snap joints are deferred (see `TODOS.md`).

### Locked decisions

1. **Multi-body import = measure-time expansion.** New `import_assembly` language item lowering to
   one opaque `ImportedAssembly { asset }` IR leaf. The evaluator does no I/O, so the solid COUNT is
   unknown until the kernel opens the file; at measure/lower time it explodes into N **distinct,
   non-fused** solids (`TopExp_Explorer(shape, TopAbs_SOLID)` — reuse the existing explode loop at
   `shim.cpp:1283`/`:633` via a shared `explode_solids` helper). NOT a boolean `union` (that would
   weld the parts and destroy the clearance gap). The static `datum check` path treats arity as
   unknown ⇒ `robot-plan --infer` without OCCT is Indeterminate (exit 3). FFI returns `rust::Vec<u64>`
   handles + hash (a bridge fn may return a Vec; the shared struct may not).
2. **Part identity = canonical geometric sort** (centroid, then volume tie-break), NOT raw kernel
   explorer order — stable across OCCT versions / re-exports, mirroring `measure_mate`'s canonical
   discipline. The sort **admits ties**: an equal-key pair (symmetric twins) → localized ambiguity
   E-code, never arbitrary order.
3. **Axis detection = widen the existing `measure_mate`.** It already finds the dominant cylindrical
   face (`BRepAdaptor_Surface` → `gp_Cylinder`) with a deterministic max-area pick, ε-band canonical
   tie-break, and ambiguity guard (E0451) — and throws the axis away. Add `axis_dir[3]` + `axis_loc[3]`
   from `gp_Cylinder::Axis()` to `MateResult`; reuse E0448/E0450/E0451. **The dominant cylinder is
   only ACCEPTED as the mating axis if the separation actually occurs along it** (else Indeterminate —
   don't trust "biggest cylinder"). **Axis SIGN is canonicalized from geometry** (moving-part centroid
   projected on the axis relative to the static) so `+θ`/`−θ` is physical, not kernel-convention.
4. **Invocation = explicit `datum robot-plan <file> -o <dir> --infer`.** Never automatic — a genuinely
   disconnected assembly must not be silently reinterpreted as an inference target.
5. **Emit reuses the shipped path.** The inference reduces to a canonical +Z frame (`align_z_to` the
   inferred axis; it already handles the antiparallel case, add a norm-too-small → Indeterminate
   guard) and feeds a raw `Vec<MotionStep>` into `build_manifest_with`/`build_steps` — which are
   already decoupled from connectors. The shipped +Z `robot_plan` pose/standoff/grip code is unchanged.

### Soundness bar (codex outside voice — the heuristic must be honest, never confidently wrong)

- **Prove MOTION, not just poses.** Clearance uses **conservative sampling**: the interval step is
  bounded by the measured clearance/feature size (not a flat 2 mm), the **intermediate twist
  rotations** from the mounted pose to θ are sampled (not just the final rotated pose — a lug that
  clears at θ but jams mid-twist must be caught), and any un-establishable safe step or near-contact
  sample → **Indeterminate**, never Pass. (Full swept-solid clearance is deferred — `TODOS.md`.)
- **Validate the START.** If the as-imported "mounted" pose already interpenetrates beyond tolerance
  → hard fail / Indeterminate (an impossible assembly must not yield a plan).
- **θ is proved SEMANTICALLY, not by angle equality.** The recovered twist is correct iff: after
  twisting by θ the part extracts cleanly along the axis AND the reverse motion reaches the mounted
  pose within tolerance. The clear set can be a wide/multi-interval; "recovered θ ≈ authored
  lock_angle" is only a **soft** secondary sanity check, not the assertion.
- **Multiple valid unlock angles** (symmetric bayonets) → ambiguity, not silent "first-clear-wins".
- **Bundled fix (required):** `retraction_offset` (`insertion.rs:729`) reads `shape_height → None →
  unwrap_or(0.0)` for imported solids, under-counting retraction — the UNSAFE direction. Thread the
  existing `bounding_extent` measurement into the imported-part height; route a genuinely-unknowable
  height to Indeterminate, not 0.0 (closes two `TODOS.md` P3 items).

### Revised milestones

- **M0** `import_assembly` item + measure-time compound explode + canonical sort (+ ambiguity E-code).
  Self-validating round-trip: author bayonet → `build -o fixture.step` (verify a 2-solid compound,
  not a fused shape) → `import_assembly` → 2 members.
- **M1** widen `measure_mate` to return the axis; canonicalize sign; coaxial + contact; axis-explains-
  motion gate; mounted-pose interpenetration guard.
- **M2** reverse the (now clearance-bounded) `straight_path_is_clear` along the axis → slip → `[Insert]`.
- **M3** bounded angular search: intermediate-twist collision samples + post-twist straight pull;
  first semantically-valid θ (with ambiguity handling) → `[Insert, Twist(θ)]`; none → Indeterminate
  (E06xx with the part's source span). New fn alongside — the `insertion.rs:282` +Z guard is untouched.
- **M4** inject the `Vec<MotionStep>` into `build_manifest_with` (canonical-frame reduction) → same
  `plan.json` + step images as the declared path.

Two mandatory regressions (IRON RULE): the declared bayonet `robot-plan` output is unchanged after
the `MateResult` widening, and the existing +Z insertion-order tests stay green.
