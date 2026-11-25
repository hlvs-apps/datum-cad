# W7 language / CLI fixes (B4–B7) — golden `datum check` snapshot changes

Blockers from the conveyor build (`hardware/cube-conveyor-datum/CONTRACT.md` §9): B4 (a second
`emit` broke every `joint`), B5 (struct names across modules), B6 (struct field reads), B7 (a
per-part print orientation for the exported STLs and the FEM / joint build axis). Decision
**D9**: the golden snapshot is the regression contract.

## Discipline

Every existing snapshot is byte-identical. The fixes only ADD: per-deliverable joint scopes
(`Design::scope_root`, never set by the compiler and not rendered by `Debug` while `None`),
syntax and fields that no existing program uses.

| Group | Existing cases | Byte-identical | Changed | Added |
|---|---|---|---|---|
| `examples` | all | all | 0 | 0 |
| `positive` | all | all | 0 | 3 |
| `negative` | all | all | 0 | 6 |

### Added (new cases, not changes)

- `positive/w7_two_emits_joint` (B4) — the contract's repro: a jointed assembly `c` (its ball
  part modelled at the origin, placed by the joint) plus a second `emit`. Accepted with no
  diagnostic (it was `E0723`); the dump pins the IR.
- `negative/w7__e0723_features_in_two_deliverables` (B4) — the socket's part and the ball's
  part emitted SEPARATELY: no deliverable holds both, `E0723`.
- `positive/w7_struct_records/` (B5/B6, a module directory) — `lib/` exports
  `pub struct Seat { d, depth, n, body: Solid, steps: [Length] }` and a constructor; the entry
  names it as `lib::Seat` in a struct field, a parameter, a list parameter, a return type, a
  `let` annotation and a literal, and reads its fields (`s.d`, `s.steps[1]`, `h.s.body`). The
  dump pins the computed geometry (ring Ø18 × 8 mm from `seat(2)`, box 28 × 10.3 × 4 mm).
- `negative/w7__e0385_private_struct/` (B5) — the same struct without `pub`, named in a type and
  a literal: two `E0385`, each labelled at the private declaration.
- `negative/w7__e0121_unknown_struct_field` (B6) — `s.width` on a struct that declares only
  `d` and `depth`: `E0121`, listing the fields.
- `positive/w7_print_orientation` (B7) — `link_b()` sets `b.print_up = (0, 0, -1)` inside
  its builder, a bar `(2, 0, 0)` (normalized to `(1, 0, 0)`), an assembly `(0, 1, 0)`
  inherited by both members. The dump pins each `PartSpec::print_up` and every emitted part's
  resolved `PartManufacturing::print_up`.
- `negative/w7__e0710_zero_print_up` (B7) — `(0, 0, 0)`: `E0710` at eval.
- `negative/w7__e0710_print_up_lengths` (B7) — `(0mm, 0mm, -1mm)`: `E0710` at typeck.
- `negative/w7__e0707_two_print_orientations` (B7) — two bindings of one part writing
  `(0, 0, -1)` and `(1, 0, 0)`: `E0707`.

`PartSpec` and `PartManufacturing` gained `print_up`; their `Debug` is hand-written and omits it
while unset / the default `+Z`, so every existing dump is byte-identical.

## Outside the snapshot (tests)

- B5/B6 unit tests — `parser.rs` (qualified types in every position, a qualified struct literal,
  `for x in lib::xs { … }` still opens the body), `module.rs` (a `pub struct` across modules in
  types, literals and field reads with the computed values; `E0385` / `E0386` / `E0384`; a field
  read typed as declared, `E0121`), `eval.rs` (every field type reads back; a struct's list field
  is charged per cell on each copy — fuel-metered).

- `crates/datum-core/src/joint.rs` unit tests — B4: the repro proves the same analytic verdict
  and solved placements as the single-emit design (the other deliverable emitted after, or
  before and after); a design scoped to an earlier deliverable has it as its root and graph;
  features in two separate deliverables stay `E0723`; a bolt pattern 0.5 mm off in the first of
  two deliverables is still `E0365` (the located-frame check ran over the last one only).
- `crates/datum-cli/tests/cli_joints.rs` — B4 with OCCT: `check` / `verify` / `assembly` /
  `export` exit 0 on the repro; the `verify` proof table is the single-emit design's line for
  line; every part (`plate`, `k`, `cylinder`) is exported.
- B7 unit tests — `process.rs` (`print_rotation` brings `print_up` to `+Z` for axis, oblique
  and antiparallel directions; normalization), `eval.rs` (recorded normalized, inherited from
  an assembly, default `+Z`; `E0707` through two bindings and through two assemblies; `E0710`;
  no `print_up` in a dump without one; the FEM print model's build axis is `print_up`),
  `joint.rs` (a snap receiver printed on its side bends its fingers in the layer plane — a
  higher permissible strain; turned over it is unchanged).
- `crates/datum-cli/tests/cli_export.rs` — B7 with OCCT: the STLs are turned (`(0, 0, -1)`:
  half a turn about `+X`; `(1, 0, 0)`: `+X` up), the STEPs byte-identical to the un-oriented
  export, `build -o part.stl` of a single part oriented too.
- `crates/datum-cli/tests/cli_simulate.rs` — B7 with gmsh + CalculiX: a holed PETG plate in
  tension governs by the XY strength printed flat and by the across-layer Z strength printed
  `(1, 0, 0)` (lower safety factor); turned over `(0, 0, -1)` it reads the same numbers.

## B14 — physical properties (`volume` / `mass` / `weight`, `standard_gravity()`)

Existing snapshots byte-identical (the metrics are new builtin names no existing program uses;
`Metric` gains `Volume` / `Mass` / `Weight`, rendered only where an obligation uses them).

Added: `positive/b14_mass_obligations` (a PLA and a PETG link assembled; `volume`, `mass`,
scaled `2 * weight(chain)` and `2 * standard_gravity() * mass(chain)` obligations — the dump pins
each normalized predicate: metric, op, the threshold divided by the scale),
`negative/b14__e0709_mass_without_material` (`E0709` naming `link`),
`negative/b14__e0313_weight_outside_obligation` (`E0313`).

Outside the snapshot: `discharge.rs` (stub → INDETERMINATE; a scripted 1000 mm³ → PLA 1.24 g,
the pair's weight, `2 · weight <= 1N` as `weight <= 0.5N`, identical members measured once; a
sparse-infill `>=` is INDETERMINATE; the relative band), `eval.rs` (normalization incl. a
negative scale; `E0313`; `E0709` naming the part / the assembly member; `standard_gravity()`),
`datum-occt/tests/discharge.rs` (exact kernel volume of a box and of a bored block, PLA / PETG
masses, the assembly's summed weight, deterministic).

