# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [Unreleased]

### Added

**Real involute gears (M8)**
- `spur_gear(module, teeth, pa, width)` and `helical_gear(module, teeth, pa, width, helix)`
  build REAL involute gear teeth (ISO 53 full-depth profile), not plain disks. A new
  kernel-agnostic `gear` module generates the tooth profile; the OCCT backend extrudes it
  (a straight prism for spur, a lofted progressively-rotated sweep for helical teeth).
- New `examples/helical_gear.datum`; `gear_pair`/`gearbox` now build real toothed gears
  whose conjugate flanks mesh without interfering (`interference(g1, g2) <= 0` passes).
- Gear meshing is correctly **phased** (the driven gear is rotated so a tooth seats into
  the mate's gap) — meshing works for ANY tooth count, not just fortuitous parities. This
  added backend Z-rotation (`GeometryBackend::rotate_z` + OCCT shim). Guards: gear module/
  width positivity (E0404), helix angle capped at 45° (E0421), bounded helical loft.

**Gear trains (idler chains)**
- A gear CHAIN — each gear meshing at most two neighbours, in a line — now places and
  meshes (the E0420 rejection now fires only on a HUB: one gear meshing 3+ others, which
  needs a per-branch bearing angle). New `examples/gear_train.datum` (input → idler →
  output, all meshes interference-free). With odd-tooth driven gears the train is straight;
  an even driven gear meshes but acquires a half-tooth phase rotation that tilts the layout
  (documented limitation; designer-chosen bearing angles are future work).

**Real teeth in every gear example**
- `connect(a, b, distance)` takes an optional 3rd argument: an explicit gear-mesh centre
  distance overriding the nominal `m·(z1+z2)/2`. This lets a fixed-geometry real gear pair
  sit apart (clearance) or close (interference). `spaced_gears`, `interference_demo`, and
  `colliding_gears` now use REAL involute gears placed at a chosen distance (was cylinder
  blanks). `optimize_clearance` keeps cylinder blanks deliberately — the optimizer rebuilds
  geometry per probe and a toothed b-rep each time is slow; it demonstrates the search, not
  the tooth form.

**Cross-function sub-assemblies**
- A composite `Part` exposes its members' still-open (unconnected) interfaces by name, so a
  sub-assembly built by one function can be mated into a larger assembly by another:
  `bolt(sub.deck, lid.inner, screw)`. Errors on an unexposed (E0316) or ambiguous (E0317)
  name. New `examples/sub_assembly.datum` (a bracket sub-assembly with a lid bolted on).

**Nested / recursive assemblies (M-D)**
- `assembly(...)` members may themselves be composite `Part`s (a nested assembly). The
  positioning solver recursively flattens nested `union` trees to leaf members, so the
  inner connectors place correctly and a nested assembly stacks identically to its flat
  equivalent. `Design::parts` records the true recursive hierarchy. (Lifts the former
  E0315 nested-assembly rejection.)

**Composite parts (M7)**
- `assembly(a, b, ...) -> Part`: composes sub-parts joined by connectors into a real
  composite `Part` with positions **derived from the connector graph** — distinct from
  `union` (single-solid fusion). Makes the `Part`/assembly IR a first-class, exercised value.
- Per-part `process` is now demonstrated end to end (`part.process = cnc_mill;`), reported
  per deliverable, and recorded on the part's IR; new `examples/per_part_process.datum`.
- Every assembly example now returns `assembly(...)` instead of `union(...)`; the CLI
  annotates a composite deliverable with its make-up (parts + connectors).

### Changed
- A multi-file module can be entered via its **entry file** (`datum <cmd> foo/main.datum`),
  not only its directory — sibling files resolve (was `E0100 unknown function`).

### Fixed
- **Diagnostic carets now land on the right source.** Spans are byte offsets but ariadne
  indexes by character, so any multibyte char (e.g. an `—` em-dash in a comment) before a
  span shifted the underline one column per extra UTF-8 byte and made it bleed past its end.
  `Diagnostic::render` now converts byte → char offsets. Carets/labels are exact.
- Documentation honesty pass: README/LANGUAGE/CHANGELOG and every example comment now match
  the implemented language and run with their stated exit codes. Removed references to
  non-existent builtins (`box`, `assemble`), a never-implemented `#[test]` feature, and an
  invalid `cap_screw(M6, 20mm)` form; corrected the CLI table, test counts, and the
  `bushing`-as-norm-part miscategorization.

## [0.1.0.0] - 2026-06-02

### Added

**Compiler front-end (M0)**
- Lexer, parser, AST, and type checker for the Datum CAD DSL
- Static composition rejection: impossible assemblies fail at compile time, before any geometry is built
- `datum build` CLI with structured diagnostics (errors, warnings, spans)

**OpenCASCADE geometry backend + export (M1)**
- Full OCCT integration via Rust/C++ FFI (`datum-occt` crate)
- STL and STEP export from compiled designs
- Geometry builders callable from the language: cylinder, bore hole (through-cut), union/compound
- Backend envelope primitives (box, annular ring, stacked cylinders) used to lower standard-part envelopes

**Obligation discharge against real geometry (M2)**
- Clearance, interference, and fit obligations verified against built OCCT geometry
- Near-boundary indeterminate detection — borderline results surface as warnings, not silent passes
- Discharge is deterministic within a tolerance band

**Standard-library seed — ISO/DIN norm-referenced purchased parts (M3)**
- Cap screws (ISO 4762), hex nuts (ISO 4032), ball bearings (ISO 15)
- Parts are parameterized by norm designation (e.g. `cap_screw(M8, 20)` — metric size + length as bare tokens) with norm-correct geometry
- Fit classes (H7/f7, etc.) resolved automatically from the standard

**Assembly: connector-derived positioning, no-loose-parts, collision, instructions (M4)**
- Connector-pair graph solved to absolute part poses — no manual coordinate input
- No-loose-parts check: every part must be reachable from a fixed ground
- Collision detection between all part pairs using OCCT boolean intersection
- Step-by-step assembly instruction generation with tool specifications

**Human assemblability checks (M4-checks)**
- Tool-accessibility analysis: flags parts that cannot be reached with the required tool
- Insertion-order verification: detects parts that block the insertion path of later parts

**Optimizers: constraint-driven parameter + material selection (M5)**
- Clearance optimizer: bisects the feasible region to find the tightest passing value
- Mass optimizer: minimizes material volume subject to clearance constraints
- Material selector: picks the lightest material from the library that satisfies the budget

**Language v2: main function + modules + per-part process (M6)**
- Killed the `param`/`target` header — designs are now plain functions with `fn main()`
- Go-style module system: a directory of `.datum` files is one module (sibling files share scope); `import "path"` + `::` for cross-module references; explicit `pub` visibility
- Per-part `process` field: `part.process = cnc_mill;` overrides `main`'s default process for that deliverable
- v2 language fixes: `no-main` error, per-part-process visibility, module resolution

### Changed
- N/A (initial release)

### Fixed
- N/A (initial release)
