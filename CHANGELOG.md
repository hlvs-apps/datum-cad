# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/).

## [Unreleased]

## [0.3.0.0] - 2026-06-06

A major feature release: 2D sketches swept into real solids, static
manufacturability analysis per process, generated packaging with insertion
bevels, multi-step manufacturing routes, and a spec-gap hardening pass.

### Added

**2D sketches → extrude / revolve / loft (M9, M9b)**
- A `.datum` solid can now be swept from a **2D profile**. Two first-class profile types:
  `Sketch` (a closed 2D loop) and `Section` (a `Sketch` placed at a z-height), plus an
  internal `Segment` produced by the path builders.
- **Segment builders** (head-to-tail, ABSOLUTE `(x, y)` Length coords): `start(x, y)`
  (a sketch must begin with exactly one), `line(to_x, to_y)`, `arc(via_x, via_y, to_x, to_y)`
  (a 3-point arc; a collinear via is rejected), and `spline(x1, y1, ..., xn, yn)` (>= 2
  points, x,y pairs).
- **Profile builders:** `sketch(seg, ...)` folds the ordered segments into a closed,
  CCW-canonical loop (auto-closed back to `start`); `circle(d)` is a full circle.
  `extrude(circle(20mm), 12mm)` is exactly `cylinder(20mm, 12mm)`.
- **Solid builders:** `extrude(profile, height [, twist])` (embeds `(u, v) -> (X, Y)` and
  sweeps `+Z`; `twist` is an optional trailing positional `Angle`, default `0deg`, capped at
  45°); `revolve(profile, angle)` (embeds `(u, v) -> (radius = u, height = v)` about `+Z`;
  every `u >= 0`); `loft(section, ...)` (skins through `Section` values at strictly increasing
  z).
- **The OCCT backend builds these solids from EXACT curves (M9b):** lines, true circular arcs,
  and B-spline edges are assembled into wires and swept (`BRepPrimAPI_MakePrism` for extrude,
  `BRepPrimAPI_MakeRevol` for revolve, `BRepOffsetAPI_ThruSections` for loft), so
  `datum build` on a sketch part exports a real STL/STEP — not a faceted approximation. The
  no-OCCT stub validates the profile and records its tessellation.
- New error codes: E0435 (spline odd coordinate count), E0436 (extrude twist > 45°), E0437
  (loft section z not strictly increasing), E0438 (sketch assembly error), E0439 (a
  Sketch/Section/Segment used where a Solid/Part is required). Assembly stack-height readers
  account for extrude/revolve/loft axial extent, so a sketch part stacks correctly.
- New examples: `examples/sketch_extrude_bracket.datum` (a rounded bracket footprint
  extruded), `examples/turned_profile.datum` (an off-axis L-profile revolved into a turned
  bushing, `process turning`), `examples/lofted_transition.datum` (two circles lofted into a
  round-to-round reducer). Each exports a real STL/STEP via `datum build`.

**Static manufacturability by process (M10)**
- New `datum manufacture <FILE-or-DIR>` command + a kernel-AGNOSTIC `manufacture` module
  (depends ONLY on `ir` + `sketch` + `process` — no `geom::GeometryBackend`, no OCCT; builds
  and tests with `--no-default-features`). It classifies each emitted deliverable and answers,
  per its effective process, whether it is Manufacturable / Not / Indeterminate — **never
  fabricating a PASS** (an undecidable verdict is Indeterminate, reusing the discharge engine's
  discipline).
- **Geometry classes** (`GeometryClass`), keyed on the *construction* (the sketch profile, the
  revolve angle, axis-coincidence) — never the top builder name alone: **Axisymmetric** (a
  cylinder, an `extrude(circle)`, a full `revolve`, a coaxial union/bore of those),
  **Prismatic** (a polygon/arc `extrude`, a **spur gear** blank — teeth need hobbing/milling,
  a gear is NOT turning-capable), **Freeform** (a `loft`, a twisted `extrude`, a **helical**
  gear, a partial revolve — the conservative default). The classifier is an exhaustive descent
  (no `_` wildcard over `ShapeKind`).
- **Per-process verdict** (`Verdict`): fdm/sla print any class; turning needs Axisymmetric{full}
  + a chuckable OD (grip length `>= 0.5·OD`); cnc_mill needs (Prismatic|Axisymmetric) +
  mill-chuckable + a passing tool-reach pre-check; casting is Indeterminate for any
  extrude/union (vertical walls have 0° draft, unprovable statically) and best-effort on a
  revolve. Every NOT line names the failing constraint **and** a concrete fix, with a source
  caret to the disqualifying builder.
- New error codes: **E0500** (turning class mismatch), **E0501** (turning OD too short to grip),
  **E0502** (cnc_mill freeform), **E0503** (concave fillet radius < tool radius), **E0504**
  (cnc_mill not chuckable), **E0505** (casting draft unverifiable → Indeterminate). The
  tool-reach and chuckability checks are conservative, clearly-labelled **approximations**
  (sketch-profile arc fillets only — not boolean concavities; dims-based grip, not a fixture
  sim).
- `datum build` / `datum verify` now print the manufacturability block as a **non-fatal report
  by default**; the opt-in `--fail-on-unmanufacturable` flag flips their exit code to nonzero
  when any part is NOT MANUFACTURABLE (existing exit codes are unchanged without the flag).
- `eval::EmittedDeliverable` gained a `shape: Option<ShapeId>` field (from the emitted value's
  `as_shape()`), so the classifier can find each deliverable's geometry.
- New examples: `examples/not_millable.datum` (a prismatic bracket with a 0.5 mm concave inner
  fillet under a 1 mm `cnc_mill` tool → NOT MANUFACTURABLE, E0503, with a fix);
  `examples/turned_profile.datum` reports MANUFACTURABLE for turning.

**Packaging / insertion bevels (M12)**
- New `pocket` and `packaging` builtins that GENERATE PACKAGING for a part: an enclosing block
  with a cavity cut out, sized to receive the part with a loose clearance fit, plus an insertion
  **lead-in bevel** at the opening that guides the part in.
  - `pocket(part, clearance)` — a plain box cavity (arity 2).
  - `pocket(part, clearance, bevel_depth, bevel_angle)` — with an insertion lead-in (arity 4;
    the bevel depth + angle are optional trailing positionals, supplied together or not at all).
  - `packaging(part [, clearance [, bevel_depth [, bevel_angle]]])` — the high-level form with
    defaults (`clearance = 0.3mm`, `bevel_depth = 3mm`, `bevel_angle = 30deg`) so
    `packaging(part)` works.
- **LOCKED cavity approximation: the part's AXIS-ALIGNED BOUNDING BOX grown by `clearance` on
  every side** (a rectangular box pocket), NOT a true Minkowski offset of the part's b-rep (an
  exact offset is fragile around concave corners / gears / splines and is out of scope). The
  part's AABB is computed **symbolically** from the IR (a new kernel-agnostic `geom::shape_aabb`
  helper) — NO new OCCT `Bnd_Box` FFI — so packaging lowers on both the dependency-free stub and
  the OCCT backend. The block grows the cavity by a wall (`wall = max(2mm, clearance·2)`).
- **The lead-in bevel is a truncated-pyramid (frustum) CUT at the opening, not a kernel
  chamfer**: built from two rectangle sketches + `loft` + `cut` (reusing the M9b loft op) — NO
  new shim method, NO FFI sub-shape/edge selection. The frustum's top is grown by
  `bevel_depth · tan(bevel_angle)` on each side, so the cavity mouth flares wider toward the top.
- New IR: `ShapeKind::Pocket { clearance, bevel: Option<Bevel> }` (inputs `= [part]`) and a new
  `ir::Bevel { depth, angle }`. Every exhaustive `ShapeKind` match across the crate grew a
  `Pocket` arm (no `_` wildcard): `geom` lowering + `blank_height`, `geom_stub::pitch_diameter`,
  `manufacture::classify` (→ Freeform — a complex printed cavity) + `od_and_length`, and the
  assembly / accessibility / insertion height readers.
- The packaging is **3D-PRINTED** (a complex printed cavity); it classifies Freeform → additive.
- New error codes: **E0510** (pocket target is not a part/solid), **E0511** (`bevel_angle` not in
  `(0°, 90°)`), **E0512** (`bevel_depth >= cavity depth`), **E0513** (the part's bounding box is
  unavailable, so the cavity cannot be sized — never a panic). Every dimension is finite-guarded
  (E0408) before it reaches the kernel.
- Example `examples/packaging_pocket.datum` (a cylindrical part → a beveled insertion pocket,
  3D-printed to a real STL via OCCT). OCCT tests assert a valid positive-volume solid, that the
  bevel removes material at the opening (the mouth is wider than the floor), and that the cavity
  strictly contains the part + clearance.

**Multi-step manufacturing — process plans (M11)**
- New `route(...)` builtin: a **variadic** routing of `>= 1` built-in process idents returning a
  new `ProcessPlan` value, assignable to a part's process — `part.process = route(turning,
  cnc_mill);` (turn the round body, then mill the prismatic boss). It mirrors `union`'s variadic
  shape (datum has no list literal). A **single** ident still works — `part.process = cnc_mill;`
  is the unchanged single-process path (a route of one). An empty `route()` is **E0520**; a
  non-process argument is a clean reject.
- `datum manufacture` reports a routed deliverable as a **numbered routing** (mirroring the
  "Assembly instructions:" idiom) instead of the single-process block — which step makes which
  feature and what it clamps on (`turning` grips the OD; `cnc_mill` clamps the turned OD / a
  planar base) — then a summary line. The M10 single-process report path is **unchanged** for
  deliverables without a plan.
- **The routing check decomposes the part by its TOP-LEVEL union members** (exactly what the
  classifier descends — a `union`'s inputs are the candidate features; a non-union is a single
  member), classifies each, and verifies the steps, in order, **cover** them: a `turning` step
  covers an `Axisymmetric{full}` member, a `cnc_mill` step covers a `Prismatic` member (on the
  turned OD if a turning step preceded it), an additive step covers any member.
  `route(turning, cnc_mill)` on a `union(coaxial-cylinder, prismatic-boss)` ⇒ MANUFACTURABLE.
- **Honest `INDETERMINATE` where undecomposable (never rubber-stamped):** a single freeform body
  (or members no step can prove) ⇒ `INDETERMINATE` (a loud **soft** fail, exit 0, *never* a
  fabricated pass): *"route(...) cannot be verified: this part is not decomposable …"*. A step
  that genuinely cannot be produced for a **known-class** part — e.g. `route(cnc_mill, turning)`
  where no member is axisymmetric for the turning step — is the confident hard fail **E0521**
  (the first failing step is named; `datum manufacture` exits nonzero). WIP geometry between
  steps is not modeled (out of scope).
- **Additive plan field, a deliberate deviation from the contract's `PartProcess` enum.** Rather
  than refactor the now-live M10 `process: Option<String>` into a `PartProcess` enum (which would
  touch every reader and risk regressing the freshly-shipped M10 + all CLI / core tests),
  M11 ADDS a parallel `plan: Option<Vec<String>>` field to `Value::Part` and `EmittedDeliverable`
  (`None` = no plan = the byte-for-byte unchanged single-process behavior). A plan's first step
  also populates `process`, so existing single-process readers see a sensible value.
- New IR: `Process::Plan { steps: Vec<String> }` alongside `Fabricated { target }` — a SINGLE
  step stays `Fabricated` so obligation-target string matching (`process.rs` / discharge) is
  untouched for existing programs; a genuine multi-step plan lowers to `Plan`.
- New type: `Type::ProcessPlan` (display "ProcessPlan"; self-assignable only, plus `Error`; not a
  user-namable annotation). `part.process =` now accepts `Target` OR `ProcessPlan`.
- New error codes: **E0520** (empty `route()`), **E0521** (a route step cannot be produced for
  the part's class), **D0520** (route indeterminate / undecomposable — soft fail).
- Example: `examples/multi_step_part.datum` — a `union` of a coaxial cylinder + a prismatic boss
  routed `route(turning, cnc_mill)` → a 2-step MANUFACTURABLE routing.

**Spec-gap cleanup — `--strict` exit code (M13)**
- **`--strict` exit code for INDETERMINATE obligations (CLI).** `datum build`/`datum verify` now
  accept `--strict`: an INDETERMINATE obligation result (the build succeeded but a measurement was
  unavailable / near-boundary) escalates to exit `2` — a **distinct** code from a hard-FAIL's exit
  `1`, so CI can tell "unmeasured" from "violated". Default behavior is **unchanged**: a hard FAIL
  is exit `1`; an indeterminate is a soft fail at exit `0` (the export still succeeded). A clear
  note is printed when `--strict` escalates. New example `examples/near_boundary_clearance.datum`
  (a tangent gear pair vs a sub-band threshold) reproduces a deterministic indeterminate.

### Fixed

**Spec-gap cleanup (M13)**
- **`bore_hole` cutter-height fallback (E0540).** `lower_bore_hole` previously did
  `blank_height(blank).unwrap_or(0.0)`, which silently produced a ~2mm cutter (a shallow pocket,
  not a through-bore) when the blank had no directly-readable height (e.g. a revolve / loft / union
  blank). It now falls back to the blank's symbolic bounding-box **Z-extent** (the kernel-agnostic
  `shape_aabb`, which covers cylinder/extrude/revolve/bore_hole/gear/union/loft/pocket); only when
  even that is unavailable does it emit a localized **E0540** rather than drill a silently-shallow
  hole.
- **Emit export control (emit/-o, M13).** `build -o` now exports the **FIRST emit's** shape (the
  documented default deliverable) via the new `geom::lower_root`, using `EmittedDeliverable::shape`
  recorded in M10 — falling back to the `assembly_root` heuristic (last un-consumed shape) only
  when no emit shape is recorded (a pure purchased part). This fixes exporting the WRONG artifact
  when a program has multiple emits or a trailing un-consumed shape.
- **`-o` extension validation (E0560).** An unknown `-o` extension (anything other than
  `.stl` / `.step` / `.stp`, or a missing extension) is now a clean **usage error** (exit `2`,
  E0560) caught BEFORE building — never a confusing kernel error after a full build, and no file is
  written.

### Security

**Spec-gap cleanup (M13)**
- **Import path-traversal hardening (E0550).** The module loader now rejects an `import` whose
  resolved path escapes the project root: an **absolute** path, or a `../../…` escape that climbs
  above the entry module's directory, is a localized **E0550** error (rejected before any I/O).
  The root is the parent of the entry module's directory, so legitimate **sibling** (`../lib`) and
  subdirectory imports — the established module model — keep working.

## [0.2.0.0] - 2026-06-05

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
- **Adversarial-review fixes (cross-function / cd-override / gear chains).** A multi-lens
  review of the three features above surfaced (and these fix) five real defects:
  - *Dimension-blind center distance.* `connect(a, b, <3rd>)` accepted ANY scalar and used
    its base magnitude as millimetres, so `connect(a, b, 30deg)` silently placed the gears at
    0.5236 mm (the radian value). The 3rd argument is now required to be a **Length** (rejected
    at type-check; eval re-checks as defense-in-depth), and a non-positive center distance is
    rejected (**E0331**) — a negative value used to pass clearance against `|distance|`.
  - *Duplicate `provide` of one face.* Providing the same physical face twice created two
    interface entries with an identical `FaceRef`; since exposure/consumption are tracked by
    interface index, that produced a spurious-and-false `E0317` ambiguity AND (worse) left an
    internally-consumed interface silently EXPOSED. A face now carries at most one interface —
    a duplicate `provide` is rejected at the source (**E0332**), keeping the index⇔face map 1:1.
    The `E0317` message now counts open interfaces, not "members".
  - *Silently-tilted gear chain.* An even-tooth driven gear takes a half-tooth mesh phase that,
    mid-chain, tilts the closed-form layout off-axis. `build`/`verify` exported that bent train
    with no indication (only `datum assembly` hinted at it). They now emit a **W0420** warning
    naming the off-axis offset; the meshes remain interference-free (this is a pose, not a mesh,
    limitation — the real fix is to decouple the tooth phase from the layout transform).
  - *Example honesty.* `sub_assembly.datum`'s header claimed `datum assembly` exits 0; it exits
    1 because the lid, stacked coaxially over the bracket, obstructs the tool reaching the
    bracket's inner bolts (a correct accessibility finding). The header now documents this.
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
