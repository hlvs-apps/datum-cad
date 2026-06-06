# datum cad

**A compiler-style CAD DSL.** Geometry is described as deterministic source code
in a small, C/Rust-flavored language. A real compiler front end **parses,
type-checks composition, and statically *rejects* malformed designs with
localized errors** — the way `rustc` rejects code that won't compile — before any
geometry is built.

This repository contains the **complete M0→M13 pipeline**:

| Milestone | What it delivers |
|-----------|-----------------|
| **M0** | Compiler front-end: lex → parse → typeck → fuel-limited eval → IR → **static rejection** of malformed composition before any geometry |
| **M1** | OpenCASCADE backend + **STL/STEP export** — `datum build -o part.stl` |
| **M2** | Obligation discharge against real geometry (clearance, interference) with Pass/Fail/**Indeterminate** lattice |
| **M3** | ISO/DIN norm std-lib: cap screws, hex nuts, ball bearings — purchased parts with mounting interfaces |
| **M4** | Assembly: connector-derived positioning, no-loose-parts DOF check, collision, assembly instructions |
| **M4-checks** | Human assemblability: fastener tool-accessibility + collision-free insertion-order |
| **M5** | Optimizers: constraint-driven parameter + material selection, using obligation-discharge as the feasibility oracle |
| **M6** | Language v2: `fn main()` entry point, Go-style modules, `pub` visibility, per-part `process` |
| **M7** | Composite **`Part`** via `assembly(...)` — sub-parts joined by connectors, positions derived (no `union` for parts) |
| **M8** | **Real involute gears** — `spur_gear` / `helical_gear` extrude the involute tooth profile (teeth, not disks) |
| **M9** | **2D sketches → extrude / revolve / loft** — `sketch(start, line, arc, spline)` / `circle` profiles swept into solids |
| **M10** | **Static manufacturability by process** — `datum manufacture` classifies each part (Axisymmetric / Prismatic / Freeform) and reports Manufacturable / Not / **Indeterminate** per turning / cnc_mill / casting / fdm / sla — kernel-free, never a fabricated PASS |
| **M11** | **Multi-step manufacturing (process plans)** — `part.process = route(turning, cnc_mill);` declares an ordered routing; `datum manufacture` decomposes the part's top-level members and prints a numbered routing (which step makes which feature, what it clamps on). Undecomposable → **Indeterminate** (never rubber-stamped); a step that can't be produced → **E0521** |
| **M12** | **Packaging / insertion bevels** — `pocket` / `packaging` generate a 3D-printed cavity (the part's AABB + clearance) with a truncated-pyramid insertion lead-in bevel that guides the part in; reuses `box3`/`cut`/`loft` (no new FFI) |
| **M13** | **Hardening** — `--strict` exit code for Indeterminate obligations; `bore_hole` cutter-height bbox fallback; `import` path-traversal guard; `emit`/`-o` export selects the first deliverable and validates the extension |

Real artifacts: `artifacts/bushing.stl`, `artifacts/gear_pair.step`,
`artifacts/sketch_extrude_bracket.stl`, `artifacts/turned_profile.step`,
`artifacts/lofted_transition.stl`, `artifacts/packaging_pocket.stl`

---

## Quick start

```sh
# Build a clean parametric solid and export STL (add .step for STEP):
cargo run -p datum-cli -- build examples/bushing.datum -o /tmp/bushing.stl

# Build a meshing pair of REAL involute gears (a directory module) and export it:
cargo run -p datum-cli -- build examples/gear_pair -o /tmp/gear_pair.stl

# Build a helical gear (involute teeth cut along a helix):
cargo run -p datum-cli -- build examples/helical_gear.datum -o /tmp/helical.stl

# Build a 2D sketch extruded into a 3D bracket (exact arcs/splines in the b-rep):
cargo run -p datum-cli -- build examples/sketch_extrude_bracket.datum -o /tmp/bracket.stl

# Revolve an off-axis profile into a turned bushing (exact CYLINDRICAL_SURFACE in STEP):
cargo run -p datum-cli -- build examples/turned_profile.datum -o /tmp/turned.step

# Loft a round-to-round reducer through two circular sections:
cargo run -p datum-cli -- build examples/lofted_transition.datum -o /tmp/reducer.stl

# Statically check manufacturability by process (kernel-free; no OCCT needed):
cargo run -p datum-cli -- manufacture examples/turned_profile.datum   # MANUFACTURABLE (turning)
cargo run -p datum-cli -- manufacture examples/not_millable.datum     # NOT MANUFACTURABLE (E0503 + fix)

# Multi-step routing: turn the body, then mill the boss (a 2-step numbered routing):
cargo run -p datum-cli -- manufacture examples/multi_step_part.datum  # route(turning -> cnc_mill), OK

# Generate 3D-printed packaging (an insertion pocket with a lead-in bevel) for a part:
cargo run -p datum-cli -- build examples/packaging_pocket.datum -o /tmp/m12_pkg.stl

# Generate assembly instructions for a bolted assembly:
cargo run -p datum-cli -- assembly examples/bolted_assembly

# Rejected at compile time: mismatched gear modules / H7/H7 fit class (two holes):
cargo run -p datum-cli -- check examples/bad_module.datum
cargo run -p datum-cli -- check examples/bad_fit.datum

# Run all tests:
cargo test
```

> A **module is a directory** of `.datum` files that share one scope (the Go
> package model). You may pass either the directory (`examples/gear_pair`) or its
> entry file (`examples/gear_pair/main.datum`) — both load the whole module, so
> sibling files see each other with no `import`. Single-file examples
> (`examples/bushing.datum`) are self-contained modules passed as the file.

### The CLI (`datum`)

Each command takes a `.datum` FILE or a module DIRECTORY (`<PATH>`).

| Command                          | What it does                                                                          |
| -------------------------------- | ------------------------------------------------------------------------------------- |
| `datum check <PATH>`             | Parse, type-check, and discharge obligations. Exit `0` accepted, `1` rejected.        |
| `datum build <PATH> [-o <out>]`  | Full pipeline: compile + OCCT build + obligation discharge. Exports the FIRST emit (the default deliverable) only with `-o` (`.stl`/`.step`/`.stp`); with no `-o` it behaves like `check`. `--strict` escalates any INDETERMINATE obligation to exit `2`. |
| `datum verify <PATH>`            | Compile and discharge obligations against built geometry (no export). Nonzero if any obligation hard-FAILs. Also prints a non-fatal manufacturability block (`--fail-on-unmanufacturable` to gate). `--strict` escalates any INDETERMINATE obligation to exit `2`. |
| `datum manufacture <PATH>`       | Static manufacturability by process (kernel-free): classify each part + report Manufacturable / Not (with a fix) / Indeterminate. Nonzero iff any part is NOT MANUFACTURABLE. |
| `datum assembly <PATH>`          | Solve the connector graph: assembly instructions, no-loose-parts, collision, and fastener tool-accessibility. Nonzero on a loose/colliding/obstructed part. |
| `datum optimize <PATH> ...`      | Choose a design parameter (`--var`/`--range`/`--minimize`/`--maximize`) or a material (`--material <g>`) from declared constraints. |
| `datum lex <PATH>`               | Print the token stream (front-end debugging).                                         |

Exit codes:

| Code | Meaning |
| ---- | ------- |
| `0`  | Accepted. (An INDETERMINATE obligation is a SOFT fail: reported loudly, but still `0` by default — the export succeeded, nothing confidently violated.) |
| `1`  | Rejected (hard errors), OR an obligation HARD-fails, OR a loose / colliding / obstructed assembly. |
| `2`  | A usage / I/O error (file not found; an unknown `-o` extension — must be `.stl` / `.step` / `.stp`, E0560), OR — with `build`/`verify` `--strict` — an INDETERMINATE obligation (a DISTINCT code from the hard-fail `1`, so CI can tell "unmeasured" from "violated"). |

---

## The language (v2)

A complete surface-language reference is in [`LANGUAGE.md`](LANGUAGE.md). The short version:

```rust
// examples/gear_pair/main.datum — the entry file of a directory module.
fn main() {
    process fdm;                              // default process for all parts
    emit gear_pair(module: 2.0mm, z1: 17, z2: 31, pa: 20deg);
}
```

```rust
// examples/gear_pair/gears.datum — a SIBLING file in the same module.
// No import: files in one directory share scope (the Go package model).
pub fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Part {
    let g1 = gear(module, z1, pa, 8.0mm);
    let g2 = gear(module, z2, pa, 8.0mm);
    connect(mesh(g1), mesh(g2));              // type-checks iff module & pressure angle unify;
                                              // also DERIVES g2's position from the mesh
    obligation(clearance(g1, g2) >= 0.2mm, fdm);   // discharged post-build (2 args: pred, process)
    return assembly(g1, g2);                  // a composite Part — placed sub-parts, not a fused Solid
}
```

> A **`Part`** is either a single solid (with an optional fabrication `process`) or a
> *composition of sub-parts joined by connectors*, built with **`assembly(...)`**.
> Sub-part positions are **derived from the connector graph** (`connect`, `bolt`,
> `mesh`, …) — never absolute coordinates. `union` is for fusing one solid; it is
> *not* how parts are assembled. Each part may set its own process
> (`part.process = cnc_mill;`); `datum assembly` prints the derived positions.

**Built-in checks the compiler runs:**

1. **Dimensional consistency** — `Length + Angle` is a type error, localized to the operation.
2. **Fuel-limited total evaluation** — the evaluator is bounded; a runaway is a compile error (not an infinite loop).
3. **`require(expr)`** — statically checked from compile-time constants.
4. **`connect(a, b[, distance])`** — interface signature unification: `GearMesh` pairs unify only if module and pressure angle match; the optional third argument overrides the nominal mesh centre distance.
5. **Fit-class arithmetic** — ISO fit table lookup: `H7/g6` is valid; `H7/H7` is rejected.
6. **`obligation(pred, process)`** — deferred to post-build discharge against real OCCT geometry.
7. **Assembly invariants** — no loose parts (DOF), no collisions, human-assemblable (tool access + insertion order).

---

## Workspace layout

```
crates/datum-core/    library: the whole compiler (no OCCT dependency)
  src/
    token.rs lexer.rs        logos lexer → tokens
    ast.rs parser.rs         chumsky parser → AST
    units.rs types.rs        dimensions (f64 + Dimension enum) and the type lattice
    typeck.rs                dimensioned type checker
    ir.rs eval.rs            fuel-limited evaluator → normalized design IR
    module.rs                Go-style module loader (import, pub visibility)
    geom.rs geom_stub.rs     geometry backend trait + OCCT stub
    gear.rs sketch.rs        involute-gear + 2D-sketch (line/arc/circle/spline) math
    manufacture.rs           static manufacturability classifier + process routing
    assembly.rs              connector-pair graph solver
    assembly_collision.rs    collision detection
    insertion.rs             insertion-order solver
    accessibility.rs         tool-accessibility checker
    discharge.rs             obligation discharge (Pass/Fail/Indeterminate)
    optimize.rs              parameter + material optimizer
    standard.rs norms.rs     ISO/DIN norm parts
    material.rs fit.rs       material library + fit-class arithmetic
    check.rs diag.rs         static checks + ariadne diagnostics
    pipeline.rs process.rs   end-to-end driver + process annotations
  (src/ unit tests)          415 unit tests across the modules above
  tests/integration.rs       28 end-to-end integration tests
crates/datum-cli/     binary `datum`: CLI driver
  tests/cli_build.rs         39 CLI pipeline tests
crates/datum-occt/    OpenCASCADE FFI (C++ shim + Rust bindings)
  tests/                     discharge, export, optimize, assembly, packaging tests
examples/             .datum example programs
artifacts/            built STL + STEP outputs committed for reference
```

---

## Building and testing

Requires OpenCASCADE 7.9+ installed (for the `datum-occt` crate).
`datum-core` builds with zero OCCT — the geometry kernel stays behind a trait.

```sh
cargo build --workspace
cargo test --workspace    # 534 tests
cargo clippy --all-targets -D warnings
```

---

## Open items

See [`TODOS.md`](TODOS.md) for known issues and planned improvements.

License: MIT OR Apache-2.0.
