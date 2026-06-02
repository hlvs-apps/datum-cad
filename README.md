# datum cad

**A compiler-style CAD DSL.** Geometry is described as deterministic source code
in a small, C/Rust-flavored language. A real compiler front end **parses,
type-checks composition, and statically *rejects* malformed designs with
localized errors** — the way `rustc` rejects code that won't compile — before any
geometry is built.

This repository contains the **complete M0→M6 pipeline**:

| Milestone | What it delivers |
|-----------|-----------------|
| **M0** | Compiler front-end: lex → parse → typeck → fuel-limited eval → IR → **static rejection** of malformed composition before any geometry |
| **M1** | OpenCASCADE backend + **STL/STEP export** — `datum build -o part.stl` |
| **M2** | Obligation discharge against real geometry (clearance, interference) with Pass/Fail/**Indeterminate** lattice |
| **M3** | ISO/DIN norm std-lib: cap screws, hex nuts, ball bearings, bushings — purchased parts with mounting interfaces |
| **M4** | Assembly: connector-derived positioning, no-loose-parts DOF check, collision, assembly instructions |
| **M4-checks** | Human assemblability: fastener tool-accessibility + collision-free insertion-order |
| **M5** | Optimizers: constraint-driven parameter + material selection, using obligation-discharge as the feasibility oracle |
| **M6** | Language v2: `fn main()` entry point, Go-style modules, `pub` visibility, per-part `process` |

Real artifacts: `artifacts/bushing.stl`, `artifacts/gear_pair.step`

---

## Quick start

```sh
# Build a gear pair and export STEP + STL:
cargo run -p datum-cli -- build examples/gear_pair/main.datum

# Build a bolted assembly and generate assembly instructions:
cargo run -p datum-cli -- build examples/bolted_assembly/main.datum

# Rejected: mismatched gear modules:
cargo run -p datum-cli -- check examples/bad_module.datum

# Rejected: H7/H7 fit class (two holes):
cargo run -p datum-cli -- check examples/bad_fit.datum

# Run all tests:
cargo test
```

### The CLI (`datum`)

| Command                    | What it does                                                                 |
| -------------------------- | --------------------------------------------------------------------------- |
| `datum check <FILE>`       | Parse, type-check, discharge obligations. Exit `0` accepted, `1` rejected.  |
| `datum build <FILE> [-o <out>]` | Full pipeline: compile + OCCT build + STL/STEP export.               |
| `datum lex <FILE>`         | Print the token stream (front-end debugging).                               |

Exit codes: `0` accepted, `1` rejected (hard errors), `2` usage / I/O error.

---

## The language (v2)

A complete surface-language reference is in [`LANGUAGE.md`](LANGUAGE.md). The short version:

```rust
// examples/gear_pair/main.datum
import "gears";

fn main() {
    process fdm;                              // default process for all parts
    let pair = gears::gear_pair(
        module: 2.0mm, z1: 17, z2: 31, pa: 20deg
    );
    emit pair;
}
```

```rust
// examples/gear_pair/gears.datum
pub fn gear_pair(module: Length, z1: Count, z2: Count, pa: Angle) -> Part {
    let g1 = gear(module, z1, pa, 8.0mm);
    let g2 = gear(module, z2, pa, 8.0mm);
    connect(mesh(g1), mesh(g2));
    obligation(clearance(g1, g2) >= 0.2mm);
    return assembly(g1, g2);
}
```

**Built-in checks the compiler runs:**

1. **Dimensional consistency** — `Length + Angle` is a type error, localized to the operation.
2. **Fuel-limited total evaluation** — the evaluator is bounded; a runaway is a compile error (not an infinite loop).
3. **`require(expr)`** — statically checked from compile-time constants.
4. **`connect(a, b)`** — interface signature unification: `GearMesh` pairs unify only if module and pressure angle match.
5. **Fit-class arithmetic** — ISO fit table lookup: `H7/g6` is valid; `H7/H7` is rejected.
6. **`obligation(pred)`** — deferred to post-build discharge against real OCCT geometry.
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
  tests/integration.rs       288 integration tests
crates/datum-cli/     binary `datum`: CLI driver
  tests/cli_build.rs         20 CLI pipeline tests
crates/datum-occt/    OpenCASCADE FFI (C++ shim + Rust bindings)
  tests/                     discharge, export, optimize, assembly tests
examples/             .datum example programs
artifacts/            built STL + STEP outputs committed for reference
```

---

## Building and testing

Requires OpenCASCADE 7.9+ installed (for the `datum-occt` crate).
`datum-core` builds with zero OCCT — the geometry kernel stays behind a trait.

```sh
cargo build --workspace
cargo test --workspace    # 364 tests
cargo clippy --all-targets -D warnings
```

---

## Open items

See [`TODOS.md`](TODOS.md) for known issues and planned improvements.

License: MIT OR Apache-2.0.
