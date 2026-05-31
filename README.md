# datum cad

**A compiler-style CAD DSL.** Geometry is described as deterministic source code
in a small, C/Rust-flavored language. A real compiler front end **parses,
type-checks composition, and statically *rejects* malformed designs with
localized errors** — the way `rustc` rejects code that won't compile — before any
geometry is built.

This repository is **Milestone 0 (M0): the zero-OCCT kill-test.** It is a
complete, honest compiler front end with **geometry stubbed** (no OpenCascade).
The thesis it proves: *invalid composition can be rejected statically, and
parametric re-derivation is total* — change one number and the whole assembly
re-derives, deterministically, with no dangling references and no silent
breakage. Milestone 1 wires the OCCT kernel behind the same IR and discharges the
deferred obligations against real geometry.

> **Geometry is stubbed in M0.** `cylinder`, `bore_hole`, and `union` return
> *symbolic* shapes — nodes in a build graph, not b-reps. The measurement
> accessors (`center_distance`, `mesh`) read the *parametric* IR. There is **zero
> OpenCascade**, so the whole type checker installs and runs with no kernel
> setup. Milestone 1 replaces the stubs with a real OCCT backend.

---

## Quick start

```sh
# Compile the reference gear pair (accepts; reports the deferred obligation):
cargo run -p datum-cli -- check examples/gear_pair.datum

# Two gears with mismatched modules: rejected by signature non-unification:
cargo run -p datum-cli -- check examples/bad_module.datum

# An H7/H7 press fit: rejected by ISO fit-class arithmetic:
cargo run -p datum-cli -- check examples/bad_fit.datum
```

Expected output for the reference program:

```
OK: gear_pair compiled; 1 obligation deferred to post-build
```

The two `bad_*` examples are **rejected** with a localized, caret-annotated
diagnostic (rendered with [ariadne](https://crates.io/crates/ariadne)) and exit
code `1`.

### The CLI (`datum`)

| Command                    | What it does                                                                 |
| -------------------------- | --------------------------------------------------------------------------- |
| `datum check <FILE>`       | Run the full M0 pipeline and report. Exit `0` if accepted, `1` if rejected. |
| `datum build <FILE>`       | Identical to `check` in M0 (no export yet; Milestone 1 wires OCCT).         |
| `datum lex <FILE>`         | Print the token stream (front-end debugging).                               |

Exit codes: `0` accepted, `1` rejected (hard errors), `2` usage / I/O error
(e.g. file not found). **Malformed input is always reported as diagnostics —
never a panic.**

---

## The language (M0)

The entire language is a tiny, fixed set of constructs. Geometry builders and
measurement accessors are *library functions over the IR*, not language
constructs — so the kernel can grow without touching the grammar or type checker.

**Language constructs (keywords):** `param`, `target`, `struct`, `fn`, `let`,
`return`, plus the built-in contract forms `require(...)`, `ensure(...)`,
`obligation(...)`, `provide(...)`, `connect(...)`.

**Types & literals:** `name: Type` annotations; unit-suffixed numeric literals
(`2.0mm`, `6.0mm`, `20deg`); bare integers for `Count` (`17`). Base dimensions
are `Length` (mm), `Angle` (rad/deg), and `Count`.

**Operators:** `+ - * /` and comparisons `>= > <= < ==`. Calls `foo(a, b)`,
field access `body.inner`, struct literals `Name { field: expr, ... }`.

The reference program (`examples/gear_pair.datum`):

```rust
param module: Length = 2.0mm;
param z1: Count = 17;
param z2: Count = 31;
param pa: Angle = 20deg;

target fdm = FDM { min_wall: 1.2mm, max_overhang: 45deg };

struct Bore     { d: Length, fit: FitClass }          // typed interface signatures
struct GearMesh { module: Length, pa: Angle, teeth: Count }

fn gear(module: Length, teeth: Count, pa: Angle, bore: Length) -> Solid {
    require(teeth >= 8);                                // static
    let pitch_d: Length = module * teeth;              // units checked
    require(bore < pitch_d - 4.0*module);              // static hub-wall sanity

    let axis: Axis = datum_z();                         // named reference, survives changes
    let blank = cylinder(pitch_d, 6.0mm, axis);
    let body  = bore_hole(blank, bore, axis);

    provide(body.inner, Bore { d: bore, fit: H7 });
    provide(body.axis,  GearMesh { module: module, pa: pa, teeth: teeth });
    return body;
}

fn gear_pair() -> Solid {
    let g1 = gear(module, z1, pa, 8.0mm);
    let g2 = gear(module, z2, pa, 8.0mm);

    connect(mesh(g1), mesh(g2));                        // type-checks iff module & pa unify
    ensure(center_distance(g1, g2) == module*(z1+z2)/2);   // approx_eq, not exact float

    obligation(clearance(g1, g2) >= 0.2mm, fdm);        // deferred to post-build
    return union(g1, g2);
}
```

---

## What the compiler checks

The pipeline is a multi-phase compiler with an **honest static/dynamic
boundary** — it makes invalid *composition* unrepresentable, and records
geometry-dependent properties as **deferred obligations** rather than pretending
to prove them.

```
source ─▶ lex ─▶ parse ─▶ typeck ─▶ evaluate (→ IR) ─▶ static checks
```

1. **Dimensional consistency** (units first). `Length * Count -> Length`;
   `Length + Angle` (i.e. `2.0mm + 20deg`) is a **dimension error**, localized to
   the operation.

2. **Fuel-limited total evaluation.** Params are compile-time constants; the
   evaluator fully reduces the design into a normalized IR (parts, features,
   interfaces, obligations). Evaluation is deterministic and **bounded by a step
   budget and a nesting-depth limit** — a runaway never loops or overflows; it is
   a compile error. This is the untrusted-AI-code sandbox property.

3. **`require(expr)`** — statically evaluated from params/constants; a false
   requirement is rejected, localized to the predicate.

4. **`connect(a, b)` — signature unification (mechanism 1).** Two `GearMesh`
   interfaces unify only if **module *and* pressure angle are equal** (teeth may
   differ — that is the gear ratio). A press fit pairs a `Bore` with a `Shaft` and
   unifies on compatible nominal diameter. A mismatch is rejected, localized to
   the `connect`.

5. **Fit-class arithmetic (mechanism 2) — separate from unification.** A
   bore/shaft pairing consults an ISO fit table: `H7/g6` (clearance), `H7/p6` and
   `H7/s6` (interference) are valid; **`H7/H7` is rejected** — *"no interference
   defined for H7/H7"* — because the tables define no fit for two holes.

6. **`ensure(expr)`** — if both sides are compile-time-known dimensioned values,
   checked statically with `approx_eq` (a tolerance band, **never exact float
   `==`**). `center_distance` of a mesh is *derived*, so
   `ensure(center_distance == module*(z1+z2)/2)` passes statically.

7. **`obligation(pred, target)`** — needs real geometry (e.g.
   `clearance(g1, g2) >= 0.2mm`), so M0 **cannot** evaluate it. It is **recorded
   as a deferred obligation** and reported ("*N obligation(s) deferred to
   post-build*"). This is the obligation-generation half of the coverage
   guarantee — nothing falls through silently. Milestone 2 discharges these
   against built geometry.

Every error is a `Diagnostic` carrying a source span, rendered with carets under
the offending construct. Determinism is enforced: no `HashMap` in any output
path; diagnostics render in source order.

---

## Workspace layout

```
crates/datum-core/    library: the whole compiler (zero kernel dep)
  src/
    token.rs lexer.rs        logos lexer → tokens
    ast.rs parser.rs         chumsky parser → AST
    units.rs types.rs        dimensions (f64 + Dimension enum) and the type lattice
    typeck.rs                dimensioned type checker (units first)
    ir.rs eval.rs            fuel-limited evaluator → normalized design IR
    geom_stub.rs             symbolic geometry builders / measurement accessors
    fit.rs                   ISO fit-class arithmetic (mechanism 2)
    check.rs                 static composition checks (unification, obligations)
    diag.rs                  Diagnostic + ariadne rendering
    pipeline.rs              the end-to-end driver
  tests/integration.rs       end-to-end tests over the example programs
crates/datum-cli/     binary `datum`: the CLI driver
examples/             gear_pair.datum, bad_module.datum, bad_fit.datum
```

Built with **logos** (lexing), **chumsky** (parsing), **ariadne** (diagnostics),
and **clap** (CLI). Physical quantities are `f64` + a `Dimension` enum (no `uom`).

---

## Building and testing

```sh
cargo build                 # builds the workspace (no OCCT, no kernel setup)
cargo test                  # unit tests + end-to-end integration tests
cargo clippy --all-targets  # lints clean
```

---

## Roadmap

- **M0 (this milestone)** — zero-OCCT front end: parse, type-check composition,
  reject malformed designs, generate deferred obligations, total re-derivation.
- **M1** — wire OpenCascade behind a `GeometryBackend` trait; lower the IR to real
  b-reps; export STL/STEP.
- **M2** — discharge the deferred obligations against built geometry (clearance,
  interference, min wall, draft), localized back to source spans.
- **M3+** — a builder standard library, norm-referenced standard parts, assembly
  & assemblability checks, optimizers.

License: MIT OR Apache-2.0.
