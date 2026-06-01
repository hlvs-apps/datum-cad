# datum cad — autonomous night log

Autonomous build run started 2026-05-31 night, per the user's "run for the night" mandate.
Rules: get as far as possible without feedback; checkpoint-commit at uncertain forks; commit each
milestone locally when green (no push); log every non-obvious decision here.

Design doc of record: `~/.gstack/projects/hlvs-apps-datum-cad/henrisauer-hlvs-apps-cad-dsl-compiler-design-20260531-175421.md`

---

## M0 — compiler front-end + static rejection (zero-OCCT kill-test) ✅

**Status:** DONE, green, committed.

Built via a workflow (scaffold → 3 implement layers → verify → 4-lens adversarial review → fix).

**Result:** `cargo build/test/clippy/doc` all clean. 97 tests (89 unit + 8 integration). The kill-test passes:
- `examples/gear_pair.datum` → exit 0, compiles, the `clearance` obligation is **deferred** (not discharged) — proves obligation *generation*.
- `examples/bad_module.datum` → exit 1, **statically rejected** before any geometry: E0405 "gear meshes do not unify: module 2mm ≠ 3mm" (signature non-unification, mechanism 1), localized to `connect(mesh(g1), mesh(g2))`.
- `examples/bad_fit.datum` → exit 1, **statically rejected**: E0408 "no interference defined for H7/H7" (fit-class arithmetic, mechanism 2).
- `2.0mm + 20deg` → dimension error; changing `module` re-derives totally; garbage input → diagnostics, never a panic.

**Stack:** logos (lexer) + chumsky (parser) + ariadne (diagnostics) + clap (CLI). Quantities are f64 + a `Dimension` enum (no `uom`). Fuel-limited evaluator (bounded `MAX_EXPR_DEPTH`) for the untrusted-AI-code sandbox property.

**Review:** 19 findings, 0 critical/high. Fix stage applied 13 (out-of-range literals now rejected as E0004; duplicate fn params rejected; non-Unit fn missing `return` rejected; `pitch_diameter` recursion → worklist+visited so a future cyclic IR can't stack-overflow; de-duplicated `is_fit_class`/`split_unit`/`trim` into single sources of truth; doc-rot removed). Skipped 2 (duplicate-`provide`-on-same-face and forward-param-ref-phase) as low-value/regression-risk — see workflow result.

**Conscious M0 scope reductions (flagged, not bugs):**
- Datum well-formedness = construction-history graph check (no dangling refs, acyclic). Full GD&T 3-2-1 / six-DOF analysis deferred — the M0 grammar has no datum-frame declaration syntax yet.
- Fit-class arithmetic uses a single hard-coded ISO 286 size band (6..10mm); nominal diameter feeds mechanism-1 unification only. The qualitative class + H7/H7 rejection (the only verdicts M0 asserts) are band-independent for these grades. Size-correct fits = M1+.

---

## M1 — OpenCascade + STL/STEP export (the basis) ✅

**Status:** DONE, green, committed.

**Built hands-on** (not via workflow): the M1 workflow aborted early on a schema flake and the cxx/OCCT FFI build needs tight compiler-driven iteration, so I drove it directly. The Backend stage's `geom.rs` (GeometryBackend trait + StubBackend + IR lowering, 856 lines) was salvaged from the failed run — it was good, just never wired into `lib.rs`.

**Deliverable achieved:** real CAD exported from the datum language.
- `artifacts/bushing.stl` (232 triangles) + `bushing.step` (202 entities) — a clean parametric tube
- `artifacts/gear_pair.stl` (596 triangles) + `gear_pair.step` (430 entities) — two gears placed at the derived center distance (compound assembly)
- All valid: STL begins `solid` with facets; STEP has `ISO-10303-21` + b-rep entities.

**Architecture decisions (logged):**
- **Hand-rolled `cxx` wrapper** against Homebrew **OCCT 7.9.3** (`/usr/local/opt/opencascade`) — NOT the `opencascade` crate (it vendors+builds its own OCCT). New crate `crates/datum-occt` (C++ shim `shim.{h,cpp}` + `build.rs` + cxx bridge + `OcctBackend`).
- **OCCT 7.9 toolkit rename caught:** STEP/STL libs are `TKDESTEP`/`TKDESTL` (7.8+ "DE" modularization), not `TKSTEP`/`TKSTL`.
- **`GeometryBackend` trait lives in `datum-core`** (zero OCCT dep). `datum-occt` is pulled in by `datum-cli` behind a **default `occt` feature**; `cargo build -p datum-core` and `datum-cli --no-default-features` both build with NO OCCT (portability + fast CI). Confirmed.
- **Arena-index handles** (`Handle(usize)`) so no kernel pointer crosses the FFI.
- **FFI safety:** every shim fn validates dims (reject ≤0) and catches `Standard_Failure`, rethrowing `std::runtime_error` → cxx `Err`. Negative/zero dims and out-of-range handles are tested to error, not crash.
- **`union` lowers to a compound** (not boolean fuse) — tangent gear blanks fuse fragilely; a compound exports cleanly. `bore_hole` → `cut` with a through-cutter. `g2` translated by derived center_distance.
- Silenced OCCT's console messenger so CLI stdout stays clean/parseable.
- `CompileResult` now carries the evaluated `Design` IR so the CLI can lower it.

**Verification:** 113 tests pass (datum-core 96 + integration 8, datum-occt 4 unit + 2 export, datum-cli 3). `cargo build/test/clippy -D warnings` clean; `datum-core` + CLI build without OCCT. Determinism caveat respected — tests assert STL/STEP *structure*, never bytes.

**Note:** M1 built directly rather than by workflow. Per user instruction, M2+ return to workflow coordination.
