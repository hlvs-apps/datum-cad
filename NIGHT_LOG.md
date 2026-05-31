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
