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

---

## M2 — detail checkers / obligation discharge ✅

**Status:** DONE, green, committed. Built by workflow (Measure → Discharge → Verify → 3-lens review → Fix); I black-box verified + committed without reading the code.

**What it does:** closes the obligation coverage loop. M0 *generates* deferred obligations; M2 builds the geometry, MEASURES it, and DISCHARGES each against real OCCT geometry. Result lattice: `Pass | Fail | Indeterminate` (Indeterminate = soft-fail, reported distinctly; near-boundary / unsupported predicate / kernel error). Measurements: **clearance** = min solid distance (`BRepExtrema_DistShapeShape`); **interference** = boolean-common volume (`BRepAlgoAPI_Common` + `BRepGProp`). New `crates/datum-core/src/discharge.rs` (kernel-agnostic, generic over the backend; no OCCT dep). CLI: `datum verify` (discharge only) and `datum build` (export + discharge; hard-FAIL flips exit code, export still written; `--no-check-obligations` to skip).

**Demo (instructive):** `spaced_gears.datum` → clearance PASS; `gear_pair.datum` (tangent blanks) → clearance ~0 → hard FAIL, never a silent pass; `interference_demo.datum` (overlapping blanks) → interference FAIL. 152 tests; build/test/clippy -D warnings clean; datum-core builds with no OCCT.

**Review: 11 findings, 3 critical/high — ALL FIXED by the Fix stage (verified):**
- CRITICAL: NaN/Inf translate offset → SIGSEGV across the FFI (OS fault inside OCCT, bypasses C++/cxx exception handling). Fixed: `std::isfinite` validation at the shim boundary (translate, cylinder, box3, deflection) — input validation, not catch, since OCCT faults bypass exceptions.
- CRITICAL: `+Infinity` diameter passed the `> 0.0` guard → `common_volume` hung forever. Fixed by the same finiteness guards.
- HIGH: `Quantity::checked_mul` returned `Ok(inf)` on overflow → non-finite Length could reach the backend. Fixed: all unit arithmetic routes through a `finite()` helper that rejects non-finite results, upholding the IR's finite invariant.
- Reviewer scratch file `zz_ffi_probe.rs` removed.

**Known minor refinement (logged, not a blocker):** a sub-epsilon POSITIVE interference sliver from kernel noise on a tangent (not truly overlapping) pair can hard-FAIL `interference <= 0` instead of resolving Indeterminate. Direction is conservative/safe (never a silent pass — no false confidence), but it's a determinism-in-the-fail-direction wart; route 0 < measured <= eps to Indeterminate later. Also a cosmetic: tangent FAIL detail prints femtometre float-noise instead of a clean `0mm`.

---

## M3 — standard library seed: ISO/DIN norm parts ✅

**Status:** DONE, green, committed. Built by workflow; black-box verified (incl. norm-value spot checks) + committed.

**What it adds:** norm-referenced PURCHASED parts. A standard part carries a norm designation, **mounting interfaces (PROVIDES + REQUIRES the mate's complement geometry)**, and only a **simplified envelope** (for collision/accessibility), and is marked **purchased / no fabrication process** — exactly the user's "a buyable part needs only mounting instructions + mounting possibility, no fabrication."
- `crates/datum-core/src/norms.rs`: source-cited data tables — ISO 262/261 coarse thread pitch (M3–M12), ISO 4762 socket-head cap screws (head dia/height/key + Renard preferred lengths), ISO 4032 hex nuts (across-flats + thickness), deep-groove ball bearings (623/625/608/6000/6200/6201, d×D×B).
- `crates/datum-core/src/standard.rs`: standard-part factories (`cap_screw`, `hex_nut`, `ball_bearing`) producing the model with mounting interfaces. Cap-screw clearance hole = `Bore H12`; bearing seats = press fits; **nut thread engagement = a `ThreadEngagement` signature** (NOT a press-fit FitSymbol — fixed in review so a future M4 fit pass can't mis-apply ISO 286 to an ISO 965 thread class).
- Envelope lowering via the existing `GeometryBackend` (screw = head+shank cylinders; nut = hex/conservative; bearing = outer−bore over width). Minimal language builders wired into eval/typeck.
- examples: `cap_screw.datum`, `ball_bearing.datum`, `bolted_plate.datum`.

**Forward-compat (deliberate):** the durable norm DATA + standard-part MODEL live in Rust (survive the coming v2 surface rewrite); the full datum-source std-lib is DEFERRED to post-v2 (current language lacks loops/arrays and the syntax changes). Standard parts model as connectors → feed M4.

**Review: 6 findings, 0 critical/high (all low).** Norm-data lens found NO wrong dimensions. Fixed: nut thread-engagement re-modeled as `ThreadEngagement`. Known-minor (logged, deferred): a *standalone* purchased part can't be exported via `datum build -o` yet (its envelope is lowerable but the CLI export only walks the made-part shape graph; M4 will consume envelopes for collision anyway — or add an envelope-export fallback later); some ir.rs test fixtures hand-roll instead of calling the factories. ~202 tests; build/test/clippy -D warnings clean; datum-core builds with no OCCT.

---

## M4 — assembly: connector-derived positioning + no-loose-parts + collision + instructions ✅

**Status:** DONE, green, committed. The M4 *workflow* under-delivered (free-text impl stages "succeeded" without doing the heavy work; the parallel reviewers all schema-flaked → no review). Per the user's "go on with subagents like last time the infra stopped," I finished it with **direct subagents**: a completion subagent built the core, then 3 parallel review subagents did the adversarial pass the workflow missed, then a fix subagent applied the findings. Black-box verified + committed.

**What it adds (the user's assembly requirements):**
- `crates/datum-core/src/assembly.rs` (kernel-agnostic): `Transform` (rigid 3×3 rot + translation), `build_graph`, and **`solve`** — the **connector-derived positioning solver**: ground = identity, every other part DERIVED by BFS propagation, closed-form per connector kind (gear-mesh center distance; bolted/face-mate flush +Z stack; coaxial seat). **Replaces the M1 `+X` placeholder** in `geom::lower_union` (which now applies solved transforms). `loose_parts` = the **no-loose-parts DOF check** (per-connector removed-DOF union minus declared intentional freedoms; no-ground-path ⇒ loose). `instructions` = deterministic topological assembly steps naming connector kinds + ISO fasteners.
- `crates/datum-core/src/assembly_collision.rs`: pairwise `common_volume` in solved positions, Pass/Fail/Indeterminate (reuses M2 discipline).
- CLI: `datum assembly <FILE>` (prints instructions + loose/collision verdicts; nonzero on a loose part or collision).
- examples: `bolted_assembly` (constrained, exit 0), `loose_bracket` (loose, exit 1), `colliding_gears` (901 mm³ collision, exit 1).

**Adversarial review (3 direct subagents): robustness PASSED clean** (no crash/panic/FFI fault producible; NaN/Inf defended at 3 layers; deterministic; kernel-agnostic; no M0–M3 regression). Two real findings, **both fixed + tested:**
- **CRITICAL — loose-part FALSE-PASS:** the anti-spin (Rz) credit fired on a raw `edge_count >= 2` without checking the mates were at distinct locations → two collinear bolts on the same interface reported a still-spinning part as constrained. Fixed: credit Rz only with ≥2 **spatially-distinct interface sites** (conservative — over-flags rather than ever false-passes). `bolted_assembly` (distinct `.inner`/`.left`) still passes; collinear bolts now flagged loose.
- **HIGH — gear-chain mis-placement:** gear-mesh placement encoded only distance along +X, so 3+ gear trains stacked collinearly/wrong. Fixed: a part with ≥2 incident gear-mesh edges is now **rejected with a localized E0420** ("needs an explicit mesh bearing angle, not yet modeled") instead of silently mis-placed. Single pairs unaffected.
- MEDIUM (fixed): face-mate now offsets by from-part height (faces flush, not coincident); coaxial seat overlap excluded from false collision while a real gear overlap still FAILs. LOW: stale `+X` docs synced.

**243 tests (datum-core 186); build/test/clippy -D warnings clean; datum-core builds with no OCCT.** Positioning is connector-derived and re-derives on parameter change (the "assembly that can't break" thesis). Known scope limit (documented): closed-form placements are exact for single-pair / origin-authored parts; 3+ gear trains and general coaxial seat depth need IR-carried angles/datums (rejected-not-faked for now).

---

## M4-checks — human assemblability (tool accessibility + insertion order) ✅

**Status:** DONE, green, committed. Built by a **free-text workflow** (no schema anywhere → the reviewer-flake/abort failure mode that killed the M4 workflow is gone; all 3 free-text reviewers returned). Black-box verified + committed.

**What it adds (the user's "verify human assemblability" requirement):**
- `crates/datum-core/src/accessibility.rs` (kernel-agnostic): for each fastener, build a conservative tool-clearance cylinder (≥ screw head diameter) swept along the fastener axis outward, and measure `common_volume` vs every other part in its SOLVED position. Positive ⇒ **OBSTRUCTED** (names the blocking part); else **REACHABLE**. Pass/Fail/Indeterminate (stub ⇒ Indeterminate, no false pass).
- `crates/datum-core/src/insertion.rs`: greedy **collision-free insertion-order** check — sample each part's envelope along its insertion axis from retracted to seated, check `common_volume` vs already-placed; place a clear one, repeat; report the order or the blocked parts. Deterministic. Engineering approximation (straight-axis, sampled), documented.
- `datum assembly` now also prints per-fastener REACHABLE/OBSTRUCTED and the insertion order; exits nonzero on an obstruction or no-order (alongside loose/collision).
- example `blocked_screw.datum`: a part blocks two screw heads ⇒ OBSTRUCTED (758 mm³ in the tool clearance) ⇒ exit 1, while the other two screws are REACHABLE and an insertion order still exists.

**Verified:** `bolted_assembly` ⇒ 2 reachable + order exists, exit 0; `blocked_screw` ⇒ 2 obstructed, exit 1 (the dangerous "false-reachable" direction does NOT occur). **279 tests; build/test/clippy -D warnings clean; datum-core builds with no OCCT.** M0–M4 unbroken.

---

## M5 — optimizers (constraint-driven, discharge as the oracle) ✅

**Status:** DONE, green, committed. Free-text workflow + black-box verified.

**What it adds (the user's "choose materials/wall thickness from constraints + CAE feedback"):** a constraint-driven optimizer that uses the **M2 obligation-discharge engine as the feasibility oracle** (the geometric "simulation feedback"). CAE/FEA stays stubbed (per the doc).
- `pipeline::compile_with_overrides` — recompile with a top-level `param` overridden (the optimizer's recompile primitive; wrong-dim/missing-param override = clean error, deterministic via BTreeMap).
- `GeometryBackend::volume` (OCCT `BRepGProp`; stub ⇒ Err ⇒ mass Indeterminate, never fabricated) for the mass objective.
- `crates/datum-core/src/material.rs` — cited material table (PLA/ABS/Al-6061/steel densities + relative cost; MatWeb-cited).
- `crates/datum-core/src/optimize.rs` — 1-D constraint-driven search: vary a `param` over `[lo,hi]`, find the optimal value that is FEASIBLE (override compiles AND every obligation PASSes; INDETERMINATE treated conservatively as infeasible — never ship an uncertain-thin wall). Deterministic coarse-sample + bisection on the feasible-interval boundary. **Never returns an infeasible point.** Plus material selection (min-cost meeting a mass budget).
- CLI `datum optimize <FILE> --var <p> --range lo..hi --minimize|--maximize param|mass` and `--material <budget-g>`. No new language keywords (in-language `optimize` is a v2 concern).
- examples: `optimize_clearance.datum` (minimize `blank_under`; feasible iff ≥ 0.5mm) and `optimize_material.datum`.

**Verified — the dangerous direction holds:** minimize over `0.0..2.0` ⇒ optimum **0.5001mm [FEASIBLE]** (lands on the true boundary); an all-infeasible range `0.0..0.4` ⇒ "no feasible value found", refuses to return an infeasible point; material selection ⇒ ABS, 3.14 g ≤ 30 g budget, min cost. **322 tests; build/test/clippy -D warnings clean; datum-core builds with no OCCT.** M0–M4checks unbroken.

---

## Night chain COMPLETE

The full pipeline the user laid out is built, committed, and green: **prompt → strict DSL → compile/type-check/static-reject → OCCT geometry → STL/STEP export → detail checkers (obligation discharge) → ISO/DIN norm std-lib → assembly (connector-derived positioning, no-loose-parts) → human assemblability (tool accessibility + insertion order) → constraint-driven optimization.** 322 tests, clippy -D warnings clean, `datum-core` builds with zero OCCT. Each milestone adversarially reviewed; every dangerous direction (false-pass of a failing obligation, a loose part, an obstructed fastener, a non-assemblable design, an infeasible optimum) is guarded.

**The v2 language redesign followed (M6 below).** See `~/.claude/.../memory/language-v2-redesign.md` for the confirmed decisions.

---

## M6 — language v2 (breaking front-end redesign) ✅

**Status:** DONE, green, committed. Built by a free-text workflow; it "failed" its gate on a single clippy `ptr_arg` lint (`&PathBuf`→`&Path` in `run_build`/`read_source`/`run_lex`) — I fixed that one lint by hand; the rest of the breaking rewrite had landed correctly. Black-box verified.

**Confirmed syntax (user chose):** `pub` visibility (Rust-like, private by default); `::` module access; **per-part process is a settable field** `part.process = cnc_mill;` (null → main's default — because a fn can return a *list* of parts, and a part can contain sub-parts with different processes); function args with **default values** + named-or-positional calls.

**What changed (surface + entrypoint + modules only — lowers to the SAME IR, so M1–M5 are untouched):**
- **Killed the `param`/`target` header entirely** (grep proves 0 occurrences anywhere). Params → function arguments with defaults. `target` → built-in process idents (`crates/datum-core/src/process.rs`: fdm/sla/cnc_mill/turning/casting + their params) + `main`'s `process <ident>;` default + the per-part `process` field.
- **`fn main`** is the entry point (replaces "last zero-arg fn"); `process <ident>;` sets the build default; `emit <expr>;` declares deliverables.
- **Go-style modules** (`crates/datum-core/src/module.rs`): a directory of `.datum` files = one module (sibling files auto-visible); `import "path"`; `pub`/private enforced across modules; `module::name` access. CLI subcommands now accept a file OR a module directory (`pipeline::compile_path`).
- Examples migrated: `gear_pair/`, `bolted_assembly/`, `drivetrain/`, `gearbox/` are now **multi-file module directories** (exercising sibling visibility + cross-module `import`/`::`); the rest are single-file `fn main` modules.
- Spec written to repo `LANGUAGE.md`.

**Verified:** **354 tests** (was 322; ~32 new for v2 grammar/modules/visibility); build/test/clippy `-D warnings` clean; `datum-core` builds with no OCCT; **0 v1 header syntax** anywhere. Every CLI command works on the migrated v2 examples — `check`/`build -o` (bushing 232 tris, gear_pair *module dir* 596 tris), `verify` (spaced_gears passes), `assembly` (bolted_assembly *module dir* — no loose parts), `optimize` (finds 0.5001mm feasible). No M1–M5 regression (same-IR strategy held).

**Post-commit review (3 subagents) + fixes (committed separately):** no critical, no M1–M5 regression, and the dangerous **private-visibility leak does NOT exist** (cross-module `pub` genuinely enforced, verified 3 ways). Two HIGH gaps that undercut v2, both fixed + tested: (1) a no-`main` entry was silently accepted ("OK, builds nothing") → now a hard error E0390/E0391 (imported library modules stay main-optional); (2) the per-part `process` field + multiple `emit`s were computed but never shown by any CLI command → `check`/`build`/`verify`/`assembly` now report every deliverable with its **effective process** (`OK: cap_screw [purchased] compiled`). Plus mediums: real import-cycle detection (E0387), ambiguous-import-alias error (E0388), `optimize --var <typo>` now an invalid-config error (not a misleading "obligation failed"). Spec reconciled: `LANGUAGE.md` marks tuple `(Solid,Solid)` / `Map<K,V>` / list-of-parts returns as **PLANNED, not yet implemented** — that's the user-requested "return a pair/map of solids" feature, the natural next milestone (M7). Final: **364 tests**, build/test/clippy -D warnings clean, datum-core no-OCCT, zero v1 syntax.

---

## M7 — complete the language: honest examples/docs + first-class composite Part (in progress)

Second autonomous run, started 2026-06-04 on a fresh complaint: "very many issues in this DSL — the examples don't work, the docs don't match the examples, and the examples don't use the features the language SHOULD have (connectors, **parts = a combination of other parts with their positions set, or a solid with FDM/process params set**)." Follow-up: "**I don't want `union` for parts — the example is missing the positioning.**" Then: "if you think I'll approve, auto-continue." Operating like the original overnight mandate: make the obvious calls, checkpoint-commit locally (no push), log decisions, reserve only genuine taste forks. See `~/.claude/.../memory/complete-the-language-run.md`.

**Audit of record (workflow `datum-language-audit`, 5 source audits + 3 live probes + synthesis).** Findings, ground-truthed:
- Build is green, 364 tests, `datum check` passes on every example. The breakage is in build/assembly *semantics*, the surface Part/connector story, and the docs.
- **The composite-Part model is fully built in the IR (`ir.rs:756-825`: `PartKind::Assembly{children,connectors}`, `Design::add_part`) but is DEAD CODE** — `eval.rs` never calls `add_part`, so `Design::parts` is always empty. Runtime `Value::Part` (eval.rs:181-184) is only `{shape, process}` — a Solid with an optional process, no children. "Part = sub-parts joined by connectors" is **not expressible** at the surface.
- Connectors (`connect`/`bolt`/`mesh`) are **global side effects returning `Unit`**, not composable values. Every assembly example ends in `return union(...)` (a flat compound) with connectors floating beside it → exactly the "no positioning in the returned value" the user called out. (The assembly *solver* DOES derive + apply transforms on export — bolted plates export at Z 0..6 / 6..12 — but the returned value is an anonymous union, not a placed Part.)
- Per-part `process` (`part.process = cnc_mill;`) is wired parse→typeck→eval and reaches the *reported* process, but reaches NO example and never the geometry (`ir::Part.process` never written).
- README quick-start `build <module>/main.datum` **fails E0100** (entry FILE doesn't resolve siblings — must pass the DIRECTORY); README's inline example (`import`, `-> Part`, `assembly(g1,g2)`, 1-arg `obligation`) matches no file and contradicts LANGUAGE.md; LANGUAGE.md lists non-existent `box`/`assemble`; CHANGELOG fabricated `#[test]` blocks + wrong `cap_screw(M6,20mm)` + `bushing`-as-norm.
- KEY INSIGHT: the README was written to the *intended* v2 (Part/connectors/`assembly()`), the examples to the *implemented* v1-ish idiom (Solid/`union`). So "make docs match examples" goes the AMBITIOUS direction the user asked for: make the **examples** real Part compositions, not dumb the README down.

**Decisions taken (autonomous, reversible — flagged for the user):**
- Composite-Part constructor = a builtin **`assembly(a, b, ...)` returning `Part`** (matches the form the README already promised; reads as "a combination of parts"; clearly distinct from `union`, which stays ONLY for true single-solid boolean fusion).
- gear_pair's tangent 0mm-clearance FAIL is **intentional pedagogy** (the trio gear_pair=tangent / spaced_gears=clears / interference_demo=overlaps; night-log M2 confirms). So do NOT change gear geometry — fix the doc COMMENTS to be honest about the deferred-obligation fail, and use a clean passing example (`bushing`) as the README export flagship.
- Multi-file entry-FILE resolution: a directory is "one module" iff ≤1 of its files has `fn main` (cleanly separates a module dir like `gear_pair/` from `examples/`, a flat folder of ~11 independent `main` scripts). [Commit 2]
- Deferred to the user's return (M-F tier): rotated connector frames, 3+ gear trains, standard-parts-as-exported-members, clearance-hole cutting, tuple/Map/list returns — the "general CAD kernel" tier, not needed for "the language is honest and the marquee features work."

**Commit 1 — honesty pass (no language change), DONE + verified.** README: working quick-start (directory form + `-o`; bushing export flagship), full CLI table (added verify/assembly/optimize), corrected build description, fixed test-count labels (288 unit / 17 integration, was "288 integration"), removed `bushing` from the ISO/DIN list, inline example rewritten to the REAL current gear_pair. LANGUAGE.md: removed non-existent `box`/`assemble`. CHANGELOG: removed `#[test]` claim, fixed `cap_screw(M8,20)`, removed `bushing`-as-norm, split language-builtins vs backend-envelope prims. Example comments: gear_pair/gearbox now honest about the tangent clearance fail; optimize_material clarified (ABS dominates; metals drop at 5g but pick stays ABS until <3.14g → none); loose_bracket notes the incidental collision. **All 16 documented commands re-run and match their claimed exit codes.**

**Commit 2 — multi-file module entry-FILE resolution, DONE + verified.** `module::load` now routes the entry through a new `resolve_entry`: a passed `.datum` FILE is PROMOTED to its parent directory module when that directory holds ≥2 `.datum` files and ≤1 declares a top-level `fn main` (the Go package model). So `datum <cmd> examples/gear_pair/main.datum` now loads the sibling `gears.datum` (was E0100 unknown function) — the README quick-start file form works. A flat folder of independent `fn main` scripts (the `examples/` shape) is NOT a module, so a file in it loads alone (no symbol collision). `fn main` is detected with a `//`-comment-stripped line scan (datum has only line comments); the only inaccuracy direction leaves a single module un-promoted (graceful), never merges independent scripts. +4 tests (2 module unit via `compile_path` round-trip, 2 CLI on the real example file form). **368 tests; build/test/clippy -D warnings clean; datum-core builds no-OCCT.** Directory form + the flat single-file examples are unchanged.

**Commit 3 — composite `Part` via `assembly(...)`, core DONE + green (review next).** The user's central ask ("parts = a combination of other parts with positions set; no `union` for parts"). Added an **`assembly(a, b, ...) -> Part`** builtin that returns a real composite Part — sub-parts joined by connectors, positions DERIVED from the connector graph — distinct from `union` (single-solid fusion, stays `-> Solid`). This makes the long-DEAD `ir::Part`/`PartKind::Assembly`/`Design::add_part` model LIVE (was only ever built in `ir.rs` `#[cfg(test)]`).
- **eval:** `Value::Part` gained a `part: Option<PartId>` field (carries the composite's id; `None` for a solid-with-process leaf). The `assembly` arm records each member as a leaf `PartKind::Solid` (or nests an existing composite), builds a `PartKind::Assembly { children, connectors }` via `add_part`, and returns a `Value::Part` whose `shape` is the placed compound (lowers exactly like `union` → members positioned by the solver on export, so the geometry/assembly/collision/accessibility machinery is UNCHANGED). Connectors are attributed by a high-water mark (each `assembly(...)` claims the connectors created since the previous one — partitions cleanly across sequential/nested assemblies). A purchased `StandardPart` as a direct member is a localized error (E0314: join it via a connector like `bolt`, it has no made geometry). Per-part `.process` on a composite now also writes `ir::Part.process`.
- **typeck:** `assembly` → `Builtin { params: [Part], ret: Part, variadic_min: 1 }`; `Solid` members auto-cast to the `Part` param; the result is genuinely `Part` (returning it as `-> Solid` is a type error — what makes it distinct from `union`).
- **CLI:** `EmittedDeliverable` gained `part: Option<PartId>`; `describe_deliverables` now reads `Design::parts` and annotates a composite deliverable `{assembly: N parts joined by M connector(s); positions derived — see datum assembly}` (so `Design::parts` is written AND read).
- **Collision:** renamed 3 `check.rs` test fixtures' user fn `assembly` → `press_fit` (the new builtin shadows same-named user fns; no real example used the bare name).
- **+6 tests** (4 eval: composite recorded in `Design::parts`, connectors attributed, `union` stays a Solid, standard-part-member rejected; 2 typeck: Part-typed accept + `-> Solid` reject). Probe: a bolted `assembly(a,b)` exports byte-identically to the `union` form (plates placed at Z 0/6/12), `datum assembly` reports it fully constrained. **374 tests; build/test/clippy -D warnings clean; datum-core no-OCCT.** Scope note: the assembly solver/geom still derive placement from the union-root shape (`assembly` produces one), so `Design::parts` is the first-class record but not yet the solver's input — wiring the solver to read `Design::parts` directly is the M-D follow-up. Adversarial review + example migration (Commit 4) next.

**Commit 4 — examples migrated to `assembly(...)` + docs finalized, DONE + verified.** Every assembly example now returns a composite `Part` via `assembly(...)` instead of `union(...)` — directly answering "no `union` for parts": `gear_pair/`, `drivetrain/` (→ `gearbox`), `bolted_assembly/`, `spaced_gears`, `interference_demo`, `colliding_gears`, `loose_bracket` (3-member, idler loose), `blocked_screw` (3-plate), `optimize_clearance`. `bolted_assembly` also sets per-part processes (base `cnc_mill`, cover `fdm`). New `examples/per_part_process.datum` demonstrates the override with VISIBLE output (`OK: compiled 2 deliverables: machined_housing [cnc_mill], printed_cover [fdm]`). README + LANGUAGE.md inline gear_pair examples rewritten to the `-> Part` / `assembly(...)` form with a Parts explainer; CHANGELOG gets an Unreleased section. **Every example command re-verified to the same exit codes as before the migration** (clearance/interference/collision/loose/obstructed verdicts unchanged — `assembly` exports byte-identically to `union`, members placed), per-part process visible. **374 tests; build/test/clippy -D warnings clean; datum-core no-OCCT.** `union` no longer appears in any example (it stays in the language for genuine single-solid fusion). Result: the user's three complaints are addressed — examples work + are honest, docs match, and connectors + composite Parts + per-part process are now real and exercised.

**Commit 5 — adversarial-review fixes, DONE + verified.** The `assembly-feature-review` workflow (4 lenses — edge-cases / regression / safety / intent — each finding independently re-reproduced by a verifier) returned: feature correct + panic-free + deterministic + **no regression** (union/solver path byte-identical; the 3 lenses that checked all agreed), with **two real defects**, both now fixed:
1. **HIGH — nested `assembly(assembly(a,b), c)` silently exported overlapping geometry** (the solver derives members from one level of the union-root shape, so the inner union collapsed its two sub-parts into one frame and dropped the inner connector → a green `build` writing interpenetrating plates, 6mm Z-span vs the correct 18mm). Fixed conservatively per the reject-not-fake discipline: a composite-Part member of `assembly(...)` is now a localized error **E0315** ("nested assemblies not supported yet… compose all leaf parts in one assembly()") — no example nests, so nothing is lost, and the silent-wrong-geometry is gone. True recursive nesting waits for the M-D solver work.
2. **MEDIUM — connector high-water-mark mis-attributed connectors** by global creation order (order-dependent count, cross-assembly theft, sweeping in an unrelated earlier connector). Only the CLI annotation + `ir::Part.connectors` record were affected today (the solver reads the global list), but it was a latent M-D landmine. Replaced the HWM entirely with **membership-based attribution**: a connector joins an assembly iff BOTH its interface endpoints (`interfaces[c.a/b].face.shape`) sit in a member's construction-history subtree (new `shape_subtrees` worklist helper). Order-independent; removed the `assembly_connector_hwm` field. +2 tests (E0315 rejection; membership attribution proven with an orphan-connector-created-first program). **376 tests; build/test/clippy -D warnings clean; datum-core no-OCCT.** The review found NO critical issue and NO regression; both confirmed defects fixed.

**Commit 6 — kill-test examples off `union`.** `bad_module`/`bad_fit` (rejected-by-design) migrated to `assembly(...)` too; each still rejects with its single intended error (E0405 / E0408). Zero `return union` in any example.

---

## M8 — REAL involute gears (spur + helical) ✅

Third autonomous ask (2026-06-05): "make the gears real gears, right now they're just round without teeth … and I also want helical gears." The old `gear()` helpers built a plain `cylinder(pitch_d, …)` — a disk. Now they build REAL involute teeth. Plus the user said "do the proposals you proposed" (M-D/M-F) — gears led, M-D follows.

**What shipped:**
- `crates/datum-core/src/gear.rs` — kernel-agnostic involute math: `involute_profile(module, teeth, pa)` generates the 2D tooth-profile polygon via the standard half-angle `ψ(r) = π/(2z) + inv(α) − inv(α_r)` (ISO 53 full-depth: addendum=m, dedendum=1.25m; tip radius m·(z+2)/2; radial root fillet below the base circle), plus `gear_radii` and `helix_twist = width·tan(β)/r_pitch`. 5 unit tests incl. "exactly one radial maximum per tooth" (proves the tooth count/well-formedness). No OCCT.
- `ShapeKind::Gear { module, teeth, pressure_angle, width, helix_angle }`; `geom_stub::gear` ctor + `pitch_diameter(Gear)=m·z` (so `center_distance`/`mesh` read the true pitch); `Gear`-width handling in `blank_height` (geom) + the height readers in `assembly`/`accessibility`/`insertion`.
- `GeometryBackend::gear_prism(profile, height, twist)` (default-errors so gear-agnostic test mocks need not implement it); **OCCT shim**: a closed `BRepBuilderAPI_MakePolygon` wire → `MakeFace` → `BRepPrimAPI_MakePrism` (spur, zero twist) OR `BRepOffsetAPI_ThruSections` over progressively rotated+raised copies (helical loft). New toolkit link: **TKOffset**. Finiteness/degeneracy guards at the boundary (no panic). `StubBackend` records a `GearPrism` node.
- Surface builtins `spur_gear(module, teeth, pa, width)` / `helical_gear(…, helix)` → `Solid` (eval + typeck + `is_builtin`). The example `gear()` helpers now call `spur_gear(...)` then `bore_hole`.

**Verified:** a spur gear exports **2620 triangles** (vs 268 for the old disk), tip radius EXACTLY 19.00mm (= m·(z+2)/2 for m=2,z=17). A helical gear (20° helix over a 10–12mm face) lofts a twisted toothed solid (teeth rotate bottom→top). A real meshing pair (z=17 & 31) measures **clearance ~0.001mm** (conjugate flanks contact) and **interference 0mm³** (no overlap) — so `gear_pair`/`gearbox` now assert `interference(g1,g2) <= 0` → **PASS** and export real toothed pairs (gear_pair STL spans to 81mm = g2 at the 48mm centre distance + its 33mm tip).

**Re-baselined examples (honest, data-driven):** `gear_pair`/`drivetrain`→`gearbox` use REAL teeth (PASS interference). New `examples/helical_gear.datum`. The clearance/interference/collision/optimizer demos (`spaced_gears`, `interference_demo`, `colliding_gears`, `optimize_clearance`) KEEP parametric cylindrical blanks **with explicit comments** — real meshing gears contact conjugately, so a *controllable* clear/overlap (what those checks demonstrate) cannot be drawn from real teeth; they point to `gear_pair`/`helical_gear` for teeth. Stale tangent-FAIL tests (CLI verify/build, integration predicate, occt discharge) re-pointed to the new reality (gear_pair PASSES interference; `interference_demo` is the failing-obligation fixture). **385 tests; build/test/clippy -D warnings clean; datum-core builds with no OCCT.**

**Known limits (honest):** the involute flank is a finely-sampled polygon (not a B-spline) and the root is a radial line (no trochoid fillet) — visually/dimensionally a real toothed gear, exact at the tip/pitch. Helical teeth are a faceted loft, so a meshing helical PAIR leaves ~0.01mm³ of contact-facet noise (within the 1mm³ collision allowance, but it trips a strict `interference <= 0`) — hence the helical example is a single showcase gear; a smooth-surface helical mesh + profile shift + a center-distance-override for real-gear clearance/interference demos are future work.

**M8 review fixes (adversarial `gear-feature-review`, 3 lenses + verifiers), DONE + verified.** The review confirmed the tooth GEOMETRY is correct (exact tip/root/base radii, exactly z tips, simple non-self-intersecting CCW profile, watertight, converging teeth, correct helical twist magnitude+sign, no regression on any non-gear example, datum-core still builds no-OCCT). It found 4 real defects, all fixed:
1. **HIGH — meshing had no rotational phasing**: gears were placed at the centre distance with both gears' tooth 0 on +X, so `interference <= 0` passed only when the mated tooth count was ODD (z=17,31 by luck); an even pair like z=20,20 rammed teeth head-on (~101mm³ → false FAIL on a valid design). FIXED by **phase-rotating** the driven gear (`gear_mesh_phase` brings a tooth GAP onto the line of centres; ≈0 for odd z, ±π/z for even). This required real **backend rotation** (the M-F "rotated frames" item): new `GeometryBackend::rotate_z` + OCCT shim `rotate_z` (gp_Trsf about Z) + `geom::apply_transform` now applies a pure-Z rotation before the translation (`z_rotation_angle` extractor; a general 3D rotation still E0410). Additive: phase≈0 for all committed odd-z examples (zero change), and a (20,20) pair now meshes (interference 0mm³, end-to-end test). The conservative insertion/accessibility +Z guards stay (an even-z gear pair reports insertion Indeterminate — soft/honest, never a false "assemblable"; no committed example hits it).
2. **MEDIUM — helical loft unbounded cost** (a 60° helix ran ~100s/134MB; near-90° hung): now the helix angle is capped (E0421, |β| ≤ 45° — beyond any practical helical gear) and the loft section count is capped at 64 (was 400). A 20° helical gear still builds in ~6s.
3. **MEDIUM — negative `module`/`width` (or out-of-range pressure angle) silently built a bogus solid** that poisoned `pitch_diameter`/`center_distance`: now a localized E0404 positivity guard in the Gear lowering, mirroring cylinder/box.
4. **LOW — gear_prism's own error messages were masked** as "unknown C++ exception" by `catch(...)`: added a `catch(std::exception&)` that preserves them.
+2 tests (even-pair meshing discharge; the phase/rotation path). Removed the now-dead free `rotation_is_identity`. **386 tests; build/test/clippy -D warnings clean; datum-core builds no-OCCT.** Net: gears now genuinely MESH for any tooth count (not parity-luck), and backend Z-rotation is delivered (a down payment on M-F).

---

## M-D — nested/recursive assemblies (lift E0315) ✅

User: "do the m-d." The user-visible goal of M-D is **recursive `Part` composition** (an `assembly(...)` whose member is itself an `assembly(...)`), which M7's review had blocked with E0315 because the solver derived members from only ONE level of the union-root shape (a nested union collapsed its inner sub-parts into one frame and dropped the inner connector → wrong/overlapping geometry).

**Delivered via union-tree flattening (the low-risk path to the same outcome):**
- `assembly.rs` `top_level_members` now **recursively flattens nested `Union` inputs** to leaf members (`flatten_union_members`, worklist-style with a `seen` cycle guard). `assembly(assembly(a,b), c)` reduces to leaf members `[a, b, c]`; `member_owner_map` then maps every connector (including the inner ones) onto the leaves, so the inner connector is preserved (no longer a dropped self-loop) and `solve` propagates the full chain.
- `eval.rs` `assembly()` arm: the composite-Part member branch is RESTORED (E0315 removed) — a nested assembly's union shape becomes a union input AND its `PartId` becomes a child, so `Design::parts` records the TRUE recursive hierarchy (verified: the outer assembly has the inner assembly as a child).
- The existing `geom::lower_union` recursion places the leaves at their solved transforms (a non-member inner-union input lowers at identity, its leaves carry the solved positions), so the EXPORT is correct too.

**Verified:** `assembly(assembly(a,b), c)` with a–b and b–c bolted now exports **byte-stacked Z 0..18** — identical to the flat `assembly(a,b,c)` form (the M7 review's "6mm collapse vs correct 18mm" is fixed). Solver-level test: the nested union flattens to 3 leaf members stacked at Z 0/6/12, none collapsed to the origin. **387 tests; build/test/clippy -D warnings clean; datum-core builds no-OCCT.** No regression: the flat examples have no nested unions, so their member derivation is unchanged.

**Note on "read `Design::parts` directly":** the solver derives the SAME flattened leaf-member set from the union tree (which mirrors the `PartKind::Assembly` hierarchy `Design::parts` records), rather than a separate `Design::parts` walk — same result, reusing the tested `solve`/`member_owner_map`/`lower_union` machinery instead of a risky parallel path. Per-part `process` is recorded on `ir::Part` + reported per deliverable; it is intentionally NOT baked into the exported b-rep (STL/STEP geometry is process-agnostic — process belongs to the build manifest, which already shows it). **Still open (M-F):** cross-function nested composition where the OUTER connects to an interface EXPOSED by an inner composite Part (today the inner assembly's union shape provides no mounting interface) — needs interface-forwarding on composite Parts; plus 3+ gear trains, standard-parts-as-exported-members, tuple/Map/list returns.

---

## Cross-function sub-assemblies (interface exposure) ✅

User priority (2026-06-05, "do the things", going shopping → auto-continue): make nested
`Part`s usable across functions — a sub-assembly built by one function exposes mounting
interfaces an OUTER assembly can mate to (the "reusable module" use case M-D enabled
structurally but couldn't yet wire). Also noted: a future SIMULATION direction (kinematic
motion); kept the connector/DOF model clean toward it (the gear-mesh already declares Rz an
intended freedom — the seed of a motion model).

**What shipped:** a composite `Part` now EXPOSES its members' still-OPEN (not-internally-
connected) interfaces by name. `eval_field` on a `Value::Part { part: Some(pid) }` resolves
`sub.deck` to the unique member interface named `deck` whose `face.shape` is in the
assembly's member subtrees (`part_leaf_shapes` + `shape_subtrees`) and is NOT consumed by
the assembly's connectors (`part_consumed_interfaces`). Exactly one → that interface; none →
E0316; more than one → E0317 (ambiguous). The outer's `bolt(sub.deck, lid.inner, screw)`
then references a leaf interface inside the sub-assembly; the flattening solver (M-D) maps
it to the right leaf and places everything. No new keyword — just field access on a Part.

**Verified:** `examples/sub_assembly.datum` — a `bracket()` (two plates bolted, exposing
`b.deck` + `b.mount` on its top plate) with a `lid` bolted onto it by `product()`. `datum
assembly` → no loose parts, all collision pairs PASS, ordered, exit 0; `build -o` exports
the three leaves correctly stacked (Z 0/6/12/18). +4 tests (eval: exposure resolves, E0317
ambiguous, E0316 consumed/missing; plus the example). **310 core-unit tests; full suite
green; clippy clean; datum-core no-OCCT.** Remaining "things" (user wants all): real teeth
in the clearance/interference/collision demos (center-distance override), 3-gear/idler
trains (needs tooth-phase / layout decoupling), multi-value returns (tuple/list/map).

---

## Real teeth in every gear demo (center-distance override) ✅

Continuing the "do the things" list (autonomous, user shopping). Goal: make the
clearance/interference/collision demos use REAL involute gears, not cylinder blanks.
Real gears are fixed-geometry (size from module/teeth), so the only way to get a
controllable clear/overlap is to place them at a chosen centre distance.

**What shipped:** `connect(a, b, distance)` — an optional 3rd argument to `connect` sets
an EXPLICIT gear-mesh centre distance, overriding the nominal `m·(z1+z2)/2`. Stored as
`Connector.cd_override: Option<f64>` (a field on the struct, so no `ConnectorKind` match
explosion); `relative_transform` uses it when present. eval accepts 2-or-3 args (E0326 if
the 3rd isn't a length); typeck allows the optional length. Migrated `spaced_gears`
(56mm → ~4.5mm clearance, PASS), `interference_demo` (40mm → 745mm³ interference, FAIL),
`colliding_gears` (40mm → collision, FAIL) to real `spur_gear`s + the override. Comments
re-baselined to the real measured values.

**`optimize_clearance` stays cylinders, deliberately:** the optimizer rebuilds geometry on
every probe, and a full toothed b-rep per probe pushed the documented `datum optimize`
command past a minute (each probe = recompile + build two toothed solids + a distance
measurement). Cheap cylinders keep it ~0.8s; it demonstrates the parameter SEARCH, not the
tooth form, with an explicit comment pointing to the real-gear examples.

**Verified + tests:** spaced PASS / interference FAIL / colliding FAIL (real gears), the
occt discharge test re-baselined to the ~4.5mm real clearance, +1 solver test (the override
places g2 at 56mm not the nominal 48mm). **392 tests; build/test/clippy -D warnings clean;
datum-core no-OCCT.** Remaining "things": 3-gear/idler trains (needs tooth-phase / layout
decoupling — the middle gear's phase spin must not drag downstream gears; deferred as a
focused refactor) and multi-value returns (tuple/list/map — large grammar work).

---

## Gear trains — idler chains (lift E0420 for chains) ✅

Continuing "the things" (autonomous). Goal: a 3+ gear train. Insight: the existing model
ALREADY places a CHAIN (g1—g2—g3, each gear meshing ≤2, in a line) correctly — the solver
puts each driven gear one centre distance along +X from its driver, and the per-mesh tooth
phase meshes each joint. Only a HUB (one gear meshing 3+ others) genuinely needs a per-branch
bearing angle (the branches would otherwise stack collinearly). So this was a LOW-risk change,
not the feared solver refactor.

**What shipped:** `gear_train_diagnostics`' E0420 threshold moved from `degree >= 2` to
`degree >= 3` — a chain link (degree 2: one driver + one driven) is allowed; a hub (degree 3+)
is still rejected with a clear message. New `examples/gear_train.datum` (input z=23 → idler
z=17 → output z=23): `verify` PASSES all three interference obligations (both meshes + the
end-to-end pair, 0mm³), `assembly` reports no loose parts, no collisions, an insertion order,
exit 0; `build` exports a straight 3-gear train (X −25..105, Y ±25 = tip radius → centres on
the axis). Updated the former "3-gear chain is rejected" test to "a chain is placeable but a
hub is rejected" (+ a hub fixture → E0420).

**Straightness caveat (documented):** the tooth phase of an ODD driven gear is exactly 0, so
an odd-driven chain is straight with no per-gear spin. An EVEN driven gear meshes fine but
acquires a half-tooth phase ROTATION; because the phase currently lives in the placement
transform, that rotation tilts the layout downstream (and trips the insertion check's
pure-translation guard → Indeterminate). The showcase uses odd driven gears (23/17/23) to stay
clean. Fully general gear trains (arbitrary parities + designer bearing angles) want the
phase decoupled from the layout transform (a per-gear spin applied at lowering, not propagated)
— the focused refactor noted earlier; deferred. **392 tests; build/test/clippy -D warnings
clean; datum-core no-OCCT.** Remaining "thing": multi-value returns (tuple/list/map).

---

## Adversarial review of the 3 new features → 5 real fixes ✅

Ran a multi-lens workflow review (cross-function / cd-override / gear-chains, with a verify
phase) over the three just-shipped features — same discipline that caught real bugs in the
M7/M8 reviews. It confirmed **5 live defects** (no false alarms), all now fixed with regression
tests:

1. **[high] cd-override was dimension-blind.** `connect(a, b, 30deg)` was accepted and the
   0.5236 rad magnitude consumed as mm; the documented E0326 was unreachable. Now the 3rd arg
   must be a **Length** — typeck rejects a wrong dimension (the user-facing path), eval
   re-checks (defense-in-depth, `eval` skips typeck).
2. **[med] cd-override accepted ≤0.** A negative centre distance placed the gear on −X and
   still PASSED clearance (measured against `|distance|`). Now rejected with **E0331**.
3. **[med] duplicate `provide` of one face → spurious E0317.** Index-vs-face mismatch counted
   two entries on one face as "2 members".
4. **[med→the real hole] duplicate `provide` silently re-exposed a consumed interface.** One
   index consumed by an internal bolt, its twin left open and externally mateable with no
   diagnostic — breaking the only-open-interfaces invariant. Both (3) and (4) are killed at the
   source: a face carries at most one interface (**E0332**), so the index⇔face map is 1:1. The
   E0317 message now counts open interfaces, not "members".
5. **[med] even-driven gear chain exported a tilted layout silently from build/verify.** Only
   `datum assembly`'s insertion guard noticed. Added `assembly::layout_warnings` (off-axis gear
   member detection — `dy/dz ≠ 0` on a gear-mesh member) and wired it into `run_build`/
   `run_verify` → **W0420**. A single even PAIR (driven gear spins in place at [cd,0,0]) is NOT
   flagged — only the genuine downstream chain tilt. The proper fix remains the phase/layout
   decoupling refactor; this stops the SILENT bad export in the meantime.

Plus an example-honesty fix: `sub_assembly.datum` documented `datum assembly` exit 0 but it
exits 1 (the coaxial lid obstructs the tool reaching the bracket's inner bolts — a correct
accessibility finding); the header now explains it and points to check/build (exit 0).

**+5 regression tests (397 total); build/test/clippy -D warnings clean; datum-core no-OCCT.**
Reproduced every fix against the CLI (angle→reject, −56mm→E0331, dup provide→E0332, even chain
→W0420 in both build & verify with the reviewer's −7.293mm tilt; odd-driven control clean,
exit 0). Remaining "thing": multi-value returns (tuple/list/map — large grammar work, and
partly subsumed by `assembly(...)` now returning a multi-part composite); and the still-deferred
general-gear-train phase/layout decoupling (now WARNED, not silent).

---

## M10 — deep-modeling primitives (box / revolve / fillet / linear+circular pattern) ✅

Fourth autonomous run (2026-06-07), scoped by `/office-hours` after the user committed
`VISION.md`. Pillar 2 (deep modeling) was the #1 usability gap — before tonight the only
shapes were `cylinder`/`bore_hole`/`gear`/`union`. A parallel-agent evaluation ranked deep
modeling highest; the cross-model (codex) and adversarial verifiers converged on a SAFE
subset (box + patterns + revolve, fillet-all-edges as the stretch) over a broad
sweep/loft/chamfer/shell push that was judged overnight-risky. See
`~/.claude/.../memory/night-run-2026-06-07-deep-modeling.md`. Each builder followed the
same vertical-slice template the `box()` and `linear_pattern()` commits established
(typeck signature → eval dispatch + `is_builtin` → `ShapeKind` variant + `pitch_diameter`
arm → `geom_stub` ctor → `geom::lower_*` to the existing `GeometryBackend` trait → example
→ tests), and lowers to the **same IR** the discharge/optimize/assembly layers already
consume — no parallel path.

**What shipped (5 builders, each green-gated and committed):**
- **`box(x, y, z) -> Solid`** [`0e9d98a`] — surfaces the already-implemented `box3` backend
  primitive as a language builtin (axis-aligned block, one corner at the origin). NO shim
  edit. Example `examples/box_plate.datum`.
- **`linear_pattern(solid, count, spacing, axis) -> Solid`** [`7d7bbb6`] — a COMPOUND of
  `count` copies, copy `k` translated `k·spacing` along `axis` (`+Z`). Pure reuse of
  `translate` + `compound` (never a boolean fuse — robust when copies touch); the base is
  built ONCE and each copy reuses the handle. `count == 1` short-circuits to the base. NO
  shim edit. Example `examples/linear_pattern.datum` (a row of 5 pegs).
- **`circular_pattern(solid, count, radius, axis) -> Solid`** [`2205813`] — a bolt circle:
  a compound of `count` copies arranged evenly around a full circle of `radius` centred on
  `axis`, copy `k` translated out `radius` along `+X` then rotated `k·2π/count` about Z.
  Mirrors the linear slice (translate → rotate). NO shim edit. Example
  `examples/circular_pattern.datum` (a 6-hole bolt circle of bosses).
- **`revolve(width, height, angle, axis) -> Solid`** [`bee6843`] — a `width`×`height`
  rectangular section (inner edge on the axis) revolved by `angle` about `axis` — a
  shaft/disc/cone primitive with NO sketch grammar. ONE shim edit (batched relink): a new
  OCCT `revolve` method (`MakePolygon`+`MakeFace`+`MakeRevol` in TKPrim, already linked, so
  no `build.rs` change), `Standard_Failure`-guarded and finiteness/range-checked. Verified:
  a full 2π turn matches the analytic disc volume `π·width²·height`; a 90° sweep is exactly
  a quarter of it. Example `examples/revolve_disc.datum`.
- **`fillet(solid, radius) -> Solid`** [`4ae1dd7`] — rounds EVERY edge of a solid at a
  uniform radius (result has strictly LESS volume). The stretch goal: it shipped because
  "all edges" needs no edge-selection grammar. ONE shim edit (forced relink): OCCT
  `BRepFilletAPI_MakeFillet` over every `TopAbs_EDGE`, REQUIRING `IsDone()` before returning
  (a too-large radius is a clean Err, never a half-built shape). Added **`TKFillet`** to
  `build.rs` `TK_LIBS` (it was the absent toolkit the office-hours doc flagged). Example
  `examples/fillet_box.datum`.

**New E-codes (10 — every degenerate input gets a localized E#### at the kernel boundary,
mirroring the box positivity guard; all documented in `docs/ERRORS.md` table + fix list):**
`E0422` non-positive box extent · `E0423` empty linear_pattern count · `E0424` non-positive
linear_pattern spacing · `E0425` empty circular_pattern count · `E0426` non-positive
circular_pattern radius · `E0427` degenerate revolve width/height · `E0428` revolve angle
outside `(0, 2π]` · `E0429` non-positive fillet radius · `E0430` fillet radius too large for
the smallest edge (the kernel fillet failure is MAPPED to a fix-able diagnostic, never a raw
kernel message) · `E0431` pattern count over the 10000-copy cap.

**Adversarial-review fix [`da124cd`] — one real defect (no false alarms), invariant #2.**
The fuel limiter bounds EVALUATION steps, but a pattern node costs ~1 fuel to evaluate and
store; `lower()` (run by `datum build`) is NOT fuel-limited, so a literal like
`linear_pattern(boss, 1_000_000_000, 1mm, axis)` would loop a billion times below the fuel
boundary — exactly the untrusted-AI runaway the fuel invariant exists to prevent. Fixed with
a deterministic `MAX_PATTERN_COPIES = 10_000` cap (`E0431`) enforced through a shared
`pattern_count()` chokepoint that validates + clamps to a bounded `u64` BEFORE any
`Vec::with_capacity`/loop, applied to BOTH pattern builders so the guard can't be
re-introduced piecemeal. The cap is INCLUSIVE (exactly 10000 copies still lowers). Two
findings left unchanged with justification: the `<cmath>` M_PI finding was a false positive
(shim.cpp includes it directly), and the +Z-only axis is the documented, intentional
limitation shared with `cylinder`/`bore_hole`/`gear` (`datum_z()` is the only Axis
constructor).

**Deferred and WHY (the broad deep-modeling set the verifiers held back):**
- **chamfer + shell** — need an **edge/face-selection grammar** that doesn't exist yet
  (fillet shipped ONLY because "all edges" needs no selection; a chamfer that selects which
  edges, or a shell that selects which faces to remove, has no surface syntax to name them).
- **sweep + loft** — need a **profile/path grammar** (a 2D sketch profile and a guide
  path/curve); datum has no sketch surface, so there is nothing to sweep or loft between.
- These (plus DFM checks and PDF drawings) are the recommended follow-ons now that the
  primitive set exists.

**Tests: +64 across the 6 commits** (typeck signature/arity, eval, stub-lowering
degenerate-guard, integration lowering-guard, OCCT volume relationships — box volume
`= x·y·z`, revolve `= π·width²·height`, pattern `= count·single-copy`, filleted box
strictly smaller — plus a CLI export test per builder asserting exit 0 + a valid
`ISO-10303-21` header, and the two E0431 runaway/inclusive-boundary tests). Full suite now
**592 passing** (datum-core unit 461 + integration 36 + datum-occt unit 14 + export 20 +
assembly 9 + discharge 5 + optimize 7 + CLI 40). **Both gates green: `cargo test
--workspace` and `cargo clippy --all-targets -- -D warnings`; datum-core still builds with
no OCCT.** Tests assert STRUCTURE / volume relationships, never byte-identity (the
determinism invariant lives at the IR level).

---

## 2026-06-07 (cont.) — chamfer + DFM checks v1 + Pillar-2 vocabulary design ✅

Same fourth run, continued straight off M10. The M10 section closed by *deferring* chamfer
(needs no edge selection for "all edges", but was held back with shell as overnight-risky) and
naming DFM checks as a recommended follow-on. Both shipped tonight, plus the design doc that
unblocks the rest of Pillar 2. Three commits, each green-gated and committed locally (no push),
on top of `next-steps-base` (`c843863`, the M10 docs commit).

**What shipped:**
- **`chamfer(solid, distance) -> Solid`** [`70399f0`] — bevels EVERY edge of a base solid at one
  uniform setback `distance` (the angled counterpart of `fillet`'s round); the result has strictly
  **less** volume (material removed at the bevelled edges — the defining property of a chamfer). It
  is the EXACT `fillet` vertical slice swapping `BRepFilletAPI_MakeFillet` → `BRepFilletAPI_MakeChamfer`
  (same `TKFillet` toolkit, already linked by the fillet commit — **no `build.rs` change**).
  SAME-IR: a single `ShapeKind::Chamfer { distance }` over the single base shape (like `fillet`'s
  base), built ONCE in `geom::lower_shape` via the new `GeometryBackend::chamfer` trait method
  (mirrored in `StubBackend` + the OCCT backend), NOT an eval-time expansion. The shim `Add(distance,
  edge)` over every `TopAbs_EDGE` and REQUIRES `IsDone()` before returning, under the standard
  `Standard_Failure`/`std::exception`/catch-all guards — a too-large distance is a clean Err, never a
  half-built shape or a crash. `pitch_diameter` follows `inputs[0]` (bevelling does not change the
  diameter a shape presents), like `fillet`/`bore_hole`. Example `examples/chamfer_box.datum`
  (a 50×30×20mm block, all edges bevelled 4mm).
- **DFM (buildability) checks v1 — process-aware minimum wall** [`029e13a`] — the first step of
  the buildability pillar (VISION Pillar 6): the compiler now MEASURES a design-for-manufacture
  obligation directly off the symbolic IR and **REJECTS** an unmanufacturable part for its DECLARED
  process, the same way it rejects a malformed one. v1 scope is the one robust, false-positive-free
  rule: the minimum wall of a bored cylinder. A `bore_hole(cylinder(outer_d, …), bore_d, …)` whose
  remaining wall `(outer_d − bore_d)/2` is below the emit process's `min_wall` is rejected with the
  new `E0500` at the `bore_hole(...)` span. Wiring is SAME-IR, no parallel path: a new kernel-agnostic
  `dfm` module reads the already-evaluated `Design` + per-emit effective process and traverses the
  shapes reachable from each emit root deterministically (Vec inputs, BTreeSet visited, sorted by
  ShapeId — never a HashMap; bounded by the shape count the fuel-limited evaluator already bounded,
  so no new untrusted loop/cap). It runs in `pipeline::run_semantic_phases`' Check phase, so `datum
  check` and `datum build` both honor it; `process.rs` gains a typed `BuiltinProcess::min_wall()`.
  The CLI prints a `DFM: manufacturability checks passed for <part> (<process>)` coverage line on
  success (the buildability counterpart of "N obligations deferred").
- **Pillar-2 modeling-vocabulary design doc** [`6826997`] — `docs/design/pillar2-modeling-vocabulary.md`
  (581 lines, docs-only): a rigorous design for the language vocabulary that unblocks the rest of
  Pillar 2 — selective fillet/chamfer, sweep, loft, shell. Recommendation: build edge/face references
  by generalizing the construction-tag `FaceRef` into deterministic `EdgeSet`/`FaceSet` selectors
  named by author-facing tags (`b.face_top`, edges named as the edge BETWEEN two tagged faces),
  rejecting open geometric-predicate queries as a grammar + determinism-of-intent hazard;
  determinism comes from a canonical eps-tie-broken geometric rule owned by `datum-core`, never
  kernel iteration order. For sweep/loft, two opaque types (`Profile`, `Path`) produced ONLY by
  dimensioned-scalar builtins — a vocabulary addition, not a grammar one, keeping the
  absolute-coordinate ban intact. Everything lowers to the SAME backend/IR; a contiguous
  `E0434`–`E0444` band is reserved. Phased smallest-first; boolean tag propagation deferred last.
  Added a one-line **M10.5** pointer in VISION's roadmap.

**False-positive-free by construction (the DFM gate):** fires ONLY when the deliverable names a
KNOWN built-in process that declares a `min_wall` (a process-less program is never touched — no
shipped example regresses, verified against the FULL suite + every example); measures ONLY the
robust symbolic pattern *bore drilled into a plain cylinder* (a gear-blank bore or a compound has
no single wall and is conservatively skipped); the conservative thresholds (`fdm` 1.2, `sla` 0.6,
`cnc_mill`/`turning` 0.8, `casting` 3.0mm) pass every current example; a wall exactly at the
threshold passes (`>=`).

**New E-codes (3):** `E0432` non-positive (or non-finite) chamfer distance · `E0433` chamfer
distance too large for the smallest edge (the kernel chamfer failure MAPPED to a fix-able
diagnostic, never a raw kernel message) · `E0500` minimum wall below the declared process
`min_wall` (the first `E05xx` buildability code; a hard `check`-phase rejection). All documented in
`docs/ERRORS.md` (table + fix list, with a new "6b. check / DFM — buildability `E05xx` band"
section).

**Examples (+3):** `chamfer_box.datum`; `dfm_min_wall_ok.datum` (3mm wall, fdm — accepted, exit 0)
and `bad_dfm_min_wall.datum` (1mm wall, fdm — REJECTED with `E0500`, exit 1). Example count now
**32 programs** (28 single-file + 4 directory modules; 34 `.datum` files).

**Two optimizer boundary tests legitimately tightened** [in `029e13a`]: minimizing a bored-cylinder
wall now lands on the BUILDABILITY boundary (the `fdm`-min 1.2mm wall) instead of the looser
clearance boundary, since a too-thin wall is now a hard compile rejection — updated
`optimize::finds_the_thinnest_feasible_wall_at_the_boundary` (6.0 → 6.4mm) and datum-occt
`mass_objective_minimizes_real_measured_material` (13 → 14.4mm) with the manufacturability
rationale. (Not a regression — the optimizer correctly now respects the new hard constraint.)

**Deferred / WHY (unchanged from M10's reasoning, now formalized in the design doc):** selective
fillet/chamfer (needs the edge/face-selection grammar), sweep + loft (need the profile/path
grammar), and shell — all blocked on vocabulary datum lacks, which the `pillar2-modeling-vocabulary`
doc now specifies as the next layer (M10.5). Further DFM rules (overhang/draft/tool-radius) are the
natural follow-ons now that the `dfm` engine + the `E05xx` band exist.

**Tests: +30** (592 → **622**: datum-core unit 461→479, integration 36→41, CLI 40→44, datum-occt
export 20→23). Chamfer added typeck signature/arity + Angle-distance rejection, eval dispatch,
stub-lowering degenerate-guard (distance 0 → `E0432`), integration lowering-guard, OCCT
volume-strictly-smaller + over-large-distance-is-Err-not-crash + valid STL/STEP export, and a CLI
`ISO-10303-21`-header export test. DFM added datum-core unit tests for the wall math + deterministic
traversal (through a union, per-process thresholds, threshold boundary, gear-blank skip,
process-gating), integration tests that the ok example is accepted and the bad one rejected with
`E0500` localized to the `bore_hole` plus an assertion that NO existing example regresses to an
`E0500`, and CLI tests that the ok example exits 0 + prints the DFM line, the bad one exits 1 with
`E0500` on stderr, and `build` writes nothing on a DFM rejection. **Both gates green: `cargo test
--workspace` (622 pass) and `cargo clippy --all-targets -- -D warnings` (clean); datum-core still
builds with no OCCT.** Tests assert STRUCTURE / volume relationships, never byte-identity.

**Nothing reverted.** All three slices passed both gates on the first green and were committed.

---

## 2026-06-07 (cont.) — Pillar-2 deep-modeling vocabulary (profiles/shell/selective fillet/sweep/loft) ✅

**Status:** DONE, green, committed. The four phases of `docs/design/pillar2-modeling-vocabulary.md`
(§7) landed as four template-following vertical slices (Phase 0–3) plus an adversarial-review fix
slice. **Phase 4 (boolean tag propagation) is deferred as the design prescribes** — a reference
into a post-boolean solid is a clean `E0434`, a documented limitation, never a silent wrong pick.
Each slice followed the fillet template (`4ae1dd7`) end to end: typeck signature → `eval` dispatch
→ `ir.rs` variant → `geom.rs` `lower()` + a resolver in `datum-core` → a defaulted
`GeometryBackend` method + `StubBackend` mirror → OCCT shim (`IsDone()`-gated) → example `.datum`
→ tests → localized E-codes + `docs/ERRORS.md` + `docs/AUTHORING.md`. **No `build.rs` change** —
`TKPrim`/`TKOffset`/`TKFillet`/`TKBO` were already linked.

**Phase 0 — `Profile` + `extrude` (the wedge)** [`0334b91`]. New opaque `Profile` type
(annotatable like `Solid`, so a helper may `-> Profile`), the four `*_profile` builtins
(`rect`/`circle`/`regular`/`rounded_rect`), and `extrude(Profile, Length, Axis) -> Solid` — the
path-free degenerate sweep (the axis IS the path, so NO reference scheme and NO `Path` type yet). A
fresh insertion-ordered `profiles: Vec<Profile>` arena on `Design` (`ProfileId`, Vec not HashMap),
a `Profile` param enum (Rect/Circle/Regular/RoundedRect), `ShapeKind::Extrude { profile, height }`,
two new defaulted trait methods (`profile(&[(f64,f64)])` → a planar face, `extrude(Handle, f64)` →
a +Z prism). **Determinism (§3):** the circle/rounded-corner discretization lives in `datum-core`
(`profile_polygon`) at a FIXED `PROFILE_ARC_SEGMENTS = 64`, so the same source yields the same
polygon across OCCT versions (a determinism test builds the same hex/circle twice and asserts
byte-identical polygons). `regular_profile`'s untrusted side count is bounded by
`MAX_PROFILE_SIDES = 4096` + `E0439` (lowering is not fuel-limited — the `MAX_PATTERN_COPIES`
pattern). Example: `extrude_hexpost.datum`.

**Phase 1 — face-tag scheme + `shell`** [`55cb1fb`]. The first real use of the deterministic
sub-shape reference scheme (Approach A), on a box's easy planar faces. A `.face_<tag>` access on a
Solid/Part yields a new `FaceSet` type (NOT writable as an annotation, the `Face` precedent),
carried in the IR as `SubShapeRef { shape, kind: Face|Edge, tag }` — a symbolic construction tag,
NEVER a kernel index. **The §3 contract, owned by `datum-core` not OCCT:** `resolve_box_face_tag`
resolves a tag to concrete `FaceKey`s (centroid + outward normal computed from the box IR extents),
CANONICALLY TIE-BROKEN by `(centroid.z, centroid.y, centroid.x, area)` rounded to `FACE_KEY_EPS`
(1nm) — never `TopExp` order; the backend only does an order-independent nearest-centroid match.
Catalog (§5): `top`/`bottom`/`xmin`/`xmax`/`ymin`/`ymax`/`all`. `shell(solid, FaceSet|[FaceSet],
thickness)` (the single form is sugar for a 1-list, typeck special-cases the overloaded arg like
`len`) lowers to `GeometryBackend::shell` via `BRepOffsetAPI_MakeThickSolid`. **No silent
failures:** `MakeThickSolidByJoin` silently returns the solid UNCHANGED when the wall is too thick
(`IsDone()==true`, equal volume), so the shim REQUIRES strictly-less volume, mapping a no-op hollow
to `E0437`, never a silent wrong shape. Example: `shell_box.datum`.

**Phase 2 — selective `fillet_edges`/`chamfer_edges` + edge tags** [`4ca6de9`]. Extends the
reference scheme to EDGES. `.edge_<tag>` yields an `EdgeSet`; the box edge catalog (§5): `top`
(4 top-rim), `bottom` (4 bottom-rim), `vertical` (4 uprights), `all` (12). `edge_between(FaceSet,
FaceSet) -> EdgeSet` (Approach C) names the single edge shared by two adjacent faces (a synthesized
`between:` tag). `fillet_edges`/`chamfer_edges(EdgeSet, Length) -> Solid` round/bevel ONLY the named
SUBSET — the most-requested deep-model op. **Determinism:** `box_edge_catalog` is the single source
of truth both the tag resolver and the `edge_between` resolver read (so they cannot disagree),
sorted by `(midpoint.z, midpoint.y, midpoint.x, length)`; the backend does a pure
nearest-midpoint lookup. The OCCT shim adds ONLY the keyed edges into the SAME
`BRepFilletAPI_MakeFillet`/`MakeChamfer` the M10 all-edges builder uses (the smallest kernel delta).
**M10 note:** the M10 all-edges `fillet`/`chamfer` paths are kept INTACT (not unified to
`edge_all`) — full unification would route them through the box-only edge catalog, regressing
fillet/chamfer of non-box solids (cylinders, gears). Example: `fillet_edges_box.datum`.

**Phase 3 — `sweep` + `loft` + `Path`** [`e8007ca`]. The two showcase builders, reusing Phase 0's
`Profile`. New opaque `Path` type (annotatable like `Profile`), a `paths: Vec<Path>` arena
(`PathId`), a `Path` param enum (`Arc { radius, angle }`, `Helix { radius, pitch, turns }`),
`arc_path`/`helix_path` builtins, `sweep(Profile, Path) -> Solid`,
`loft([Profile], Length, Axis) -> Solid`. `ShapeKind::Sweep`/`Loft` lower to defaulted
`sweep(Handle, &PathSpec)`/`loft(&[Handle])`. **Determinism (§3):** the path is carried as EXACT
analytic parameters (`PathSpec`) computed in `datum-core` (`path_wire`); the shim builds a TRUE
circular-arc edge (`GC_MakeArcOfCircle`, so an arc sweeps a Pappus-correct torus segment — a
polyline spine would mis-measure on its kinks) and a B-spline through fixed helix samples. **Runaway
guards (lowering is not fuel-limited):** loft's profile list is bounded by `MAX_PROFILE_SECTIONS =
256` (`E0442`); a helix's untrusted `turns` by `MAX_PATH_SEGMENTS = 100_000` (`E0440`). Examples:
`sweep_pipe.datum`, `loft_transition.datum`.

**Adversarial-review fix slice** [`ac0d747`]. The review found **no crit/high/med defects** — all
four invariants hold. Three low items addressed without weakening any test: the
across-build-orders face-tag determinism test now reaches the same extents via two genuinely
different arithmetic paths and asserts the full canonical `(centroid, normal)` key SEQUENCE is
bit-identical; the through-lowering test compares the resolved open-face KEY SEQUENCE at the
`datum-core` boundary (design risk #2), not just a count; and the shim nearest-match strict-`<`
tie-break is documented as correct within the box-primitive scope (well-separated centroids never
tie) with a caveat for extending the catalog to non-box primitives.

**New E-codes (11, the contiguous `E0434`–`E0444` band the design reserved):** `E0434` a
`.face_*`/`.edge_*` tag names no sub-shape (a zero-match selector, NEVER a silent empty set) ·
`E0435` non-positive selective fillet/chamfer size · `E0436` selective size too large for the
smallest selected edge (kernel non-convergence MAPPED, not a raw message) · `E0437`/`E0438`
degenerate `shell` thickness / open-face set · `E0439` degenerate profile dimension (incl. a
`regular_profile` with < 3 sides) · `E0440` degenerate-or-runaway path · `E0441` non-positive
`extrude`/`loft` height · `E0442` a `loft` with < 2 (or > 256) profiles · `E0443` an
`extrude`/`sweep`/`loft` kernel build failure (`IsDone()==false`) · `E0444` an `edge_between` that
does not name exactly one shared edge. All documented in `docs/ERRORS.md` (table + fix list) and
each builder in `docs/AUTHORING.md` / `LANGUAGE.md`.

**Examples (+5):** `extrude_hexpost.datum`, `shell_box.datum`, `fillet_edges_box.datum`,
`sweep_pipe.datum`, `loft_transition.datum`. Example count now **37 programs** (33 single-file + 4
directory modules; 39 `.datum` files).

**Tests: +105** (622 → **727**: datum-core unit 479→541, integration 41→55, CLI 44→49, datum-occt
23→82 across unit/export/assembly/discharge/optimize). Each slice added: typeck signature/arity +
wrong-dimension rejection, eval dispatch, a stub-lowering degenerate-guard test per new E-code, a
DETERMINISM test (design risk #2 — same solid built two ways / twice, asserting an identical
resolved face/edge key SEQUENCE, and a profile/path discretized identically across evaluations), and
an OCCT structural test (valid STL `solid` / STEP `ISO-10303-21` header, non-empty, the right
volume relationship — a shell strictly smaller, an arc sweep Pappus-correct — and the over-large /
self-intersecting case mapped to an `Err`, never a crash). Tests assert STRUCTURE / volume
relationships, NEVER byte-identity. **Both gates green: `cargo test --workspace` (727 pass) and
`cargo clippy --all-targets -- -D warnings` (clean); datum-core still builds with no OCCT.**

**Deferred / WHY:** **Phase 4 — boolean tag propagation** (`.face_*`/`.edge_*` tags surviving
`union`/`bore_hole`/`cut`) stays deferred as the design's hardest sub-problem (the topological-
naming core). Until it lands, selective references are SPECIFIED to work on primitive/single-builder
solids, and a reference into a post-boolean solid is a clean `E0434` — a documented limitation with
a fixable code, never a silent wrong result (invariant 3 holds throughout). The tag catalog
currently covers the box primitive (+ `all` on any solid) and grows per builder as deeper modeling
lands.

**Nothing reverted.** All five slices passed both gates on the first green and were committed.

---

## 2026-06-07 — `datum bom` (the buildability BOM) + Pillar-5 import design ✅

**Status:** DONE, both gates green, committed (no push). Two slices: a shipped CLI subcommand and a
design doc; one review-fix slice in between.

**`datum bom <PATH>` — a deterministic bill of materials** [`55b938d`, fix `37d0ef2`]. A design's
purchasable standard parts come straight out of the compiler, orderable. New PURE `datum-core::bom`
module (no OCCT, no I/O — a standard part is a norm reference, not a fabrication model, so the BOM
needs no kernel): `Bom::of` walks `Design.standard_parts` and GROUPS identical parts — same
`(designation, norm, kind)` — into counted line items via a **`BTreeMap` (never a `HashMap`)**, so
the order is a deterministic function of the key. The sort is `(designation, norm, kind-name)` —
designation first because that is what a buyer scans, with the norm + kind name as total tie-breakers
so two kinds that happen to share a designation never collapse or reorder. `Bom::render` emits a
stable column-aligned `Qty | Norm | Designation | Kind` table (+ a total line-item / total-quantity
count) as a pure function of the BOM — byte-identical across runs of the same design. An **empty
design yields an empty BOM, not an error** (`Bill of materials: (empty — …)`, still exit `0`).

New `datum bom` CLI handler mirroring `run_assembly`: compile to IR, print the BOM to stdout, write
no file. **Exit `0`** on success (empty BOM included), **`1`** if the design is rejected at compile
time, **`2`** on a missing file. Registered in the clap table + `--help`.

**Determinism (§1) is the whole point of this slice and is proven, not asserted:** the byte-identical
render test feeds the second run the SAME parts in REVERSED insertion order, so a byte-identical
result proves the **`BTreeMap` SORT** — not input order — fixes the output. (The review caught the
first version of that test as insertion-order-symmetric; this is the fix.)

**Review fix — the "missing file = exit 2" convention made UNIFORM** [`37d0ef2`]. The adversarial
review found the new `run_bom` guarded a missing path to exit 2, but the OTHER file-consuming
handlers (`check`/`build`/`verify`/`assembly`) still let a missing entry path reach `module::load`,
where it surfaced as the **`E0380` *rejection* (exit 1)** — conflating "you typed a bad path" (usage
/ I/O, exit 2) with "your design is broken" (exit 1). Lifted `run_bom`'s inline `file.exists()` into
a shared `missing_file_guard` and applied it to all five handlers BEFORE the loader. A new test
(`every_file_subcommand_maps_a_missing_file_to_exit_two`) locks the convention in. `E0380` (exit 1)
is now reserved for a module reached _from inside_ a loadable design — a dangling `import`, a vanished
directory member — which is a genuine rejection. (Docs synced: `README.md` / `AGENTS.md` exit-code
tables + `docs/ERRORS.md` §5/§8 previously documented the old E0380→exit-1 behavior for the entry
file; corrected here.)

**Pillar-5 design doc — STEP/STL import + insertion-bevel** [`9373932`, docs only]. The rationale of
record for the M12 slice: import an externally-supplied B-rep as a **fixed, already-manufactured**
reference solid and **derive new features against it** — chiefly an **insertion bevel / lead-in
chamfer** parameterized by clearance, lead-in distance, and a fit class, so an author can design
*packaging* (trays, fixtures, sockets) that accepts the foreign part with a **compiler-verified**
fit. Recommends a dedicated `import_geometry "path"` item reusing the existing `import` Str token +
the **E0389** project-root sandbox; an immutable-leaf `ImportedSolid` that is still
measurable / boolean-able / connectable; the file read at LOWER time (never in the fuel-limited
evaluator — invariant 2) with a content-hash for determinism; and the bevel COMPOSED from existing
`ChamferEdges` + the edge-tag scheme + the `fit.rs` clearance band, with auto-emitted
clearance / interference obligations so the fit is `discharge.rs`-verified, **not hoped**. Reserves a
new `E0445`–`E0457` block (live geom band maxes at `E0444`). Phased: import + measure + export →
boolean + connect → verified bevel. Adds the M12 roadmap pointer in `VISION.md`. This pillar is
unusually well-supported by existing machinery — mostly a new input source + new builders, not new
compiler theory.

**Tests: +11** (727 → **738**: datum-core unit 541→546 — grouping / counting / sorting (4 screws / 2
designations → 2 sorted line items, counts 3 + 1), mixed kinds, empty BOM, the reversed-input
byte-identity proof; CLI 49→55 — the screw line item + count + exit 0, byte-identical determinism
across two runs, the empty-BOM exit-0 case, a rejected design exit 1, a missing file exit 2, and the
every-subcommand missing-file convention test). integration 55 and datum-occt 82 unchanged. **Both
gates green: `cargo test --workspace` (738 pass) and `cargo clippy --all-targets -- -D warnings`
(clean); `datum-core` (so `bom`) still builds with no OCCT.**

---

## M12 — Pillar 5: `import_geometry` + insertion-bevel (design around bought parts) ✅ — 2026-06-08

**Status:** DONE, green, committed. Phases 1–3 of `docs/design/pillar5-import-and-insertion-bevel.md`
all landed (Phase 4 — the asset manifest — **deferred to M13/BOM**, per the design doc). Accept an
externally-supplied B-rep as a **fixed, already-manufactured** reference solid and **derive new
features against it** — chiefly an insertion bevel — so an author can design *packaging* with a
**compiler-verified** fit. Built as three green-gate vertical slices on the fillet template; the
four critical invariants (no eval I/O, deterministic content hash, no `HashMap`, no silent failure,
same-IR) held throughout and were re-audited by an adversarial review pass.

**Phase 1 — `import_geometry` as an immutable reference Solid (import + measure + export)** [`e2153d8`].
A new top-level item `import_geometry <name> "path" [as <alias>];` (Approach A) reuses the existing
`Str` token and the **E0389** project-root sandbox verbatim, binding a **module-scoped, immutable
`Solid`**. The only new IR is the immutable-leaf `ShapeKind::ImportedSolid { asset }` (no solid
inputs, like `Box`) + a `Vec` asset arena `Design.imported_assets` indexed by `AssetId`
(insertion-ordered, never a `HashMap`) — same-IR. **The load-bearing decision (invariant 2): the
evaluator never reads the file** — it records the sandbox-validated path on the leaf and stops; the
asset is read **only in `geom::lower`** (the non-fuel-limited build phase that already calls
`box3`/`write_step`), through new `GeometryBackend::import_step`/`import_stl`. The OCCT shim lands
both readers in **one relink**: `import_step` via `STEPControl_Reader` (`ReadFile` →
`IFSelect_RetDone` → `TransferRoots` → `OneShape`, requiring a non-null solid), `import_stl` via
`StlAPI_Reader`, each wrapped in the `Standard_Failure`/`std::exception`/catch-all guards so a
missing/malformed/no-solid file is a clean `Err`, never a crash or half/null shape. Determinism
(§4.2): the asset bytes are pinned by a **dependency-free FNV-1a content hash** (`geom::fnv1a_hex`;
the OCCT side hashes identically) — never a randomly-seeded hasher. The `StubBackend` mirrors both
readers with `StubNode::Imported { path, hash }` (a deterministic path-derived hash, no I/O) so
`datum-core` builds + tests with **no OCCT**. **New E-codes: E0445** (missing/unreadable at build),
**E0446** (reader fails / no solid), **E0447** (unsupported extension — caught in eval before any
read), **E0457** (content hash uncomputable).

**Phase 2 — boolean + connect the imported solid** [`ca5e75e`]. Make the Phase-1 leaf a **full
first-class operand** with no new wiring: a boolean operand (`union`/`bore_hole`/`cut` — the foreign
B-rep stays untouched, the *result* is your editable solid) and a connector endpoint placed purely
from the connector graph (the assembly solver runs DOF/collision/insertion-order/tool-access over
the mixed graph — never x/y/z). The **one new guard** is **E0449**: a bought part has no construction
history, so a *tagged* in-place editor over a bare imported base (`shell`, or a selective
`fillet_edges`/`chamfer_edges` naming `.face_top`/`.edge_vertical`/… it never built) is now a
localized `E0449` (replacing the generic zero-match `E0434`, which read as "wrong tag" not "wrong
operand"). The guard sits in `lower_shell`/`resolve_selected_edges`, fires **before** the asset is
read (so a missing path still yields E0449, not E0445), and is `HashMap`-free. The universal `all`
is the one legal tag: an `.edge_all` fillet/chamfer (rounding the whole foreign body) and all
booleans stay legal.

**Phase 3 — the insertion bevel + pocket-to-fit + verified fit (the headline)** [`35899a8`].
Design packaging *against* a bought part. Two new IR nodes — `ShapeKind::PocketToFit { mate, fit }`
and `InsertionBevel { mouth, mate, clearance, lead_in, fit }` — that lower to **existing** ops:
`pocket_to_fit` lowers to a coaxial `cut` (the way `bore_hole` does) sized at build time from the
part's **measured** mate Ø via `fit.rs`; `insertion_bevel` lowers to the **existing** `chamfer_edges`
node with the setback **derived** from clearance + lead-in (reusing the E0436 guard). **Mate-feature
resolution (invariant 1):** `.mate_outer`/`.mate_bore`/`.mate_face` field access yields a `FaceSet`,
resolved + **measured at lower time** (not in eval) by a new `GeometryBackend::measure_mate`; the
OCCT shim picks the dominant analytic cylinder/plane by the §3 canonical rule — **maximum area,
ε-tie-broken by a canonical centroid key, never `TopExp` order** — so the same part names the same
feature across OCCT versions (a determinism test proves it). The `StubBackend` mirrors it with a
deterministic placeholder. **Verification (invariant 3, §3.4):** both builders **auto-emit** an
`interference(pocket, part) <= 0` gate + a `clearance(pocket, part) >= 0` companion against the
imported solid; `lower_root` seats the foreign part **coaxially** in the pocket and exposes the
operand handles so `discharge.rs` **measures** the real distance + common-volume — a correctly-sized
pocket clears the seated part (**exit 0**), a too-tight required clearance **hard-fails (exit 1)** with
a measured value, a near-tangent one is **INDETERMINATE (exit 3)**. The fit is the **basic-hole
system** (the pocket is the `H7` datum hole; the author names a SHAFT class `g6`/`p6`/…). **New
E-codes: E0448** (STL has no clean analytic mate), **E0450/E0451** (zero/ambiguous mate),
**E0452** (invalid fit — a second hole), **E0453/E0454** (degenerate lead-in/clearance),
**E0455** (derived setback too large), **E0456** (pocket past the base wall).

**Adversarial-review fix** [`069a2b3`]. The four critical invariants were confirmed clean; four
genuine findings fixed: **(b, med)** content-hash overclaim — the FNV-1a hash gates the build (E0457)
but was never persisted on a cross-run fingerprint, so the doc comments were corrected to say it is a
**per-build determinism guard** (re-read + re-hashed every build), with the persisted fingerprint
documented as future work (Approach-C / M13). **(c, med — sandbox)** a symlink-escape through the
missing-file lexical fallback: because `import_geometry`'s asset is absent at check time (no-I/O),
resolution fell to a plain lexical clean that left a symlinked intermediate dir unresolved — fixed
with `canonicalize_existing_prefix` (canonicalize the deepest *existing* ancestor, resolving on-disk
symlinks, then lexically append the missing tail), with two tests proving a symlinked-subdir escape
and a `../..` climb are both rejected even with a missing leaf. **(low)** cross-OCCT mate
determinism — `measure_mate` now always applies the canonical centroid tie-break within an ε-band
instead of gating on exact float-equal area, so kernel jitter cannot flip the winner; E0451 fires
only on a within-ε *canonically equal* competitor (indistinguishable same-Ø twins). **(low)**
documented that the auto-emitted obligation pair is the always-on safety net (rides the discharge ε
band) while the author's explicit tighter obligation is the hard gate.

**Architecture decisions (logged):**
- **`import_geometry` is an item, not a `load_solid("…")` builtin** (Approach A, not B): the path is
  *only* an `import`-family string, never a value — keeps the no-general-strings limit intact. Placement
  is *only* via a connector — keeps the no-absolute-coordinates limit intact. The asset-manifest
  scale-up (Approach C) is deferred to M13/BOM, where an asset grows a hash + provenance + SKU.
- **The file read happens at lower time, never in the evaluator** — `datum check` does **no file I/O**
  (proven by a CLI test that points `import_geometry` at a *missing* in-tree asset and shows `check`
  still exits 0); only `build`/`verify` read the asset.
- **Same IR:** the only new IR is the immutable-leaf `ImportedSolid` + its arena, plus the two
  Phase-3 leaf nodes that lower to existing `cut`/`chamfer_edges`. Mate tags reuse `SubShapeRef`;
  the verification reuses the `Obligation`/`discharge` engine. No parallel pipeline.

**Committed fixtures + examples (inside the repo root — the sandbox forbids `/tmp`):**
`examples/vendor/cube.step` (a 20mm cube, exported by the STEP writer; source `_cube_source.datum`)
and `examples/vendor/plug.step` (a Ø12 cylinder; source `_plug_source.datum`), with `.gitignore`
exempting `examples/vendor` assets. Examples: `import_demo.datum` (Phase 1: import + measure +
export), `import_boolean.datum` (Phase 2: union + drill the derived result), `import_connect.datum`
(Phase 2: a connector-placed assembly), `packaging_tray.datum` (Phase 3: the §3.5 verified-fit
packaging flow, exit 0).

**Tests: +51** (738 → **789**): `datum-core` 546→552 (parser: `import_geometry` parses as one item,
plain `import` still parses; typeck: binds a module `Solid`, rejects binding to a `Length`),
`integration` 55→83 (StubBackend + the vendor fixtures: a bound usable `Solid`; **E0389** on an
escaping/absolute/symlinked-subdir asset path; **E0447** on a `.txt`; the **critical no-I/O test**
— `check` passes with a *missing* in-tree asset, the leaf has no inputs, the hash is `None` pre-build;
**E0445** at lower for a missing asset; the fixture lowers to an `Imported` node with a deterministic
hash across two lowers; `union(box, imported)` → compound; `bore_hole(imported)` → cut; **E0449**
(and NOT E0434) on a tagged shell / selective fillet of a bare imported base; the `.edge_all` fillet
lowers to the all-edges `Fillet`; `import_connect` places by exactly one connector; `pocket_to_fit`
lowers to a measured cut with a deterministic Ø; `insertion_bevel` lowers to a chamfer;
`pocket_to_fit` auto-emits the 2 obligations; **E0450/E0452/E0453/E0454/E0456** negatives; the
packaging example compiles + emits 4 obligations), `datum-occt` 82→ (STEP export→import round-trip
matches the box volume; a re-imported cube is a first-class `cut`/`fuse` operand; `measure_mate`
resolves the plug Ø off the real B-rep, is deterministic across two reads, resolves a planar
`mate_face`, and a box has no `mate_outer` → `Err`), `cli_build` (build `import_demo`/`import_boolean`/
`import_connect`/`packaging_tray` each export a valid ISO-10303-21 STEP at exit 0; `check` does no I/O;
`verify` PASSES with a good clearance (exit 0) and **HARD-FAILS (exit 1)** with a measured value when
the required clearance is too tight). **Both gates green: `cargo test --workspace` (789 pass, 0 fail)
and `cargo clippy --all-targets -- -D warnings` (clean); `datum-core` still builds with no OCCT.**

**Deferred:** Phase 4 (the `assets` manifest + procurement metadata — Approach C) → **M13/BOM**, where
an asset *should* grow a content hash + provenance + SKU. Until then the inline `import_geometry` item
is the documented, sufficient single-asset form. A persisted cross-run build fingerprint that records
the content hash (vs. the current per-build guard) is the same M13 work. A hard file-size / triangle
cap on imported assets is a noted future E-code extension (the read is at lower time, so it cannot hang
the evaluator regardless).

**Nothing reverted.** Both shipped slices passed both gates on the first green and were committed.

---

## M11 Phase 1 — deterministic 2D engineering-drawing export (`datum draw`) ✅ — 2026-06-13

**Status:** DONE, green, committed (5 commits). Both gates green; the `--no-default-features` (no-OCCT)
build still green. Subagents did the editing; I integrated + gated.

**CEO pick rationale.** With Pillar 5 (import + fit-to-foreign) shipped through M12.6, the next
**unbuilt** pillar was Pillar 1 (toleranced drawings). The drawings layer is also **double leverage**:
it is the cheapest path to **Pillar 7** ("the AI must see what it built") — an orthographic vector
projection an AI can read back to verify intent, far cheaper than the M14 viewer. So Phase 1 is scoped
as the *vertical slice* that unblocks both pillars: real HLR-projected views + a measured title block,
deterministic, no grammar yet. (Office-hours-style framing: ship the wedge — the SVG views — not the
full toleranced-PDF pillar in one night.)

**Flow: understand → review → implement.** Two understanding workflows first (one mapping the existing
HLR machinery — `swept_outline` — so we **generalize the one engine, don't duplicate it**; one mapping
the full `drawing { view … }` front-end path so the deferred grammar is a known quantity, not a guess).
Then a **3-lens adversarial review** of the contract (determinism / no-silent-failure / same-IR), whose
binding amendments (spec §10) drove the final design. Then **3 implementation subagents** along the
dependency DAG: (1) datum-core layer, (2) datum-occt `project_hlr` (the one C++ relink, serial), (3) the
CLI verb.

**Key decisions (logged):**
- **Generalize the HLR engine, don't duplicate.** `project_hlr` reuses `swept_outline`'s direction
  guards, the **mandatory** process-global `hlr_mutex` (HLRBRep_Algo is not thread-safe), and the HLR
  setup; it diverges only in *what it collects* (visible `VCompound` + `OutLineVCompound` edges, not a
  swept prism). The projected edges land in the global XY plane (Z≈0) so X,Y **are** the 2D page coords.
- **No grammar in Phase 1.** A drawing is **derived metadata** — no new `ShapeKind`, no IR-geometry node,
  no change to the lowering walk. `project_hlr` is a post-lower query like the discharge engine's
  measurements. The four views are hard-coded (`PHASE1_VIEWS`); the `drawing{}` grammar is Phase 2.
- **Determinism via quantize + canonical-sort-in-Rust.** The C++ shim emits raw segments in *any* order
  (no sort/round in C++); **all** canonicalization lives in the Rust `OcctBackend` wrapper and is
  unit-testable: quantize every coord to 1e-4 mm (`−0.0 → 0.0`), orient each segment `a ≤ b`, sort by
  `f64::total_cmp`, dedup. Curves tessellate to a **fixed point count** (`DRAW_ARC_POINTS = 32`), not a
  deflection, so the segment count is cross-kernel-stable. The writer is pure datum-core (Vec/BTreeMap,
  floats via `ir::format_value`). A follow-up fix quantizes the measured title-block dims too (they
  showed raw `bounding_extent` noise like `60.0000002`).
- **Per-view resilient, never silently incomplete.** `project_drawing` returns `(Drawing, Vec<String>)`:
  a view that fails to project becomes an empty view **plus a warning** the CLI prints as a `note:` line.
  **All** views empty → the hard **`E0470`** (a blank SVG is never written). A partially-empty drawing
  (≥1 view) is allowed by design.
- **`E0470` / `E0414`.** `E0470` is the no-visible-edges guard (`project_drawing`). `E0414` is the
  `StubBackend` `project_hlr` "unmeasurable without a real kernel" code — the next free code after the
  `E0410`–`E0413` stub-measurement run; like its siblings it is an indeterminate build property, not a
  source bug.

**What shipped.** `datum draw <file.datum> -o out.svg`: compiles a part on the `build` path, selects the
single emitted deliverable (reused `select_export_target`), lowers it, HLR-projects the four standard
views (front/top/right/iso), and writes a deterministic SVG — projected visible edges in a fixed 2×2 A4
(297×210) layout, view labels, and a title block (part name, measured overall W×D×H mm, scale, units,
`datum cad v<VERSION>` via `include_str!` of the `VERSION` file, sheet 1/1). Non-`.svg` `-o` is a usage
error (exit 2) before any build; the no-OCCT binary prints the same clean error as `export`.

**Tests: +13.** datum-core +11 (`render` of a hand-built `Drawing` is a valid SVG with the part name +
overall dims + view labels; **byte-identity across two `render` runs**; `overall = None` renders `—`,
never a number; `project_drawing` with a mock backend builds the expected `Drawing`; an all-empty-views
mock → `Err` **E0470**; a one-non-empty-view mock → `Ok` + a warning per empty view; `StubBackend`
`project_hlr` → coded **E0414**; the `canonicalize_segments` quantize/orient/sort/dedup logic on an
unsorted+duplicated buffer). datum-occt +4 (hermetic `box3` cube front-view extent ≈ 20 mm + non-empty;
iso two-call determinism; the cylinder curved-edge path non-empty; degenerate/zero-direction → clean
`Err`). datum-cli +5 cli_build (box_plate structural SVG; revolve_disc curved path; missing file → exit
2; non-`.svg` → exit 2; two-run byte-identity — each a **unique** temp file to dodge the known shared-temp
race).

**Gates.** `cargo test --workspace` green; `cargo clippy --all-targets -- -D warnings` clean;
`cargo build -p datum-core --no-default-features` green (the no-OCCT mirror). Real run verified:
`box_plate` and `revolve_disc` both draw, two runs byte-identical.

**Deferred to Phase 2 (→ `TODOS.md`):** the `drawing { view … }` declaration grammar (front-end path
fully mapped), fit/GD&T tolerance callouts via `fit::classify_pair` (the differentiator — a callout that
**is** the thing the compiler checked), hidden-line (dashed) edges via `HCompound`/`OutLineHCompound`,
per-feature dimension witness/extension lines, section/detail views, and the vector **PDF** wrapper.
Phase 1 is a vertical slice — the full toleranced-PDF Pillar 1 is still ahead.

**Commits:** `d8b66bd` (datum-core drawings layer — `Segment2D`, the `project_hlr` trait seam, the
deterministic SVG writer), `e18621b` (OCCT `project_hlr` HLR backend op), `6190b23` (quantize the
measured title-block dims), `45c3e2d` (the `datum draw` CLI verb). VERSION `0.6.0.1 → 0.7.0.0`.

---

## M11 Phase 2a — PDF + PNG (image) export for `datum draw` ✅ — 2026-06-13

**Status:** DONE, green, committed (3 commits). Both gates green; the `--no-default-features` (no-OCCT)
build still green. Subagents did the editing; I integrated + gated. **No C++ relink** — both new
renderers are pure `datum-core`.

**Rationale.** The user asked for **image + PDF** output. Both land on the roadmap exactly: the **PDF**
is the *literal* Pillar-1 deliverable (the vision is "export a proper engineering drawing as a PDF") —
Phase 1 emitted SVG as the cheap deterministic stand-in, so this ticks the actual PDF box. The **PNG**
is the **Pillar-7** "the AI must *see* what it built" format: vision models read **raster**, not SVG/PDF
markup, so a PNG is the AI's eyes on its own geometry. Two formats, two pillars, one projection.

**Approach: one layout → three renderers.** The crux is that SVG, PDF, and PNG must **never disagree**.
So the first move was a refactor: extract the placement math (scale fold, 2×2 cell origins, per-view
Y-flip, title-block rows) out of `render()` into a format-agnostic **`SheetLayout`** — `LineP` / `RectP`
/ `TextP` in millimetres (top-left origin, Y-down). SVG was reimplemented over the layout (`render_svg`),
and PDF/PNG are two more serializers of the *same* layout (same-IR / DRY — the view placement is computed
**once**). Both new writers are **hand-rolled and dependency-free** (no new crates), preserving the
no-deps + byte-determinism invariants a third-party converter/compressor would risk.

**2-lens adversarial byte-format review (before building — caught real corruption).** The contract went
through a byte-level review whose binding amendments (spec §10) drove the implementation and **caught
bugs that would have shipped broken files**:
- **PDF — the `String`-vs-`Vec<u8>` corruption.** Building the content stream as a Rust `String`
  silently **re-encodes a raw `0xD7`** (the `×` WinAnsi byte) **to UTF-8**, corrupting the PDF. Fix: the
  stream is a `Vec<u8>`; a **total** `winansi_byte(c)` maps every char (never `char as u8` on a
  multibyte char — that was the second latent bug); rects draw as **four explicit edges** (no `re`
  lower-left/top-left corner trap); xref offsets are byte-exact from the live write cursor.
- **PNG — three byte bugs caught pre-build.** (N1) An **OOB panic at the sheet edge**: `x_mm=297 → px
  1188 == w` is one past the last index — fixed by one `round().clamp(0, dim-1)` conversion **plus** a
  per-pixel bounds guard in the Bresenham inner loop. (N2) **Adler-32 overflow**: deferring the `% 65521`
  over the ~1 M-byte raster overflows `u32` — the mod must run **inside** the loop. (N3) **Stored-block
  split**: blocks split by exhaustion with exactly one `BFINAL=1` final block (+ an empty-raster guard),
  and `!len` taken as a **`u16`** (16-bit ones-complement), never on a `usize`. Plus panic-proof font
  indexing with Unicode transliteration (N6). Endianness (BE CRC/Adler) locked with code comments (N7).

**What shipped.** `datum draw <file.datum> -o out.{svg|pdf|png}` — the output **format is the extension**:
- **`.pdf`** → a deterministic, dependency-free **vector PDF 1.4** (A4 landscape, base-14
  Helvetica/WinAnsi): the four views + title block as the PDF content stream, byte-exact xref, no
  `/CreationDate` / `/ID` / timestamps.
- **`.png`** → a deterministic, dependency-free **8-bit grayscale raster** (1188×840 @ 4 px/mm): crisp
  1 px integer-Bresenham lines + an embedded **5×7 ASCII bitmap font**, encoded with hand-written
  **CRC-32** (per chunk) + **Adler-32** (over the filtered scanlines) + **stored DEFLATE** (no
  compressor → no nondeterminism).
- CLI: `run_draw`'s extension guard now accepts `svg|pdf|png` (else **exit 2** before any build); the
  `draw` verb dispatches to `render_svg`/`render_pdf`/`render_png` and writes text or bytes. The success
  line reports the format label + byte size; the per-view `note:` warnings and the `E0470`
  all-views-empty guard are unchanged (shared via `project_drawing`).

**External validation.** On the real binary: **`qpdf --check`** passes the PDF (no syntax/stream errors,
v1.4, 1 page); **`pdfinfo`** reports the A4 page; **`file`** reads the PNG as `PNG image data, 1188 x 840,
8-bit grayscale`; **`sips`** + a **python `zlib`** roundtrip decompress the IDAT stream to 998 760
filtered bytes (every chunk CRC valid, Adler valid); all-`0xFF` Adler == `0x32570e5a`. Two runs of each
format `cmp` byte-identical.

**Tests.** datum-core: `layout()` shape (4 views + title block), `winansi_byte` totality + a non-Latin1
title (`é→°`) renders clean, PDF header/EOF/catalog/stream + xref offsets each land on `N 0 obj`
(offset-drift guard) + two-run byte-identity; PNG chunk-CRC recompute, zlib stored-block + Adler
roundtrip, all-`0xFF` Adler, empty-block, Unicode-font no-panic, two-run byte-identity. datum-cli: `.pdf`
exits 0 + starts `%PDF`, `.png` exits 0 + PNG signature, `.svg` regression, `.dxf` → exit 2, two-run
byte-identity for pdf + png (unique temp files per test).

**Gates.** `cargo test --workspace` green; `cargo clippy --all-targets -- -D warnings` clean;
`cargo build -p datum-core --no-default-features` green (the no-OCCT mirror). Real run verified:
`box_plate` draws to all three formats, each two runs byte-identical.

**Still deferred (→ `TODOS.md`).** This is **orthographic views + a title block in three formats** — not
a full toleranced drawing. Remaining Phase 2: fit/GD&T tolerance callouts via `fit::classify_pair` (the
differentiator), hidden-line (dashed) edges via `HCompound`/`OutLineHCompound`, the `drawing { view … }`
declaration grammar, per-feature dimension witness/extension lines, and section/detail views. The full
toleranced/GD&T Pillar 1 is still ahead.

**Commits:** `a72a5a5` (shared `SheetLayout` refactor + the deterministic vector PDF renderer),
`9c77a82` (the deterministic grayscale PNG raster renderer), `df980fd` (the `.pdf`/`.png` CLI format
dispatch + tests). VERSION `0.7.0.0 → 0.7.1.0`.

---

## M11 Phase 2 — hidden lines + colored surfaces for `datum draw` ✅ — 2026-06-13

**Trigger.** Two **user bug reports** + one **feature request**, all off the first render of
`datum draw … -o test.png`:
1. *"inner holes don't get displayed correctly."* A through-bore was shown only where it was directly
   visible (face-on, iso) and **dropped** from the edge-on (front/right) views where it sits behind
   material — there was no hidden geometry on the sheet at all.
2. *"the png text rendering does not work."* The PNG title block + view labels came out **upside-down**.
3. *"i want the possibility for colored surfaces so different surfaces can more easily be
   differentiated."* The drawing was wireframe-only; in the iso view especially it was hard to tell one
   face from another.

**Root causes (both bugs, found by reading the source).**
- **Visible-only HLR.** `project_hlr` collected only the **VISIBLE** edge compounds (`VCompound` +
  `OutLineVCompound`). OCCT *already* computes the **HIDDEN** edges (`HCompound` + `OutLineHCompound`)
  in the same HLR pass — the op simply never returned them, so a bore occluded behind material was
  drawn nowhere. The engineering convention is to show occluded features as **dashed** lines.
- **Font bit-row flip.** The 5×7 bitmap `FONT` packs each column **LSB = top** (bit 0 = top row), but
  `draw_text` blitted row `r` from bit `6−r` (treating bit 6 as top), flipping **every** glyph
  vertically. A one-character fix: read bit `r`. (SVG/PDF text was never affected — only the PNG
  rasterizer.) A pixel-decoding test on an asymmetric glyph (`'L'`) now pins it upright.

**Fix 1 — hidden (dashed) lines (`1b1f822`).** `project_hlr` now also collects the hidden pair the same
way (same `TopExp` edge walk, same straight/curved tessellation) and tags each segment: the FFI buffer
went to **5 doubles/segment** (`x1,y1,x2,y2,kind`, kind 0=Visible 1=Hidden); `Segment2D` carries a new
`EdgeKind {Visible, Hidden}`; `canonicalize_segments` dedups **visible-over-hidden** (a segment visible
in any edge set never *also* draws dashed). All three renderers dash hidden edges with a **fixed** dash
constant (deterministic, not derived from anything variable) — SVG `stroke-dasharray`, PDF dash pattern,
PNG dashed Bresenham (`DASH_PX` from the fixed mm constant). The bore now shows as dashed lines in its
edge-on + iso views.

**Fix 2 — colored surfaces (`1813a24`).** A new **opt-in** `datum draw --color`. Design:
- A new OCCT op **`project_faces(shape, dx,dy,dz)`** projects each **front-facing** face to a 2D
  polygon + a representative depth + a stable per-face index. Faces are iterated in a **stable order**
  (`TopExp::MapShapes(…, TopAbs_FACE, map)` → the index is the color/sort key); the **back-face cull**
  is a dot product `n·d` (outward normal vs view dir) whose sign was **pinned empirically by box
  face-count tests** — a FRONT view of `box3(20,20,20)` keeps **exactly 1** face, an ISO view keeps
  **exactly 3** (grazing/edge-on faces `|n·d|<eps` culled too). The outer wire is walked with the
  2-arg `BRepTools_WireExplorer(wire, face)` and **every** sampled 3D point is run through
  `projector.Transform` (the page X,Y + linear depth Z) — these are real 3D edges, not pre-projected.
- datum-core: `Face2D` + a fixed `FACE_PALETTE` + `canonicalize_faces` (quantize, drop degenerate,
  ring-rotate each polygon to its lex-min start so the stored order is wire-start-invariant, painter's
  sort = depth so the **near face draws last**, total-order `f64::total_cmp` — never a
  `partial_cmp().unwrap()`). The renderers fill the polygons **back-to-front UNDER** the wireframe
  (SVG `<polygon>`, PDF `rg`/`f`, PNG scanline fill); the **PNG switches to 8-bit RGB** (`color_type 2`,
  3 B/px) in color mode. Without `--color`, `fills` is empty → output is byte-for-byte the prior
  grayscale/fill-free sheet (a regression guard).

**Adversarial OCCT review *before* building (spec §8 amendments — caught the real traps).** An
OCCT-specifics review of the colored-surfaces contract found and pre-empted the bugs most likely to
ship:
- **Cull + depth signs are ambiguous against OCCT's eye convention** — easy to get backwards. The
  amendment forced the cull to be a `n·d` dot product whose sign is chosen by making **both** box
  face-count tests pass (1 front / 3 iso), and pinned **larger projector-Z = nearer** so the painter's
  sort draws the near face last. (Don't assume the sign — assert face counts.)
- **The "Transform every sampled point" trap.** Unlike `project_hlr` (whose edges arrive
  pre-projected from `HLRBRep_HLRToShape`), `project_faces` walks **real 3D** outer-wire edges — the
  review flagged that forgetting `projector.Transform` on each sampled point (reading raw 3D X,Y) was
  the single most likely bug, so it became a binding §8(D) item.
- Plus: use the orientation-aware `BRepGProp_Face` normal (don't double-flip on `REVERSED`), no
  `hlr_mutex` needed (re-entrant calls only), per-face 3-arm catch + `continue` (a bad face is skipped,
  never fatal), null/degenerate guards (`OuterWire.IsNull`, zero normal, zero shoelace area).

**Gates.** `cargo test --workspace` green; `cargo clippy --all-targets -- -D warnings` clean;
`cargo build -p datum-core --no-default-features` green (the no-OCCT mirror — the StubBackend
`project_faces` returns the new coded **`E0415`** "unmeasurable without a real kernel", mirroring
`project_hlr`/`E0414`). Determinism preserved: fixed dash constants, stable face index → palette color,
total-order sorts, no `HashMap` — two runs of every format (with and without `--color`) byte-identical.

**Visual validation.** `bushing`/`gear_pair` re-rendered: PNG text **upright**; the bore shows as
**dashed** lines in the edge-on + iso views; `--color` fills each surface with a distinct palette color
under crisp black visible/dashed outlines; the non-`--color` output is unchanged (clean grayscale line
drawing). On the real binary, `datum draw examples/bushing.datum -o c.png --color` exits 0 (RGB PNG,
~3.0 MB vs ~1.0 MB grayscale), `-o c.svg --color` emits `<polygon …fill="#…">`, and the default sheet
is byte-for-byte the prior behavior.

**Still deferred (→ `TODOS.md`).** Hidden lines + colored surfaces now ship; remaining Phase 2 is the
**fit/GD&T tolerance callouts** (the differentiator, via `fit::classify_pair`), the
`drawing { view … }` declaration grammar, per-feature dimension witness/extension lines, and
section/detail views — a full toleranced/GD&T Pillar-1 drawing is still ahead.

**Note on painter's algorithm (logged, not a bug).** `--color` sorts **whole faces** by a
representative depth with **no per-pixel depth test** — clean for convex parts (the bushing), but for a
complex non-convex part where two faces interpenetrate in the view the fill order can be slightly off
in the overlap region. It is meant to *differentiate surfaces*, not to render a shaded solid; the black
wireframe on top is the precise geometry either way.

**Commits:** `1b1f822` (hidden-line dashed edges + the upright-PNG-text font fix), `1813a24`
(`datum draw --color` colored-surface fills — `project_faces` + painter's algorithm + RGB PNG).
VERSION `0.7.1.0 → 0.7.2.0`.

---

## M11 Phase 2 — `datum draw --color` becomes a real OCCT SHADED render ✅ — 2026-06-14

**User feedback on the shipped painter's `--color`.** Two complaints + a directive: (1) the per-face
palette colored **every** face a different color — **noise**, not information (you couldn't read the
form, you read a kaleidoscope); (2) **holes were not rendered** — only the outer wires were projected
and filled solid, so a through-bore survived merely as the **black edge** drawn over a solid fill, never
as an actual hole; (3) the directive: **"use OCCT rendering"** — stop hand-rolling a fake fill, hand the
part to OpenCascade's actual renderer and get shading / hidden-surface removal / real holes for free.

**Feasibility tested first.** Before committing to the rewrite I confirmed OCCT 7.9 can render
**offscreen** with no on-screen window: `V3d_View::ToPixMap` over an `Aspect_NeutralWindow` on the
OpenGl driver renders to an in-memory `Image_PixMap` (RGB bytes) headless. That made the pivot real, so
I built it.

**The pivot — `render_shaded` (`64febc4`).** A new OCCT op renders each view as a proper shaded 3D
solid:
- Offscreen `V3d_View::ToPixMap` (OpenGl driver, `Aspect_NeutralWindow`, **orthographic**, white bg).
  Each SOLID is added shaded in a **per-part palette color** with black face-boundary edges, the camera
  is set from the view dir/up (same convention as `project_hlr`), `FitAll`, then `ToPixMap` → **RGB
  bytes**. So: real shading, correct **hidden-surface removal**, **real holes** (the bore is an actual
  hole), crisp edges — all from the kernel, none hand-rolled.
- **MANDATORY GL mutex.** `V3d` / the GL context are **not** thread-safe; a global mutex around the
  whole render serializes it so it runs clean under parallel `cargo test`. `build.rs` links
  `TKV3d`/`TKOpenGl`/`TKService` + the macOS `OpenGL`/`Cocoa` frameworks.
- **datum-core:** a `render_shaded` trait method (default `Err`; the StubBackend returns the coded
  **`E0416`** — "unrenderable without a real kernel" — on a no-OCCT build); a `RasterImage`; the
  per-view shaded raster is carried on the layout with its placed sheet rect. The three renderers
  **EMBED** it: PNG blits it (8-bit RGB, `color_type 2`), SVG `<image href="data:image/png;base64,…">`,
  PDF an image XObject (dynamic object + xref). The whole **painter's path was removed** — `Face2D`,
  `FACE_PALETTE`, `canonicalize_faces`, the scanline/polygon fills, the `project_faces` op. The default
  line drawing is unchanged.
- **Per-part colors + real holes + shading** are the whole point: the two gears of a pair read as
  distinct parts (per-part color), but surfaces *within* a part now read by **shading**, not per-face
  noise; and a bore is a hole you can see through, not a black edge over a fill.

**The `bounding_extent` dims fix (same commit).** A shaded render **meshes** the shape, and the old
`bounding_extent` default boxed that **coarse mesh** — inflating the title-block dims (a Ø20 bushing
read **20.0761**, and the value drifted with render order). `bounding_extent` now boxes the **EXACT
geometry** (`BRepBndLib::Add`, `useTriangulation=false`; STL export still falls back to the mesh). Dims
are clean — **20 × 20 × 12** — and render-order-independent.

**Determinism caveat (logged, important).** The shaded render is a **GPU render**: deterministic
**per-machine** but **NOT** part of the cross-platform byte-identity guarantee — its tests assert
**structure** (an embedded `<image>` / image XObject / RGB PNG), never bytes. The **default** line
drawing keeps the **full** guarantee (byte-identical per platform, same geometry across kernels). The
old `E0415` (`project_faces` stub) is **retired** with the op; the current no-OCCT stub codes are
`E0410`–`E0414` + **`E0416`**.

**Gates.** `cargo test --workspace` green; `cargo clippy --all-targets -- -D warnings` clean; the
no-OCCT `datum-core` mirror green (StubBackend `render_shaded` → `E0416`). **Visual validation:**
`bushing` + `gear_pair` ISO render as proper shaded 3D solids with **real bore holes** and **per-part
colors**, clean dims. (An edge-on view of a many-toothed gear is still a dense bar — a faithful render
of a lot of coincident geometry, not a bug.)

**Commit:** `64febc4` (`datum draw --color` → OCCT shaded render via `render_shaded` + the
`bounding_extent` exact-geometry dims fix; painter's path removed). VERSION `0.7.2.1 → 0.7.3.0`.
