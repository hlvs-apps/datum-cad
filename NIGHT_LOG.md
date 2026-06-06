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

## M9 — 2D sketches → extrude / revolve / loft ✅

**Status:** datum-core DONE, green, no-OCCT. (The OCCT exact-edge decode is M9b, separable.)

A solid can now be swept from a 2D profile. Design decisions:

**Two first-class types, one internal.** `Sketch` (a closed 2D loop) and `Section` (a Sketch +
its z) are first-class `Value`/`Type`s; `Segment` is internal — produced by the path builtins
and consumed only inside `sketch(...)`. `loft` deliberately consumes `Section` values, not bare
sketches (a bare Sketch to `loft` is a TYPE error), so each section carries its own z explicitly.

**Point was dropped — segment builders take absolute x,y.** Rather than a `Point` type, the
segment builders take raw `(x, y)` Length pairs: `start(x, y)`, `line(to_x, to_y)`,
`arc(via_x, via_y, to_x, to_y)`, `spline(x1, y1, ..., xn, yn)`. Coordinates are ABSOLUTE,
head-to-tail; a sketch MUST begin with exactly one `start`. `assemble()` canonicalizes winding
to CCW and hard-rejects a collinear arc via (not the tessellator's silent line-fallback).

**Twist is an optional trailing POSITIONAL arg, not named.** The plan said "named arg", but
builtins are positional-only (`eval_positional_args` rejects named args), so `extrude(profile,
height [, twist])` takes twist as an optional trailing positional `Angle` (default `0deg`),
capped at 45° (E0436). Angle quantities already store radians (deg is converted at literal
time), so no further coercion was needed.

**Plane convention.** extrude/loft embed `(u, v) -> (X, Y)` and sweep `+Z`; revolve embeds
`(u, v) -> (radius = u, height = v)` about `+Z` (every u >= 0). A full 360° revolve may touch
the axis (a sphere); a partial revolve needs a strictly off-axis profile (u > 0) or it makes a
degenerate zero-radius edge (E0433). `extrude(circle(20mm), 12mm)` is exactly
`cylinder(20mm, 12mm)` — the bridge identity.

**M9.0 baseline fix.** A test's `StubNode` match was non-exhaustive (the new sketch shape
kinds were not covered); fixed so the no-OCCT build stays green.

**Error codes E0430–E0439:** E0430 extrude height not positive, E0431 invalid profile, E0432
revolve angle out of (0°, 360°], E0433 revolve off-axis rule, E0434 loft needs >= 2 sections,
E0435 spline odd coordinate count, E0436 extrude twist > 45°, E0437 loft z not strictly
increasing, E0438 sketch assembly error, E0439 a Sketch/Section/Segment where a Solid/Part is
required.

**3 new examples (all `datum check` exit 0, no-OCCT):** `sketch_extrude_bracket.datum` (a
rounded bracket footprint, `sketch(start, line, arc, line)` → extrude), `turned_profile.datum`
(an off-axis L-profile revolved 360° into a turned flanged bushing, `process turning` to
foreshadow M10), `lofted_transition.datum` (two circles lofted into a round-to-round reducer).
`build -o` for sketch solids waits on the M9b OCCT shim; the examples document `check`.

---

## M10 — static manufacturability analysis by process ✅

**Status:** DONE, green (no-OCCT). Not committed (parent verifies + commits).

A NEW kernel-AGNOSTIC `crates/datum-core/src/manufacture.rs`: it depends ONLY on `ir` + `sketch`
+ `process` + `span` — it does NOT reference `geom::GeometryBackend` or any OCCT type, so the
whole classifier builds and tests with `--no-default-features`. **It never fabricates a PASS:**
an undecidable verdict is `Indeterminate` (reusing the discharge engine's discipline), the
locked cross-cutting guard #6.

**Classifier (`classify`)** — a pure deterministic descent (the `pitch_diameter` worklist+visited
pattern, visited-guarded against a future cyclic IR), with an EXHAUSTIVE `match ShapeKind` (no
`_` wildcard — a new builder variant is a compile error here, the completeness discipline). Keyed
on the SKETCH PROFILE + revolve angle + axis-coincidence, NEVER the top builder alone:
- cylinder → Axisymmetric{full}; `extrude(circle)` → Axisymmetric{full} (the cylinder XY path);
  full `revolve` (≈ 2π within 1e-9) → Axisymmetric{full}; **partial** revolve → Freeform.
- `extrude` with twist != 0 → Freeform; polygon/arc profile → Prismatic.
- **`spur_gear` → Prismatic** (teeth need hobbing/milling — a gear is NOT turning-capable, the
  adversarial-flagged false-pass); **helical gear → Freeform** (twisted teeth).
- `loft` → Freeform; `bore_hole` descends inputs[0] (a coaxial bore preserves the blank's class,
  so a bored cylinder stays Axisymmetric); `union` → Axisymmetric iff EVERY input is Axisymmetric,
  else Prismatic iff every input is Prismatic-or-Axisymmetric, else Freeform (Axis inputs ignored).
- DEFAULT: anything not PROVABLY axisymmetric or prismatic is Freeform (conservative).

**Per-process verdict (`report`/`analyze`)** using each deliverable's effective process:
- fdm/sla → Manufacturable for ANY class (additive prints anything), with a soft note.
- turning → Manufacturable IFF Axisymmetric{full} AND turning-chuckable (a cylindrical OD with
  grip length `>= 0.5·OD`, read from cylinder dims / extrude-circle bounds / revolve bbox).
  Else E0500 (class mismatch) or E0501 (OD too short). Each NOT line carries a fix.
- cnc_mill → Manufacturable IFF (Prismatic|Axisymmetric) AND mill-chuckable AND tool-reach does
  not FAIL. Freeform → E0502; a sub-tool-radius authored concave fillet → E0503; a true-3D-reach
  / enclosed-void / spline-curvature question → Indeterminate (honest, never a fabricated PASS).
- casting → Indeterminate for any Extrude/Union (vertical extrude walls have 0° draft, unprovable
  statically — E0505); a full revolve gets a best-effort re-entrant-undercut check via `min_u`
  monotonicity, but its draft is still unverifiable statically. NEVER a casting PASS.

**APPROXIMATIONS called out (in the module doc AND the report text):**
- *Tool-reach* (M10.d) is a CONSERVATIVE SKETCH-LEVEL pre-check: it walks a Prismatic Extrude
  profile's authored `PathSeg::Arc`s, reads each radius via `sketch::circle_through` (made
  `pub(crate)`), and finds the smallest CONCAVE arc (a CW sweep on the CCW-canonical loop, the
  same sign convention as the tessellator's `arc_sweep`). It catches AUTHORED-ARC fillets only —
  NOT boolean-interaction concavities (those → Indeterminate). It is a SEPARATE, clearly-labelled
  check from `accessibility.rs` (which measures real 3D tool clearance in the solved assembly);
  it does not contradict it. A spline profile → Indeterminate for reach.
- *Chuckability* (M10.e) is a dims approximation, not a fixture sim: a Prismatic extrude has a
  planar XY base BY CONSTRUCTION (said so); a round part milled is a WARNING ("clamp on the OD in
  a collet / machine a flat"), not a fail.

**Error codes E0500–E0505:** E0500 turning class mismatch, E0501 turning OD too short, E0502
cnc_mill freeform, E0503 concave radius < tool radius, E0504 cnc_mill not chuckable, E0505 casting
unverifiable (→ Indeterminate). The CLI carets carry D0500 (Indeterminate note) / M0500 (pass note).

**CLI:** new `datum manufacture <FILE-or-DIR>` (kernel-free) — classify each emit, print the
per-part report, exit nonzero IFF any verdict is NotManufacturable (Indeterminate is a SOFT fail
→ reported loudly, exit 0). Integrated into `build` AND `verify` as a NON-FATAL report by default
+ an opt-in `--fail-on-unmanufacturable` flag that flips the exit code. Existing `cli_build.rs`
exit codes are unchanged without the flag.

**IR touch:** `eval::EmittedDeliverable` gained `shape: Option<ShapeId>` (set from the emitted
value's `as_shape()` in `eval_emit_stmt`), so the classifier finds each deliverable's geometry.

**Determinism:** no `HashMap` (Vec only); reports emitted in deliverable INDEX order; a
determinism test pins the ordering. Float comparisons are tolerance-banded (1e-9) /
`total_cmp`, never bare `partial_cmp().unwrap()`.

**Tests:** 22 classifier/verdict unit tests in `manufacture.rs` (one part per class incl.
spur→Prismatic / helical→Freeform / partial-revolve→Freeform / bored-cylinder→Axisymmetric /
union-of-coaxial→Axisymmetric / union(cylinder,prism)→Prismatic; fdm accepts every class; turning
rejects prismatic E0500 + a short OD E0501 + accepts a chuckable cylinder; cnc_mill rejects
freeform E0502 + flags a sub-tool-radius fillet E0503; casting on extrude/revolve is Indeterminate
E0505; a spline reach is Indeterminate; a purchased no-shape part is Indeterminate, never a pass)
plus 4 CLI tests. `cargo test -p datum-core --no-default-features`: 374 pass.

**2 examples (no-OCCT):** `examples/not_millable.datum` (an L-bracket with a 0.5 mm concave inner
fillet < the 1 mm cnc_mill tool → NOT MANUFACTURABLE E0503 with a fix, exit nonzero — a teaching
example); `examples/turned_profile.datum` reports MANUFACTURABLE for turning (exit 0).

---

## M12 — insertion bevels / packaging generation ✅

**Status:** DONE, green (no-OCCT + OCCT). Not committed (parent verifies + commits). A direct
user request, re-ordered AHEAD of M11.

GENERATE PACKAGING for a part: an enclosing block with a cavity cut out (sized to receive the
part with a loose clearance fit) plus an insertion **lead-in bevel** at the opening so the part
guides itself in. Two builtins: `pocket(part, clearance [, bevel_depth, bevel_angle])` and the
high-level `packaging(part [, clearance [, depth [, angle]]])` with defaults (0.3mm / 3mm / 30deg)
so `packaging(part)` works. Both lower to a new `ShapeKind::Pocket { clearance, bevel }`.

**Key decisions (refinements over the spec's literal text — DRY-er + stub-testable):**
- **Symbolic AABB, not a new OCCT `Bnd_Box` FFI.** A new kernel-agnostic `geom::shape_aabb`
  reads the part's bounding box from the parametric IR (cylinder: x,y∈[-d/2,d/2], z∈[0,h];
  extrude: profile bounds × height; revolve: ±max_u × v-range; gear: ±tip × width; bore: the
  blank's box; union: the connector-solved union of member boxes). This makes `pocket` lower on
  BOTH the dependency-free stub AND OCCT with **no new C++**.
- **Cavity + bevel from EXISTING backend ops only** (`box3`/`translate`/`cut`, plus `loft`/`cut`
  for the bevel) — **no new shim method**. The bevel is a truncated-pyramid (frustum) cut at the
  opening: two rectangle sketches lofted (the M9b loft op, reused) then cut, so the mouth flares
  `depth·tan(angle)` wider at the top. NOT `BRepFilletAPI_MakeChamfer` (which needs FFI edge
  selection the Handle arena does not expose).
- **LOCKED cavity approximation: AABB + clearance** (a true Minkowski offset of an arbitrary
  b-rep is out of scope) — documented in the IR, the lowering, and LANGUAGE.md.

**Cross-cutting completeness:** every exhaustive `ShapeKind` match across the crate grew an
explicit `Pocket` arm (no `_` swallow): `geom` lowering + `blank_height`,
`geom_stub::pitch_diameter`, `manufacture::classify` (→ Freeform, a complex printed cavity) +
`od_and_length`, and the assembly / accessibility / insertion height readers.

**Error codes:** E0510 (target not a part/solid), E0511 (bevel angle not in 0..90°), E0512
(bevel depth >= cavity depth), E0513 (part bounding box unavailable — never a panic). Every
dimension is finite-guarded (E0408) before it reaches the kernel.

**Tests:** no-OCCT — pocket lowers to box+box+cut (and +loft+cut with a bevel); angle 0/90
rejected E0511; over-deep bevel E0512; the symbolic AABB returns the right extents for a cylinder
and an extrude; E0510 on a sketch target; arity-3 rejected; typeck signatures + the optional-arg
arities. OCCT — `packaging` exports a valid positive-volume solid; the beveled pocket removes
MORE material than the plain one (kernel proof the opening is wider than the floor); the cavity
strictly contains the part + clearance. `cargo test -p datum-core --no-default-features`: 391
pass; `datum-occt`: green (incl. 3 new packaging tests).

**Example:** `examples/packaging_pocket.datum` (a cylindrical part → a beveled insertion pocket,
`process fdm`). Builds a real STL: `datum build examples/packaging_pocket.datum -o /tmp/m12_pkg.stl`
→ exit 0, 48 triangles, 12160 bytes.

---

## M11 — multi-step manufacturing (process plans) ✅

**Status:** DONE, green (no-OCCT + clippy ×2). Not committed (parent verifies + commits). The
LAST big milestone; reuses M10 entirely (kernel-free) — a routing path ADDED beside the M10
single-process path, never replacing it.

A part declares an ordered routing — `part.process = route(turning, cnc_mill);` — and `datum
manufacture` decomposes the part and reports the routing.

**Additive `plan` field — a deliberate deviation from the contract's `PartProcess` enum, chosen
for minimal regression risk now that M10 is LIVE.** The contract said "introduce
`enum PartProcess { Single(String), Plan(Vec<String>) }` on Value::Part + EmittedDeliverable".
But M10 + its 391 core / 30 CLI tests now read `process: Option<String>` directly; refactoring it
to an enum would touch every reader (emit, eval `.process`, the CLI summary, `manufacture`) and
risk regressing freshly-shipped code for no behavioral gain. So M11 instead:
- KEEPS `process: Option<String>` EVERYWHERE byte-for-byte (the single-process path is unchanged);
- ADDS a parallel `plan: Option<Vec<String>>` to `Value::Part` AND `EmittedDeliverable` AND the
  `manufacture::EmittedPart` mirror (`None` = no plan = existing behavior). A plan's first step
  also populates `process`, so every existing single-process reader sees a sensible value.

**IR:** `Process::Plan { steps: Vec<String> }` ADDED alongside `Fabricated { target }`. A SINGLE
step stays `Fabricated` so obligation-target string matching (`process.rs` from_ident / discharge
target lookup) is **untouched** for existing programs (regression-tested:
`single_process_assembly_part_records_fabricated_not_plan`); a genuine multi-step routing lowers
to `Plan` (`routed_assembly_part_records_a_plan_in_the_ir`). `Process` had no exhaustive `match`
in the crate (only `is_purchased`'s `matches!`), so no arm-completeness fallout.

**`route(...)` builtin → a new `Value::ProcessPlan(Vec<String>)`:** variadic (`variadic_min 1`),
each arg a built-in process ident (`Value::Target`, exactly what a bare `cnc_mill` evaluates to)
— mirrors `union` (datum has no list literal). Empty `route()` ⇒ **E0520** (emitted in typeck so
it beats the generic "takes at least 1" arity error with a stable code); a non-process arg ⇒
clean reject. Registered in `is_builtin` + `eval_builtin`; `Value::kind_name` (the one exhaustive
`Value` match) grew a `ProcessPlan` arm. `Type::ProcessPlan` added (display "ProcessPlan",
self-assignable only, NOT in `from_builtin_name`); `route`'s typeck signature is `(Target…) ->
ProcessPlan`; `part.process =` now accepts `Target` OR `ProcessPlan`. The single-ident
`part.process = cnc_mill;` is unchanged (the `Value::Target` branch of the assignment).

**Routing check (`manufacture::route_report`) — HONEST, Indeterminate where undecomposable.** The
IR has one opaque construction graph per part, so the check proves only the TOP-LEVEL union
members (a `union`'s non-axis inputs; a non-union is a single member) — read with the SAME descent
`classify` uses. Each member is classified; the steps, in order, must COVER them: `turning` covers
`Axisymmetric{full}` (grips the OD), `cnc_mill` covers `Prismatic` (clamps the turned OD if a
turning step preceded it, else a planar base), additive covers anything. MANUFACTURABLE iff every
member is covered and no step is left with nothing to make.
- The key discriminator for a step/member that can't be covered: **does the part have a FREEFORM
  member?** A freeform body cannot be PROVEN to decompose into turn/mill features ⇒ `INDETERMINATE`
  (a loud soft fail, exit 0, never a fabricated pass — "not decomposable into [steps] from its
  construction graph"). A KNOWN-class part (axisym/prismatic) whose route is mis-ordered/incomplete
  — e.g. `route(cnc_mill, turning)` on a prism, the turning step finds no axisymmetric member — is
  the confident hard fail **E0521** (first failing step named, exit 1). This is what keeps the
  freeform case honest while still hard-failing a genuinely wrong route. (A `worse_verdict` helper
  folds per-step verdicts into the overall one, hard > indeterminate > pass.) WIP geometry between
  steps is NOT modeled (out of scope, per the spec).

**CLI:** `run_manufacture` walks emits in source order; a deliverable with a `plan` prints a
numbered routing (mirroring "Assembly instructions:") via `print_route_report`, else the M10
single-process block via `print_single_manufacture_report` (factored out of the old
`print_manufacture_report`, which is removed). Exit nonzero **iff** a route step FAILS (E0521); an
Indeterminate route is a loud soft fail (exit 0), like M10. Carets: a FAILED step → E0521 error,
the undecomposable note → D0520 warning, a clean step → M0520 note.

**Error codes:** **E0520** (empty `route()`), **E0521** (a route step cannot be produced for the
part's class), **D0520** (route indeterminate / undecomposable — soft fail).

**Tests:** core lib +8 in `manufacture` (turn-then-mill on a cylinder+prism union ⇒ OK; a
freeform loft ⇒ Indeterminate, NOT pass + "not decomposable"; `route(cnc_mill, turning)` on a
prism ⇒ E0521; `route(turning)` on a prism ⇒ E0521; empty route guarded; invalid-process step;
determinism). Integration +6 (plan recorded in order + process mirrors step[0]; single-ident still
works with no plan; empty route E0520; non-process arg rejected; single-process assembly stays
Fabricated; routed assembly records a Plan). typeck +2 (route plan type-checks; non-process arg is
a type error). `cargo test -p datum-core --no-default-features`: **400 lib + 28 integration**;
`datum-cli`: **30**. Clippy clean (both feature sets), no `_` swallow in any
Value/Process/ShapeKind/Type match.

**Example:** `examples/multi_step_part.datum` — a `union(coaxial-cylinder, prismatic-boss)` routed
`route(turning, cnc_mill)`. `datum manufacture examples/multi_step_part.datum` → a 2-step routing:
`1. turning: produce axisymmetric core (OD 20mm, chuck on OD) — OK`,
`2. cnc_mill: mill the prismatic feature (clamp on the turned OD 20mm) — OK`, exit 0.
REGRESSION verified: `datum manufacture examples/turned_profile.datum` still prints the
single-process MANUFACTURABLE turning block, exit 0.

---

## M13 — spec-gap cleanup (4 independent fixes) ✅

**Status:** DONE, green (no-OCCT core + OCCT CLI + clippy ×2). Not committed (parent verifies +
commits). Four independent hygiene/correctness fixes from TODOS.md, done in priority order 1>2>3>4.

**1) `--strict` exit code for INDETERMINATE obligations (CLI-only, highest value).** Added a
`--strict` flag to `build` and `verify`. Default behavior is **unchanged**: a hard obligation FAIL
⇒ exit 1; an INDETERMINATE (build succeeded, measurement unavailable / near-boundary) ⇒ exit 0
(the export succeeded). With `--strict`: any INDETERMINATE ⇒ exit **2** — a DISTINCT code from the
hard-fail 1 — with a clear "escalated to a failure (exit 2)" note. Threaded `strict` through
`run_build`/`run_verify` → both cfg variants of `discharge_obligations`; a shared
`strict_indeterminate_exit(strict, count)` chooses 0-vs-2 (also used by the no-OCCT path, where
every obligation is indeterminate). New example `examples/near_boundary_clearance.datum`: a tangent
gear pair whose clearance measures ~0mm against a `0.00005mm` threshold (inside
`NEAR_BOUNDARY_EPSILON`) ⇒ a deterministic INDETERMINATE.

**2) `bore_hole` cutter-height fallback (E0540).** `lower_bore_hole` did
`blank_height(blank).unwrap_or(0.0)` ⇒ a ~2mm cutter (a shallow pocket, not a through-bore) for any
blank `blank_height` returns `None` for (revolve / loft / union; the `_ => None` arm). FIX: on
`None`, fall back to the blank's symbolic bounding-box Z-extent (`shape_aabb`, the M12 kernel-
agnostic helper — covers cylinder/extrude/revolve/bore_hole/gear/union/loft/pocket); only when even
that is unavailable (a truly unknown envelope) emit a localized **E0540** rather than drill a
silently-shallow hole.

**3) Import path-traversal hardening (E0550, security/TODOS P1).** The module loader resolved
`import` paths with no restriction (absolute, `../../..`, symlinks → any accessible file readable as
a module). FIX: a new `Loader::root` (the **parent of the entry module's directory**, canonicalized)
plus an `import_within_root` guard in `load_entry`: reject an **absolute** written path, and require
the canonical resolved path to be a **descendant** of the root — else a localized **E0550**,
rejected before any I/O. The root is the entry dir's PARENT so the established one-`..` **sibling**
import model (`import "../lib"`, used throughout the loader tests) keeps working; only an escape
ABOVE the project (`../../etc`) or an absolute path is rejected.

**4) Emit export correctness + `-o` extension validation (E0560, TODOS P2, lowest priority).**
- `build -o` exported `assembly_root(design)` (the last un-consumed shape) — the WRONG artifact with
  multiple emits / a trailing shape. Now exports the **FIRST emit's** shape (the documented default
  deliverable) via a new `geom::lower_root(design, ShapeId, backend)`, reading
  `EmittedDeliverable::shape` (added in M10); falls back to `assembly_root`/`lower` only when no
  emit shape is recorded (a pure purchased part). Verified: a two-emit program now exports the first
  (small) cylinder, byte-for-byte equal to building it alone.
- The `-o` extension is validated (`validate_output_extension`) BEFORE building: anything other than
  `.stl` / `.step` / `.stp` (or a missing extension) ⇒ a clean usage error **E0560** (plain stderr,
  exit 2), no file written — never a confusing kernel error after a full build.

**Tests:** core `--no-default-features` **405 lib + 28 integration** (was 400+28): +2 bore_hole
(extrude blank spans full height; revolve blank uses the bbox fallback), +3 module loader (sibling
import still loads; `../../escape` ⇒ E0550; absolute import ⇒ E0550). CLI **36** (was 30): +5 (verify
indeterminate ⇒ 0; verify --strict ⇒ 2; hard fail ⇒ 1 with/without --strict; build --strict ⇒ 2 but
still exports; bogus -o extension ⇒ 2 + E0560 + no file; build exports the first emit). Clippy clean
(both feature sets); no `_` swallow added to any exhaustive match.

**Error codes:** **E0540** (bore_hole cutter fallback), **E0550** (import path traversal), **E0560**
(emit/-o extension; a CLI usage error).

---

## 2026-06-06 — FINAL WRAP-UP (v0.3.0.0)

Autonomous overnight run. Plan locked via a gstack-style multi-lens review (4 Claude lenses +
Codex, auto-decided); implementation driven entirely through Agent/Workflow subagents (the main
thread architected the contract, compile-gated, integrated, and committed). Shipped, each commit
green and independently verified:

- **M9** 2D sketch surface (lines / arcs / circles / interpolating splines → `extrude` / `revolve`
  / `loft`), stub-green. Two first-class types `Sketch` + `Section` (internal `Segment`); `Point`
  dropped (segment builders take absolute x,y Lengths); `twist` an optional trailing positional.
- **M9b** OCCT exact-edge build — `build_wire` decodes the opcode stream into real edges
  (`GC_MakeArcOfCircle`, `GeomAPI_Interpolate`, `gp_Circ`); arcs/splines stay curves in STEP.
- **M10** static manufacturability by process — a kernel-AGNOSTIC classifier
  (Axisymmetric/Prismatic/Freeform) + per-process verdicts + chuckability/tool-reach, `datum
  manufacture` + build/verify integration. Headline invariant: **never fabricate a PASS**
  (undecidable → Indeterminate). Gear → Prismatic (teeth are not turnable).
- **M12** packaging / insertion bevels — `pocket` / `packaging` (AABB+clearance cavity, frustum
  lead-in bevel). Symbolic AABB + reuse of `box3`/`cut`/`loft` ⇒ **no new FFI**; bevel is a frustum
  cut, not an OCCT chamfer (no stable edge identity across the boundary).
- **M11** multi-step routing — `route(turning, cnc_mill)` → `Value::ProcessPlan` / `Process::Plan`
  (additive `plan` field, single-process path untouched); honest decomposition routing.
- **M13** hardening — `--strict` Indeterminate exit (2), `bore_hole` bbox fallback, `import`
  path-traversal guard, `emit`/`-o` first-deliverable export + extension validation.

**Adversarial review (post-implementation):** 4 lenses + Codex over the full diff, every finding
adversarially re-verified with reproductions. **8 confirmed defects, all fixed** — notably three
places the static analyzer could fabricate a manufacturability PASS (axis-crossing/invalid revolve;
`route` rubber-stamping by class alone; a stepped-revolve grip overcount) and a latent FFI
integer-overflow that defeated the `build_wire` bounds guard. The honest grip fix also exposed that
the `turned_profile` example's flange was too thin to chuck → example corrected to a real bushing.

**Final state:** **534 tests** green (415 core unit + 28 integration + 39 CLI + 52 OCCT);
`cargo clippy --all-targets -- -D warnings` clean in BOTH feature sets; `datum-core` builds and
tests with zero OCCT. 7 local commits (M9, M9b, M10, M12, M11, M13, review-fixes) + this
finalization; not pushed. New error codes this run: E0430–E0439 (sketch), E0500–E0505 + E0541
(manufacturability), E0510–E0513 (packaging), E0520–E0521 (routing), E0540/E0550/E0560 (hardening).
New reference artifacts: sketch_extrude_bracket.stl, turned_profile.step, lofted_transition.stl,
packaging_pocket.stl.
