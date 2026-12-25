//! # datum-core
//!
//! The compiler core for **datum cad** — a compiler-style CAD DSL. This crate is
//! the Milestone-0 (M0) "zero-OCCT kill-test": a real compiler front-end that
//! statically REJECTS malformed composition with localized errors, with all
//! geometry STUBBED (no OpenCascade).
//!
//! ## Pipeline
//!
//! ```text
//!   source ──▶ lexer ──▶ parser ──▶ typeck ──▶ eval (→ IR) ──▶ check
//! ```
//!
//! - [`lexer`] (logos): source → `Vec<Spanned<Token>>` + lex diagnostics.
//! - [`parser`] (chumsky): tokens → [`ast::Program`] + parse diagnostics.
//! - [`typeck`]: dimensioned type checking (units first).
//! - [`eval`]: fuel-limited total evaluation into the [`ir::Design`] graph.
//! - [`check`]: static composition checks — signature unification ([mechanism 1])
//!   and fit-class arithmetic ([mechanism 2] via [`fit`]), plus obligation
//!   generation.
//!
//! Every error is a [`diag::Diagnostic`] carrying a [`span::Span`], rendered with
//! `ariadne`. Malformed input yields Diagnostics, never panics.
//!
//! Every phase is fully implemented: the shared types ([`span`], [`token`],
//! [`ast`], [`diag`], [`units`], [`types`], [`ir`]) plus the live [`lexer`],
//! [`parser`], [`typeck`], [`eval`], and [`check`] phases. There is no stubbed
//! body or `todo!()` — this crate is the complete M0 kill-test.
//!
//! [mechanism 1]: crate::check
//! [mechanism 2]: crate::fit

// Foundational shared types (frozen).
pub mod diag;
pub mod span;
pub mod token;

// Front end.
/// `///` doc comments: the DESCRIPTION of a parameter, struct field or module context.
pub mod doc;
pub mod lexer;
pub mod parser;
pub(crate) mod string_lit;

// AST and semantic types.
pub mod ast;
/// Precedence-aware expression printer (diagnostic predicates, configure formulas).
pub mod pretty;
pub mod types;
pub mod units;

// IR.
pub mod build_chain;
pub mod ir;
pub mod shapes;

// Construction-history READERS: pure, backend-independent functions over a
// `Design` that descend a shape's `inputs[0]` history to read a fact about the
// underlying solid (axial height, imported-solid identity, the deliverable root),
// transform-aware (peeling `move`/`rotate`). Shared by `geom` and the assembly /
// insertion / accessibility solvers so they all agree, instead of each carrying a
// drifting copy. No kernel.
pub mod history;

// LANGUAGE v2: the built-in PROCESS table (fdm/sla/cnc_mill/turning/casting and
// their manufacturing parameters), replacing v1's top-level `target` decls. Pure
// data — it lowers to the same `ir::TargetInfo` a v1 `target` produced, so the
// obligation discharge engine (M2) is unchanged.
pub mod laser;
pub mod process;

// Filled areas of a flat drawing (the letters of a sketch, a laser contour with its holes):
// each a loop with holes, apart from each other or one in a hole of another. No kernel.
pub mod areas;

// LANGUAGE v2: the MODULE LOADER. A module is a directory of `.datum` files
// sharing one scope (sibling files auto-visible); `import "path"` pulls in another
// module; `pub` names are reached as `module::name`. The loader FLATTENS a module
// graph into the single `ast::Program` + source string the rest of the compiler
// already consumes (it mangles imported names, rebases spans, and resolves +
// visibility-checks every `module::name` path), so typeck/eval/check are
// unchanged. Pure file-system + AST rewriting — no kernel.
/// Module context parameters (`context c: T = default;`): lowered to ordinary
/// leading parameters before typeck.
pub mod context;
pub mod module;
/// Part names (`part.name = "…";`), the project file's naming convention and the name
/// registry (LANGUAGE.md §7.5).
pub mod naming;
/// The part list of a project (`datum names csv`, `[partlist]` of datum.toml).
pub mod partlist;

// Milestone 3: norm (ISO/DIN) data tables for standard, purchasable parts. Pure
// data + parsing — no kernel, no global state. The durable semantic layer behind
// the IR's `StandardPart` model, kept in Rust so it survives the planned
// language-surface "v2" rewrite.
pub mod norms;

// Milestone 3: the factory bridge from norm DATA (`norms`) to the standard-part
// MODEL (`ir::StandardPart`). Builds a purchased part — mounting interfaces +
// simplified envelope, no fabrication — from a parsed designation. Kept in Rust
// (not `.datum` source) so the durable model survives the planned "v2" rewrite;
// only minimal language builders (`cap_screw`/`hex_nut`/`ball_bearing`) call it.
pub mod standard;

// Later phases (typeck, eval, static composition checks).
pub mod check;
pub mod configure;
pub mod eval;
/// The numbers of a whole design that can be tried out without editing it.
pub mod tune;
// Parametric export, Phase 1: the expression graph over a part function's parameters
// and the evaluator's symbolic shadow of every number (`Design::param`). Pure, no OCCT.
pub mod fit;
pub mod param;

// The dimensions of `datum configure --render`'s plans. `placement` is the tiny,
// pure affine-transform helper shared with the kernel's pattern lowering (so the
// dimensioning walk and the geometry build place every copy identically);
// `dimension` walks the construction tree, emits one driven dimension per core
// primitive / pattern field anchored in world space, and orthographically projects
// them into a drawing view. Both are OCCT-free (std + crate types only).
pub mod dimension;
pub mod placement;
pub mod tree_walk;

// Buildability pillar (VISION.md Pillar 6): design-for-manufacture (DFM) checks.
// Kernel-agnostic — measures a manufacturability obligation (v1: minimum wall of a
// bored cylinder) directly off the evaluated symbolic IR and REJECTS a part its
// declared process cannot make, with a localized E-code. Runs in the `check` phase.
pub mod dfm;
pub mod geom;
pub mod geom_stub;
/// The per-part naming and distinct-print rules shared by `datum export` and the
/// parametric export (file stems, print keys, print names).
pub mod part_plan;
/// What a STEP file holds, counted in its text (every STEP datum writes is checked by it).
pub mod step_count;
/// The named product tree of a union deliverable (its STEP, `interference(x)` reports).
pub mod step_names;
// W3 modeling vocabulary: the evaluator/lowerer glue for `sphere`, the general
// `revolve(profile, …)` and the point-path sweep — geometry-free validation and the
// kernel-failure -> E-code mapping (E0492–E0496).
pub mod modeling;
pub mod typeck;

// Milestone 8: involute gear tooth-profile generation. Pure f64 math (no kernel) —
// the 2D cross-section polygon of a standard full-depth involute gear, which the
// geometry backend extrudes (straight for a spur gear, twisted for a helical gear).
/// Printer calibration: a printer's measured thread fit (per size, piece and print
/// orientation), its file and the test coupon that measures it.
pub mod calibration;
pub mod gear;
/// `datum inspect`: body survey, section curves, ray probes and thread / screw-pair fits of a
/// geometry file or a design's built deliverables (the analysis, kernel-free).
pub mod inspect;
/// Printed (FDM) metric threads with tested clearances (`printed_thread`, `printed_thread_hole`).
pub mod printed_thread;

// Milestone 2: the obligation discharge engine (detail checkers). Kernel-agnostic
// — generic over a `geom::GeometryBackend` — so it builds and tests with no OCCT.
pub mod discharge;

// W4b (T8): FEM load cases → `GeometryBackend::structural` runs, shared by
// `datum simulate` and the `--fem` obligation discharge.
pub mod fem_run;

// Milestone 4: the connector-derived ASSEMBLY layer. `assembly` is kernel-agnostic
// (the positioning solver, the no-loose-parts DOF check, and the deterministic
// assembly-instruction generator need no OCCT). `assembly_collision` reuses the
// `geom::GeometryBackend` trait to measure pairwise common volume in the solved
// positions, so it too builds and tests with no OCCT (the stub yields Indeterminate).
pub mod assembly;
pub mod assembly_collision;
// The ASSEMBLED STEP export: every member at its solved pose + every bolted
// fastener envelope as named, coloured solids in one STEP (E0502–E0504).
pub mod assembly_export;
// Where a bolt's head comes to rest on a part, a mesh (STL) too, and where the part it is screwed
// into begins.
mod bearing;
// Where a bolt without a place of its own can be, by the holes its two parts have, and where its head
// sits then: its length, its tool and its drawing are read from the one place.
mod stacked_bolt;
// `accessibility` is the M4-CHECKS fastener/tool ACCESSIBILITY check: for each
// bolted fastener it sweeps a conservative tool-clearance cylinder along the
// fastener axis and measures `common_volume` against every other part in its solved
// position (REACHABLE / OBSTRUCTED). Like `assembly_collision`, it is generic over
// the `geom::GeometryBackend` trait, so it builds and tests with no OCCT (the stub
// yields Indeterminate — never a silent pass).
pub mod accessibility;
// `insertion` is the M4-CHECKS collision-free INSERTION ORDER check: it greedily
// searches for an order in which the sub-parts can be added one by one, each slid
// into its seated position along its insertion axis (`+Z`) without colliding with the
// already-placed parts (sampling the part's envelope along the approach and measuring
// `common_volume` at each sample). Like `assembly_collision` / `accessibility` it is
// generic over the `geom::GeometryBackend` trait, so it builds and tests with no OCCT
// (the stub yields Indeterminate — never a silent "assemblable").
pub mod insertion;
// MESH COLLISION for the sweeps (insertion order, maneuvers, keyed turns, motion check):
// each part triangulated once within a measured deviation, BVH queries per sample.
pub mod collide;
// NEST RETENTION: proves (or disproves) with real geometry that a form-fit `nest`
// part cannot lift out of — or spin in — its pocket, discharging the
// `PendingRetention` claims the kernel-free DOF check leaves (E0366).
pub mod retention;
// Mechanism joints (`pivot` / `slide` / `rail` / `rest`): joint coordinates, the loop
// solver and the closure residuals.
pub mod mechanism;
pub mod spring;
pub mod spring_mount;
pub mod spring_pose;
pub mod spring_statics;
// Mounting instructions written from a VERIFIED insertion order.
pub mod mounting;
// The pose a spring machine is put together in when it is emitted at another one.
pub mod mounting_pose;
// The motion check: every declared range swept, no collision anywhere along it.
pub mod motion_check;
// RETAINED JOINTS (W5): `ball_joint` / `hinge_joint` builders with process-derived
// fits, and the assembleable / retained / free proofs (analytic, Lipschitz-sound) plus
// the kernel cross-check that keep a jointed pair from ever falling apart.
pub mod joint;
// LOCKED SNAP JOINTS (W5c): `ball_joint(…, snap_locked, …)` / `peg_joint(…)` — a soft
// snap locked by a captive collar, retained by the hooks' strength.
pub mod joint_lock;
pub mod joint_tongue;
// DOVETAILS: `dovetail_joint` — a split part's halves joined by a tail sliding into a
// socket onto a 45° stop ledge; the undercut / fit / strength / printability proofs.
pub mod dovetail;
// `channel` is the build-time INSERTION-CHANNEL verification check: for every
// `insertion_channel` node it rebuilds the carved body + seated insert via the SAME
// `geom::build_channel` derivation the lowering uses, then VERIFIES (not hopes) the
// channel clears the insert — a straight-line path sweep of the seated insert along the
// entry-face normal against the carved body (`insertion::straight_path_is_clear`) plus a
// seat-overlap measurement that must be ~0. Like the other M4 checks it is generic over
// the `geom::GeometryBackend` trait, so it builds and tests with no OCCT (the stub yields
// Indeterminate — never a silent pass on an unmeasured carve).
pub mod channel;

// ASSEMBLY-MOTION INFERENCE (M1): recover the mating AXIS of a part PAIR from measured
// geometry and classify their contact — honestly (Indeterminate/Impossible over a
// confident wrong answer). `motion_infer` is the feature-recognition front of the
// disassembly planner (docs/design/assembly-motion-inference.md): it consumes the
// backend's mate-axis measurement + part centroids + `common_volume`/`distance` and
// produces a canonically sign-oriented mating axis, gated on coaxiality + contact + a
// mounted-pose interpenetration guard. The MOTION SEARCH (M2/M3) is separate. The
// classification math is pure (no kernel), so it unit-tests with no OCCT; the OCCT tests
// feed it real measurements.
pub mod motion_infer;

// The SYMBOLIC ROBOT-ASSEMBLY plan builder. `robot_plan` turns a solved assembly
// (`assembly::build_graph` + `assembly::solve`) into a deterministic, serializable
// `Manifest`: per-part start/seat poses, an own-frame measured grasp, and a start→seat
// motion path (Insert, plus a Twist to lock a bayonet). The pure core takes
// a caller-supplied own-frame grasp box, so it builds and tests with no OCCT; the
// `build_manifest` convenience measures that box via the `geom::GeometryBackend`
// (`measure_bbox`). Rendering the plan is the CLI's job, not this module's.
pub mod robot_plan;

// W6 KINEMATICS: the pure path / pose math of the `ride` connector (a chain of rigid links
// riding a track loop). `route` reproduces the kernel's point-path SPINE (same curve family
// and parameterization as `GeometryBackend::sweep_point_path`) with arc length under a
// proven error bound and upright frames; places chain joints (first crossing at chord
// pitch); closes the loop with a tensioner (bracketing root find, typed no-closure error);
// and checks the motion over a complete circulation (or the derived pattern period) with a
// certified Lipschitz-split bound between samples. No kernel, no I/O; the assembly walk
// owns placements and calls in here.
pub mod route;

// PATH FRAMES: the frame `sweep(profile, path)` seats a profile in at an arc length (the
// same spine + `up` field as the kernel), the locus of a frame-fixed point, its true arc
// length, stations spaced along it and a dense trace of it (`on_path`, `path_stations`,
// `trace_path`, `rack_along`). Pure Rust: the mechanism solver can call it kernel-free.
pub mod path_frame;
// `rail_along` (a keyed carriage travelling along a path: the joint's frames, its motion,
// the coordinate read back from a pose) and `rack_drive` (a pinion on the carriage rolled
// on a `rack_along` rack by the travel: the coupled turn, the mesh's geometry and phase).
pub mod path_rail;

// The exact spine of a `segment_path`: lines, arcs and sampled clothoid transitions in arc
// length, their upright frames and the pieces the kernel sweeps.
pub mod segment_path;

// W6b RIDES: the `ride(track, path, links, phase [, tensioner])` connector in the assembly
// walk — resolve the chain against the graph (link frames derived from the joints, one
// pitch), close the loop with the tensioner at the build phase, place every link and the
// idler, and report (E0751–E0756) — plus `ride_motion`, the on-demand full-circulation
// motion check (joint ranges in each joint's own frame, tensioner envelope, chord
// deviation, kernel clearance against the track / structure) run by `datum simulate
// --motion` and `--motion` on build / verify — and `ride_assembly`, how the chain is put
// together: snapped OPEN one joint at a time, laid in, closed by one snap at slack.
/// Wall and CPU time of a phase for the `DATUM_ASSEMBLY_PROFILE` lines.
pub mod profile;
pub mod ride;
pub mod ride_assembly;
pub mod ride_motion;
/// The letters of a `text_profile` as exact filled areas.
pub mod text;

// Milestone 5: the OPTIMIZERS. `material` is the cited density/cost table (pure
// data, no kernel). `optimize` is the constraint-driven optimizer engine: it uses
// the param-OVERRIDE compile (`pipeline::compile_with_overrides`) + the obligation
// discharge engine (`discharge`) as the feasibility oracle, and the `volume`
// backend measurement for a mass objective. Both are kernel-agnostic — `optimize`
// is generic over a `geom::GeometryBackend`, so it builds and tests with no OCCT
// (the stub yields an UNAVAILABLE mass / INDETERMINATE feasibility — never a
// fabricated feasible point). In-language `optimize` declarations are a v2 concern;
// the optimizer config lives in Rust / the CLI for now.
pub mod material;
pub mod optimize;

// The BUILDABILITY pillar: the BILL OF MATERIALS. `bom` walks a design's purchasable
// standard parts, groups identical parts into deterministically-ordered counted line
// items, and renders a stable columnar table the CLI prints — so a design's
// orderable parts come straight out of the compiler. Pure (no OCCT, no I/O): a
// standard part is a norm reference, not a fabrication model.
pub mod bom;

// The part list of one assembly by the rules of the BOM and the print plan: what each body is
// called and which are the same.
pub mod part_list;

// Pillar 1 Phase 1: deterministic 2D engineering DRAWINGS. `draw` projects a lowered
// solid's four standard views via the backend's `project_hlr` and renders a stable,
// byte-identical SVG sheet (canonical segment order, every float via `format_value`).
// Pure (no OCCT, no I/O): the projection runs in the backend; the writer is `datum-core`.
pub mod draw;

// The deterministic SVG serializer of `draw::SheetLayout`, the one shared placement.
pub mod draw_svg;

// Pillar 1 Phase 2a: the deterministic, dependency-free VECTOR PDF serializer. Consumes
// `draw::SheetLayout` (the one shared placement) and hand-rolls a minimal PDF 1.4 — fixed
// object order, byte-exact xref offsets, no timestamps. Pure (no OCCT, no I/O, no deps).
pub mod draw_pdf;

// Pillar 7 Phase 2a: the deterministic, dependency-free RASTER PNG serializer. Consumes the
// same `draw::SheetLayout` and hand-rolls a minimal 8-bit grayscale PNG — Bresenham line
// art, an embedded 5×7 bitmap font, and a stored-DEFLATE zlib stream with hand-rolled
// CRC-32 / Adler-32 (no compressor nondeterminism). The "AI must SEE what it built" format
// (vision models consume raster). Pure (no OCCT, no I/O, no deps).
pub mod draw_png;

// Orchestration.
pub mod pipeline;

// ---- convenient top-level re-exports ----
pub use diag::{Diagnostic, Severity};
pub use pipeline::{
    compile, compile_path, compile_path_up_to, compile_path_up_to_with_overrides,
    compile_path_with_overrides, compile_up_to, compile_up_to_with_overrides,
    compile_with_overrides, CompileResult, Phase,
};
pub use span::{Span, Spanned};

/// A build-time SHA-256 of every `datum-core/src` file (`build.rs`): part of the key of a
/// cache of what this compiler computes (the OpenCascade backend's persistent geometry
/// cache), so an entry is never reused across a change to the code that produced it.
pub const SOURCE_HASH: &str = env!("DATUM_CORE_SOURCE_HASH");
