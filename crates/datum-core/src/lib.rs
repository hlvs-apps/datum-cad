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
pub mod lexer;
pub mod parser;

// AST and semantic types.
pub mod ast;
pub mod types;
pub mod units;

// IR.
pub mod ir;

// LANGUAGE v2: the built-in PROCESS table (fdm/sla/cnc_mill/turning/casting and
// their manufacturing parameters), replacing v1's top-level `target` decls. Pure
// data — it lowers to the same `ir::TargetInfo` a v1 `target` produced, so the
// obligation discharge engine (M2) is unchanged.
pub mod process;

// LANGUAGE v2: the MODULE LOADER. A module is a directory of `.datum` files
// sharing one scope (sibling files auto-visible); `import "path"` pulls in another
// module; `pub` names are reached as `module::name`. The loader FLATTENS a module
// graph into the single `ast::Program` + source string the rest of the compiler
// already consumes (it mangles imported names, rebases spans, and resolves +
// visibility-checks every `module::name` path), so typeck/eval/check are
// unchanged. Pure file-system + AST rewriting — no kernel.
pub mod module;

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
pub mod eval;
pub mod fit;
pub mod geom;
pub mod geom_stub;
pub mod typeck;

// Milestone 8: involute gear tooth-profile generation. Pure f64 math (no kernel) —
// the 2D cross-section polygon of a standard full-depth involute gear, which the
// geometry backend extrudes (straight for a spur gear, twisted for a helical gear).
pub mod gear;

// 2D sketch profiles (lines / arcs / circles / splines) and the kernel-agnostic
// path math (tessellation, bounds, signed area, FFI opcode encoding) the geometry
// backend turns into 3D via extrude / revolve / loft.
pub mod sketch;

// Milestone 2: the obligation discharge engine (detail checkers). Kernel-agnostic
// — generic over a `geom::GeometryBackend` — so it builds and tests with no OCCT.
pub mod discharge;

// Milestone 4: the connector-derived ASSEMBLY layer. `assembly` is kernel-agnostic
// (the positioning solver, the no-loose-parts DOF check, and the deterministic
// assembly-instruction generator need no OCCT). `assembly_collision` reuses the
// `geom::GeometryBackend` trait to measure pairwise common volume in the solved
// positions, so it too builds and tests with no OCCT (the stub yields Indeterminate).
pub mod assembly;
pub mod assembly_collision;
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

// Milestone 10: STATIC manufacturability analysis by process. A kernel-AGNOSTIC
// classifier: it reads the parametric IR (`ir`), the 2D sketch profiles (`sketch`),
// and the built-in process parameters (`process`) ONLY — it does NOT reference the
// `geom::GeometryBackend` trait or any OCCT type, so it builds and tests with no
// kernel. It classifies each emitted deliverable (Axisymmetric / Prismatic /
// Freeform) and answers, per its effective process, whether it is Manufacturable /
// NotManufacturable / Indeterminate — NEVER fabricating a PASS (an undecidable
// verdict is Indeterminate, reusing the discharge engine's discipline). The
// tool-reach + chuckability checks are conservative, clearly-labelled APPROXIMATIONS.
pub mod manufacture;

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
