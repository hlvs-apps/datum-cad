//! # datum-fem — approximate print-aware FEM for datum (gmsh + CalculiX)
//!
//! A standalone engine wrapper (decision D4: gmsh mesh + CalculiX solve, both
//! run as separate processes; no dependency on `datum-core`). The integration
//! layer (wave W4b: `GeometryBackend::structural`, E-codes, STEP export,
//! region classification) drives it through typed Rust APIs and maps every
//! [`FemError`] to its own diagnostics.
//!
//! ## Pipeline
//!
//! ```text
//! Geometry (STEP bytes | gmsh .geo) ─ gmsh (1 thread, Tet10, size h + curvature refinement,
//!                                            element-cap pre-check)
//!   → TetMesh (own msh 4.1 parser) → boundary facets
//!   → shell volume fraction per tet (within perimeters × line width of the boundary)
//!   → LoadCase resolved on facets (fixtures: all DOF; forces: uniform traction, consistent loads)
//!   → CalculiX .inp (C3D10, *STATIC, one material per shell-fraction level) → ccx (1 thread) → .dat
//!   → per-element extrapolated, stiffness-weighted nodal material stress
//!   → Solution (max von Mises, interlayer stress (layer normal + shear), safety factor, max deflection)
//! Engine::analyze = Solution at h and at h × refinement + convergence gate → Analysis
//! ```
//!
//! ## Typical use (what W4b does)
//!
//! ```no_run
//! use datum_fem::*;
//! # fn main() -> Result<(), FemError> {
//! let tools = Toolchain::discover()?; // DATUM_GMSH / DATUM_CCX / PATH, version-probed
//! let engine = Engine::new(tools).with_cache(ResultCache::new("/var/cache/datum/fem"));
//! let geometry = Geometry::step_file("link.step")?;
//! let case = LoadCase::new("chain tension")
//!     .fix("joint b", FacetSelector::predicate("region-b#sha256…", |f| f.centroid[0] < 1.0))
//!     .force("joint a", FacetSelector::in_box([99.0, -50.0, -50.0], [101.0, 50.0, 50.0]), [200.0, 0.0, 0.0]);
//! let material = Material {
//!     name: "PETG".into(),
//!     youngs_modulus: 2100.0,
//!     poisson_ratio: 0.38,
//!     tensile_strength_xy: 50.0,
//!     tensile_strength_z: 30.0,
//! };
//! let print = PrintModel {
//!     perimeters: 3,
//!     line_width: 0.45,
//!     infill: 0.2,
//!     infill_exponent: DEFAULT_INFILL_STIFFNESS_EXPONENT,
//!     build_axis: [0.0, 0.0, 1.0],
//! };
//! let problem = Problem { geometry: &geometry, case: &case, material: &material, print: &print };
//! let analysis = engine.analyze(&problem, &Settings::with_mesh_size(2.0))?;
//! match analysis.result() {
//!     Ok(r) => {
//!         let bound = match r.bound {
//!             Bound::Settled => "",
//!             Bound::MeshLimitedUpperBound { .. } => " (mesh-limited upper bound)",
//!         };
//!         println!("SF {:.2} at {:?}{bound}", r.safety_factor.value, r.safety_factor.location)
//!     }
//!     Err(nc) => println!("INDETERMINATE: {:?} grows under refinement at {:?}", nc.quantity, nc.location),
//! }
//! write_vtu(&analysis.refined, std::path::Path::new("out/link.vtu"))?;
//! # Ok(()) }
//! ```
//!
//! Region selectors that need the kernel (W4b: OCCT point-in-solid
//! classification of every facet centroid against a region solid) use
//! [`FacetSelector::External`] and a [`FacetClassifier`] passed to
//! [`Engine::analyze_with`]: one batch call per selector and mesh level, the
//! selector key (region geometry + rule) in the cache key.
//!
//! ## Guarantees
//!
//! * **Bounded** (A4): every subprocess has a wall-clock limit
//!   ([`Limits::timeout`], default 600 s) and every mesh an element cap
//!   ([`Limits::element_cap`], default 1,000,000 tetrahedra), checked before
//!   3D meshing from the solid volume and again on the written mesh.
//! * **No false PASS** (A8): empty regions, missing fixture, no load, a load
//!   swallowed by a fixture, unconstrained mesh pieces → typed errors; a
//!   stress that grows under mesh refinement outside the singular-edge zone
//!   (a point-like load, an unresolved concentration) →
//!   [`Convergence::NonConverged`] naming the location, never a number.
//! * **Never on the unsafe side**: the convergence gate is one-sided
//!   (approximate FEM, user decision D1). Every reported value is the larger
//!   of the base- and refined-mesh values; a value that shrank under
//!   refinement is reported as a [`Bound::MeshLimitedUpperBound`]. See
//!   [`analysis`] for the rule.
//! * **Deterministic**: gmsh and ccx pinned to one thread with fixed
//!   options; all iteration is over `Vec`s / sorted keys. Identical inputs give
//!   identical numbers run-to-run (tested).
//! * **Units**: millimetres, newtons, megapascals throughout.
//! * **Print strength in three modes**: in-plane von Mises vs XY strength,
//!   and the interlayer traction (tension across and shear along the layer
//!   plane) vs Z strength ([`StressDirection`]).
//! * **Sandboxed input**: production accepts STEP bytes only; gmsh `.geo`
//!   scripts (which can run shell commands) need the test-only `geo-script`
//!   feature.
//! * **Cache keyed on the code**: [`SOURCE_HASH`] (a build-time hash of this
//!   crate's source) is part of every cache key.
//!
//! ## Print-aware material model
//!
//! See [`material`] for the two-zone (shell / infill) model, how it is
//! evaluated per element, the strength criterion and its assumptions, and
//! [`PrintModel::resolving_mesh_size`] for mesh-size guidance when infill < 1.
//!
//! ## Stresses next to singular edges
//!
//! An all-DOF fixture's rim, the edge of an assembly's contact / tied face or
//! a fastener's thread zone, and a sharp re-entrant edge may be stress
//! singularities of the model; nodes within [`Settings::exclusion`] (default:
//! one base mesh size; a re-entrant edge's `√2 ×` the print shell depth more when the
//! infill is softer than the shell) of such an edge form its edge zone, which the
//! convergence gate does not judge. A zone whose peak GROWS under mesh
//! refinement is singular: it never governs the safety factor and is reported
//! separately ([`Reported::edge_peaks`]); a zone whose peak settles counts like
//! any stress. See [`solve`] and [`analysis`].

#![warn(missing_docs)]

pub mod analysis;
pub mod assembly;
pub mod cache;
pub mod case;
mod ccx;
pub mod error;
mod geom;
pub mod material;
pub mod mesh;
mod process;
pub mod solve;
pub mod tools;
pub mod vtu;

pub use analysis::{
    convergence, Analysis, Bound, Changes, Convergence, ConvergencePolicy, EdgePeak, Engine,
    GoverningEdge, NonConvergence, Quantity, Reported, Settings, DEFAULT_DEFLECTION_TOLERANCE,
    DEFAULT_REFINEMENT, DEFAULT_STRESS_TOLERANCE,
};
pub use cache::{
    cache_key, CacheKey, ResultCache, CACHE_FORMAT_VERSION, DEFAULT_CACHE_MAX_BYTES, SOURCE_HASH,
};
pub use case::{
    FacetClassifier, FacetGeometry, FacetPredicate, FacetSelector, Fixture, FixtureReport,
    ForceLoad, ForceReport, LoadCase, NoClassifier, MAX_FIXTURE_SHARE,
};
pub use error::{FemError, RegionKind, Stage, ToolKind, INSTALL_HINT};
pub use geom::Vec3;
pub use material::{
    Material, PrintModel, Zone, DEFAULT_INFILL_STIFFNESS_EXPONENT, MIN_INFILL_STIFFNESS_RATIO,
};
pub use mesh::{
    mesh_geometry, parse_msh, BoundaryFacet, CurvatureRefinement, CurvatureSizing, Geometry,
    LocalSize, MeshOptions, TetMesh, DEFAULT_CURVATURE_ELEMENTS, DEFAULT_CURVATURE_MIN_FRACTION,
    TETS_PER_CUBIC_SIZE,
};
pub use solve::{
    EdgeZone, Extremum, Field, FixtureExclusion, LayerPeak, Limits, Problem, SafetyFactor,
    SingularEdge, Solution, StressDirection, Timings, DEFAULT_ELEMENT_CAP, DEFAULT_TIMEOUT,
    REENTRANT_TURN_DEG,
};
pub use tools::{Tool, Toolchain, PROBE_TIMEOUT};
pub use vtu::{write_vtu, VTU_SAFETY_FACTOR_CAP};
