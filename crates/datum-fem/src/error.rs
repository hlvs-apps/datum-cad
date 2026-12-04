//! Typed errors for every failure path of the FEM pipeline.
//!
//! The crate never panics on a production path and never returns a number it
//! did not measure: every way the pipeline can fail is one variant of
//! [`FemError`]. The integrating layer (datum-core / datum-cli, wave W4b) maps
//! each variant to a localized E-code; this crate deliberately carries no
//! E-codes itself.
//!
//! Mapping guidance for the integrator:
//!
//! | variant | meaning for an obligation |
//! |---|---|
//! | [`FemError::ToolNotFound`], [`FemError::ToolUnusable`], [`FemError::Timeout`], [`FemError::ElementCapExceeded`], [`FemError::MeshFailed`], [`FemError::SolverFailed`], [`FemError::Io`], [`FemError::Parse`], [`FemError::Cache`], [`FemError::Export`], [`FemError::SelectorFailed`] | INDETERMINATE (exit 3): the check could not be measured; not a source bug |
//! | [`FemError::InvalidInput`], [`FemError::EmptySelection`], [`FemError::NoFixture`], [`FemError::NoLoad`], [`FemError::LoadAbsorbedByFixture`], [`FemError::Unconstrained`], [`FemError::ExclusionCoversModel`] | a defect of the load case / settings the source supplied: a source-level error |

use std::fmt;
use std::path::PathBuf;
use std::time::Duration;

/// One of the two external programs the engine drives.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum ToolKind {
    /// The gmsh mesher (`gmsh`), overridable with `DATUM_GMSH`.
    Gmsh,
    /// The CalculiX solver (`ccx`), overridable with `DATUM_CCX`.
    Ccx,
}

impl ToolKind {
    /// The executable name searched on `PATH` (`gmsh` / `ccx`).
    pub fn program(self) -> &'static str {
        match self {
            ToolKind::Gmsh => "gmsh",
            ToolKind::Ccx => "ccx",
        }
    }

    /// The environment variable that overrides the lookup (`DATUM_GMSH` / `DATUM_CCX`).
    pub fn env_var(self) -> &'static str {
        match self {
            ToolKind::Gmsh => "DATUM_GMSH",
            ToolKind::Ccx => "DATUM_CCX",
        }
    }

    /// The Debian/Ubuntu package that provides the tool.
    pub fn apt_package(self) -> &'static str {
        match self {
            ToolKind::Gmsh => "gmsh",
            ToolKind::Ccx => "calculix-ccx",
        }
    }
}

impl fmt::Display for ToolKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(self.program())
    }
}

/// The install hint carried by every missing-tool error (and printed by the
/// test suite when the tools are absent, decision D10).
pub const INSTALL_HINT: &str = "install gmsh and CalculiX: `apt install gmsh calculix-ccx` \
(or use the datum-tight-fem docker image), or set DATUM_GMSH / DATUM_CCX to the executables";

/// The subprocess stage that hit a limit.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum Stage {
    /// `gmsh --version` / `ccx -v` while probing a tool.
    VersionProbe,
    /// The gmsh meshing run.
    Mesh,
    /// The CalculiX solve.
    Solve,
}

impl fmt::Display for Stage {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Stage::VersionProbe => "version probe",
            Stage::Mesh => "gmsh meshing",
            Stage::Solve => "CalculiX solve",
        })
    }
}

/// Whether an empty selection was a fixture or a force region.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum RegionKind {
    /// A [`crate::Fixture`] region.
    Fixture,
    /// A [`crate::ForceLoad`] region.
    Force,
}

impl fmt::Display for RegionKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            RegionKind::Fixture => "fixture",
            RegionKind::Force => "force",
        })
    }
}

/// Every failure of the FEM pipeline.
///
/// `Display` renders a one-line, user-facing message (it names the tool,
/// region, limit or location involved); the fields carry the same data typed
/// for the integrator.
#[derive(Debug, Clone, PartialEq)]
pub enum FemError {
    /// A tool could not be found. `searched` says where we looked (the
    /// override variable's value, or `PATH`); `hint` is [`INSTALL_HINT`].
    ToolNotFound {
        /// Which tool.
        tool: ToolKind,
        /// Where the lookup looked (env override value or "PATH").
        searched: String,
        /// How to install it ([`INSTALL_HINT`]).
        hint: &'static str,
    },
    /// The tool exists but its version probe failed (not executable, wrong
    /// program, crashed).
    ToolUnusable {
        /// Which tool.
        tool: ToolKind,
        /// The resolved executable.
        path: PathBuf,
        /// What went wrong.
        detail: String,
    },
    /// A subprocess exceeded its wall-clock limit and was killed (A4).
    Timeout {
        /// Which run.
        stage: Stage,
        /// The configured limit.
        limit: Duration,
    },
    /// The mesh has (or, before meshing, is estimated to have) more
    /// tetrahedra than the configured cap (A4).
    ElementCapExceeded {
        /// The counted (or estimated) number of tetrahedra.
        count: u64,
        /// The configured cap ([`crate::Limits::element_cap`]).
        cap: u64,
        /// `true` when `count` is the pre-mesh estimate from the solid volume
        /// (gmsh never ran the 3D mesher), `false` when it was counted.
        estimated: bool,
    },
    /// gmsh failed or produced no usable second-order tetrahedra.
    MeshFailed {
        /// gmsh's error lines or what was missing.
        detail: String,
    },
    /// CalculiX failed (input error, singular system, non-positive Jacobian…).
    SolverFailed {
        /// ccx's `*ERROR` lines or what was missing.
        detail: String,
    },
    /// A tool's output file could not be parsed.
    Parse {
        /// Which file.
        file: String,
        /// What was wrong.
        detail: String,
    },
    /// A filesystem / process-spawn error.
    Io {
        /// What we were doing.
        context: String,
        /// The OS error text.
        detail: String,
    },
    /// An input value is out of range (non-finite force, mesh size ≤ 0,
    /// infill outside 0..=1, a non-unit build axis, …).
    InvalidInput {
        /// Which input and why.
        what: String,
    },
    /// A [`crate::FacetSelector::External`] selector could not be answered:
    /// the [`crate::FacetClassifier`] failed (or none was supplied, or it
    /// returned the wrong number of flags). The selection is unknown, so the
    /// analysis could not be measured (never an empty selection).
    SelectorFailed {
        /// Fixture or force.
        kind: RegionKind,
        /// The region's name.
        name: String,
        /// The classifier's reason.
        detail: String,
    },
    /// A fixture or force selector selected zero boundary facets (A8: never a
    /// ~0 MPa false PASS).
    EmptySelection {
        /// Fixture or force.
        kind: RegionKind,
        /// The region's name.
        name: String,
    },
    /// The load case has no fixture at all.
    NoFixture,
    /// The load case has no force with a nonzero vector (the result would be a
    /// trivially zero stress field).
    NoLoad,
    /// More than [`crate::case::MAX_FIXTURE_SHARE`] (5 %) of a force
    /// region's load sits on fixed nodes, where the structure never feels it.
    LoadAbsorbedByFixture {
        /// The force region's name.
        name: String,
        /// Fraction of the requested force that reached free nodes (0..=1).
        applied_fraction: f64,
    },
    /// A connected piece of the mesh has no fixture: a rigid-body mode, the
    /// solve would be singular.
    Unconstrained {
        /// Index of the unconstrained connected component (ordered by lowest node index).
        component: usize,
        /// Number of tetrahedra in it.
        elements: usize,
        /// A point inside it (its first node), mm.
        location: [f64; 3],
    },
    /// The fixture exclusion zone (stresses next to an idealized clamp are not
    /// evaluated) covers every node, so no stress could be evaluated.
    ExclusionCoversModel {
        /// The exclusion distance used, mm.
        distance: f64,
    },
    /// The result cache could not be written.
    Cache {
        /// What failed.
        detail: String,
    },
    /// An assembly's fastener cannot be modelled on the mesh: no thread surface in its
    /// thread zone, a printed screw that touches no other member at or before its hole
    /// entry (it floats), no head-bearing or thread-engagement face for a bolt. A defect
    /// of the supplied case (the fastener's geometry), not a measurement failure.
    Fastener {
        /// The fastener's name.
        name: String,
        /// What is missing.
        detail: String,
    },
    /// An assembly's CONTACT solve did not converge (CalculiX cut the increment back
    /// until it gave up): a member held only by frictionless / open contact, a gap that
    /// never closes, a load that slides a joint apart. Could not be measured
    /// (INDETERMINATE), never a number.
    ContactNotConverged {
        /// CalculiX's last messages.
        detail: String,
    },
    /// A fastener's preload (a contact case, a nonzero target) could not be applied or
    /// its force not measured on a mesh level — a printed screw without a flat head face
    /// bearing on a member ahead of the hole entry (a conical head, a shoulder seated at
    /// the entry: no free shank), or with a free shank shorter than half an element: the
    /// joint would be analysed without the clamping it has, so the case is not measured
    /// (INDETERMINATE), never a number without the preload.
    PreloadNotApplied {
        /// The fastener's name.
        name: String,
        /// Why, and the fix.
        detail: String,
        /// The mesh size of the level that could not apply it, mm.
        mesh_size: f64,
    },
    /// VTU export failed.
    Export {
        /// What failed.
        detail: String,
    },
}

impl FemError {
    /// `true` for the variants that mean "could not measure" (map to
    /// INDETERMINATE / exit 3), `false` for defects of the supplied case.
    pub fn is_indeterminate(&self) -> bool {
        matches!(
            self,
            FemError::ToolNotFound { .. }
                | FemError::ToolUnusable { .. }
                | FemError::Timeout { .. }
                | FemError::ElementCapExceeded { .. }
                | FemError::MeshFailed { .. }
                | FemError::SolverFailed { .. }
                | FemError::Parse { .. }
                | FemError::Io { .. }
                | FemError::Cache { .. }
                | FemError::Export { .. }
                | FemError::SelectorFailed { .. }
                | FemError::ContactNotConverged { .. }
                | FemError::PreloadNotApplied { .. }
        )
    }

    pub(crate) fn io(context: impl Into<String>, err: impl fmt::Display) -> FemError {
        FemError::Io {
            context: context.into(),
            detail: err.to_string(),
        }
    }

    pub(crate) fn parse(file: impl Into<String>, detail: impl Into<String>) -> FemError {
        FemError::Parse {
            file: file.into(),
            detail: detail.into(),
        }
    }

    pub(crate) fn invalid(what: impl Into<String>) -> FemError {
        FemError::InvalidInput { what: what.into() }
    }
}

fn fmt_point(p: &[f64; 3]) -> String {
    format!("({:.3}, {:.3}, {:.3}) mm", p[0], p[1], p[2])
}

impl fmt::Display for FemError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FemError::ToolNotFound {
                tool,
                searched,
                hint,
            } => write!(
                f,
                "FEM tool `{tool}` not found (looked in {searched}); {hint}"
            ),
            FemError::ToolUnusable { tool, path, detail } => write!(
                f,
                "FEM tool `{tool}` at {} is not usable: {detail}; {INSTALL_HINT}",
                path.display()
            ),
            FemError::Timeout { stage, limit } => write!(
                f,
                "{stage} exceeded its wall-clock limit of {:.1} s and was killed \
                 (coarsen the mesh or raise the limit)",
                limit.as_secs_f64()
            ),
            FemError::ElementCapExceeded {
                count,
                cap,
                estimated,
            } => {
                if *estimated {
                    write!(
                        f,
                        "mesh would have about {count} tetrahedra (estimated from the solid volume), \
                         over the cap of {cap}; use a larger mesh size"
                    )
                } else {
                    write!(
                        f,
                        "mesh has {count} tetrahedra, over the cap of {cap}; use a larger mesh size"
                    )
                }
            }
            FemError::MeshFailed { detail } => write!(f, "gmsh meshing failed: {detail}"),
            FemError::SolverFailed { detail } => write!(f, "CalculiX solve failed: {detail}"),
            FemError::Parse { file, detail } => write!(f, "could not parse {file}: {detail}"),
            FemError::Io { context, detail } => write!(f, "{context}: {detail}"),
            FemError::InvalidInput { what } => write!(f, "invalid FEM input: {what}"),
            FemError::SelectorFailed { kind, name, detail } => write!(
                f,
                "{kind} region `{name}`: facet selection failed: {detail}"
            ),
            FemError::EmptySelection { kind, name } => write!(
                f,
                "{kind} region `{name}` selects no boundary facet of the meshed part \
                 (a load case on nothing would report a false ~0 MPa)"
            ),
            FemError::NoFixture => f.write_str(
                "load case has no fixture: an unsupported part has rigid-body motion and no stress answer",
            ),
            FemError::NoLoad => f.write_str(
                "load case has no nonzero force: the stress would be trivially zero (a false PASS)",
            ),
            FemError::LoadAbsorbedByFixture {
                name,
                applied_fraction,
            } => write!(
                f,
                "force region `{name}` overlaps a fixture: {:.1} % of its load would sit on fixed nodes \
                 (at most 5 % is redistributed); move the load off the support",
                (1.0 - applied_fraction) * 100.0
            ),
            FemError::Unconstrained {
                component,
                elements,
                location,
            } => write!(
                f,
                "mesh piece #{component} ({elements} tetrahedra, near {}) has no fixture: \
                 it can move as a rigid body",
                fmt_point(location)
            ),
            FemError::ExclusionCoversModel { distance } => write!(
                f,
                "the fixture exclusion zone ({distance:.3} mm) covers the whole part, so no stress \
                 could be evaluated; use a smaller mesh size"
            ),
            FemError::Cache { detail } => write!(f, "FEM result cache: {detail}"),
            FemError::Export { detail } => write!(f, "VTU export failed: {detail}"),
            FemError::Fastener { name, detail } => {
                write!(f, "fastener `{name}` cannot be modelled: {detail}")
            }
            FemError::ContactNotConverged { detail } => write!(
                f,
                "the assembly's contact solve did not converge ({detail}): a member held only \
                 by contact can slide or lift off; hold it by a screw / bolt, or analyse the \
                 tied upper bound (`tied()`)"
            ),
            FemError::PreloadNotApplied {
                name,
                detail,
                mesh_size,
            } => write!(
                f,
                "fastener `{name}`: its preload could not be applied at h = {mesh_size:.3} mm: \
                 {detail}"
            ),
        }
    }
}

impl std::error::Error for FemError {}
