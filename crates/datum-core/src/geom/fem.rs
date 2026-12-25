//! The FEM (structural analysis) contract between `datum-core` and a geometry
//! backend: [`GeometryBackend::structural`](super::GeometryBackend::structural)
//! takes a [`FemCase`] and returns a [`FemOutcome`] (wave W4b, decisions D4/D5,
//! findings A2/A4/A8, Q4).
//!
//! Everything here is PLAIN DATA in canonical units — millimetres, newtons,
//! megapascals, seconds — so `datum-core` stays free of the FEM engine (the
//! `datum-fem` crate: Gmsh meshing and native structural solving) and of the kernel. The
//! OCCT backend (`datum-occt`) maps these types to and from `datum-fem`; the
//! dependency-free [`StubBackend`](super::StubBackend) answers every valid case
//! with [`FemIndeterminate::NoKernel`].
//!
//! ## Frames
//!
//! The part, every region solid, every force vector and the print model's build
//! axis are in ONE common frame: the frame of the [`FemCase::part`] handle as given
//! (normally the part's own, unplaced frame, where the build direction is the
//! part-local `+Z`).
//!
//! ## Regions: which boundary facets a fixture / force acts on
//!
//! A fixture or force names a REGION SOLID (any solid handle: a box around a face,
//! a cylinder around a bore). Whether a region is EMPTY is decided on the exact
//! geometry, never on a mesh: the area of the part's surface inside-or-on the region
//! (a boolean common; a part face lying ON the region's boundary counts). Zero area
//! is [`FemInvalid::EmptyRegion`] (A8: never a zero-load case), reported before any
//! tool runs.
//!
//! The backend then meshes the part and selects every boundary facet (surface
//! triangle) whose CENTROID, or ALL THREE CORNERS, lie inside-or-on the region
//! solid (within the backend's classification tolerance). Corners sit exactly on the
//! CAD surface, so a region flush with a curved face (a sleeve around a shaft, a pin
//! in a bore) selects it even though the chord centroids lie inside the part; a
//! region flush with a flat face selects it either way. A region narrower than
//! about three base elements gets a local mesh size (its overlap box at a third of
//! its width). If the mesh still cannot resolve the region — no facet selected, or a
//! selected area off the exact overlap area by more than 50 % on either mesh level —
//! the case is [`FemIndeterminate::RegionUnderResolved`] (never INVALID: the region
//! is real). Both areas are reported ([`FemForceReport::exact_area`]).
//!
//! ## Outcome lattice (how the language half maps it)
//!
//! | outcome | meaning | obligation status |
//! |---|---|---|
//! | [`FemOutcome::Measured`] | gated measurement ([`FemReport`]) | compare the value: PASS / FAIL |
//! | [`FemOutcome::Indeterminate`] | could not be measured ([`FemIndeterminate`]: no kernel, tools missing, not converged, timeout, element cap, tool failure) | INDETERMINATE (exit 3) |
//! | [`FemOutcome::Invalid`] | the case itself is defective ([`FemInvalid`]: empty region, no fixture, no load, load absorbed by a fixture, unconstrained piece, bad region, out-of-range input) | a source error |
//! | `Err(GeometryError)` | backend failure (stale handle, kernel export failure) | INDETERMINATE, like every other measurement |
//!
//! A [`FemReport`] is never a guess: every value is the envelope (maximum) of a
//! base-mesh and a refined-mesh solve, and a value that shrank under refinement is
//! flagged as a mesh-limited UPPER BOUND ([`FemBound`]) — always on the safe side.

use std::fmt;
use std::path::PathBuf;
use std::time::Duration;

use super::Handle;

/// Default refined-mesh factor of the convergence gate: the second solve uses
/// `0.6 × h` (mirrors `datum_fem::DEFAULT_REFINEMENT`; a test in `datum-occt` keeps
/// them equal).
pub const FEM_DEFAULT_REFINEMENT: f64 = 0.6;

/// The deflection tolerance of the convergence gate: 5 % growth from the base to the
/// refined mesh (mirrors `datum_fem::DEFAULT_DEFLECTION_TOLERANCE`; a test in
/// `datum-occt` keeps them equal).
pub const FEM_DEFLECTION_TOLERANCE: f64 = 0.05;

/// Default cap on tetrahedra per mesh (A4; mirrors `datum_fem::DEFAULT_ELEMENT_CAP`).
pub const FEM_DEFAULT_ELEMENT_CAP: u64 = 1_000_000;

/// Default wall-clock limit per external-tool run (A4; mirrors
/// `datum_fem::DEFAULT_TIMEOUT`).
pub const FEM_DEFAULT_TIMEOUT: Duration = Duration::from_secs(600);

/// Default infill stiffness exponent `k` in `E_infill = E · infill^k` (Gibson–Ashby
/// bending-dominated cellular solid; mirrors
/// `datum_fem::DEFAULT_INFILL_STIFFNESS_EXPONENT`).
pub const FEM_DEFAULT_INFILL_EXPONENT: f64 = 2.0;

/// One structural load case on one part: what
/// [`GeometryBackend::structural`](super::GeometryBackend::structural) analyses.
/// Canonical units: mm, N, MPa.
#[derive(Clone, Debug, PartialEq)]
pub struct FemCase {
    /// The case name (reports, messages, the result-cache key).
    pub name: String,
    /// The part (ONE solid) to analyse.
    pub part: Handle,
    /// Supports: every degree of freedom of the selected facets is fixed. At least one.
    pub fixtures: Vec<FemFixture>,
    /// Loads: a total force spread uniformly over the selected facets. At least one
    /// with a nonzero vector.
    pub forces: Vec<FemForce>,
    /// The solid printed material.
    pub material: FemMaterial,
    /// The print settings driving the two-zone (shell / infill) model.
    pub print: FemPrint,
    /// Mesh size and convergence refinement.
    pub mesh: FemMeshSpec,
    /// Resource bounds of the external tools (A4).
    pub limits: FemLimits,
    /// Write the refined-mesh fields (displacement, stresses, safety factor, zones)
    /// as a VTU file here (ParaView), when set. Parent directories are created.
    pub vtu: Option<PathBuf>,
}

/// A rectangular cantilever gauge in the FEM case frame. X runs from the
/// root to the crown center, with width along Y and thickness along Z.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FemLeafGauge {
    pub length: f64,
    pub width: f64,
    pub thickness: f64,
    pub nose_radius: f64,
}

impl FemLeafGauge {
    /// The two sampling planes stand clear of the root-edge disturbance.
    pub fn stations(self) -> [f64; 2] {
        [3.0 * self.thickness, 5.0 * self.thickness]
    }

    /// The cap regularizes a sphere/plane point contact as finite traction.
    pub fn cap_height(self) -> f64 {
        0.35 * self.nose_radius
    }
}

/// Measurements from one mesh for an integral leaf. The safety factor is
/// the observed whole-body value on that mesh, including corner stresses.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FemLeafLevel {
    pub root_strain: f64,
    pub deflection: f64,
    pub observed_safety_factor: f64,
}

/// A printed leaf analysis that ran: both mesh levels' gauge measurements
/// (or why the gauge could not be read), and the requested VTU export.
#[derive(Clone, Debug, PartialEq)]
pub struct FemLeafRun {
    pub levels: Result<[FemLeafLevel; 2], crate::geom::GeometryError>,
    /// [`FemCase::vtu`]'s outcome, whenever the solver produced fields.
    pub vtu: Option<FemVtu>,
}

/// A fixture: the facets of [`FemCase::part`] inside `region` are clamped.
#[derive(Clone, Debug, PartialEq)]
pub struct FemFixture {
    /// Name used in reports and errors.
    pub name: String,
    /// The region solid selecting the clamped facets (see the module docs).
    pub region: Handle,
}

/// A force: `force` (N, total) spread as a uniform traction over the facets of
/// [`FemCase::part`] inside `region`.
#[derive(Clone, Debug, PartialEq)]
pub struct FemForce {
    /// Name used in reports and errors.
    pub name: String,
    /// The region solid selecting the loaded facets (see the module docs).
    pub region: Handle,
    /// The total force vector, N, in the part frame.
    pub force: [f64; 3],
}

/// The solid printed material (isotropic stiffness, directional strength).
#[derive(Clone, Debug, PartialEq)]
pub struct FemMaterial {
    /// Name used in reports.
    pub name: String,
    /// Young's modulus of solid printed material, MPa (> 0).
    pub youngs_modulus: f64,
    /// Poisson's ratio, `0 ≤ ν < 0.5`.
    pub poisson_ratio: f64,
    /// Tensile strength in the layer plane (XY), MPa (> 0). The in-plane check: von
    /// Mises stress against it.
    pub tensile_strength_xy: f64,
    /// Tensile strength across the layers (build Z, the interlayer bond), MPa (> 0).
    /// The interlayer check: `√(max(σn, 0)² + 3τ²)` on the layer plane against it —
    /// so the interlayer SHEAR allowable is `S_z / √3` (no separate shear strength).
    pub tensile_strength_z: f64,
}

/// The approximate print-aware (two-zone) model: within the shell depth
/// (`perimeters × line_width`) of the surface the part is solid material; deeper it is
/// a smeared infill of stiffness `E · infill^k`.
#[derive(Clone, Debug, PartialEq)]
pub struct FemPrint {
    /// Perimeter (wall) line count, ≥ 1.
    pub perimeters: u32,
    /// Extrusion line width, mm (> 0).
    pub line_width: f64,
    /// Infill density, `0..=1` (1 = solid).
    pub infill: f64,
    /// Infill stiffness exponent `k` (> 0; [`FEM_DEFAULT_INFILL_EXPONENT`]).
    pub infill_exponent: f64,
    /// The build (layer-stacking) direction, a UNIT vector in the part frame
    /// (part-local `+Z` = `[0, 0, 1]`).
    pub build_axis: [f64; 3],
}

impl FemPrint {
    /// A fully solid part (100 % infill) printed along `+Z` (one 0.4 mm perimeter;
    /// with `infill = 1` the shell depth is irrelevant).
    pub fn solid() -> FemPrint {
        FemPrint {
            perimeters: 1,
            line_width: 0.4,
            infill: 1.0,
            infill_exponent: FEM_DEFAULT_INFILL_EXPONENT,
            build_axis: [0.0, 0.0, 1.0],
        }
    }

    /// The shell depth `perimeters × line_width`, mm.
    pub fn shell_depth(&self) -> f64 {
        f64::from(self.perimeters) * self.line_width
    }
}

/// Mesh size and convergence refinement.
#[derive(Clone, Debug, PartialEq)]
pub struct FemMeshSpec {
    /// Base (coarse) tetrahedron size h, mm; `None` = automatic from the part: `h =
    /// V / A` (half the characteristic wall thickness `2V/A`, so about two quadratic
    /// elements through the thinnest wall), raised when needed so the REFINED mesh
    /// stays within half the element cap. The size used is reported
    /// ([`FemLevel::mesh_size`], [`FemRun::auto_mesh_size`]).
    pub size: Option<f64>,
    /// The refined solve uses `h × refinement`, `0 < refinement < 1`
    /// ([`FEM_DEFAULT_REFINEMENT`]).
    pub refinement: f64,
}

impl Default for FemMeshSpec {
    fn default() -> FemMeshSpec {
        FemMeshSpec {
            size: None,
            refinement: FEM_DEFAULT_REFINEMENT,
        }
    }
}

/// Resource bounds (A4): over either is INDETERMINATE, never a hang.
#[derive(Clone, Debug, PartialEq)]
pub struct FemLimits {
    /// Maximum tetrahedra per mesh (> 0; [`FEM_DEFAULT_ELEMENT_CAP`]).
    pub element_cap: u64,
    /// Wall-clock limit per external-tool run (> 0; [`FEM_DEFAULT_TIMEOUT`]).
    pub timeout: Duration,
}

impl Default for FemLimits {
    fn default() -> FemLimits {
        FemLimits {
            element_cap: FEM_DEFAULT_ELEMENT_CAP,
            timeout: FEM_DEFAULT_TIMEOUT,
        }
    }
}

impl FemCase {
    /// Validate everything that needs no geometry: at least one fixture, a nonzero
    /// finite force, material / print / mesh / limit numbers in range. Backends call it
    /// first (so even the stub reports a defective case as [`FemInvalid`]); the
    /// language half may call it at check time.
    pub fn precheck(&self) -> Result<(), FemInvalid> {
        let invalid = |what: String| Err(FemInvalid::InvalidInput { what });
        let pos = |v: f64| v.is_finite() && v > 0.0;
        if self.fixtures.is_empty() {
            return Err(FemInvalid::NoFixture);
        }
        for f in &self.forces {
            if !f.force.iter().all(|c| c.is_finite()) {
                return invalid(format!(
                    "force `{}` has a non-finite component {:?}",
                    f.name, f.force
                ));
            }
        }
        if !self
            .forces
            .iter()
            .any(|f| f.force.iter().any(|&c| c != 0.0))
        {
            return Err(FemInvalid::NoLoad);
        }
        let m = &self.material;
        if !pos(m.youngs_modulus) {
            return invalid(format!(
                "material `{}`: Young's modulus must be > 0 MPa, got {}",
                m.name, m.youngs_modulus
            ));
        }
        if !(m.poisson_ratio.is_finite() && (0.0..0.5).contains(&m.poisson_ratio)) {
            return invalid(format!(
                "material `{}`: Poisson's ratio must be in [0, 0.5), got {}",
                m.name, m.poisson_ratio
            ));
        }
        if !pos(m.tensile_strength_xy) || !pos(m.tensile_strength_z) {
            return invalid(format!(
                "material `{}`: tensile strengths must be > 0 MPa, got XY {} / Z {}",
                m.name, m.tensile_strength_xy, m.tensile_strength_z
            ));
        }
        let p = &self.print;
        if p.perimeters < 1 {
            return invalid("print settings: perimeters must be >= 1".to_string());
        }
        if !pos(p.line_width) {
            return invalid(format!(
                "print settings: line width must be > 0 mm, got {}",
                p.line_width
            ));
        }
        if !(p.infill.is_finite() && (0.0..=1.0).contains(&p.infill)) {
            return invalid(format!(
                "print settings: infill must be in 0..=1, got {}",
                p.infill
            ));
        }
        if !pos(p.infill_exponent) {
            return invalid(format!(
                "print settings: infill stiffness exponent must be > 0, got {}",
                p.infill_exponent
            ));
        }
        let n = p.build_axis.iter().map(|c| c * c).sum::<f64>().sqrt();
        if !(n.is_finite() && (n - 1.0).abs() <= 1e-6) {
            return invalid(format!(
                "print settings: the build axis must be a unit vector, got {:?}",
                p.build_axis
            ));
        }
        if let Some(h) = self.mesh.size {
            if !pos(h) {
                return invalid(format!("mesh size must be > 0 mm, got {h}"));
            }
        }
        let r = self.mesh.refinement;
        if !(r.is_finite() && r > 0.0 && r < 1.0) {
            return invalid(format!("mesh refinement must be in (0, 1), got {r}"));
        }
        if self.limits.element_cap == 0 {
            return invalid("the element cap must be > 0".to_string());
        }
        if self.limits.timeout.is_zero() {
            return invalid("the FEM timeout must be > 0 s".to_string());
        }
        Ok(())
    }
}

/// The result of one [`FemCase`] (see the module docs for the lattice).
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub enum FemOutcome {
    /// Converged (settled or mesh-limited upper bound): real measurements.
    Measured(Box<FemReport>),
    /// Could not be measured: INDETERMINATE, never a number.
    Indeterminate(Box<FemIndeterminate>),
    /// The case is defective (a source-level error, never a ~0 MPa false PASS).
    Invalid(FemInvalid),
}

impl FemOutcome {
    /// The report, when measured.
    pub fn report(&self) -> Option<&FemReport> {
        match self {
            FemOutcome::Measured(r) => Some(r),
            _ => None,
        }
    }

    /// The requested VTU export (written, or why not), whenever the solver ran
    /// far enough to produce fields: a measured or a non-converged case.
    pub fn vtu(&self) -> Option<&FemVtu> {
        match self {
            FemOutcome::Measured(r) => r.run.vtu.as_ref(),
            FemOutcome::Indeterminate(i) => match i.as_ref() {
                FemIndeterminate::NonConverged { run, .. } => run.vtu.as_ref(),
                _ => None,
            },
            FemOutcome::Invalid(_) => None,
        }
    }
}

/// Which material zone a node / element belongs to.
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum FemZone {
    /// Mostly within the shell depth: solid walls.
    Shell,
    /// Mostly deeper: infill.
    Infill,
}

/// The strength check a stress is measured against.
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum FemStressMode {
    /// von Mises stress against the XY (in-plane) tensile strength.
    InPlane,
    /// Interlayer criterion, tension across the layers dominating, against Z strength.
    LayerNormal,
    /// Interlayer criterion, shear along the layer plane dominating, against Z strength.
    LayerShear,
}

impl FemStressMode {
    /// A short report label (`xy` / `layer-normal` / `layer-shear`).
    pub fn label(self) -> &'static str {
        match self {
            FemStressMode::InPlane => "xy",
            FemStressMode::LayerNormal => "layer-normal",
            FemStressMode::LayerShear => "layer-shear",
        }
    }
}

/// A stress or deflection extremum.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct FemExtremum {
    /// The value: MPa for a stress, mm for a deflection.
    pub value: f64,
    /// Where (undeformed position), mm.
    pub location: [f64; 3],
    /// The zone there (`None` for a deflection).
    pub zone: Option<FemZone>,
}

/// The peak interlayer equivalent stress `√(max(σn, 0)² + 3τ²)` and its components.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct FemLayerPeak {
    /// The equivalent stress, MPa (checked against the Z strength).
    pub value: f64,
    /// The normal stress on the layer plane there, MPa (signed).
    pub normal: f64,
    /// The shear stress on the layer plane there, MPa.
    pub shear: f64,
    /// Where, mm.
    pub location: [f64; 3],
    /// The zone there.
    pub zone: FemZone,
    /// Which term dominates ([`FemStressMode::LayerNormal`] or
    /// [`FemStressMode::LayerShear`]).
    pub mode: FemStressMode,
}

/// The governing (minimum) safety factor.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct FemSafetyFactor {
    /// `strength / stress` (dimensionless; `+∞` for an unstressed part).
    pub value: f64,
    /// Where, mm.
    pub location: [f64; 3],
    /// The zone there.
    pub zone: FemZone,
    /// The governing check.
    pub mode: FemStressMode,
    /// The stress used (von Mises or interlayer equivalent), MPa.
    pub stress: f64,
    /// The strength used (XY or Z), MPa.
    pub strength: f64,
}

/// A kind of edge whose stress may be a singularity of the model (`datum_fem::solve`).
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize)]
pub enum FemEdgeKind {
    /// Where a fixture ends (an idealized clamp's edge).
    FixtureRim,
    /// Where an assembly's contact / tied face or a fastener's thread zone / head
    /// bearing ends.
    JointRim,
    /// A sharp re-entrant (concave, unfilleted) edge.
    ReentrantCorner,
}

impl FemEdgeKind {
    /// Human-readable name (`fixture edge`, `joint edge`, `sharp re-entrant edge`).
    pub fn label(self) -> &'static str {
        match self {
            FemEdgeKind::FixtureRim => "fixture edge",
            FemEdgeKind::JointRim => "joint edge",
            FemEdgeKind::ReentrantCorner => "sharp re-entrant edge",
        }
    }
}

/// The governing value lies next to an edge (display it).
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
pub struct FemGoverningEdge {
    /// The kind of edge.
    pub edge: FemEdgeKind,
    /// `false`: the edge zone's own peak, which SETTLED under refinement (a finite
    /// stress next to the edge); `true`: the zone's peak is singular and this is its
    /// hot-spot stress (the field outside extrapolated linearly to the edge).
    pub hot_spot: bool,
}

/// A singular edge peak: an edge zone whose peak GREW under mesh refinement (a stress
/// singularity of the model — an idealized clamp / tie edge, a sharp re-entrant corner).
/// It does not govern the safety factor but is reported (`W0816`) whenever it implies a
/// lower safety factor than the governing one.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct FemEdgePeak {
    /// The assembly member it lies on (`None` for a single-part case).
    pub member: Option<String>,
    /// The kind of edge.
    pub edge: FemEdgeKind,
    /// The safety factor the peak would imply, with its stress, strength, mode and
    /// location (the lower of the two mesh levels).
    pub safety_factor: FemSafetyFactor,
    /// Its growth from the base to the refined mesh (relative utilization change).
    pub growth: f64,
}

/// How exact the reported values are.
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize)]
pub enum FemBound {
    /// Every quantity settled within its tolerance under refinement.
    Settled,
    /// A quantity SHRANK beyond its tolerance under refinement: the reported value is
    /// the larger (base-mesh) one, an upper bound limited by the mesh (safe side).
    /// The flags say which; display it.
    MeshLimitedUpperBound {
        /// Max von Mises is an upper bound.
        von_mises: bool,
        /// Max interlayer stress is an upper bound.
        interlayer: bool,
        /// Max deflection is an upper bound.
        deflection: bool,
    },
}

impl FemBound {
    /// `true` for [`FemBound::MeshLimitedUpperBound`].
    pub fn is_upper_bound(self) -> bool {
        matches!(self, FemBound::MeshLimitedUpperBound { .. })
    }
}

/// Signed relative changes from the base to the refined mesh (positive = grew),
/// normalized as `datum-fem`'s gate does (stresses relative to the governing
/// utilization, deflection relative to the larger deflection).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct FemChanges {
    /// von Mises change.
    pub von_mises: f64,
    /// Interlayer change.
    pub interlayer: f64,
    /// Deflection change.
    pub deflection: f64,
}

/// Stage timings of one solve (measured and reported only).
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct FemTimings {
    /// gmsh run + parse.
    pub mesh: Duration,
    /// Zones, region selection, input deck.
    pub setup: Duration,
    /// Native structural solve.
    pub solve: Duration,
    /// Stress recovery and extrema.
    pub post: Duration,
}

impl FemTimings {
    /// The sum of all stages.
    pub fn total(&self) -> Duration {
        self.mesh + self.setup + self.solve + self.post
    }
}

/// One mesh level of the convergence gate.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct FemLevel {
    /// The tetrahedron size h, mm.
    pub mesh_size: f64,
    /// Node count.
    pub nodes: usize,
    /// Tetrahedron count.
    pub elements: usize,
    /// Elements entirely within the shell depth.
    pub shell_elements: usize,
    /// Elements entirely deeper than the shell depth.
    pub infill_elements: usize,
    /// Elements straddling the shell depth.
    pub mixed_elements: usize,
    /// Nodes in the fixture-rim zone (not judged by the gate; still reported).
    pub excluded_nodes: usize,
    /// The max deflection on this level, mm (a stiffness comparison's reference reads the
    /// smaller level — even when a STRESS did not converge, as long as the deflection
    /// did).
    pub max_deflection: f64,
    /// Stage timings.
    pub timings: FemTimings,
}

/// How a fixture resolved on the (refined) mesh.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct FemFixtureReport {
    /// The fixture's name.
    pub name: String,
    /// Selected boundary facets.
    pub facets: usize,
    /// Clamped nodes.
    pub nodes: usize,
    /// Selected area, mm².
    pub area: f64,
    /// The exact area of the part's surface inside-or-on the region, mm² (the
    /// geometry the selected facets approximate).
    pub exact_area: f64,
}

/// How a force resolved on the (refined) mesh.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct FemForceReport {
    /// The force's name.
    pub name: String,
    /// Selected boundary facets.
    pub facets: usize,
    /// Selected area, mm².
    pub area: f64,
    /// The exact area of the part's surface inside-or-on the region, mm².
    pub exact_area: f64,
    /// The requested total force, N.
    pub requested: [f64; 3],
    /// The force applied to the structure, N (the full request, up to rounding).
    pub applied: [f64; 3],
    /// Fraction of the region's load that sat on clamped nodes and was redistributed
    /// (≤ 5 %; more is [`FemInvalid::LoadAbsorbedByFixture`]).
    pub fixture_share: f64,
}

/// A requested VTU export.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct FemVtu {
    /// The file requested ([`FemCase::vtu`]).
    pub path: PathBuf,
    /// `None` when written; else why it was not (the analysis itself still stands).
    pub error: Option<String>,
}

/// Facts about the analysis that ran (both mesh levels).
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct FemRun {
    /// The base (coarse) level.
    pub coarse: FemLevel,
    /// The refined level.
    pub refined: FemLevel,
    /// `true` when the base size came from the automatic rule ([`FemMeshSpec::size`]
    /// was `None`).
    pub auto_mesh_size: bool,
    /// The fixture-rim exclusion distance, mm.
    pub exclusion_distance: f64,
    /// Fixture resolution on the refined mesh.
    pub fixtures: Vec<FemFixtureReport>,
    /// Force resolution on the refined mesh.
    pub forces: Vec<FemForceReport>,
    /// The gmsh version used.
    pub gmsh_version: String,
    /// The structural solver identity used.
    pub solver_version: String,
    /// Linear algebra work performed when this analysis was computed.
    pub solver_work: String,
    /// Wall-clock time of the analysis when it was computed.
    pub elapsed: Duration,
    /// `true` when loaded from the result cache (identical numbers; `elapsed` and the
    /// timings are the original computation's).
    pub from_cache: bool,
    /// The VTU export, when one was requested.
    pub vtu: Option<FemVtu>,
    /// Why this result could not be stored in the result cache (best effort: the
    /// result stands; display it as a note). `None` when stored, cached or no cache.
    pub cache_warning: Option<String>,
}

/// A gated FEM measurement: the envelope (maximum) of both mesh levels, stresses
/// evaluated away from SINGULAR edge peaks (`datum_fem::analysis`: an edge zone whose
/// peak grows under refinement contributes its hot-spot stress instead and is listed in
/// [`FemReport::edge_peaks`]).
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct FemReport {
    /// The case name.
    pub case: String,
    /// Max von Mises material stress, MPa (never a singular edge peak).
    pub max_von_mises: FemExtremum,
    /// Max interlayer equivalent stress, with its layer-plane components (never a
    /// singular edge peak).
    pub max_interlayer: FemLayerPeak,
    /// Max layer-normal stress outside the edge zones, MPa (informational; `≤ 0`: no
    /// tension across the layers).
    pub max_layer_normal: FemExtremum,
    /// Max layer-plane shear outside the edge zones, MPa (informational).
    pub max_layer_shear: FemExtremum,
    /// The governing safety factor `min(S_xy / σ_vm, S_z / σ_interlayer)` — what
    /// `safety_factor(part, case)` measures (singular edge peaks excluded).
    pub safety_factor: FemSafetyFactor,
    /// Max displacement magnitude, mm — what `max_deflection(part, case)` measures.
    pub max_deflection: FemExtremum,
    /// Settled, or a mesh-limited upper bound (display it).
    pub bound: FemBound,
    /// The measured base → refined changes.
    pub changes: FemChanges,
    /// The governing stress lies next to an edge (display it): `None` away from edges.
    pub governing_edge: Option<FemGoverningEdge>,
    /// Singular edge peaks implying a LOWER safety factor than the governing one (every
    /// member's for an assembly): they do not govern, they are reported (`W0816`).
    pub edge_peaks: Vec<FemEdgePeak>,
    /// Mesh levels, region resolution, tool versions, timings, cache, VTU.
    pub run: FemRun,
    /// The per-member / per-joint results of an ASSEMBLY case ([`FemAssemblyCase`]);
    /// `None` for a single part. The headline fields above are then the assembly's:
    /// the governing member's safety factor and stresses, the whole's max deflection.
    pub assembly: Option<Box<FemAssemblyReport>>,
}

// ---------------------------------------------------------------------------
// Assemblies (several members joined by interface models)
// ---------------------------------------------------------------------------

/// How the touching faces of an assembly's members are modelled.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub enum FemInterfaceModel {
    /// Surface-to-surface contact with Coulomb friction (compression only; faces may
    /// open and slide).
    Contact {
        /// Friction coefficient, `≥ 0`.
        friction: f64,
    },
    /// Every interface tied (bonded): the stiffness upper bound.
    Tied,
}

/// A fastener of an assembly case.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub enum FemFastenerKind {
    /// A printed screw: member `screw` (meshed) threaded into member `receiver`.
    PrintedScrew {
        /// Index of the screw's member.
        screw: usize,
        /// Index of the member with the threaded hole.
        receiver: usize,
    },
    /// A bought bolt (not meshed: a spring of its axial stiffness).
    Bolt {
        /// The clamped member (under the head).
        head: usize,
        /// The member its thread engages.
        base: usize,
        /// Axial stiffness, N/mm.
        stiffness: f64,
        /// The head's bearing-ring outer radius, mm.
        head_radius: f64,
        /// The bearing ring's inner radius (the clearance hole), mm.
        hole_radius: f64,
        /// From the head's bearing face to the thread origin, mm.
        head_offset: f64,
    },
}

/// One fastener: where its thread engages (axis, length, radius) and its preload.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct FemFastener {
    /// Report name (`screw-1`, `bolt-1`, …).
    pub name: String,
    /// Printed screw or bolt.
    pub kind: FemFastenerKind,
    /// Where the thread engagement starts on the axis (the hole's entry), assembly frame.
    pub origin: [f64; 3],
    /// Unit axis into the thread.
    pub axis: [f64; 3],
    /// Engaged thread length, mm.
    pub engaged: f64,
    /// Thread-zone radius, mm.
    pub radius: f64,
    /// Largest distance of a tied thread surface pair, mm.
    pub tie_tolerance: f64,
    /// Preload, N.
    pub preload: f64,
}

/// One member of an assembly case.
#[derive(Clone, Debug, PartialEq)]
pub struct FemMember {
    /// Report name (the assembly's member name).
    pub name: String,
    /// The member's solid PLACED in the assembly frame.
    pub part: Handle,
    /// Its material.
    pub material: FemMaterial,
    /// Its print model (build axis in the assembly frame).
    pub print: FemPrint,
}

/// A load case on an ASSEMBLY: its members meshed separately and joined by interface
/// models (`datum_fem::assembly`). Regions and forces are in the assembly frame (the
/// ground member's own frame) and act on every member's surface inside them.
#[derive(Clone, Debug, PartialEq)]
pub struct FemAssemblyCase {
    /// The case name.
    pub name: String,
    /// The members (at least two).
    pub members: Vec<FemMember>,
    /// Supports.
    pub fixtures: Vec<FemFixture>,
    /// Loads.
    pub forces: Vec<FemForce>,
    /// Contact or tied.
    pub interface: FemInterfaceModel,
    /// Member pairs that are always tied (glued, panel-mounted).
    pub bonded: Vec<(usize, usize)>,
    /// Screws and bolts.
    pub fasteners: Vec<FemFastener>,
    /// Faces of two members closer than this (facing each other) are an interface, mm.
    pub contact_distance: f64,
    /// Mesh size and refinement.
    pub mesh: FemMeshSpec,
    /// Resource bounds.
    pub limits: FemLimits,
    /// Write the refined fields of all members here (one VTU).
    pub vtu: Option<PathBuf>,
}

impl FemAssemblyCase {
    /// Validate the data that needs no geometry: the member-independent checks of
    /// [`FemCase::precheck`] on each member's material / print model, at least two
    /// members, finite fasteners.
    pub fn precheck(&self) -> Result<(), FemInvalid> {
        if self.members.len() < 2 {
            return Err(FemInvalid::InvalidInput {
                what: format!(
                    "an assembly load case needs at least two analysable members, found {}",
                    self.members.len()
                ),
            });
        }
        for m in &self.members {
            let single = FemCase {
                name: self.name.clone(),
                part: m.part,
                fixtures: self.fixtures.clone(),
                forces: self.forces.clone(),
                material: m.material.clone(),
                print: m.print.clone(),
                mesh: self.mesh.clone(),
                limits: self.limits.clone(),
                vtu: None,
            };
            single.precheck().map_err(|e| match e {
                FemInvalid::InvalidInput { what } => FemInvalid::InvalidInput {
                    what: format!("member `{}`: {what}", m.name),
                },
                other => other,
            })?;
        }
        if let FemInterfaceModel::Contact { friction } = self.interface {
            if !(friction.is_finite() && friction >= 0.0) {
                return Err(FemInvalid::InvalidInput {
                    what: format!("the friction coefficient must be >= 0, got {friction}"),
                });
            }
        }
        if !(self.contact_distance.is_finite() && self.contact_distance > 0.0) {
            return Err(FemInvalid::InvalidInput {
                what: format!(
                    "the contact distance must be > 0 mm, got {}",
                    self.contact_distance
                ),
            });
        }
        Ok(())
    }
}

/// One member's results in an assembly case.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct FemMemberReport {
    /// The member's name.
    pub name: String,
    /// Max von Mises material stress, MPa.
    pub max_von_mises: FemExtremum,
    /// Max interlayer equivalent stress.
    pub max_interlayer: FemLayerPeak,
    /// The member's governing safety factor (singular edge peaks excluded).
    pub safety_factor: FemSafetyFactor,
    /// The member's governing stress lies next to an edge.
    pub governing_edge: Option<FemGoverningEdge>,
    /// The member's max deflection under the load (after the preload), mm.
    pub max_deflection: FemExtremum,
    /// Settled or a mesh-limited upper bound.
    pub bound: FemBound,
}

/// One interface (two members' touching faces) of an assembly case.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct FemJointReport {
    /// The first member (index).
    pub a: usize,
    /// The second member (index).
    pub b: usize,
    /// Tied instead of contact.
    pub tied: bool,
    /// The interface's area, mm².
    pub area: f64,
    /// The part that touches in the design, mm².
    pub closed_area: f64,
    /// The largest opening of a touching point (envelope of both levels), mm; `None`
    /// when the joint measures no gap: it is tied (a tied face never opens) or no faces
    /// of it touch in the design on both mesh levels.
    pub max_gap: Option<FemExtremum>,
    /// The largest slip under the load, mm.
    pub max_slip: f64,
    /// The largest contact pressure, MPa.
    pub max_pressure: f64,
}

/// One fastener's measured axial force.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct FemFastenerReport {
    /// The fastener's name.
    pub name: String,
    /// The preload target, N.
    pub preload_target: f64,
    /// The measured force after preloading, N.
    pub preload: Option<f64>,
    /// The measured force under preload + load, N (the larger of both levels).
    pub force: Option<f64>,
    /// Why something is unmeasured.
    pub note: Option<String>,
}

/// The assembly part of a [`FemReport`].
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct FemAssemblyReport {
    /// Per member, in case order.
    pub members: Vec<FemMemberReport>,
    /// The member whose safety factor governs.
    pub governing: usize,
    /// The member with the max deflection.
    pub deflection_member: usize,
    /// The largest joint gap — what `joint_gap(assembly, case)` measures; `None` when no
    /// joint measured one (no contact joint has faces that touch in the design on both
    /// mesh levels — every face pair has more play, none lie within the contact distance,
    /// or every joint is tied): `joint_gap` is then INDETERMINATE (`W0808`), never `0`.
    pub joint_gap: Option<FemExtremum>,
    /// The interfaces found (refined level, gap / pressure / slip the envelope).
    pub joints: Vec<FemJointReport>,
    /// The fasteners.
    pub fasteners: Vec<FemFastenerReport>,
}

/// One of the two external FEM tools.
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum FemTool {
    /// The gmsh mesher (`DATUM_GMSH` overrides the lookup).
    Gmsh,
}

impl FemTool {
    /// The program name (`gmsh`).
    pub fn program(self) -> &'static str {
        match self {
            FemTool::Gmsh => "gmsh",
        }
    }
}

/// An external-tool run that hit its wall-clock limit.
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum FemStage {
    /// A tool's version probe.
    VersionProbe,
    /// The gmsh meshing run.
    Mesh,
    /// The structural solve.
    Solve,
}

impl FemStage {
    /// A short label.
    pub fn label(self) -> &'static str {
        match self {
            FemStage::VersionProbe => "version probe",
            FemStage::Mesh => "gmsh meshing",
            FemStage::Solve => "structural solve",
        }
    }
}

/// The quantity that failed the convergence gate.
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum FemQuantity {
    /// Maximum von Mises stress.
    MaxVonMises,
    /// Maximum interlayer equivalent stress.
    MaxInterlayer,
    /// Maximum deflection.
    MaxDeflection,
    /// An assembly's largest joint gap.
    JointGap,
}

impl FemQuantity {
    /// A short label.
    pub fn label(self) -> &'static str {
        match self {
            FemQuantity::MaxVonMises => "max von Mises stress",
            FemQuantity::MaxInterlayer => "max interlayer stress",
            FemQuantity::MaxDeflection => "max deflection",
            FemQuantity::JointGap => "joint gap",
        }
    }
}

/// Why a case could not be measured (INDETERMINATE, exit 3 — never a number).
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub enum FemIndeterminate {
    /// An assembly's CONTACT solve did not converge (`W0807`): a member held only by
    /// contact slides or lifts off, a gap never closes.
    ContactNotConverged {
        /// Numerical solver messages.
        detail: String,
    },
    /// An assembly's fastener did not get its preload (`W0809`) on a mesh level — a
    /// printed screw without a flat head face ahead of its hole entry (no free shank) or
    /// with a free shank shorter than half an element — or its force was not
    /// measured: the joint would be analysed without its clamping, so nothing of the case
    /// is reported as measured.
    PreloadNotApplied {
        /// The fastener's name (`screw-1`, `bolt-1`, …).
        fastener: String,
        /// Why, with the fix.
        detail: String,
        /// The mesh size of the level that could not apply it, mm.
        mesh_size: f64,
    },
    /// The backend has no geometry kernel (the dependency-free stub): FEM needs the
    /// OCCT backend.
    NoKernel {
        /// What is missing.
        detail: String,
    },
    /// Gmsh was not found.
    ToolMissing {
        /// Which tool.
        tool: FemTool,
        /// Where the lookup looked (`DATUM_GMSH=…` or `PATH`).
        searched: String,
        /// How to install it.
        hint: String,
    },
    /// The tool exists but its version probe failed.
    ToolUnusable {
        /// Which tool.
        tool: FemTool,
        /// The executable.
        path: PathBuf,
        /// What went wrong.
        detail: String,
        /// How to install a working one.
        hint: String,
    },
    /// A quantity GREW beyond its tolerance under mesh refinement: a stress
    /// singularity (sharp re-entrant corner, point-like load) or an unresolved
    /// concentration has no finite answer.
    NonConverged {
        /// Which quantity grew.
        quantity: FemQuantity,
        /// The assembly member it grows in (`None` for a single part).
        member: Option<String>,
        /// Its base-mesh value (MPa or mm).
        coarse: f64,
        /// Its refined-mesh value.
        refined: f64,
        /// The normalized signed change (> `tolerance`).
        relative_change: f64,
        /// The tolerance it exceeded.
        tolerance: f64,
        /// Where it grows (refined mesh), mm.
        location: [f64; 3],
        /// The part's surface there (a stress only; `None` when the kernel could not
        /// tell): a small curved face the mesh under-resolves gets mesh-size advice
        /// instead of "fillet the corner" ([`FemIndeterminate::hint`]).
        peak_surface: Option<FemPeakSurface>,
        /// The analysis that ran (mesh levels, timings, VTU for inspection).
        run: Box<FemRun>,
    },
    /// An external-tool run exceeded its wall-clock limit and was killed (A4).
    Timeout {
        /// Which run.
        stage: FemStage,
        /// The limit.
        limit: Duration,
    },
    /// The mesh would exceed (or has) more tetrahedra than the cap (A4).
    ElementCap {
        /// The counted or estimated tetrahedra.
        count: u64,
        /// The cap.
        cap: u64,
        /// `true` when `count` is the pre-mesh estimate.
        estimated: bool,
    },
    /// gmsh failed to mesh the part.
    MeshFailed {
        /// gmsh's error.
        detail: String,
    },
    /// The structural solver failed.
    SolverFailed {
        /// The numerical error.
        detail: String,
    },
    /// Any other failure of the pipeline (I/O, output parsing, region
    /// classification during the analysis).
    Failed {
        /// What failed.
        detail: String,
    },
    /// A region that overlaps the part (positive exact area) could not be resolved by
    /// the mesh: no facet selected, or the selected area is off the exact area by more
    /// than 50 %. The region is real (not INVALID); the mesh is too coarse for it.
    RegionUnderResolved {
        /// Fixture or force.
        kind: FemRegionKind,
        /// The region's name.
        name: String,
        /// The assembly member whose share of the region the mesh misses (`None`: the
        /// whole region — a single part, or the sum over the members).
        member: Option<String>,
        /// The exact overlap area, mm² (the member's share when `member` is set).
        exact_area: f64,
        /// The selected facets' area, mm² (`None`: nothing selected).
        selected_area: Option<f64>,
        /// The base mesh size of the level that failed, mm.
        mesh_size: f64,
    },
}

/// The part's surface around a stress peak that grows under mesh refinement (`W0802`
/// guidance, measured on the exact geometry within one refined element of the peak): a
/// small CURVED face (a fillet, hole or round finer than the mesh resolved) has a finite
/// answer a finer mesh reaches; a SHARP re-entrant edge is a singularity only a fillet
/// removes.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize)]
pub struct FemPeakSurface {
    /// The smallest radius of curvature of a curved face near the peak, mm; `None`: only
    /// flat faces there.
    pub radius: Option<f64>,
    /// A sharp re-entrant (concave, non-tangent) edge lies near the peak.
    pub sharp_reentrant_edge: bool,
    /// The automatic curvature refinement at the base level: elements per full turn of a
    /// curved face (`0` = off).
    pub elements_per_turn: u32,
    /// Its smallest element (the floor) at the base level, mm.
    pub min_element: f64,
}

impl FemPeakSurface {
    /// The mesh-size advice when the peak sits on a curved face SMALL against the base
    /// mesh size `h` (radius below `4 h`) with no sharp re-entrant edge next to it; `None`
    /// otherwise (the singularity hint applies). `at` is the formatted location.
    fn mesh_advice(&self, h: f64, at: &str) -> Option<String> {
        let r = self.radius?;
        if self.sharp_reentrant_edge || !(r.is_finite() && r > 0.0 && r < 4.0 * h) {
            return None;
        }
        let n = f64::from(self.elements_per_turn);
        let curvature = if n > 0.0 {
            std::f64::consts::TAU * r / n
        } else {
            f64::INFINITY
        };
        let floor = self.min_element;
        if n > 0.0 && curvature < floor && floor > 0.0 {
            // The floor (a fixed fraction of h) stopped the refinement: a smaller h lowers it.
            let resolving = curvature * h / floor;
            return Some(format!(
                "the stress grows under mesh refinement near {at}, on a curved face of \
                 radius {r:.3} mm that is too small for the automatic curvature refinement \
                 at this mesh size (h = {h:.3} mm: its elements stop at {floor:.3} mm): give \
                 the load case a mesh size of at most {resolving:.3} mm (the last argument of \
                 `load_case` / `joint_tension`), or enlarge the radius"
            ));
        }
        let reached = curvature.min(h);
        let auto = if n > 0.0 && curvature < h {
            " after the automatic curvature refinement"
        } else {
            ""
        };
        Some(format!(
            "the stress grows under mesh refinement near {at}, on a curved face of radius \
             {r:.3} mm the mesh did not resolve (elements of about {reached:.3} mm there{auto}, \
             h = {h:.3} mm): give the load case a smaller mesh size (the last argument of \
             `load_case` / `joint_tension`, e.g. {:.3} mm); if a sharp corner meets the face \
             there, fillet it",
            reached / 2.0
        ))
    }
}

impl FemIndeterminate {
    /// The actionable fix for the user, one line.
    pub fn hint(&self) -> String {
        match self {
            FemIndeterminate::NoKernel { .. } => {
                "build datum with its geometry kernel (the default `occt` feature) to run FEM"
                    .to_string()
            }
            FemIndeterminate::ToolMissing { hint, .. }
            | FemIndeterminate::ToolUnusable { hint, .. } => hint.clone(),
            FemIndeterminate::NonConverged {
                quantity: FemQuantity::MaxDeflection,
                ..
            } => "the deflection grows under mesh refinement: use a smaller mesh size or \
                  spread a point-like load over a larger region"
                .to_string(),
            FemIndeterminate::NonConverged {
                location,
                peak_surface,
                run,
                ..
            } => {
                let at = fmt_point(location);
                peak_surface
                    .and_then(|s| s.mesh_advice(run.coarse.mesh_size, &at))
                    .unwrap_or_else(|| {
                        format!(
                            "the stress grows under mesh refinement near {at} (a stress \
                             singularity): fillet the sharp corner or spread the load there"
                        )
                    })
            }
            FemIndeterminate::ContactNotConverged { .. } => {
                "hold every member by a screw / bolt or a bond (a member held only by \
                 contact can slide or lift off), check the contact faces' fit play, or \
                 analyse the tied upper bound with `tied()`"
                    .to_string()
            }
            FemIndeterminate::PreloadNotApplied { mesh_size, .. } => format!(
                "give `load_case` a smaller mesh size (it was {mesh_size:.3} mm): a printed \
                 screw's free shank between its head and the hole must span at least half an \
                 element"
            ),
            FemIndeterminate::Timeout { .. } => {
                "use a larger mesh size or raise the FEM timeout".to_string()
            }
            FemIndeterminate::ElementCap { .. } => {
                "use a larger mesh size or raise the element cap".to_string()
            }
            FemIndeterminate::MeshFailed { .. } => {
                "check that the part is one valid closed solid; try another mesh size".to_string()
            }
            FemIndeterminate::SolverFailed { .. } | FemIndeterminate::Failed { .. } => {
                "re-run; if it persists, report the case".to_string()
            }
            FemIndeterminate::RegionUnderResolved {
                exact_area,
                mesh_size,
                member,
                ..
            } => format!(
                "set a mesh size below about a third of the region's width (the region \
                 covers {exact_area:.3} mm² of {}; the mesh size was {mesh_size:.3} mm), \
                 or enlarge the region",
                member
                    .as_ref()
                    .map_or("the part".to_string(), |m| format!("member `{m}`"))
            ),
        }
    }
}

/// A defect of the case itself (a source-level error; A8: never a ~0 MPa false PASS).
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub enum FemInvalid {
    /// An assembly's fastener cannot be modelled (`E0817`): no thread surface in its
    /// thread zone, a printed screw touching no other member at or before its hole entry,
    /// no head-bearing / thread-engagement face for a bolt, an un-located bolt.
    Fastener {
        /// The fastener's name.
        name: String,
        /// What is missing.
        detail: String,
    },
    /// A fixture or force region does not overlap the part's surface at all (exact
    /// overlap area zero — decided on the geometry, not the mesh).
    EmptyRegion {
        /// Fixture or force.
        kind: FemRegionKind,
        /// The region's name.
        name: String,
    },
    /// A region handle is not a usable solid (open / inverted / no volume / a face).
    BadRegion {
        /// Fixture or force.
        kind: FemRegionKind,
        /// The region's name.
        name: String,
        /// The kernel's reason.
        detail: String,
    },
    /// The case has no fixture: the part could move as a rigid body.
    NoFixture,
    /// The case has no nonzero force: the stress would be trivially zero.
    NoLoad,
    /// More than 5 % of a force region's load sits on clamped nodes.
    LoadAbsorbedByFixture {
        /// The force's name.
        name: String,
        /// Fraction of the requested force that reached free nodes (0..=1).
        applied_fraction: f64,
    },
    /// A connected piece of the mesh has no fixture (a rigid-body mode).
    Unconstrained {
        /// Index of the unconstrained piece.
        component: usize,
        /// Tetrahedra in it.
        elements: usize,
        /// A point inside it, mm.
        location: [f64; 3],
    },
    /// The fixture-rim exclusion zone covers every node (mesh too coarse for the part).
    ExclusionCoversModel {
        /// The exclusion distance, mm.
        distance: f64,
    },
    /// A material / print / mesh / limit number is out of range (or a non-finite force).
    InvalidInput {
        /// Which input and why.
        what: String,
    },
}

/// Whether a region is a fixture's or a force's.
#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum FemRegionKind {
    /// A [`FemFixture`] region.
    Fixture,
    /// A [`FemForce`] region.
    Force,
}

impl FemRegionKind {
    /// `fixture` / `force`.
    pub fn label(self) -> &'static str {
        match self {
            FemRegionKind::Fixture => "fixture",
            FemRegionKind::Force => "force",
        }
    }
}

fn fmt_point(p: &[f64; 3]) -> String {
    format!("({:.3}, {:.3}, {:.3}) mm", p[0], p[1], p[2])
}

impl fmt::Display for FemIndeterminate {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FemIndeterminate::NoKernel { detail } => write!(f, "FEM not run: {detail}"),
            FemIndeterminate::ContactNotConverged { detail } => write!(
                f,
                "the assembly's contact solve did not converge ({detail})"
            ),
            FemIndeterminate::PreloadNotApplied {
                fastener,
                detail,
                mesh_size,
            } => write!(
                f,
                "fastener `{fastener}` got no preload at h = {mesh_size:.3} mm: {detail} — the \
                 joint would be analysed without its clamping"
            ),
            FemIndeterminate::ToolMissing {
                tool,
                searched,
                hint,
            } => write!(
                f,
                "FEM tool `{}` not found (looked in {searched}); {hint}",
                tool.program()
            ),
            FemIndeterminate::ToolUnusable {
                tool,
                path,
                detail,
                hint,
            } => write!(
                f,
                "FEM tool `{}` at {} is not usable: {detail}; {hint}",
                tool.program(),
                path.display()
            ),
            FemIndeterminate::NonConverged {
                quantity,
                coarse,
                refined,
                relative_change,
                tolerance,
                location,
                run,
                member,
                ..
            } => write!(
                f,
                "NOT CONVERGED: the {} grows under mesh refinement ({coarse:.4} at h = {:.3} mm \
                 -> {refined:.4} at h = {:.3} mm, {:+.1} % > {:.1} %) near {}{}",
                quantity.label(),
                run.coarse.mesh_size,
                run.refined.mesh_size,
                relative_change * 100.0,
                tolerance * 100.0,
                fmt_point(location),
                member
                    .as_ref()
                    .map_or(String::new(), |m| format!(" on member `{m}`"))
            ),
            FemIndeterminate::Timeout { stage, limit } => write!(
                f,
                "{} exceeded its wall-clock limit of {:.1} s and was killed",
                stage.label(),
                limit.as_secs_f64()
            ),
            FemIndeterminate::ElementCap {
                count,
                cap,
                estimated,
            } => {
                if *estimated {
                    write!(
                        f,
                        "the mesh would have about {count} tetrahedra (estimated), over the cap of {cap}"
                    )
                } else {
                    write!(f, "the mesh has {count} tetrahedra, over the cap of {cap}")
                }
            }
            FemIndeterminate::MeshFailed { detail } => write!(f, "gmsh meshing failed: {detail}"),
            FemIndeterminate::SolverFailed { detail } => {
                write!(f, "structural solve failed: {detail}")
            }
            FemIndeterminate::Failed { detail } => write!(f, "FEM analysis failed: {detail}"),
            FemIndeterminate::RegionUnderResolved {
                kind,
                name,
                member,
                exact_area,
                selected_area,
                mesh_size,
            } => {
                let (of, on) = match member {
                    Some(m) => (format!("member `{m}`"), format!(" on member `{m}`")),
                    None => ("the part".to_string(), String::new()),
                };
                match selected_area {
                    None => write!(
                        f,
                        "{} region `{name}` covers {exact_area:.3} mm² of {of} but the mesh \
                         (h = {mesh_size:.3} mm) has no surface facet in it",
                        kind.label()
                    ),
                    Some(sel) => write!(
                        f,
                        "{} region `{name}`{on}: the mesh (h = {mesh_size:.3} mm) selects \
                         {sel:.3} mm² for an exact overlap of {exact_area:.3} mm² (off by \
                         more than 50 %)",
                        kind.label()
                    ),
                }
            }
        }
    }
}

impl fmt::Display for FemInvalid {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            FemInvalid::EmptyRegion { kind, name } => write!(
                f,
                "{} region `{name}` does not touch the part's surface (a load case on nothing \
                 would report a false ~0 MPa); move the region solid onto the face it should load",
                kind.label()
            ),
            FemInvalid::BadRegion { kind, name, detail } => write!(
                f,
                "{} region `{name}` is not a usable region solid: {detail}",
                kind.label()
            ),
            FemInvalid::Fastener { name, detail } => {
                write!(f, "fastener `{name}` cannot be modelled: {detail}")
            }
            FemInvalid::NoFixture => f.write_str(
                "the load case has no fixture: an unsupported part moves as a rigid body",
            ),
            FemInvalid::NoLoad => f.write_str(
                "the load case has no nonzero force: the stress would be trivially zero",
            ),
            FemInvalid::LoadAbsorbedByFixture {
                name,
                applied_fraction,
            } => write!(
                f,
                "force region `{name}` overlaps a fixture: {:.1} % of its load would sit on \
                 clamped nodes (at most 5 % is allowed); move the load off the support",
                (1.0 - applied_fraction) * 100.0
            ),
            FemInvalid::Unconstrained {
                component,
                elements,
                location,
            } => write!(
                f,
                "piece #{component} of the part ({elements} tetrahedra, near {}) has no fixture: \
                 it can move as a rigid body",
                fmt_point(location)
            ),
            FemInvalid::ExclusionCoversModel { distance } => write!(
                f,
                "the fixture exclusion zone ({distance:.3} mm) covers the whole part; use a \
                 smaller mesh size"
            ),
            FemInvalid::InvalidInput { what } => write!(f, "invalid FEM input: {what}"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn case() -> FemCase {
        FemCase {
            name: "c".into(),
            part: Handle(0),
            fixtures: vec![FemFixture {
                name: "root".into(),
                region: Handle(1),
            }],
            forces: vec![FemForce {
                name: "tip".into(),
                region: Handle(2),
                force: [0.0, 0.0, -100.0],
            }],
            material: FemMaterial {
                name: "PLA".into(),
                youngs_modulus: 3500.0,
                poisson_ratio: 0.35,
                tensile_strength_xy: 50.0,
                tensile_strength_z: 30.0,
            },
            print: FemPrint::solid(),
            mesh: FemMeshSpec::default(),
            limits: FemLimits::default(),
            vtu: None,
        }
    }

    #[test]
    fn precheck_accepts_a_valid_case() {
        assert_eq!(case().precheck(), Ok(()));
    }

    #[test]
    fn precheck_rejects_missing_fixture_and_load() {
        let mut c = case();
        c.fixtures.clear();
        assert_eq!(c.precheck(), Err(FemInvalid::NoFixture));
        let mut c = case();
        c.forces[0].force = [0.0; 3];
        assert_eq!(c.precheck(), Err(FemInvalid::NoLoad));
        let mut c = case();
        c.forces.clear();
        assert_eq!(c.precheck(), Err(FemInvalid::NoLoad));
    }

    #[test]
    fn precheck_rejects_out_of_range_numbers() {
        let bad: [fn(&mut FemCase); 13] = [
            |c| c.forces[0].force[1] = f64::NAN,
            |c| c.material.youngs_modulus = 0.0,
            |c| c.material.poisson_ratio = 0.5,
            |c| c.material.tensile_strength_z = -1.0,
            |c| c.print.perimeters = 0,
            |c| c.print.line_width = f64::INFINITY,
            |c| c.print.infill = 1.5,
            |c| c.print.infill_exponent = 0.0,
            |c| c.print.build_axis = [0.0, 0.0, 2.0],
            |c| c.mesh.size = Some(-1.0),
            |c| c.mesh.refinement = 1.0,
            |c| c.limits.element_cap = 0,
            |c| c.limits.timeout = Duration::ZERO,
        ];
        for (i, f) in bad.iter().enumerate() {
            let mut c = case();
            f(&mut c);
            assert!(
                matches!(c.precheck(), Err(FemInvalid::InvalidInput { .. })),
                "mutation #{i} must be rejected: {:?}",
                c.precheck()
            );
        }
    }

    #[test]
    fn shell_depth_is_perimeters_times_line_width() {
        let p = FemPrint {
            perimeters: 3,
            line_width: 0.45,
            ..FemPrint::solid()
        };
        assert!((p.shell_depth() - 1.35).abs() < 1e-12);
    }

    #[test]
    fn messages_name_the_region_and_the_fix() {
        let e = FemInvalid::EmptyRegion {
            kind: FemRegionKind::Force,
            name: "tip".into(),
        };
        let m = e.to_string();
        assert!(
            m.contains("force region `tip`") && m.contains("false ~0 MPa"),
            "{m}"
        );
        let i = FemIndeterminate::NoKernel {
            detail: "FEM needs a geometry kernel".into(),
        };
        assert!(i.to_string().contains("kernel"));
        assert!(i.hint().contains("occt"));
    }

    #[test]
    fn a_peak_on_a_small_curved_face_gets_mesh_size_advice() {
        let at = "(1.000, 2.000, 3.000) mm";
        let surface = |radius: Option<f64>, sharp: bool| FemPeakSurface {
            radius,
            sharp_reentrant_edge: sharp,
            elements_per_turn: 12,
            min_element: 0.5,
        };
        // A 1.4 mm fillet at h = 2 mm: refined to 2π·1.4/12 = 0.733 mm (above the h / 4
        // floor) and still growing — the refinement was not enough: a smaller mesh size.
        let m = surface(Some(1.4), false).mesh_advice(2.0, at).unwrap();
        assert!(
            m.contains("radius 1.400 mm") && m.contains("about 0.733 mm"),
            "{m}"
        );
        assert!(
            m.contains("after the automatic curvature refinement"),
            "{m}"
        );
        assert!(
            m.contains("smaller mesh size") && m.contains("e.g. 0.367 mm"),
            "{m}"
        );
        // A 0.4 mm round: 0.209 mm < the 0.5 mm floor — the mesh size that lets the
        // refinement reach it: 2π·0.4/12 · 2 / 0.5 = 0.838 mm.
        let m = surface(Some(0.4), false).mesh_advice(2.0, at).unwrap();
        assert!(
            m.contains("too small for the automatic curvature refinement"),
            "{m}"
        );
        assert!(
            m.contains("stop at 0.500 mm") && m.contains("at most 0.838 mm"),
            "{m}"
        );
        // A sharp re-entrant edge next to it, a flat spot or a large radius: the
        // singularity hint.
        assert_eq!(surface(Some(1.4), true).mesh_advice(2.0, at), None);
        assert_eq!(surface(None, false).mesh_advice(2.0, at), None);
        assert_eq!(surface(Some(9.0), false).mesh_advice(2.0, at), None);
        // A curved face the refinement does not act on (2π·5/12 = 2.6 mm > h): halve h.
        let m = surface(Some(5.0), false).mesh_advice(2.0, at).unwrap();
        assert!(!m.contains("automatic curvature"), "{m}");
        assert!(
            m.contains("about 2.000 mm") && m.contains("e.g. 1.000 mm"),
            "{m}"
        );
    }
}
