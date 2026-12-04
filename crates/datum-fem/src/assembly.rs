//! FEM of an ASSEMBLY: several bodies, each meshed on its own, joined by interface
//! models instead of being fused.
//!
//! ```text
//! bodies (STEP, placed in ONE frame) ─ gmsh per body (same h / local sizes / curvature)
//!   → combined mesh (node / element offsets per body) → load case resolved on all facets
//!   → interfaces found GEOMETRICALLY: facets of two bodies that face each other (normals
//!     opposed within ~45°) closer than the contact distance (the fit play)
//!       contact model: CalculiX surface-to-surface CONTACT pair (penalty, Coulomb friction)
//!       tied model / bonded pair: *TIE (the upper bound: the halves act as one piece)
//!   → fasteners
//!       printed screw (a meshed member): thread zone TIED to the hole over the engaged
//!         length, head contact found like any interface, preload = thermal shrink of the
//!         free shank (step 1), screw force = ∫σ_axial dV / L over the shank
//!       bolt (bought, not meshed): a SPRINGA of the bolt's axial stiffness between two
//!         reference nodes, each the area-weighted mean (*EQUATION) of the head-bearing
//!         ring on the clamped body and the thread engagement in the base body; preload =
//!         a force pair on the reference nodes (step 1); force = F0 + k·elongation
//!   → step 1 (preload, when any) → step 2 (+ the external forces); one ccx run, bounded
//!   → per body: the single-part stress recovery (strength checks, singular-edge zone at
//!     fixture, interface and fastener rims and sharp re-entrant edges, out of the safety
//!     factor), deflection = step 2 − step 1 (the LOAD's deflection)
//!   → per interface: largest opening of faces that touched in the design (joint gap),
//!     largest slip, largest contact pressure
//! analysis = both mesh levels + the per-body convergence gate (+ the joint gap's)
//! ```
//!
//! ## What is never reported as measured
//!
//! * The JOINT GAP is measured only where a CONTACT interface has faces that touch in the
//!   design (modelled gap ≤ [`CLOSED_GAP`]) on BOTH mesh levels; otherwise (every face
//!   pair has more play, no faces within the contact distance, every interface tied — a
//!   tied face never opens) [`AssemblyReported::joint_gap`] is `None`, never `0`. Its
//!   convergence is judged on the gap itself: the change between the levels relative to
//!   the larger gap, at least [`JOINT_GAP_FLOOR`] — or the assembly's own displacement
//!   scale (the larger deflection or gap) when that is smaller, so the floor never
//!   loosens the gate on a stiff assembly.
//! * A FASTENER's preload under contact is applied or the analysis stops: a printed
//!   screw of which nothing at or before the hole entry touches another member (it
//!   floats, clamping nothing) is [`FemError::Fastener`] (a defect of the case, in every
//!   interface model); one with no flat bearing face ahead of the hole entry (a conical
//!   head, a shoulder seated at the entry, a stud: no free shank), one whose free shank
//!   the mesh cannot resolve (shorter than half an element) or whose force was not
//!   measured is [`FemError::PreloadNotApplied`] (INDETERMINATE). (Under `tied()` no
//!   preload is applied by design: it changes nothing tied; such a screw runs with a
//!   note.)
//! * Each REGION's selected area is reported PER BODY ([`AssemblySolution::region_areas`])
//!   so the caller can check every member's share of a region against its exact overlap,
//!   not just the sum.
//!
//! ## Why geometric interfaces
//!
//! A connector says how the parts are PLACED, not where they touch: a dovetail's flanks,
//! a split plane, a screw head on a plate are all just faces of two bodies that coincide
//! (or nearly — the modelled fit play). So every pair of facing faces within the contact
//! distance is an interface whatever placed the parts, and only what geometry cannot
//! show comes from a connector: a fastener's thread engagement and preload, a bond.
//!
//! ## Defaults (documented in LANGUAGE.md §9.2)
//!
//! * Friction [`DEFAULT_FRICTION`] = 0.3 (printed PLA / PETG on itself is 0.3–0.5; the
//!   lower value slips more — the compliant, safe side for stiffness).
//! * Penalty stiffness `K = 10 · E_min / h` (MPa/mm), stick slope `K / 10`: a 10 MPa
//!   contact pressure penetrates `h · p / (10 E)` ≈ 1 µm on PETG at h = 2 mm.
//! * Initial gap = the MODELLED gap (CalculiX measures it): builders model the
//!   process's fit play in the geometry (a printed thread, a dovetail).

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::time::{Duration, Instant};

use crate::analysis::{
    convergence_scaled, governing_utilization, Bound, Convergence, Engine, NonConvergence,
    Quantity, Reported, Settings,
};
use crate::case::{resolve_with, FacetClassifier, FixtureReport, ForceReport, LoadCase};
use crate::ccx::{ccx_real, parse_dat_steps, run_ccx, StepResults};
use crate::error::{FemError, RegionKind};
use crate::geom::{add, dot, norm, scale, sub, NearestTriangles, Vec3};
use crate::material::{check as check_material, level_fraction, Material, PrintModel};
use crate::mesh::{
    mesh_geometry, BoundaryFacet, CurvatureSizing, Geometry, LocalSize, MeshOptions, TetMesh,
};
use crate::solve::{
    classify_edge_zone, fixture_rim_edges, post_process, reentrant_edges, shell_levels, Extremum,
    PostInput, SingularEdge, Solution, Timings,
};
use crate::tools::Toolchain;

/// Default Coulomb friction coefficient of a contact interface.
pub const DEFAULT_FRICTION: f64 = 0.3;

/// Two facets face each other when their outward normals are opposed within this
/// cosine (`n_a · n_b ≤ −0.7`, about 45°).
pub const OPPOSED_COS: f64 = 0.7;

/// Penalty stiffness factor: `K = PENALTY_FACTOR · E_min / h`.
pub const PENALTY_FACTOR: f64 = 10.0;

/// Stick slope as a fraction of the penalty stiffness.
pub const STICK_SLOPE_FRACTION: f64 = 0.1;

/// Most increments one contact step may take (CalculiX `INC`).
pub const MAX_INCREMENTS: u32 = 200;

/// A face point counts as TOUCHING in the design (its opening is a joint gap) when its
/// modelled gap is at most this, mm (capped further at a third of the contact distance).
pub const CLOSED_GAP: f64 = 0.1;

/// The joint gap's convergence is its change between the mesh levels relative to the
/// larger gap but at least this, mm (half of [`CLOSED_GAP`]): an opening of a few µm
/// (penalty-contact noise at a joint's edge) is no signal, while a gap that doubles from
/// 0.02 to 0.04 mm is not converged whatever the assembly's deflection. On a stiff
/// assembly whose displacement scale (the larger deflection or gap) is below this, that
/// scale is the floor instead: never looser than the deflection.
pub const JOINT_GAP_FLOOR: f64 = 0.5 * CLOSED_GAP;

/// The thermal expansion coefficient given to a printed screw's shank for its preload
/// (any value works: only `α · ΔT` matters).
const PRELOAD_ALPHA: f64 = 1e-5;

/// One body of an assembly analysis: its geometry already placed in the ASSEMBLY frame
/// (the frame of the regions and forces), its material and its print model (the build
/// axis in the assembly frame).
#[derive(Debug, Clone, Copy)]
pub struct Body<'a> {
    /// Name used in reports.
    pub name: &'a str,
    /// The placed geometry (one solid).
    pub geometry: &'a Geometry,
    /// Solid material.
    pub material: &'a Material,
    /// Print model.
    pub print: &'a PrintModel,
}

/// How touching faces of two bodies are modelled.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum InterfaceModel {
    /// Surface-to-surface contact: compression only, Coulomb friction `friction`
    /// (`0` = frictionless) — faces may open and slide.
    Contact {
        /// The friction coefficient, `≥ 0`.
        friction: f64,
    },
    /// Every interface tied (bonded): the upper bound of the joint's stiffness.
    Tied,
}

/// What kind of fastener joins two bodies.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum FastenerKind {
    /// A printed screw: body `screw` (meshed) threaded into body `receiver` over the
    /// engaged length.
    PrintedScrew {
        /// The screw's body.
        screw: usize,
        /// The body with the threaded hole.
        receiver: usize,
    },
    /// A bought bolt (not meshed): its head bears on body `head` (the clamped part)
    /// at `head_offset` before the thread origin, its thread engages body `base`.
    Bolt {
        /// The clamped body (under the head).
        head: usize,
        /// The body the thread engages.
        base: usize,
        /// Axial stiffness of the bolt, N/mm.
        stiffness: f64,
        /// Outer radius of the head's bearing ring, mm.
        head_radius: f64,
        /// Inner radius of the bearing ring (the clearance hole), mm.
        hole_radius: f64,
        /// Distance from the head's bearing face to the thread origin, mm (> 0).
        head_offset: f64,
    },
}

/// A fastener between two bodies.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Fastener {
    /// Name used in reports.
    pub name: String,
    /// Printed screw or bolt.
    pub kind: FastenerKind,
    /// The point on the axis where the thread engagement starts (the hole's entry), mm.
    pub origin: Vec3,
    /// Unit axis INTO the thread (from the head toward the thread's end).
    pub axis: Vec3,
    /// Engaged thread length from `origin` along `axis`, mm.
    pub engaged: f64,
    /// Radius of the thread zone around the axis, mm.
    pub radius: f64,
    /// How far apart the thread surfaces may be and still be tied, mm (the printed
    /// thread's flank gap plus the facets' chord).
    pub tie_tolerance: f64,
    /// Preload target, N (`0`: none).
    pub preload: f64,
}

/// An assembly analysis problem.
#[derive(Debug, Clone)]
pub struct AssemblyProblem<'a> {
    /// The bodies (at least two).
    pub bodies: Vec<Body<'a>>,
    /// Fixtures and forces, selected on the facets of ALL bodies (assembly frame).
    pub case: &'a LoadCase,
    /// The interface model.
    pub interface: InterfaceModel,
    /// Body pairs whose touching faces are always tied (glued, panel-mounted).
    pub bonded: Vec<(usize, usize)>,
    /// Screws and bolts.
    pub fasteners: Vec<Fastener>,
    /// Faces of two bodies closer than this (and facing each other) form an interface, mm.
    pub contact_distance: f64,
}

/// One interface (two bodies' facing faces) as measured on one mesh level.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct InterfaceReport {
    /// The first body (the CalculiX master side).
    pub a: usize,
    /// The second body (the slave side).
    pub b: usize,
    /// Tied (bonded) instead of contact.
    pub tied: bool,
    /// The slave side's interface area, mm².
    pub area: f64,
    /// The part of it that touches in the design (modelled gap ≤ the closed gap), mm².
    pub closed_area: f64,
    /// The paired slave points that touch in the design (modelled gap ≤ the closed gap):
    /// where [`InterfaceReport::max_gap`] is measured. `0`: this interface measures no
    /// gap at all (and a tied interface never opens).
    pub closed_points: usize,
    /// The largest OPENING of a point that touches in the design (preload + load), mm,
    /// and where (`0` when nothing opens; meaningless when
    /// [`InterfaceReport::closed_points`] is `0` or the interface is tied).
    pub max_gap: Extremum,
    /// The largest slip along the faces under the load (step 2 − step 1), mm.
    pub max_slip: f64,
    /// The largest contact pressure, MPa (`0` for a tied interface or no contact).
    pub max_pressure: f64,
}

/// One fastener as measured on one mesh level.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FastenerReport {
    /// The fastener's name.
    pub name: String,
    /// The preload target, N.
    pub preload_target: f64,
    /// The measured axial force after preloading (step 1), N; `None` when unmeasured.
    pub preload: Option<f64>,
    /// The measured axial force under preload + load, N; `None` when unmeasured.
    pub force: Option<f64>,
    /// Why it is unmeasured / the preload not applied (`None` when both are).
    pub note: Option<String>,
}

/// One fixture / force region's selected area on each body of one mesh level.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RegionAreas {
    /// Fixture or force.
    pub kind: RegionKind,
    /// The region's name.
    pub name: String,
    /// Per body (problem order): the area of its facets the region selected, mm².
    pub per_body: Vec<f64>,
}

/// Everything one assembly solve at one mesh size measured.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AssemblySolution {
    /// The mesh size h, mm.
    pub mesh_size: f64,
    /// Nodes over all bodies.
    pub nodes: usize,
    /// Tetrahedra over all bodies.
    pub elements: usize,
    /// Per body: the single-part solution (deflection = the load's: step 2 − step 1).
    pub bodies: Vec<Solution>,
    /// The interfaces found, in body-pair order.
    pub interfaces: Vec<InterfaceReport>,
    /// The fasteners, in problem order.
    pub fasteners: Vec<FastenerReport>,
    /// How each fixture resolved (over all bodies).
    pub fixtures: Vec<FixtureReport>,
    /// How each force resolved.
    pub forces: Vec<ForceReport>,
    /// Per region (the fixtures in case order, then the forces): the selected area on
    /// each body — a region's share of every member, not only its sum.
    pub region_areas: Vec<RegionAreas>,
    /// Stage timings (mesh = all gmsh runs).
    pub timings: Timings,
}

impl AssemblySolution {
    /// Without the per-node fields (what the cache stores by default).
    pub fn without_field(&self) -> AssemblySolution {
        AssemblySolution {
            bodies: self.bodies.iter().map(Solution::without_field).collect(),
            ..self.clone()
        }
    }

    /// The largest load deflection over all bodies, and the body.
    pub fn max_deflection(&self) -> Option<(usize, Extremum)> {
        let mut best: Option<(usize, Extremum)> = None;
        for (b, s) in self.bodies.iter().enumerate() {
            if best.is_none_or(|(_, e)| s.max_deflection.value > e.value) {
                best = Some((b, s.max_deflection));
            }
        }
        best
    }

    /// The largest joint gap over the CONTACT interfaces with faces that touch in the
    /// design; `None` when there is none (nothing measured a gap: never `0`).
    pub fn max_joint_gap(&self) -> Option<Extremum> {
        let mut best: Option<Extremum> = None;
        for i in self.interfaces.iter().filter(|i| measures_gap(i)) {
            if best.is_none_or(|b| i.max_gap.value > b.value) {
                best = Some(i.max_gap);
            }
        }
        best
    }

    /// All bodies' fields as ONE [`Solution`] (for the VTU export): the meshes
    /// concatenated, every per-node / per-element field likewise; the headline numbers
    /// are body 0's (the VTU writer reads only the fields).
    pub fn combined(&self) -> Option<Solution> {
        let first = self.bodies.first()?;
        let mut out = first.clone();
        let f = &mut out.field;
        *f = Default::default();
        for s in &self.bodies {
            let off = f.mesh.nodes.len() as u32;
            let g = &s.field;
            f.mesh.nodes.extend_from_slice(&g.mesh.nodes);
            f.mesh
                .elements
                .extend(g.mesh.elements.iter().map(|el| el.map(|n| n + off)));
            f.shell_level.extend_from_slice(&g.shell_level);
            f.zones.extend_from_slice(&g.zones);
            f.displacement.extend_from_slice(&g.displacement);
            f.stress.extend_from_slice(&g.stress);
            f.von_mises.extend_from_slice(&g.von_mises);
            f.layer_normal.extend_from_slice(&g.layer_normal);
            f.layer_shear.extend_from_slice(&g.layer_shear);
            f.interlayer.extend_from_slice(&g.interlayer);
            f.safety_factor.extend_from_slice(&g.safety_factor);
            f.excluded.extend_from_slice(&g.excluded);
        }
        Some(out)
    }
}

/// Whether interface `i` measures a joint gap: a contact interface (a tied one never
/// opens) with points that touch in the design.
fn measures_gap(i: &InterfaceReport) -> bool {
    !i.tied && i.closed_points > 0
}

/// The gated values of an assembly analysis.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AssemblyReported {
    /// Per body, the single-part gate's reported values (envelope of both levels).
    pub bodies: Vec<Reported>,
    /// The body whose safety factor governs.
    pub governing: usize,
    /// The largest load deflection (envelope) and its body.
    pub max_deflection: Extremum,
    /// The body of [`AssemblyReported::max_deflection`].
    pub deflection_body: usize,
    /// The largest joint gap (envelope); `None` when it was not measured on both levels:
    /// no contact interface has faces that touch in the design (every face pair has more
    /// play than the closed gap, none lie within the contact distance, or every interface
    /// is tied — a tied face never opens).
    pub joint_gap: Option<Extremum>,
    /// Settled, or a mesh-limited upper bound (any body's flags).
    pub bound: Bound,
}

/// Outcome of the assembly gate.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum AssemblyConvergence {
    /// Measured.
    Converged(Box<AssemblyReported>),
    /// A quantity of body `body` (or the joint gap: `body` = `None`) grew under
    /// refinement.
    NonConverged {
        /// The body, `None` for the joint gap.
        body: Option<usize>,
        /// What grew.
        detail: NonConvergence,
    },
}

/// A convergence-gated assembly analysis.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AssemblyAnalysis {
    /// The load case name.
    pub case: String,
    /// The body names, in problem order.
    pub bodies: Vec<String>,
    /// The gate.
    pub convergence: AssemblyConvergence,
    /// The base level.
    pub coarse: AssemblySolution,
    /// The refined level.
    pub refined: AssemblySolution,
    /// gmsh version.
    pub gmsh_version: String,
    /// ccx version.
    pub ccx_version: String,
    /// Wall-clock time of the analysis when computed.
    pub elapsed: Duration,
    /// Loaded from the cache.
    pub from_cache: bool,
    /// Why it could not be cached.
    pub cache_warning: Option<String>,
}

impl AssemblyAnalysis {
    /// The reported values, when the gate passed.
    pub fn result(&self) -> Option<&AssemblyReported> {
        match &self.convergence {
            AssemblyConvergence::Converged(r) => Some(r),
            AssemblyConvergence::NonConverged { .. } => None,
        }
    }

    fn compact(&self, keep_refined_fields: bool) -> AssemblyAnalysis {
        AssemblyAnalysis {
            coarse: self.coarse.without_field(),
            refined: if keep_refined_fields {
                self.refined.clone()
            } else {
                self.refined.without_field()
            },
            from_cache: false,
            cache_warning: None,
            ..self.clone()
        }
    }
}

/// The per-body / joint-gap convergence gate of two levels.
pub fn assembly_convergence(
    coarse: &AssemblySolution,
    refined: &AssemblySolution,
    policy: &crate::analysis::ConvergencePolicy,
    materials: &[&Material],
) -> AssemblyConvergence {
    // The assembly's governing utilization: every member's stress changes are relative
    // to at least this (see `crate::analysis`).
    let floor = coarse
        .bodies
        .iter()
        .zip(&refined.bodies)
        .zip(materials)
        .map(|((c, r), m)| governing_utilization(c, r, m))
        .fold(0.0, f64::max);
    let mut bodies = Vec::with_capacity(coarse.bodies.len());
    for (b, (c, r)) in coarse.bodies.iter().zip(&refined.bodies).enumerate() {
        let Some(m) = materials.get(b) else {
            continue;
        };
        match convergence_scaled(c, r, policy, m, floor) {
            Convergence::Converged(rep) => bodies.push(*rep),
            Convergence::NonConverged(nc) => {
                return AssemblyConvergence::NonConverged {
                    body: Some(b),
                    detail: nc,
                }
            }
        }
    }
    // The joint gap (measured on both levels, else none): a growth beyond the
    // deflection tolerance of the larger gap, at least `JOINT_GAP_FLOOR` — the gap's own
    // scale, never a compliant assembly's large deflection (a gap doubling on a compliant
    // part is no settled value; a tiny opening's relative noise is no signal). The floor
    // is never looser than the assembly's own displacement scale (the larger deflection
    // or gap): on a stiff assembly deflecting 0.02 mm a gap growing 0.010 → 0.012 mm is a
    // 10 % change, not 4 % of the floor.
    let joint_gap = match (coarse.max_joint_gap(), refined.max_joint_gap()) {
        (Some(gc), Some(gr)) => {
            let deflection =
                |s: &AssemblySolution| s.max_deflection().map_or(0.0, |(_, e)| e.value);
            let displacement = deflection(coarse)
                .max(deflection(refined))
                .max(gc.value)
                .max(gr.value);
            let scale = gc
                .value
                .max(gr.value)
                .max(JOINT_GAP_FLOOR.min(displacement));
            let change = if gr.value == gc.value {
                0.0
            } else {
                (gr.value - gc.value) / scale.max(f64::MIN_POSITIVE)
            };
            if !change.is_finite() || change > policy.deflection_tolerance {
                return AssemblyConvergence::NonConverged {
                    body: None,
                    detail: NonConvergence {
                        quantity: Quantity::JointGap,
                        coarse: gc.value,
                        refined: gr.value,
                        relative_change: change,
                        tolerance: policy.deflection_tolerance,
                        location: gr.location,
                    },
                };
            }
            Some(if gc.value > gr.value { gc } else { gr })
        }
        _ => None,
    };
    let mut governing = 0;
    let mut deflection_body = 0;
    for (b, r) in bodies.iter().enumerate() {
        if r.safety_factor.value < bodies[governing].safety_factor.value {
            governing = b;
        }
        if r.max_deflection.value > bodies[deflection_body].max_deflection.value {
            deflection_body = b;
        }
    }
    let mut flags = (false, false, false);
    for r in &bodies {
        if let Bound::MeshLimitedUpperBound {
            von_mises,
            interlayer,
            deflection,
        } = r.bound
        {
            flags.0 |= von_mises;
            flags.1 |= interlayer;
            flags.2 |= deflection;
        }
    }
    let bound = if flags.0 || flags.1 || flags.2 {
        Bound::MeshLimitedUpperBound {
            von_mises: flags.0,
            interlayer: flags.1,
            deflection: flags.2,
        }
    } else {
        Bound::Settled
    };
    let Some(max_deflection) = bodies.get(deflection_body).map(|r| r.max_deflection) else {
        return AssemblyConvergence::NonConverged {
            body: None,
            detail: NonConvergence {
                quantity: Quantity::MaxDeflection,
                coarse: 0.0,
                refined: 0.0,
                relative_change: f64::INFINITY,
                tolerance: policy.deflection_tolerance,
                location: [0.0; 3],
            },
        };
    };
    AssemblyConvergence::Converged(Box::new(AssemblyReported {
        governing,
        deflection_body,
        max_deflection,
        joint_gap,
        bound,
        bodies,
    }))
}

// ---------------------------------------------------------------------------
// One level
// ---------------------------------------------------------------------------

/// A body's mesh inside the combined model.
struct BodyMesh {
    mesh: TetMesh,
    node_off: usize,
    elem_off: usize,
    levels: Vec<u8>,
    build_axis: Vec3,
}

/// A slave node's partner on the master surface (undeformed pairing).
#[derive(Debug, Clone, Copy)]
struct NodePair {
    slave: u32,
    master: [u32; 6],
    weights: [f64; 6],
    normal: Vec3,
    g0: f64,
    location: Vec3,
}

/// A found interface.
struct Interface {
    a: usize,
    b: usize,
    tied: bool,
    master: Vec<usize>,
    slave: Vec<usize>,
    pairs: Vec<NodePair>,
}

/// A fastener resolved on the mesh.
struct PlacedFastener {
    /// Tie (printed screw) or coupling surfaces (bolt): (slave/head facets, master/thread facets).
    zone_a: Vec<usize>,
    zone_b: Vec<usize>,
    /// Printed screw: elements of the free shank (global) and its length, mm.
    shank: Vec<usize>,
    shank_length: f64,
    /// Thermal pre-strain of the shank (`ΔT`), when preloaded.
    delta_t: Option<f64>,
    note: Option<String>,
}

fn axial(f: &Fastener, p: Vec3) -> (f64, f64, Vec3) {
    let d = sub(p, f.origin);
    let s = dot(d, f.axis);
    let r = sub(d, scale(f.axis, s));
    (s, norm(r), r)
}

/// Quadratic 6-node triangle shape functions at barycentric `l` (corners, then the
/// mid-edge nodes on (0,1), (1,2), (2,0)).
fn tri6_weights(l: [f64; 3]) -> [f64; 6] {
    [
        l[0] * (2.0 * l[0] - 1.0),
        l[1] * (2.0 * l[1] - 1.0),
        l[2] * (2.0 * l[2] - 1.0),
        4.0 * l[0] * l[1],
        4.0 * l[1] * l[2],
        4.0 * l[2] * l[0],
    ]
}

fn facet_tri(nodes: &[Vec3], f: &BoundaryFacet) -> [Vec3; 3] {
    [
        nodes[f.nodes[0] as usize],
        nodes[f.nodes[1] as usize],
        nodes[f.nodes[2] as usize],
    ]
}

fn bbox_of(points: impl Iterator<Item = Vec3>) -> Option<(Vec3, Vec3)> {
    let mut out: Option<(Vec3, Vec3)> = None;
    for p in points {
        out = Some(match out {
            None => (p, p),
            Some((lo, hi)) => (
                [lo[0].min(p[0]), lo[1].min(p[1]), lo[2].min(p[2])],
                [hi[0].max(p[0]), hi[1].max(p[1]), hi[2].max(p[2])],
            ),
        });
    }
    out
}

/// Union-find root.
fn root(parent: &mut [usize], mut x: usize) -> usize {
    while parent[x] != x {
        parent[x] = parent[parent[x]];
        x = parent[x];
    }
    x
}

/// Everything the deck writer and the post-processing share.
struct Model {
    bodies: Vec<BodyMesh>,
    mesh: TetMesh,
    facets: Vec<BoundaryFacet>,
    facet_body: Vec<usize>,
    interfaces: Vec<Interface>,
    fasteners: Vec<PlacedFastener>,
    /// Per fastener: its rank among the bolts (its reference nodes), `None` for a screw.
    bolt_rank: Vec<Option<usize>>,
}

/// Solve the assembly once at mesh size `h`.
#[allow(clippy::too_many_arguments)]
pub(crate) fn solve_assembly_level(
    tools: &Toolchain,
    problem: &AssemblyProblem<'_>,
    h: f64,
    local: &[LocalSize],
    curvature: Option<CurvatureSizing>,
    exclusion_distance: f64,
    limits: &crate::solve::Limits,
    work_dir: &std::path::Path,
    classifier: &mut dyn FacetClassifier,
) -> Result<AssemblySolution, FemError> {
    check_problem(problem)?;
    crate::case::precheck(problem.case)?;
    let mut axes = Vec::with_capacity(problem.bodies.len());
    for b in &problem.bodies {
        axes.push(check_material(b.material, b.print)?);
    }

    // Mesh every body on its own; the cap covers all of them together.
    let t0 = Instant::now();
    let mut bodies: Vec<BodyMesh> = Vec::with_capacity(problem.bodies.len());
    let (mut node_off, mut elem_off) = (0usize, 0usize);
    for (i, b) in problem.bodies.iter().enumerate() {
        let left = limits.element_cap.saturating_sub(elem_off as u64).max(1);
        let opts = MeshOptions {
            size: h,
            local: local.to_vec(),
            curvature,
            element_cap: left,
            timeout: limits.timeout,
        };
        let dir = work_dir.join(format!("body-{i}"));
        std::fs::create_dir_all(&dir)
            .map_err(|e| FemError::io(format!("create {}", dir.display()), e))?;
        let mesh = mesh_geometry(tools, b.geometry, &opts, &dir).map_err(|e| match e {
            FemError::ElementCapExceeded {
                count, estimated, ..
            } => FemError::ElementCapExceeded {
                count: count + elem_off as u64,
                cap: limits.element_cap,
                estimated,
            },
            other => other,
        })?;
        let n = mesh.nodes.len();
        let m = mesh.elements.len();
        bodies.push(BodyMesh {
            mesh,
            node_off,
            elem_off,
            levels: Vec::new(),
            build_axis: axes[i],
        });
        node_off += n;
        elem_off += m;
    }
    let t_mesh = t0.elapsed();

    let t1 = Instant::now();
    // The combined mesh and its boundary facets (global node / element numbers).
    let mut mesh = TetMesh {
        nodes: Vec::with_capacity(node_off),
        elements: Vec::with_capacity(elem_off),
    };
    let mut facets: Vec<BoundaryFacet> = Vec::new();
    let mut facet_body: Vec<usize> = Vec::new();
    for (i, bm) in bodies.iter_mut().enumerate() {
        let off = bm.node_off as u32;
        mesh.nodes.extend_from_slice(&bm.mesh.nodes);
        mesh.elements
            .extend(bm.mesh.elements.iter().map(|el| el.map(|n| n + off)));
        let local_facets = bm.mesh.boundary_facets();
        let tri = |f: &BoundaryFacet| facet_tri(&bm.mesh.nodes, f);
        let boundary = crate::geom::TriangleIndex::new(local_facets.iter().map(tri));
        bm.levels = shell_levels(&bm.mesh, &boundary, problem.bodies[i].print.shell_depth());
        for f in local_facets {
            facets.push(BoundaryFacet {
                element: f.element + bm.elem_off as u32,
                nodes: f.nodes.map(|n| n + off),
                ..f
            });
            facet_body.push(i);
        }
    }
    let resolved = resolve_with(problem.case, &mesh, &facets, classifier, false)?;

    let mut model = Model {
        bodies,
        mesh,
        facets,
        facet_body,
        interfaces: Vec::new(),
        fasteners: Vec::new(),
        bolt_rank: {
            let mut rank = 0;
            problem
                .fasteners
                .iter()
                .map(|f| {
                    matches!(f.kind, FastenerKind::Bolt { .. }).then(|| {
                        rank += 1;
                        rank - 1
                    })
                })
                .collect()
        },
    };
    let in_zone = place_fasteners(problem, &mut model, h)?;
    find_interfaces(problem, &mut model, &in_zone);
    measure_shanks(problem, &mut model, h)?;
    check_held(problem, &model, &resolved.fixed)?;
    // Each region's share of every body (the caller checks it against the body's exact
    // overlap: a member's share the mesh misses is no load / support on it).
    let region_areas: Vec<RegionAreas> = problem
        .case
        .fixtures
        .iter()
        .map(|f| (RegionKind::Fixture, &f.name))
        .chain(
            problem
                .case
                .forces
                .iter()
                .map(|f| (RegionKind::Force, &f.name)),
        )
        .zip(&resolved.selections)
        .map(|((kind, name), sel)| {
            let mut per_body = vec![0.0; model.bodies.len()];
            for &k in sel {
                per_body[model.facet_body[k]] += model.facets[k].area;
            }
            RegionAreas {
                kind,
                name: name.clone(),
                per_body,
            }
        })
        .collect();

    let has_contact = model.interfaces.iter().any(|i| !i.tied);
    let preloaded = problem
        .fasteners
        .iter()
        .zip(&model.fasteners)
        .any(|(f, p)| {
            p.delta_t.is_some()
                || (matches!(f.kind, FastenerKind::Bolt { .. }) && bolt_preload(problem, f) > 0.0)
        });
    if matches!(problem.interface, InterfaceModel::Tied) {
        for (f, p) in problem.fasteners.iter().zip(&mut model.fasteners) {
            if f.preload > 0.0 && p.note.is_none() {
                p.note = Some("tied interfaces: no preload (it changes nothing tied)".into());
            }
        }
    }
    let steps = if preloaded { 2 } else { 1 };
    let deck = write_deck(problem, &model, &resolved, h, has_contact, steps);
    let inp = work_dir.join("job.inp");
    std::fs::write(&inp, deck).map_err(|e| FemError::io(format!("write {}", inp.display()), e))?;
    let t_setup = t1.elapsed();

    let t2 = Instant::now();
    let n_bolts = problem
        .fasteners
        .iter()
        .filter(|f| matches!(f.kind, FastenerKind::Bolt { .. }))
        .count();
    let n_nodes = model.mesh.nodes.len() + 3 * n_bolts;
    let dat = run_ccx(tools, work_dir, limits.timeout).map_err(|e| match e {
        FemError::SolverFailed { detail }
            if has_contact
                && (detail.contains("cutback")
                    || detail.contains("increment size")
                    || detail.contains("divergence")) =>
        {
            FemError::ContactNotConverged { detail }
        }
        other => other,
    })?;
    let results = parse_dat_steps(&dat, n_nodes, model.mesh.elements.len(), steps)?;
    let t_solve = t2.elapsed();

    let t3 = Instant::now();
    let last = &results[steps - 1];
    let first = (steps == 2).then(|| &results[0]);
    let load_disp: Vec<Vec3> = match first {
        Some(f) => last
            .displacement
            .iter()
            .zip(&f.displacement)
            .map(|(a, b)| sub(*a, *b))
            .collect(),
        None => last.displacement.clone(),
    };

    // Per body: the single-part recovery with its EDGE ZONES (see `crate::solve`): the
    // RIMS where a fixture (fixture rim), an interface side or a fastener's thread zone /
    // bearing (joint rim) ENDS — each group's own boundary (a tied thread zone that
    // borders a contact face still has its start edge) — and the body's sharp
    // re-entrant edges.
    let n_bodies = model.bodies.len();
    let mut fixture_groups: Vec<Vec<Vec<usize>>> = vec![Vec::new(); n_bodies];
    let mut joint_groups: Vec<Vec<Vec<usize>>> = vec![Vec::new(); n_bodies];
    let add_group = |groups: &mut Vec<Vec<Vec<usize>>>, facets: &[usize]| {
        let mut per: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
        for &f in facets {
            per.entry(model.facet_body[f]).or_default().push(f);
        }
        for (b, mut fs) in per {
            fs.sort_unstable();
            fs.dedup();
            groups[b].push(fs);
        }
    };
    add_group(&mut fixture_groups, &resolved.fixture_facets);
    for i in &model.interfaces {
        add_group(&mut joint_groups, &i.master);
        add_group(&mut joint_groups, &i.slave);
    }
    for p in &model.fasteners {
        add_group(&mut joint_groups, &p.zone_a);
        add_group(&mut joint_groups, &p.zone_b);
    }
    let mut body_solutions = Vec::with_capacity(n_bodies);
    for (b, bm) in model.bodies.iter().enumerate() {
        let n0 = bm.node_off;
        let n1 = n0 + bm.mesh.nodes.len();
        let e0 = bm.elem_off;
        let e1 = e0 + bm.mesh.elements.len();
        let seg = |[a, c]: [u32; 2]| [model.mesh.nodes[a as usize], model.mesh.nodes[c as usize]];
        let rims = |groups: &[Vec<usize>]| -> Vec<[Vec3; 2]> {
            groups
                .iter()
                .flat_map(|g| fixture_rim_edges(&model.facets, g))
                .map(seg)
                .collect()
        };
        // The body's own sharp re-entrant edges (a dovetail root, a screw head's
        // underside meeting its shank).
        let own = (0..model.facets.len()).filter(|&f| model.facet_body[f] == b);
        let corners: Vec<[Vec3; 2]> = reentrant_edges(&model.mesh.nodes, &model.facets, own)
            .into_iter()
            .map(seg)
            .collect();
        let edges = classify_edge_zone(
            &bm.mesh.nodes,
            &[
                (SingularEdge::FixtureRim, rims(&fixture_groups[b])),
                (SingularEdge::JointRim, rims(&joint_groups[b])),
                (SingularEdge::ReentrantCorner, corners),
            ],
            exclusion_distance,
            crate::solve::corner_zone_depth(problem.bodies[b].print),
        );
        let body = &problem.bodies[b];
        let sol = post_process(
            PostInput {
                mesh: bm.mesh.clone(),
                levels: bm.levels.clone(),
                ip_stress: last.ip_stress[e0..e1].to_vec(),
                displacement: load_disp[n0..n1].to_vec(),
                edges,
                exclusion_distance,
                h,
                fixtures: Vec::new(),
                forces: Vec::new(),
            },
            body.material,
            body.print,
            bm.build_axis,
            t3,
            (t_mesh, t_setup, t_solve),
        )?;
        body_solutions.push(sol);
    }

    let interfaces = model
        .interfaces
        .iter()
        .map(|i| interface_report(problem, &model, i, &results, steps))
        .collect();
    let fasteners: Vec<FastenerReport> = problem
        .fasteners
        .iter()
        .zip(&model.fasteners)
        .enumerate()
        .map(|(k, (f, p))| fastener_report(&model, f, p, k, &results, steps))
        .collect();
    // Under contact every preloaded fastener's preload and force are MEASURED (the
    // placement already refused what it could not preload): a result without them would
    // be a joint analysed without its clamping.
    if matches!(problem.interface, InterfaceModel::Contact { .. }) {
        for (f, r) in problem.fasteners.iter().zip(&fasteners) {
            if f.preload > 0.0 && (r.preload.is_none() || r.force.is_none()) {
                return Err(FemError::PreloadNotApplied {
                    name: f.name.clone(),
                    detail: format!(
                        "its {} was not measured{}; give the load case a smaller mesh size",
                        if r.preload.is_none() {
                            "force after preloading"
                        } else {
                            "force under the load"
                        },
                        r.note.as_ref().map_or(String::new(), |n| format!(" ({n})"))
                    ),
                    mesh_size: h,
                });
            }
        }
    }
    let t_post = t3.elapsed();
    let timings = Timings {
        mesh: t_mesh,
        setup: t_setup,
        solve: t_solve,
        post: t_post,
    };
    for s in &mut body_solutions {
        s.timings = timings;
    }
    Ok(AssemblySolution {
        mesh_size: h,
        nodes: model.mesh.nodes.len(),
        elements: model.mesh.elements.len(),
        bodies: body_solutions,
        interfaces,
        fasteners,
        fixtures: resolved.fixtures,
        forces: resolved.forces,
        region_areas,
        timings,
    })
}

fn check_problem(p: &AssemblyProblem<'_>) -> Result<(), FemError> {
    let n = p.bodies.len();
    if n < 2 {
        return Err(FemError::invalid(format!(
            "an assembly analysis needs at least two bodies, got {n}"
        )));
    }
    if !(p.contact_distance.is_finite() && p.contact_distance > 0.0) {
        return Err(FemError::invalid(format!(
            "the contact distance must be > 0 mm, got {}",
            p.contact_distance
        )));
    }
    if let InterfaceModel::Contact { friction } = p.interface {
        if !(friction.is_finite() && friction >= 0.0) {
            return Err(FemError::invalid(format!(
                "the friction coefficient must be >= 0, got {friction}"
            )));
        }
    }
    for &(a, b) in &p.bonded {
        if a >= n || b >= n || a == b {
            return Err(FemError::invalid(format!(
                "bonded pair ({a}, {b}) is not two bodies"
            )));
        }
    }
    for f in &p.fasteners {
        let (x, y) = match f.kind {
            FastenerKind::PrintedScrew { screw, receiver } => (screw, receiver),
            FastenerKind::Bolt { head, base, .. } => (head, base),
        };
        if x >= n || y >= n || x == y {
            return Err(FemError::invalid(format!(
                "fastener `{}` does not join two bodies",
                f.name
            )));
        }
        let unit = (norm(f.axis) - 1.0).abs() <= 1e-6;
        let finite = f.origin.iter().chain(&f.axis).all(|v| v.is_finite());
        let pos = |v: f64| v.is_finite() && v > 0.0;
        if !(unit
            && finite
            && pos(f.engaged)
            && pos(f.radius)
            && pos(f.tie_tolerance)
            && f.preload.is_finite()
            && f.preload >= 0.0)
        {
            return Err(FemError::invalid(format!(
                "fastener `{}` has a malformed axis / thread zone / preload",
                f.name
            )));
        }
        if let FastenerKind::Bolt {
            stiffness,
            head_radius,
            hole_radius,
            head_offset,
            ..
        } = f.kind
        {
            if !(pos(stiffness)
                && pos(head_radius)
                && hole_radius.is_finite()
                && hole_radius >= 0.0
                && hole_radius < head_radius
                && pos(head_offset))
            {
                return Err(FemError::invalid(format!(
                    "bolt `{}` has a malformed stiffness / head ring",
                    f.name
                )));
            }
        }
    }
    Ok(())
}

/// Resolve every fastener's surfaces; returns per facet whether it lies in a fastener's
/// thread zone (never part of a contact interface).
fn place_fasteners(
    problem: &AssemblyProblem<'_>,
    model: &mut Model,
    h: f64,
) -> Result<Vec<bool>, FemError> {
    let mut in_zone = vec![false; model.facets.len()];
    for f in &problem.fasteners {
        let tol = f.tie_tolerance;
        let mut zone_a = Vec::new();
        let mut zone_b = Vec::new();
        match f.kind {
            FastenerKind::PrintedScrew { screw, receiver } => {
                for (k, fc) in model.facets.iter().enumerate() {
                    let body = model.facet_body[k];
                    if body != screw && body != receiver {
                        continue;
                    }
                    let (s, r, _) = axial(f, fc.centroid);
                    if s >= -tol && s <= f.engaged + tol && r <= f.radius + tol {
                        if body == screw {
                            zone_a.push(k);
                        } else {
                            zone_b.push(k);
                        }
                        in_zone[k] = true;
                    }
                }
                if zone_a.is_empty() || zone_b.is_empty() {
                    return Err(FemError::Fastener {
                        name: f.name.clone(),
                        detail: format!(
                            "its thread zone holds no {} surface (the screw does not sit in \
                             its hole where the connector says)",
                            if zone_a.is_empty() { "screw" } else { "hole" }
                        ),
                    });
                }
            }
            FastenerKind::Bolt {
                head,
                base,
                head_radius,
                hole_radius,
                head_offset,
                ..
            } => {
                let band = (0.25 * h).max(0.3);
                for (k, fc) in model.facets.iter().enumerate() {
                    let body = model.facet_body[k];
                    let (s, r, rv) = axial(f, fc.centroid);
                    if body == head
                        && (s + head_offset).abs() <= band
                        && r >= hole_radius - 0.1
                        && r <= head_radius + 0.1
                        && dot(fc.normal, f.axis) <= -0.9
                    {
                        zone_a.push(k);
                    }
                    let toward_axis = r > 1e-9 && dot(fc.normal, scale(rv, 1.0 / r)) <= -0.5;
                    if body == base
                        && s >= -0.1
                        && s <= f.engaged + 0.1
                        && r <= f.radius
                        && toward_axis
                    {
                        zone_b.push(k);
                        in_zone[k] = true;
                    }
                }
                if zone_a.is_empty() || zone_b.is_empty() {
                    return Err(FemError::Fastener {
                        name: f.name.clone(),
                        detail: format!(
                            "no {} surface found",
                            if zone_a.is_empty() {
                                "head-bearing (the clamped part's face under the head)"
                            } else {
                                "thread engagement (the base part's hole wall)"
                            }
                        ),
                    });
                }
            }
        }
        model.fasteners.push(PlacedFastener {
            zone_a,
            zone_b,
            shank: Vec::new(),
            shank_length: 0.0,
            delta_t: None,
            note: None,
        });
    }
    Ok(in_zone)
}

/// Find the interfaces between every pair of bodies (see the module docs).
fn find_interfaces(problem: &AssemblyProblem<'_>, model: &mut Model, in_zone: &[bool]) {
    let d = problem.contact_distance;
    let nb = model.bodies.len();
    let nodes = &model.mesh.nodes;
    let per_body: Vec<Vec<usize>> = (0..nb)
        .map(|b| {
            (0..model.facets.len())
                .filter(|&k| model.facet_body[k] == b && !in_zone[k])
                .collect()
        })
        .collect();
    let index: Vec<NearestTriangles> = per_body
        .iter()
        .map(|ks| {
            NearestTriangles::new(ks.iter().map(|&k| (k, facet_tri(nodes, &model.facets[k]))))
        })
        .collect();
    let boxes: Vec<Option<(Vec3, Vec3)>> = per_body
        .iter()
        .map(|ks| bbox_of(ks.iter().flat_map(|&k| facet_tri(nodes, &model.facets[k]))))
        .collect();
    let facing = |k: usize, idx: &NearestTriangles| -> bool {
        let f = &model.facets[k];
        idx.nearest(f.centroid, d)
            .is_some_and(|n| dot(f.normal, model.facets[n.id].normal) <= -OPPOSED_COS)
    };
    for a in 0..nb {
        for b in a + 1..nb {
            let (Some(ba), Some(bb)) = (boxes[a], boxes[b]) else {
                continue;
            };
            if (0..3).any(|k| ba.0[k] - d > bb.1[k] || bb.0[k] - d > ba.1[k]) {
                continue;
            }
            let slave: Vec<usize> = per_body[b]
                .iter()
                .copied()
                .filter(|&k| facing(k, &index[a]))
                .collect();
            let master: Vec<usize> = per_body[a]
                .iter()
                .copied()
                .filter(|&k| facing(k, &index[b]))
                .collect();
            if slave.is_empty() || master.is_empty() {
                continue;
            }
            // Pair every slave node with the nearest master point (undeformed).
            let master_idx = NearestTriangles::new(
                master
                    .iter()
                    .map(|&k| (k, facet_tri(nodes, &model.facets[k]))),
            );
            let mut slave_nodes: Vec<u32> =
                slave.iter().flat_map(|&k| model.facets[k].nodes).collect();
            slave_nodes.sort_unstable();
            slave_nodes.dedup();
            let mut pairs = Vec::with_capacity(slave_nodes.len());
            for n in slave_nodes {
                let p = nodes[n as usize];
                let Some(hit) = master_idx.nearest(p, 2.0 * d) else {
                    continue;
                };
                let mf = &model.facets[hit.id];
                let g0 = dot(sub(p, hit.point), mf.normal);
                // Only a node over the master face pairs (one beyond its edge has no
                // partner: CalculiX ties / contacts nothing there either).
                let lateral = norm(sub(sub(p, hit.point), scale(mf.normal, g0)));
                if lateral > 1e-3 + 0.05 * d {
                    continue;
                }
                pairs.push(NodePair {
                    slave: n,
                    master: mf.nodes,
                    weights: tri6_weights(hit.bary),
                    normal: mf.normal,
                    g0,
                    location: p,
                });
            }
            let tied = matches!(problem.interface, InterfaceModel::Tied)
                || problem
                    .bonded
                    .iter()
                    .any(|&(x, y)| (x, y) == (a, b) || (y, x) == (a, b));
            model.interfaces.push(Interface {
                a,
                b,
                tied,
                master,
                slave,
                pairs,
            });
        }
    }
}

/// For each printed screw: its free shank (between the head's bearing face and the hole
/// entry) — where the preload strain goes and where the axial force is measured.
///
/// A screw of which NOTHING at or before the hole entry (outside its thread zone) lies in
/// an interface with another member floats: it clamps nothing, [`FemError::Fastener`]
/// (the case's defect). A screw that does touch a member there but has no FLAT bearing
/// face ahead of the hole entry (a conical / countersunk head, a shoulder or face seated
/// on the receiver AT the hole entry, a headless stud) has no free shank to pre-strain:
/// under contact with a preload target that is [`FemError::PreloadNotApplied`]
/// (INDETERMINATE, never numbers without the clamping), otherwise its force is unmeasured
/// with a note. Under contact a preloaded screw whose free shank the mesh cannot resolve
/// (shorter than half an element, or no element in it) would silently lose its preload:
/// [`FemError::PreloadNotApplied`] (a smaller mesh size fixes it). Under `tied()` no
/// preload is applied by design; the force is then unmeasured with a note.
fn measure_shanks(
    problem: &AssemblyProblem<'_>,
    model: &mut Model,
    h: f64,
) -> Result<(), FemError> {
    let contact = matches!(problem.interface, InterfaceModel::Contact { .. });
    for (k, f) in problem.fasteners.iter().enumerate() {
        let FastenerKind::PrintedScrew { screw, .. } = f.kind else {
            continue;
        };
        // What of the screw at or before the hole entry touches another member (its
        // thread zone is never part of an interface), and of that its flat bearing face:
        // facing along the axis (toward the thread), ahead of the hole entry.
        let mut touches = false;
        let mut head_s: Option<f64> = None;
        for i in &model.interfaces {
            for &fk in i.master.iter().chain(&i.slave) {
                if model.facet_body[fk] != screw {
                    continue;
                }
                let fc = &model.facets[fk];
                let (s, _, _) = axial(f, fc.centroid);
                if s > f.tie_tolerance {
                    // Beyond the hole entry: the shank inside the hole, not the head.
                    continue;
                }
                touches = true;
                if dot(fc.normal, f.axis) >= 0.9 && s < -f.tie_tolerance {
                    head_s = Some(head_s.map_or(s, |m: f64| m.max(s)));
                }
            }
        }
        if !touches {
            return Err(FemError::Fastener {
                name: f.name.clone(),
                detail: "the screw touches no other member: no face of it at or before the \
                         hole entry (its head, shoulder or shank outside the thread zone) lies \
                         within the contact distance of a member, so it clamps nothing — seat \
                         the head on the clamped member"
                    .to_string(),
            });
        }
        let place = &mut model.fasteners[k];
        let Some(s_head) = head_s else {
            let why = "no flat head-bearing face found ahead of the hole entry (the screw \
                       touches a member there, but no face of it facing along its axis bears \
                       on one before the thread: a conical / countersunk head, a shoulder \
                       seated at the hole entry, a headless stud), so there is no free shank \
                       to pre-strain";
            if contact && f.preload > 0.0 {
                return Err(FemError::PreloadNotApplied {
                    name: f.name.clone(),
                    detail: format!(
                        "{why} (no preload) and its force is not measured; a flat head \
                         seated on the clamped member ahead of the hole entry can be \
                         preloaded, or analyse the case with `tied()` (no preload by design)"
                    ),
                    mesh_size: h,
                });
            }
            place.note = Some(format!("{why}: no preload, no force measured"));
            continue;
        };
        let margin = 0.1 * s_head.abs();
        let (lo, hi) = (s_head + margin, -margin);
        let length = hi - lo;
        let bm = &model.bodies[screw];
        let shank: Vec<usize> = (0..bm.mesh.elements.len())
            .filter(|&e| {
                let (s, r, _) = axial(f, bm.mesh.centroid(e));
                s >= lo && s <= hi && r <= f.radius + f.tie_tolerance
            })
            .map(|e| e + bm.elem_off)
            .collect();
        if length < 0.5 * h || shank.is_empty() {
            let why = format!(
                "the free shank ({:.3} mm between the head and the hole) is shorter than \
                 half an element",
                length.max(0.0)
            );
            if contact && f.preload > 0.0 {
                return Err(FemError::PreloadNotApplied {
                    name: f.name.clone(),
                    detail: format!(
                        "{why}, so it cannot be pre-strained (no preload) and its force is \
                         not measured; give the load case a mesh size of at most {:.3} mm \
                         (twice the free shank)",
                        2.0 * length.max(0.0)
                    ),
                    mesh_size: h,
                });
            }
            place.note = Some(format!("{why}: no force measured"));
            continue;
        }
        let volume: f64 = shank
            .iter()
            .map(|&e| model.mesh.corner_volume(e).abs())
            .sum();
        let area = volume / length;
        place.shank = shank;
        place.shank_length = length;
        if contact && f.preload > 0.0 && area > 0.0 {
            // F ≈ k_s k_c / (k_s + k_c) · α ΔT L with the clamped plastic about as stiff as
            // the plastic screw (k_c ≈ k_s, measured on the split-block fixture: 0.71 of
            // the target with k_c = 3 k_s): α ΔT = −2 F / (E A). The force reached is
            // measured and reported either way.
            let e = problem.bodies[screw].material.youngs_modulus;
            let strain = 2.0 * f.preload / (e * area);
            place.delta_t = Some(-strain / PRELOAD_ALPHA);
        } else if contact && f.preload > 0.0 {
            return Err(FemError::PreloadNotApplied {
                name: f.name.clone(),
                detail: "its free shank has no volume on this mesh, so it cannot be \
                         pre-strained (no preload); give the load case a smaller mesh size"
                    .to_string(),
                mesh_size: h,
            });
        }
    }
    Ok(())
}

/// Every group of bodies joined by interfaces / fasteners needs a fixture.
fn check_held(
    problem: &AssemblyProblem<'_>,
    model: &Model,
    fixed: &[bool],
) -> Result<(), FemError> {
    let nb = model.bodies.len();
    let mut parent: Vec<usize> = (0..nb).collect();
    let join = |x: usize, y: usize, parent: &mut Vec<usize>| {
        let (rx, ry) = (root(parent, x), root(parent, y));
        if rx != ry {
            parent[rx.max(ry)] = rx.min(ry);
        }
    };
    for i in &model.interfaces {
        join(i.a, i.b, &mut parent);
    }
    for f in &problem.fasteners {
        let (x, y) = match f.kind {
            FastenerKind::PrintedScrew { screw, receiver } => (screw, receiver),
            FastenerKind::Bolt { head, base, .. } => (head, base),
        };
        join(x, y, &mut parent);
    }
    let mut held = vec![false; nb];
    for (b, bm) in model.bodies.iter().enumerate() {
        let n0 = bm.node_off;
        if fixed[n0..n0 + bm.mesh.nodes.len()].iter().any(|&x| x) {
            let r = root(&mut parent, b);
            held[r] = true;
        }
    }
    for (b, bm) in model.bodies.iter().enumerate() {
        let r = root(&mut parent, b);
        if !held[r] {
            return Err(FemError::Unconstrained {
                component: b,
                elements: bm.mesh.elements.len(),
                location: bm.mesh.nodes.first().copied().unwrap_or([0.0; 3]),
            });
        }
    }
    Ok(())
}

fn surface_lines(out: &mut String, name: &str, model: &Model, facets: &[usize]) {
    let _ = writeln!(out, "*SURFACE, NAME={name}, TYPE=ELEMENT");
    for &k in facets {
        let f = &model.facets[k];
        let face = model.mesh.facet_face_number(f).unwrap_or(1);
        let _ = writeln!(out, "{}, S{face}", f.element + 1);
    }
}

/// Area-weighted mean coupling of `reference` to the mid-edge nodes of `facets`
/// (consistent with a uniform traction), one `*EQUATION` per direction; with
/// `pretension = Some((p, a))` the reference is the mean PLUS `a · u_p` (the bolt's
/// length node `p`, its dof 1, along the unit axis `a`).
fn coupling_lines(
    out: &mut String,
    reference: usize,
    model: &Model,
    facets: &[usize],
    pretension: Option<(usize, Vec3)>,
) {
    let mut w: BTreeMap<u32, f64> = BTreeMap::new();
    for &k in facets {
        let f = &model.facets[k];
        for &n in &f.nodes[3..6] {
            *w.entry(n).or_insert(0.0) += f.area / 3.0;
        }
    }
    let total: f64 = w.values().sum();
    if total <= 0.0 {
        return;
    }
    for dof in 1..=3 {
        let mut terms: Vec<String> = vec![format!("{}, {dof}, 1.0", reference + 1)];
        for (&n, &a) in &w {
            terms.push(format!("{}, {dof}, {}", n + 1, ccx_real(-a / total)));
        }
        if let Some((pn, axis)) = pretension {
            let c = axis[dof - 1];
            if c != 0.0 {
                terms.push(format!("{}, 1, {}", pn + 1, ccx_real(-c)));
            }
        }
        out.push_str("*EQUATION\n");
        let _ = writeln!(out, "{}", terms.len());
        for chunk in terms.chunks(4) {
            let _ = writeln!(out, "{}", chunk.join(", "));
        }
    }
}

fn write_deck(
    problem: &AssemblyProblem<'_>,
    model: &Model,
    resolved: &crate::case::ResolvedCase,
    h: f64,
    has_contact: bool,
    steps: usize,
) -> String {
    let mut s = String::with_capacity(model.mesh.nodes.len() * 64 + model.mesh.elements.len() * 80);
    s.push_str("*HEADING\ndatum-fem assembly\n*NODE, NSET=NALL\n");
    let num = |v: f64| ccx_real(v);
    for (i, p) in model.mesh.nodes.iter().enumerate() {
        let _ = writeln!(s, "{}, {}, {}, {}", i + 1, num(p[0]), num(p[1]), num(p[2]));
    }
    // Bolt nodes, 3 per bolt after the mesh nodes: the head reference A (the mean of
    // the bearing ring), the thread end M (the mean of the thread engagement PLUS the
    // length node's travel along the axis) and the length node P (its dof 1: how far the
    // bolt was pulled in). Step 1 loads P with the preload — the bolt's tension is then
    // exactly the preload, whatever the joint's stiffness —, step 2 freezes P
    // (`*BOUNDARY, FIXED`), so the bolt acts as its spring from the preloaded state on.
    let n_mesh = model.mesh.nodes.len();
    let mut bolt_refs: Vec<(usize, usize, usize, usize)> = Vec::new(); // (fastener, A, M, P)
    for (k, f) in problem.fasteners.iter().enumerate() {
        if let FastenerKind::Bolt { head_offset, .. } = f.kind {
            let r = n_mesh + 3 * bolt_refs.len();
            let ph = add(f.origin, scale(f.axis, -head_offset));
            let pt = add(f.origin, scale(f.axis, 0.5 * f.engaged));
            for (id, p) in [(r, ph), (r + 1, pt), (r + 2, pt)] {
                let _ = writeln!(s, "{}, {}, {}, {}", id + 1, num(p[0]), num(p[1]), num(p[2]));
            }
            bolt_refs.push((k, r, r + 1, r + 2));
        }
    }
    // Elements: per body, per shell level, preload shank separately.
    let mut shank_of: BTreeMap<usize, usize> = BTreeMap::new(); // element → fastener
    for (k, p) in model.fasteners.iter().enumerate() {
        if p.delta_t.is_some() {
            for &e in &p.shank {
                shank_of.insert(e, k);
            }
        }
    }
    let mut sets: Vec<(String, usize, u8, bool)> = Vec::new(); // (name, body, level, preload)
    for (b, bm) in model.bodies.iter().enumerate() {
        let mut groups: BTreeMap<(u8, bool), Vec<usize>> = BTreeMap::new();
        for (e, &lv) in bm.levels.iter().enumerate() {
            let g = e + bm.elem_off;
            groups
                .entry((lv, shank_of.contains_key(&g)))
                .or_default()
                .push(g);
        }
        for ((lv, pre), ids) in groups {
            let name = format!("B{b}L{lv}{}", if pre { "P" } else { "" });
            let _ = writeln!(s, "*ELEMENT, TYPE=C3D10, ELSET={name}");
            for g in ids {
                let _ = write!(s, "{}", g + 1);
                for &n in &model.mesh.elements[g] {
                    let _ = write!(s, ", {}", n + 1);
                }
                s.push('\n');
            }
            sets.push((name, b, lv, pre));
        }
    }
    s.push_str("*ELSET, ELSET=EALL\n");
    for chunk in sets.chunks(8) {
        let names: Vec<&str> = chunk.iter().map(|x| x.0.as_str()).collect();
        let _ = writeln!(s, "{}", names.join(", "));
    }
    for (name, b, lv, pre) in &sets {
        let body = &problem.bodies[*b];
        let e = body.material.youngs_modulus * body.print.stiffness_ratio(level_fraction(*lv));
        let _ = writeln!(s, "*MATERIAL, NAME=M{name}");
        let _ = writeln!(
            s,
            "*ELASTIC\n{}, {}",
            num(e),
            num(body.material.poisson_ratio)
        );
        if *pre {
            let _ = writeln!(s, "*EXPANSION\n{}", num(PRELOAD_ALPHA));
        }
        let _ = writeln!(s, "*SOLID SECTION, ELSET={name}, MATERIAL=M{name}");
    }
    // Bolts: an axial spring between the two reference nodes.
    let n_el = model.mesh.elements.len();
    for (j, &(k, ra, rm, _)) in bolt_refs.iter().enumerate() {
        if let FastenerKind::Bolt { stiffness, .. } = problem.fasteners[k].kind {
            let _ = writeln!(s, "*ELEMENT, TYPE=SPRINGA, ELSET=BOLT{j}");
            let _ = writeln!(s, "{}, {}, {}", n_el + j + 1, ra + 1, rm + 1);
            let _ = writeln!(s, "*SPRING, ELSET=BOLT{j}\n\n{}", num(stiffness));
        }
    }
    // Supports.
    s.push_str("*NSET, NSET=NFIXED\n");
    let fixed: Vec<usize> = (0..resolved.fixed.len())
        .filter(|&n| resolved.fixed[n])
        .collect();
    for chunk in fixed.chunks(8) {
        let line: Vec<String> = chunk.iter().map(|n| (n + 1).to_string()).collect();
        let _ = writeln!(s, "{}", line.join(", "));
    }
    s.push_str("*BOUNDARY\nNFIXED, 1, 3\n");
    // A bolt without a preload step: its length node is held from the start.
    for &(k, _, _, rp) in &bolt_refs {
        if steps == 1 || bolt_preload(problem, &problem.fasteners[k]) <= 0.0 {
            let _ = writeln!(s, "{}, 1, 1", rp + 1);
        }
    }
    // Interfaces.
    for (k, i) in model.interfaces.iter().enumerate() {
        surface_lines(&mut s, &format!("IS{k}"), model, &i.slave);
        surface_lines(&mut s, &format!("IM{k}"), model, &i.master);
        if i.tied {
            let _ = writeln!(
                s,
                "*TIE, NAME=TI{k}, POSITION TOLERANCE={}, ADJUST=NO\nIS{k}, IM{k}",
                num(2.0 * problem.contact_distance)
            );
        } else {
            let e_min = problem.bodies[i.a]
                .material
                .youngs_modulus
                .min(problem.bodies[i.b].material.youngs_modulus);
            let k_pen = PENALTY_FACTOR * e_min / h;
            let mu = match problem.interface {
                InterfaceModel::Contact { friction } => friction,
                InterfaceModel::Tied => 0.0,
            };
            let _ = writeln!(
                s,
                "*SURFACE INTERACTION, NAME=SI{k}\n*SURFACE BEHAVIOR, PRESSURE-OVERCLOSURE=LINEAR\n{}, 0.0",
                num(k_pen)
            );
            if mu > 0.0 {
                let _ = writeln!(
                    s,
                    "*FRICTION\n{}, {}",
                    num(mu),
                    num(STICK_SLOPE_FRACTION * k_pen)
                );
            }
            let _ = writeln!(
                s,
                "*CONTACT PAIR, INTERACTION=SI{k}, TYPE=SURFACE TO SURFACE\nIS{k}, IM{k}"
            );
        }
    }
    // Fasteners.
    let mut bolt_no = 0usize;
    for (k, (f, p)) in problem.fasteners.iter().zip(&model.fasteners).enumerate() {
        match f.kind {
            FastenerKind::PrintedScrew { .. } => {
                surface_lines(&mut s, &format!("FS{k}"), model, &p.zone_a);
                surface_lines(&mut s, &format!("FH{k}"), model, &p.zone_b);
                let _ = writeln!(
                    s,
                    "*TIE, NAME=TF{k}, POSITION TOLERANCE={}, ADJUST=NO\nFS{k}, FH{k}",
                    num(f.tie_tolerance)
                );
            }
            FastenerKind::Bolt { .. } => {
                let (_, ra, rm, rp) = bolt_refs[bolt_no];
                bolt_no += 1;
                coupling_lines(&mut s, ra, model, &p.zone_a, None);
                coupling_lines(&mut s, rm, model, &p.zone_b, Some((rp, f.axis)));
            }
        }
    }
    let thermal = model.fasteners.iter().any(|p| p.delta_t.is_some());
    if thermal {
        s.push_str("*INITIAL CONDITIONS, TYPE=TEMPERATURE\nNALL, 0.0\n");
    }
    let step_head = |s: &mut String| {
        if has_contact {
            let _ = writeln!(
                s,
                "*STEP, INC={MAX_INCREMENTS}\n*STATIC\n1.0, 1.0, 1e-5, 1.0"
            );
        } else {
            s.push_str("*STEP\n*STATIC\n");
        }
    };
    let prints = |s: &mut String, contact: bool| {
        s.push_str("*NODE PRINT, NSET=NALL, FREQUENCY=100000\nU\n");
        s.push_str("*EL PRINT, ELSET=EALL, FREQUENCY=100000\nS\n");
        if contact {
            s.push_str("*CONTACT PRINT, FREQUENCY=100000\nCSTR\n");
        }
    };
    // The shank temperatures (every other node at 0): written in EVERY step, CalculiX
    // wants a step's final temperatures.
    let mut temperatures = String::new();
    if thermal {
        temperatures.push_str(
            "*TEMPERATURE
NALL, 0.0
",
        );
        for p in &model.fasteners {
            let Some(dt) = p.delta_t else { continue };
            let mut ns: Vec<u32> = p
                .shank
                .iter()
                .flat_map(|&e| model.mesh.elements[e])
                .collect();
            ns.sort_unstable();
            ns.dedup();
            for n in ns {
                let _ = writeln!(temperatures, "{}, {}", n + 1, num(dt));
            }
        }
    }
    if steps == 2 {
        // Step 1: the preload.
        step_head(&mut s);
        s.push_str(&temperatures);
        let bolt_loads: Vec<String> = bolt_refs
            .iter()
            .map(|&(k, _, _, rp)| (bolt_preload(problem, &problem.fasteners[k]), rp))
            .filter(|&(f0, _)| f0 > 0.0)
            .map(|(f0, rp)| format!("{}, 1, {}", rp + 1, num(f0)))
            .collect();
        if !bolt_loads.is_empty() {
            s.push_str("*CLOAD\n");
            for l in bolt_loads {
                let _ = writeln!(s, "{l}");
            }
        }
        prints(&mut s, false);
        s.push_str("*END STEP\n");
    }
    // The (last) load step.
    step_head(&mut s);
    s.push_str(&temperatures);
    let frozen: Vec<usize> = bolt_refs
        .iter()
        .filter(|&&(k, _, _, _)| steps == 2 && bolt_preload(problem, &problem.fasteners[k]) > 0.0)
        .map(|&(_, _, _, rp)| rp)
        .collect();
    if !frozen.is_empty() {
        s.push_str("*BOUNDARY, FIXED\n");
        for rp in &frozen {
            let _ = writeln!(s, "{}, 1, 1", rp + 1);
        }
    }
    if !resolved.nodal_forces.is_empty() || !frozen.is_empty() {
        // `OP=NEW`: the length nodes' preload loads end (they are held now).
        s.push_str(if frozen.is_empty() {
            "*CLOAD\n"
        } else {
            "*CLOAD, OP=NEW\n"
        });
        for (n, f) in &resolved.nodal_forces {
            for (k, v) in f.iter().enumerate() {
                if *v != 0.0 {
                    let _ = writeln!(s, "{}, {}, {}", n + 1, k + 1, num(*v));
                }
            }
        }
    }
    prints(&mut s, has_contact);
    s.push_str("*END STEP\n");
    s
}

fn interface_report(
    problem: &AssemblyProblem<'_>,
    model: &Model,
    i: &Interface,
    results: &[StepResults],
    steps: usize,
) -> InterfaceReport {
    let last = &results[steps - 1].displacement;
    let first = (steps == 2).then(|| &results[0].displacement);
    let closed = CLOSED_GAP.min(problem.contact_distance / 3.0);
    let rel = |u: &[Vec3], p: &NodePair| -> Vec3 {
        let mut um = [0.0; 3];
        for (n, w) in p.master.iter().zip(p.weights) {
            um = add(um, scale(u[*n as usize], w));
        }
        sub(u[p.slave as usize], um)
    };
    let mut max_gap = Extremum {
        value: 0.0,
        location: [0.0; 3],
        zone: None,
    };
    let mut max_slip: f64 = 0.0;
    for p in &i.pairs {
        let d = rel(last, p);
        // The gap grows when the slave moves along the master's outward normal.
        let opening = dot(d, p.normal);
        if p.g0 <= closed && opening > max_gap.value {
            max_gap = Extremum {
                value: opening,
                location: p.location,
                zone: None,
            };
        }
        let d_load = match first {
            Some(u1) => sub(d, rel(u1, p)),
            None => d,
        };
        let tangential = sub(d_load, scale(p.normal, dot(d_load, p.normal)));
        max_slip = max_slip.max(norm(tangential));
    }
    let slave_faces: Vec<(u32, u8)> = i
        .slave
        .iter()
        .filter_map(|&k| {
            let f = &model.facets[k];
            Some((f.element + 1, model.mesh.facet_face_number(f)?))
        })
        .collect();
    let mut sorted = slave_faces.clone();
    sorted.sort_unstable();
    let max_pressure = if i.tied {
        0.0
    } else {
        results[steps - 1]
            .contact
            .iter()
            .filter(|(e, f, _)| sorted.binary_search(&(*e, *f)).is_ok())
            .map(|&(_, _, p)| p)
            .fold(0.0, f64::max)
    };
    let area: f64 = i.slave.iter().map(|&k| model.facets[k].area).sum();
    let mut closed_nodes: Vec<u32> = i
        .pairs
        .iter()
        .filter(|p| p.g0 <= closed)
        .map(|p| p.slave)
        .collect();
    let closed_points = closed_nodes.len();
    closed_nodes.sort_unstable();
    let closed_area: f64 = i
        .slave
        .iter()
        .filter(|&&k| {
            model.facets[k].nodes[..3]
                .iter()
                .all(|n| closed_nodes.binary_search(n).is_ok())
        })
        .map(|&k| model.facets[k].area)
        .sum();
    InterfaceReport {
        a: i.a,
        b: i.b,
        tied: i.tied,
        area,
        closed_area,
        closed_points,
        max_gap,
        max_slip,
        max_pressure,
    }
}

/// A bolt's head reference point A and thread reference point M, as written into the
/// deck.
fn bolt_points(f: &Fastener) -> Option<(Vec3, Vec3)> {
    let FastenerKind::Bolt { head_offset, .. } = f.kind else {
        return None;
    };
    Some((
        add(f.origin, scale(f.axis, -head_offset)),
        add(f.origin, scale(f.axis, 0.5 * f.engaged)),
    ))
}

/// The preload force pair a bolt gets: its preload under contact, none when tied.
fn bolt_preload(problem: &AssemblyProblem<'_>, f: &Fastener) -> f64 {
    match problem.interface {
        InterfaceModel::Contact { .. } => f.preload,
        InterfaceModel::Tied => 0.0,
    }
}

fn fastener_report(
    model: &Model,
    f: &Fastener,
    p: &PlacedFastener,
    k: usize,
    results: &[StepResults],
    steps: usize,
) -> FastenerReport {
    let force = |r: &StepResults| fastener_force(model, f, p, k, r);
    FastenerReport {
        name: f.name.clone(),
        preload_target: f.preload,
        preload: if steps == 2 { force(&results[0]) } else { None },
        force: force(&results[steps - 1]),
        note: p.note.clone(),
    }
}

/// The axial force of fastener `k` in result `r` (tension positive), N.
fn fastener_force(
    model: &Model,
    f: &Fastener,
    p: &PlacedFastener,
    k: usize,
    r: &StepResults,
) -> Option<f64> {
    match f.kind {
        FastenerKind::PrintedScrew { .. } => {
            if p.shank.is_empty() || p.shank_length <= 0.0 {
                return None;
            }
            let mut sum = 0.0;
            for &e in &p.shank {
                let ips = r.ip_stress.get(e)?;
                let mean: f64 = ips
                    .iter()
                    .map(|s| dot(crate::solve::traction(s, f.axis), f.axis))
                    .sum::<f64>()
                    / 4.0;
                sum += mean * model.mesh.corner_volume(e).abs();
            }
            Some(sum / p.shank_length)
        }
        FastenerKind::Bolt { stiffness, .. } => {
            let n_mesh = model.mesh.nodes.len();
            let rank = *model.bolt_rank.get(k)?.as_ref()?;
            let (ra, rm) = (n_mesh + 3 * rank, n_mesh + 3 * rank + 1);
            let (ua, um) = (*r.displacement.get(ra)?, *r.displacement.get(rm)?);
            let (xa, xm) = bolt_points(f)?;
            // The spring's change of LENGTH (CalculiX's SPRINGA force in a nonlinear
            // step: a rotation of the joint does not stretch it), the unloaded model's
            // length the zero.
            let l0 = norm(sub(xm, xa));
            let l = norm(sub(add(xm, um), add(xa, ua)));
            Some(stiffness * (l - l0))
        }
    }
}

// ---------------------------------------------------------------------------
// The analysis: both levels, the gate, the cache
// ---------------------------------------------------------------------------

impl Engine {
    /// Analyse an assembly ([`AssemblyProblem`]) at `settings.mesh_size` and the refined
    /// size, apply the per-body convergence gate and the joint gap's, and cache the
    /// result like [`Engine::analyze_with`] (the key covers every body's geometry,
    /// material and print model, the interface model, the bonds, the fasteners and the
    /// contact distance).
    pub fn analyze_assembly_with(
        &self,
        problem: &AssemblyProblem<'_>,
        settings: &Settings,
        classifier: &mut dyn FacetClassifier,
    ) -> Result<AssemblyAnalysis, FemError> {
        crate::analysis::check_settings(settings)?;
        check_problem(problem)?;
        let key = self
            .cache
            .as_ref()
            .map(|_| crate::cache::assembly_cache_key(problem, settings, &self.tools));
        if let (Some(cache), Some(key)) = (&self.cache, &key) {
            if let Some(hit) = cache.load_assembly(key) {
                let has_field = hit.refined.bodies.iter().all(Solution::has_field);
                if !self.cache_fields || has_field {
                    return Ok(hit);
                }
            }
        }
        let start = Instant::now();
        let scratch = self.scratch()?;
        let h = settings.mesh_size;
        let excl = settings.exclusion.distance(h);
        let r = settings.convergence.refinement;
        let mut levels = Vec::with_capacity(2);
        for (name, hh, factor) in [("h0", h, 1.0), ("h1", h * r, r)] {
            let dir = scratch.path().join(name);
            std::fs::create_dir_all(&dir)
                .map_err(|e| FemError::io(format!("create {}", dir.display()), e))?;
            let local: Vec<LocalSize> = settings
                .local_sizes
                .iter()
                .map(|l| LocalSize {
                    size: l.size * factor,
                    ..*l
                })
                .collect();
            levels.push(solve_assembly_level(
                &self.tools,
                problem,
                hh,
                &local,
                settings.curvature.at(hh, factor),
                excl,
                &settings.limits,
                &dir,
                classifier,
            )?);
        }
        let mut levels = levels.into_iter();
        let (Some(coarse), Some(refined)) = (levels.next(), levels.next()) else {
            return Err(FemError::invalid("internal: an assembly level is missing"));
        };
        let materials: Vec<&Material> = problem.bodies.iter().map(|b| b.material).collect();
        let convergence =
            assembly_convergence(&coarse, &refined, &settings.convergence, &materials);
        let mut analysis = AssemblyAnalysis {
            case: problem.case.name.clone(),
            bodies: problem.bodies.iter().map(|b| b.name.to_string()).collect(),
            convergence,
            coarse,
            refined,
            gmsh_version: self.tools.gmsh.version.clone(),
            ccx_version: self.tools.ccx.version.clone(),
            elapsed: start.elapsed(),
            from_cache: false,
            cache_warning: None,
        };
        if let (Some(cache), Some(key)) = (&self.cache, &key) {
            if let Err(e) = cache.store_assembly(key, &analysis.compact(self.cache_fields)) {
                analysis.cache_warning = Some(e.to_string());
            }
        }
        Ok(analysis)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quadratic_triangle_weights_partition_unity() {
        for l in [[1.0, 0.0, 0.0], [0.2, 0.3, 0.5], [1.0 / 3.0; 3]] {
            let w = tri6_weights(l);
            assert!((w.iter().sum::<f64>() - 1.0).abs() < 1e-12);
        }
        // At a corner only that corner node counts; at an edge midpoint only its mid node.
        assert_eq!(tri6_weights([0.0, 1.0, 0.0])[1], 1.0);
        let w = tri6_weights([0.5, 0.5, 0.0]);
        assert!((w[3] - 1.0).abs() < 1e-12 && w[0].abs() < 1e-12);
    }
}
