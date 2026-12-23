//! One solve at one mesh size: mesh → shell fractions → load resolution →
//! FieldCraft equilibrium → stress recovery → extrema and safety factor.
//!
//! ## Stress recovery
//!
//! FieldCraft evaluates the stress tensor at the four integration points of each
//! C3D10. Within an element the four values define a linear field exactly;
//! it is extrapolated to the corners (`c_i = (f_i − b·Σf) / (a − b)` with the
//! 4-point rule's barycentric coordinates `a = 0.5854…`, `b = 0.1382…`;
//! mid-edge nodes take the edge mean). The nodal material stress is the
//! stiffness-weighted mean of the sharing elements' material stresses
//! `σ*_e = σ_e · E / E_e` (see [`crate::material`]), i.e. `Σ σ_e / Σ (E_e /
//! E)`: at a shell/infill interface the load-carrying material dominates, so
//! a coarse element mostly made of soft infill cannot inflate the wall
//! stress. Extrapolation recovers surface peaks (bending) that the interior
//! integration points underestimate.
//!
//! ## Strength checks (three modes)
//!
//! * **In-plane** ([`StressDirection::InPlane`]): von Mises of the material
//!   stress against the XY tensile strength.
//! * **Interlayer**: the traction on the layer plane (normal = build axis)
//!   splits into the normal stress `σn` and the in-plane shear `τ`; the
//!   interlayer equivalent stress `√(max(σn, 0)² + 3·τ²)` (von Mises form of
//!   the interface traction) is checked against the Z tensile strength. It is
//!   reported as [`StressDirection::LayerNormal`] when the tension term
//!   dominates (`σn² ≥ 3τ²`), else [`StressDirection::LayerShear`]. With no
//!   cited interlayer shear strength available for the generic FDM
//!   materials, the shear allowable is the von Mises one, `S_z / √3`.
//!
//! ## Edge zones (singular-edge candidates)
//!
//! Some edges can be stress singularities of the MODEL: the FE stress there
//! may grow without bound as the mesh is refined, so its value at any mesh
//! would be an artefact of the mesh size. Three kinds of candidate edge are
//! recognised ([`SingularEdge`]):
//!
//! * **fixture rims** — where an idealized all-DOF fixture ends on free surface;
//! * **joint rims** (assemblies) — where a contact / tied interface face or a
//!   fastener's tied thread zone / head bearing ends (the start of a thread's
//!   tie, a contact pair's boundary, a screw head's bearing edge);
//! * **sharp re-entrant edges** — concave boundary edges whose outward facet
//!   normals turn by more than [`REENTRANT_TURN_DEG`] (interior angle above
//!   240°: an unfilleted step, a dovetail root). A meshed fillet turns by at
//!   most about 45° between two facets (its arc is at most 90° and a facet's
//!   normal is its chord's), so a fillet is never taken for a sharp edge, at
//!   any mesh level: its finite concentration is judged like any stress.
//!
//! The candidate edges of a kind fall into EDGE GROUPS: edges that touch or lie
//! within one exclusion distance of each other are one group — a fixture's rim,
//! one side of a joint face, the start ring of a screw's tied thread zone, one
//! re-entrant corner (with every concave edge it runs into). Nodes within the
//! exclusion distance ([`FixtureExclusion`], default one BASE mesh size `h` at
//! both levels) of a group's edges form that group's EDGE ZONE (a node within
//! reach of several groups of a kind belongs to the nearest edge's). The
//! convergence gate judges only the stresses outside every zone
//! ([`Solution::max_von_mises`], [`Solution::max_interlayer`]). Each zone's own
//! maxima, lowest safety factor and hot-spot stress are kept PER GROUP
//! ([`Solution::edge_zones`], each with its [`EdgeZone::trace`] — where its edges
//! lie, so that the two levels' groups can be matched): whether a zone's peak is
//! a singularity (it GROWS under refinement — then it never governs the safety
//! factor) or a finite stress that merely lies next to the edge (a cantilever's
//! root bending stress at its clamp — then it counts) is decided per group by
//! comparing both levels ([`crate::analysis`]), so a singular clamp edge never
//! decides about a stress next to another fixture or corner. The clamp face
//! interior is evaluated like any other surface. Deflection is never excluded.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::time::{Duration, Instant};

use rayon::prelude::*;

use crate::case::{resolve, FacetClassifier, FixtureReport, ForceReport, LoadCase};
use crate::error::FemError;
use crate::geom::{dot, norm, sub, SegmentIndex, TriangleIndex, Vec3};
use crate::material::{
    check as check_material, level_fraction, sub_tet_centroids, Material, PrintModel, Zone,
    SHELL_SAMPLES,
};
use crate::mesh::{
    mesh_geometry, BoundaryFacet, CurvatureSizing, Geometry, LocalSize, MeshOptions, TetMesh,
};
use crate::tools::Toolchain;

/// Default cap on tetrahedra per mesh (A4; the plan's estimated value).
pub const DEFAULT_ELEMENT_CAP: u64 = 1_000_000;

/// Default deadline for a mesh or structural solve.
pub const DEFAULT_TIMEOUT: Duration = Duration::from_secs(600);

/// Barycentric coordinates of the C3D10 4-point integration rule: point `i`
/// has weight `A` on corner `i` and `B` on the other three (CalculiX
/// `gauss3d5` ordering: point `i` is nearest corner `i`).
const IP_A: f64 = 0.585_410_196_624_968_5;
const IP_B: f64 = 0.138_196_601_125_010_5;

/// Resource bounds applied to every mesh and equilibrium solve.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Limits {
    /// Maximum tetrahedra per mesh ([`DEFAULT_ELEMENT_CAP`]).
    pub element_cap: u64,
    /// Wall-clock limit per subprocess ([`DEFAULT_TIMEOUT`]).
    pub timeout: Duration,
}

impl Default for Limits {
    fn default() -> Limits {
        Limits {
            element_cap: DEFAULT_ELEMENT_CAP,
            timeout: DEFAULT_TIMEOUT,
        }
    }
}

/// A concave boundary edge is a sharp RE-ENTRANT edge (a stress singularity,
/// [`SingularEdge::ReentrantCorner`]) when the outward normals of its two facets
/// turn by more than this, degrees (interior angle above 180° + this). Part of
/// the cache key.
pub const REENTRANT_TURN_DEG: f64 = 60.0;

/// The kind of candidate singular edge a node lies next to (see the module
/// docs). A node near several kinds belongs to the first in this order.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum SingularEdge {
    /// Where a fixture ends: the edge of an idealized clamp.
    FixtureRim,
    /// Where an assembly's interface face or a fastener's tied thread zone /
    /// head bearing ends.
    JointRim,
    /// A sharp re-entrant (concave) edge of the geometry.
    ReentrantCorner,
}

/// One edge group's zone on one level (see the module docs): where its edges lie,
/// its maxima, its lowest safety factor and its hot-spot stress.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct EdgeZone {
    /// The kind of edge.
    pub edge: SingularEdge,
    /// Where the group's edges lie: points along them, one per cubic cell of half
    /// the exclusion distance, in cell order (the first point — the lowest cell —
    /// is the zones' sort key after the kind). The two levels' zones of one edge
    /// are matched by these points ([`crate::analysis`]); a zone without them is
    /// never matched (its peak counts).
    pub trace: Vec<Vec3>,
    /// Nodes in this zone.
    pub nodes: usize,
    /// Max von Mises stress in the zone, MPa.
    pub max_von_mises: Extremum,
    /// Max interlayer equivalent stress in the zone.
    pub max_interlayer: LayerPeak,
    /// The lowest safety factor in the zone, with its stress, mode and location.
    pub safety_factor: SafetyFactor,
    /// The HOT-SPOT von Mises stress at the edge: the field outside the zone
    /// extrapolated linearly back to the edge (see [`hot_spot`]) from the bands
    /// round THIS group's edges (a band node belongs to its nearest edge); what
    /// stands in for the zone when its own peak is singular. `None`: no node in
    /// the first band outside the zone.
    pub hot_spot_von_mises: Option<Extremum>,
    /// The hot-spot interlayer equivalent stress (its normal / shear scaled
    /// alike).
    pub hot_spot_interlayer: Option<LayerPeak>,
}

/// The hot-spot (structural) stress at an edge, as in the IIW structural
/// hot-spot method: the stress field just outside the edge zone, linearly
/// extrapolated back to the edge from two reference points — the peak `s1` at
/// distance `r1` in the first band outside the zone (`(d, 2d]`) and the peak
/// `s2` at `r2` in the second (`(2d, 3d]`): `s1 + (s1 − s2) · r1 / (r2 − r1)`
/// (the spacing taken as at least `d / 2`), never below `s1`. It keeps the
/// nominal stress gradient toward the edge (a cantilever's root bending stress)
/// and drops only the singular rise inside the zone. Without a second-band
/// value it is `s1`.
pub fn hot_spot(s1: f64, r1: f64, second: Option<(f64, f64)>, d: f64) -> f64 {
    match second {
        Some((s2, r2)) if s1 > s2 => {
            let spacing = (r2 - r1).max(0.5 * d).max(f64::MIN_POSITIVE);
            s1 + (s1 - s2) * r1.max(0.0) / spacing
        }
        _ => s1,
    }
}

/// Which nodes next to a candidate singular edge (a fixture / joint rim or a
/// sharp re-entrant edge) form its edge zone (see the module docs).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum FixtureExclusion {
    /// Nodes within one (base) mesh size of the edge. The default: the same
    /// zone at every refinement level of an analysis.
    MeshSize,
    /// Nodes within this distance (mm) of the edge.
    Distance(f64),
    /// No edge zones (every stress judged as it is).
    Off,
}

impl FixtureExclusion {
    /// The exclusion distance for a base mesh size `h`, mm.
    pub fn distance(self, h: f64) -> f64 {
        match self {
            FixtureExclusion::MeshSize => h,
            FixtureExclusion::Distance(d) => d,
            FixtureExclusion::Off => 0.0,
        }
    }
}

/// The physical problem: what is analysed.
#[derive(Debug, Clone, Copy)]
pub struct Problem<'a> {
    /// The part geometry (mm).
    pub geometry: &'a Geometry,
    /// Fixtures and forces.
    pub case: &'a LoadCase,
    /// Solid material.
    pub material: &'a Material,
    /// Print settings driving the zone model.
    pub print: &'a PrintModel,
}

/// A stress or deflection extremum.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Extremum {
    /// The value (MPa for stress, mm for deflection).
    pub value: f64,
    /// Where (undeformed node position), mm.
    pub location: Vec3,
    /// Zone label at that node (`None` for deflection).
    pub zone: Option<Zone>,
}

/// The peak interlayer equivalent stress and its traction components.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct LayerPeak {
    /// `√(max(σn, 0)² + 3·τ²)`, MPa (checked against the Z strength).
    pub value: f64,
    /// Normal stress on the layer plane `σn` there, MPa (signed).
    pub normal: f64,
    /// Shear stress on the layer plane `τ` there, MPa.
    pub shear: f64,
    /// Where, mm.
    pub location: Vec3,
    /// Zone label at that node.
    pub zone: Zone,
}

impl LayerPeak {
    /// [`StressDirection::LayerNormal`] when the tension term dominates
    /// (`max(σn, 0)² ≥ 3τ²`), else [`StressDirection::LayerShear`].
    pub fn mode(&self) -> StressDirection {
        let t = self.normal.max(0.0);
        if t * t >= 3.0 * self.shear * self.shear {
            StressDirection::LayerNormal
        } else {
            StressDirection::LayerShear
        }
    }
}

/// Which strength check governs a safety factor.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum StressDirection {
    /// von Mises stress against the in-plane (XY) tensile strength.
    InPlane,
    /// Interlayer criterion, tension across the layers dominating, against
    /// the Z strength.
    LayerNormal,
    /// Interlayer criterion, shear along the layer plane dominating, against
    /// the Z strength.
    LayerShear,
}

/// The governing (minimum) safety factor.
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SafetyFactor {
    /// `strength / stress`, dimensionless.
    pub value: f64,
    /// Where it occurs, mm.
    pub location: Vec3,
    /// Zone label at that node (shell when the mean shell fraction of the
    /// elements sharing it is ≥ 1/2).
    pub zone: Zone,
    /// The governing mode (xy / layer-normal / layer-shear).
    pub direction: StressDirection,
    /// The stress used (von Mises or interlayer equivalent), MPa.
    pub stress: f64,
    /// The strength used (XY or Z tensile strength), MPa.
    pub strength: f64,
}

// gstack-shortcut(dec-1f1d6b27): no enforced budgets, upgrade when measured timings exceed the aims
/// Wall-clock timings of one solve (measured and reported only; no budget
/// is enforced besides the per-subprocess timeout).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Timings {
    /// gmsh run + parse.
    pub mesh: Duration,
    /// Zone assignment and load resolution.
    pub setup: Duration,
    /// FieldCraft model construction, equilibrium and field extraction.
    pub solve: Duration,
    /// Stress recovery and extrema.
    pub post: Duration,
}

impl Timings {
    /// Sum of all stages.
    pub fn total(&self) -> Duration {
        self.mesh + self.setup + self.solve + self.post
    }
}

/// Nodal / element fields of one solve (for VTU export and probing).
#[derive(Debug, Clone, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Field {
    /// The mesh (Tet10, CalculiX / VTK node order).
    pub mesh: TetMesh,
    /// Shell volume fraction per element, in `1 / SHELL_SAMPLES` steps
    /// ([`crate::material::level_fraction`]).
    pub shell_level: Vec<u8>,
    /// Zone label per element ([`Zone::of_level`]).
    pub zones: Vec<Zone>,
    /// Displacement per node, mm.
    pub displacement: Vec<Vec3>,
    /// Recovered material stress per node `[sxx, syy, szz, sxy, sxz, syz]`, MPa.
    pub stress: Vec<[f64; 6]>,
    /// von Mises of the material stress per node, MPa.
    pub von_mises: Vec<f64>,
    /// Material normal stress on the layer plane per node, MPa (signed).
    pub layer_normal: Vec<f64>,
    /// Material shear stress on the layer plane per node, MPa.
    pub layer_shear: Vec<f64>,
    /// Interlayer equivalent stress `√(max(σn,0)² + 3τ²)` per node, MPa.
    pub interlayer: Vec<f64>,
    /// Safety factor per node, min over the in-plane and interlayer checks.
    pub safety_factor: Vec<f64>,
    /// `true` for nodes inside the fixture-rim exclusion zone.
    pub excluded: Vec<bool>,
}

impl Field {
    /// Evaluate CalculiX's quadratic displacement field at an interior point
    /// in a straight-sided Tet10. A curved element needs an isoparametric
    /// inverse map, so it supplies no evidence here.
    pub fn displacement_in_straight_tet(&self, point: Vec3) -> Option<Vec3> {
        use crate::geom::{cross, dot, norm, sub};

        const EDGES: [(usize, usize); 6] = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];
        for ids in &self.mesh.elements {
            let [Some(a), Some(b), Some(c), Some(d)] =
                [0, 1, 2, 3].map(|i| self.mesh.nodes.get(ids[i] as usize).copied())
            else {
                return None;
            };
            let corners = [a, b, c, d];
            if point.into_iter().enumerate().any(|(axis, v)| {
                let (lo, hi) = corners
                    .iter()
                    .map(|p| p[axis])
                    .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| {
                        (lo.min(x), hi.max(x))
                    });
                v < lo - 1e-9 || v > hi + 1e-9
            }) {
                continue;
            }
            let [u, v, w, r] = [b, c, d, point].map(|p| sub(p, a));
            let det = dot(u, cross(v, w));
            if !det.is_finite() || det <= 0.0 {
                continue;
            }
            let [l1, l2, l3] = [
                dot(r, cross(v, w)),
                dot(u, cross(r, w)),
                dot(u, cross(v, r)),
            ]
            .map(|x| x / det);
            let l = [1.0 - l1 - l2 - l3, l1, l2, l3];
            if !l.iter().all(|v| (-1e-8..=1.0 + 1e-8).contains(v)) {
                continue;
            }
            if !EDGES.into_iter().zip(&ids[4..]).all(|((i, j), &id)| {
                let midpoint = std::array::from_fn(|k| (corners[i][k] + corners[j][k]) / 2.0);
                let length = norm(sub(corners[i], corners[j]));
                self.mesh
                    .nodes
                    .get(id as usize)
                    .is_some_and(|&p| norm(sub(p, midpoint)) <= 1e-6 * length)
            }) {
                continue;
            }
            let weights = l
                .map(|v| v * (2.0 * v - 1.0))
                .into_iter()
                .chain(EDGES.into_iter().map(|(i, j)| 4.0 * l[i] * l[j]));
            let mut displacement = [0.0; 3];
            for (&id, weight) in ids.iter().zip(weights) {
                for (u, x) in displacement
                    .iter_mut()
                    .zip(self.displacement.get(id as usize)?)
                {
                    *u += weight * x;
                }
            }
            return displacement
                .into_iter()
                .all(f64::is_finite)
                .then_some(displacement);
        }
        None
    }
}

/// Everything measured by one solve at one mesh size.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Solution {
    /// The mesh size h used, mm.
    pub mesh_size: f64,
    /// Node count.
    pub nodes: usize,
    /// Tetrahedron count.
    pub elements: usize,
    /// Elements entirely within the shell depth (shell fraction 1).
    pub shell_elements: usize,
    /// Elements entirely deeper than the shell depth (shell fraction 0).
    pub infill_elements: usize,
    /// Elements that straddle the shell depth (0 < shell fraction < 1).
    pub mixed_elements: usize,
    /// The edge-zone distance used, mm.
    pub exclusion_distance: f64,
    /// Nodes in an edge zone (any kind).
    pub excluded_nodes: usize,
    /// Maximum von Mises material stress outside every edge zone, MPa (gated).
    pub max_von_mises: Extremum,
    /// Maximum interlayer equivalent stress outside every edge zone (gated).
    pub max_interlayer: LayerPeak,
    /// Maximum layer-normal stress outside the edge zones, MPa (`≤ 0`: no
    /// tension across the layers there).
    pub max_layer_normal: Extremum,
    /// Maximum layer-plane shear stress outside the edge zones, MPa.
    pub max_layer_shear: Extremum,
    /// The lowest safety factor over the nodes OUTSIDE every edge zone (the
    /// analysis combines it with the zones that are not singular).
    pub safety_factor: SafetyFactor,
    /// Per edge group present, sorted by kind, then by location (the first
    /// [`EdgeZone::trace`] point): the zone's maxima, lowest safety factor and
    /// hot-spot stress (empty: no zone).
    pub edge_zones: Vec<EdgeZone>,
    /// Maximum displacement magnitude, mm (all nodes).
    pub max_deflection: Extremum,
    /// How each fixture resolved.
    pub fixtures: Vec<FixtureReport>,
    /// How each force resolved.
    pub forces: Vec<ForceReport>,
    /// Stage timings.
    pub timings: Timings,
    /// Nodal / element fields.
    pub field: Field,
}

impl Solution {
    /// This solution without its nodal / element fields ([`Field`] empty):
    /// every reported number, none of the per-node arrays. What the result
    /// cache stores unless fields are requested.
    pub fn without_field(&self) -> Solution {
        Solution {
            mesh_size: self.mesh_size,
            nodes: self.nodes,
            elements: self.elements,
            shell_elements: self.shell_elements,
            infill_elements: self.infill_elements,
            mixed_elements: self.mixed_elements,
            exclusion_distance: self.exclusion_distance,
            excluded_nodes: self.excluded_nodes,
            max_von_mises: self.max_von_mises,
            max_interlayer: self.max_interlayer,
            max_layer_normal: self.max_layer_normal,
            max_layer_shear: self.max_layer_shear,
            safety_factor: self.safety_factor,
            edge_zones: self.edge_zones.clone(),
            max_deflection: self.max_deflection,
            fixtures: self.fixtures.clone(),
            forces: self.forces.clone(),
            timings: self.timings,
            field: Field::default(),
        }
    }

    /// `true` when the nodal fields are present (a fresh solve, or a cache
    /// entry stored with fields).
    pub fn has_field(&self) -> bool {
        !self.field.mesh.nodes.is_empty()
    }
}

pub(crate) fn von_mises(s: &[f64; 6]) -> f64 {
    let [xx, yy, zz, xy, xz, yz] = *s;
    (0.5 * ((xx - yy).powi(2) + (yy - zz).powi(2) + (zz - xx).powi(2))
        + 3.0 * (xy * xy + xz * xz + yz * yz))
        .sqrt()
}

/// Traction `σ·n` on the plane with unit normal `n`.
pub(crate) fn traction(s: &[f64; 6], n: Vec3) -> Vec3 {
    let [xx, yy, zz, xy, xz, yz] = *s;
    [
        xx * n[0] + xy * n[1] + xz * n[2],
        xy * n[0] + yy * n[1] + yz * n[2],
        xz * n[0] + yz * n[1] + zz * n[2],
    ]
}

/// Normal stress `σn` and shear magnitude `τ` on the plane with unit normal `n`.
pub(crate) fn plane_stress(s: &[f64; 6], n: Vec3) -> (f64, f64) {
    let t = traction(s, n);
    let sn = t[0] * n[0] + t[1] * n[1] + t[2] * n[2];
    let shear = [t[0] - sn * n[0], t[1] - sn * n[1], t[2] - sn * n[2]];
    (sn, norm(shear))
}

/// The interlayer equivalent stress `√(max(σn, 0)² + 3τ²)`.
pub(crate) fn interlayer_stress(sn: f64, tau: f64) -> f64 {
    let t = sn.max(0.0);
    (t * t + 3.0 * tau * tau).sqrt()
}

/// Shell volume fraction level (`0..=SHELL_SAMPLES`) of every element:
/// how many of its 64 equal-volume sub-tetrahedron centroids lie within
/// `shell_depth` of a boundary facet.
pub(crate) fn shell_levels(mesh: &TetMesh, boundary: &TriangleIndex, shell_depth: f64) -> Vec<u8> {
    let samples = sub_tet_centroids();
    (0..mesh.elements.len())
        .into_par_iter()
        .with_min_len(256)
        .map(|e| {
            let el = &mesh.elements[e];
            let p = [
                mesh.nodes[el[0] as usize],
                mesh.nodes[el[1] as usize],
                mesh.nodes[el[2] as usize],
                mesh.nodes[el[3] as usize],
            ];
            let c = mesh.centroid(e);
            let reach = p
                .iter()
                .map(|q| norm([q[0] - c[0], q[1] - c[1], q[2] - c[2]]))
                .fold(0.0, f64::max);
            // Every point of the element is within `reach` of its centroid.
            if !boundary.within(c, shell_depth + reach) {
                return 0; // no point within the shell depth
            }
            if shell_depth > reach && boundary.within(c, shell_depth - reach) {
                return SHELL_SAMPLES as u8; // every point within the shell depth
            }
            let mut inside = 0u8;
            for b in &samples {
                let mut x = [0.0; 3];
                for (k, q) in p.iter().enumerate() {
                    for d in 0..3 {
                        x[d] += b[k] * q[d];
                    }
                }
                if boundary.within(x, shell_depth) {
                    inside += 1;
                }
            }
            inside
        })
        .collect()
}

/// Rim edges of the fixture region: corner edges of fixture facets that are
/// not shared with another fixture facet (the boundary surface is closed, so
/// their other neighbour is a free facet). Sorted, deterministic.
pub(crate) fn fixture_rim_edges(
    facets: &[BoundaryFacet],
    fixture_facets: &[usize],
) -> Vec<[u32; 2]> {
    let mut edges: Vec<[u32; 2]> = Vec::with_capacity(fixture_facets.len() * 3);
    for &i in fixture_facets {
        let c = &facets[i].nodes;
        for (a, b) in [(c[0], c[1]), (c[1], c[2]), (c[2], c[0])] {
            edges.push(if a < b { [a, b] } else { [b, a] });
        }
    }
    edges.sort_unstable();
    let mut rim = Vec::new();
    let mut i = 0;
    while i < edges.len() {
        let mut j = i + 1;
        while j < edges.len() && edges[j] == edges[i] {
            j += 1;
        }
        if j - i == 1 {
            rim.push(edges[i]);
        }
        i = j;
    }
    rim
}

/// Sharp re-entrant edges among the boundary facets `subset` (see the module
/// docs): corner edges shared by exactly two of them whose outward normals turn
/// by more than [`REENTRANT_TURN_DEG`] and that are CONCAVE (each facet's
/// opposite corner lies on the outer side of the other facet's plane). Sorted,
/// deterministic.
pub(crate) fn reentrant_edges(
    nodes: &[Vec3],
    facets: &[BoundaryFacet],
    subset: impl IntoIterator<Item = usize>,
) -> Vec<[u32; 2]> {
    let cos_max = REENTRANT_TURN_DEG.to_radians().cos();
    // (edge, facet, the facet's corner opposite the edge)
    let mut edges: Vec<([u32; 2], usize, u32)> = Vec::new();
    for i in subset {
        let c = &facets[i].nodes;
        for (a, b, o) in [(c[0], c[1], c[2]), (c[1], c[2], c[0]), (c[2], c[0], c[1])] {
            edges.push((if a < b { [a, b] } else { [b, a] }, i, o));
        }
    }
    edges.sort_unstable();
    let at = |k: u32| nodes.get(k as usize).copied();
    let mut out = Vec::new();
    let mut i = 0;
    while i < edges.len() {
        let mut j = i + 1;
        while j < edges.len() && edges[j].0 == edges[i].0 {
            j += 1;
        }
        if j - i == 2 {
            let ((e, f1, o1), (_, f2, o2)) = (edges[i], edges[i + 1]);
            let (n1, n2) = (facets[f1].normal, facets[f2].normal);
            if let (Some(p), Some(q1), Some(q2)) = (at(e[0]), at(o1), at(o2)) {
                let concave = dot(sub(q2, p), n1) > 0.0 && dot(sub(q1, p), n2) > 0.0;
                if concave && dot(n1, n2) < cos_max {
                    out.push(e);
                }
            }
        }
        i = j;
    }
    out
}

/// Where a node lies relative to the edge zones (zone width `d`). Groups are
/// indices into [`EdgeZoneMap::groups`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub(crate) struct NodeEdge {
    /// In the zone of this edge group (within `d` of one of its edges).
    pub zone: Option<usize>,
    /// Outside every zone, within `3 d` of an edge: the group of the nearest such
    /// edge, the band (1: `(d, 2d]`, 2: `(2d, 3d]`), the distance to that edge, mm,
    /// and the edge point nearest to the node — the reference points of that
    /// group's hot-spot extrapolation (see [`EdgeZone`]).
    pub band: Option<(usize, u8, f64, Vec3)>,
}

/// One edge group (see the module docs): its kind and where its edges lie
/// ([`EdgeZone::trace`]).
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct EdgeGroup {
    pub edge: SingularEdge,
    pub trace: Vec<Vec3>,
}

/// One body's edge zones: per node its zone / band ([`NodeEdge`]) and the edge
/// groups they refer to.
#[derive(Debug, Clone, Default, PartialEq)]
pub(crate) struct EdgeZoneMap {
    pub nodes: Vec<NodeEdge>,
    pub groups: Vec<EdgeGroup>,
}

/// The edge groups of `segs`: a group index per segment, numbered in the order of
/// each group's first segment. Segments that touch or come within `link` of each
/// other (measured from points along each segment at most `link` apart, at most 16
/// per segment) are one group.
fn edge_groups(segs: &[[Vec3; 2]], index: &SegmentIndex, link: f64) -> Vec<usize> {
    fn root(parent: &mut [usize], mut i: usize) -> usize {
        while parent[i] != i {
            parent[i] = parent[parent[i]];
            i = parent[i];
        }
        i
    }
    let mut parent: Vec<usize> = (0..segs.len()).collect();
    for (i, &[a, b]) in segs.iter().enumerate() {
        let n = ((norm(sub(b, a)) / link).ceil().clamp(1.0, 16.0) as usize).max(1);
        for k in 0..=n {
            let t = k as f64 / n as f64;
            let p = [
                a[0] + t * (b[0] - a[0]),
                a[1] + t * (b[1] - a[1]),
                a[2] + t * (b[2] - a[2]),
            ];
            for j in index.ids_within(p, link) {
                let (ri, rj) = (root(&mut parent, i), root(&mut parent, j));
                // The smaller index is the root: the numbering below is input-ordered.
                parent[ri.max(rj)] = ri.min(rj);
            }
        }
    }
    let mut number: BTreeMap<usize, usize> = BTreeMap::new();
    (0..segs.len())
        .map(|i| {
            let r = root(&mut parent, i);
            let next = number.len();
            *number.entry(r).or_insert(next)
        })
        .collect()
}

/// Where the segments `segs` lie (see [`EdgeZone::trace`]): points along each
/// segment at most `cell` apart (at most 1024 per segment), one kept per cubic cell
/// of size `cell` (the first one met), in cell order.
fn edge_trace<'a>(segs: impl Iterator<Item = &'a [Vec3; 2]>, cell: f64) -> Vec<Vec3> {
    let mut cells: BTreeMap<[i64; 3], Vec3> = BTreeMap::new();
    for &[a, b] in segs {
        let n = ((norm(sub(b, a)) / cell).ceil().clamp(1.0, 1024.0) as usize).max(1);
        for k in 0..=n {
            let t = k as f64 / n as f64;
            let p = [
                a[0] + t * (b[0] - a[0]),
                a[1] + t * (b[1] - a[1]),
                a[2] + t * (b[2] - a[2]),
            ];
            let key = p.map(|x| (x / cell).floor() as i64);
            cells.entry(key).or_insert(p);
        }
    }
    cells.into_values().collect()
}

/// Lexicographic order of two optional points (total order on the coordinates; no
/// point first): the edge zones' location key.
pub(crate) fn cmp_point(a: Option<&Vec3>, b: Option<&Vec3>) -> std::cmp::Ordering {
    match (a, b) {
        (Some(a), Some(b)) => a
            .iter()
            .zip(b)
            .map(|(x, y)| x.total_cmp(y))
            .find(|o| o.is_ne())
            .unwrap_or(std::cmp::Ordering::Equal),
        _ => a.is_some().cmp(&b.is_some()),
    }
}

/// Per node: the edge group whose zone it lies in (the first kind of `edges` with a
/// segment within its zone width — `distance`, a re-entrant corner's `corner_depth`
/// more — and of that kind the nearest segment's group), or, outside every zone,
/// the extrapolation band it lies in; and the edge groups of every kind (see the
/// module docs). No zones when `distance = 0`.
pub(crate) fn classify_edge_zone(
    points: &[Vec3],
    edges: &[(SingularEdge, Vec<[Vec3; 2]>)],
    distance: f64,
    corner_depth: f64,
) -> EdgeZoneMap {
    let none = || EdgeZoneMap {
        nodes: vec![NodeEdge::default(); points.len()],
        groups: Vec::new(),
    };
    if distance.is_nan() || distance <= 0.0 {
        return none();
    }
    let mut groups: Vec<EdgeGroup> = Vec::new();
    // Per kind: its segments' index, each segment's group and the zone width.
    let mut indices: Vec<(SegmentIndex, Vec<usize>, f64)> = Vec::new();
    for (kind, segs) in edges.iter().filter(|(_, segs)| !segs.is_empty()) {
        // A re-entrant corner's zone reaches `corner_depth` further: the print-zone model's
        // stiff shell follows both faces, so the shell / infill boundary has its own
        // re-entrant corner one shell depth inside the part — a singularity of the MODEL,
        // not of the print.
        let d = if *kind == SingularEdge::ReentrantCorner {
            distance + corner_depth.max(0.0)
        } else {
            distance
        };
        let index = SegmentIndex::new(segs.iter().copied());
        let local = edge_groups(segs, &index, distance);
        let count = local.iter().max().map_or(0, |m| m + 1);
        let base = groups.len();
        for g in 0..count {
            let own = segs.iter().zip(&local).filter(|(_, &l)| l == g);
            groups.push(EdgeGroup {
                edge: *kind,
                trace: edge_trace(own.map(|(s, _)| s), 0.5 * distance),
            });
        }
        indices.push((index, local.into_iter().map(|l| base + l).collect(), d));
    }
    if indices.is_empty() {
        return none();
    }
    let nodes = points
        .iter()
        .map(|&p| {
            let zone = indices.iter().find_map(|(idx, group, d)| {
                idx.nearest_within_id(p, *d)
                    .and_then(|(_, _, s)| group.get(s).copied())
            });
            if zone.is_some() {
                return NodeEdge { zone, band: None };
            }
            let band = [(1u8, 2.0), (2u8, 3.0)].into_iter().find_map(|(band, k)| {
                indices.iter().find_map(|(idx, group, d)| {
                    idx.nearest_within_id(p, k * d)
                        .and_then(|(r, foot, s)| Some((*group.get(s)?, band, r, foot)))
                })
            });
            NodeEdge { zone: None, band }
        })
        .collect();
    EdgeZoneMap { nodes, groups }
}

/// How far a re-entrant corner's edge zone reaches beyond the mesh size when the print
/// model has a softer infill: its shell / infill boundary has a re-entrant corner of its own
/// one shell depth inside BOTH faces — `√2 ×` the shell depth from a right-angled edge — and
/// that corner's zone is one mesh size round it. Nothing for a uniform (solid) print.
pub(crate) fn corner_zone_depth(print: &PrintModel) -> f64 {
    if print.infill_ratio() < 1.0 {
        std::f64::consts::SQRT_2 * print.shell_depth()
    } else {
        0.0
    }
}

/// One band's peaks, each with its distance to the edge (mm) and the edge
/// point nearest to it.
#[derive(Default, Clone, Copy)]
struct BandPeaks {
    vm: Option<(Extremum, f64, Vec3)>,
    layer: Option<(LayerPeak, f64, Vec3)>,
}

/// One edge group's running edge-zone values: the zone's maxima, lowest safety
/// factor and node count, and its two extrapolation bands' peaks.
#[derive(Default)]
struct ZoneAcc {
    peaks: Peaks,
    sf: Option<SafetyFactor>,
    nodes: usize,
    bands: [BandPeaks; 2],
}

/// Running maxima over a node set.
#[derive(Default)]
struct Peaks {
    vm: Option<Extremum>,
    layer: Option<LayerPeak>,
    normal: Option<Extremum>,
    shear: Option<Extremum>,
}

impl Peaks {
    fn add(&mut self, loc: Vec3, zone: Zone, vm: f64, sn: f64, tau: f64, il: f64) {
        let ext = |value| Extremum {
            value,
            location: loc,
            zone: Some(zone),
        };
        if self.vm.is_none_or(|b| vm > b.value) {
            self.vm = Some(ext(vm));
        }
        if self.normal.is_none_or(|b| sn > b.value) {
            self.normal = Some(ext(sn));
        }
        if self.shear.is_none_or(|b| tau > b.value) {
            self.shear = Some(ext(tau));
        }
        if self.layer.is_none_or(|b| il > b.value) {
            self.layer = Some(LayerPeak {
                value: il,
                normal: sn,
                shear: tau,
                location: loc,
                zone,
            });
        }
    }
}

/// One mesh level of an analysis: its size `h`, refined to `local` in its boxes and on
/// curved faces by `curvature`, meshed inside `work_dir`.
pub(crate) struct Level {
    pub h: f64,
    pub local: Vec<LocalSize>,
    pub curvature: Option<CurvatureSizing>,
    pub work_dir: PathBuf,
}

/// A level's mesh and how long Gmsh took for it.
pub(crate) type Meshed = Result<(TetMesh, Duration), FemError>;

impl Level {
    pub(crate) fn mesh(self, tools: &Toolchain, geometry: &Geometry, limits: &Limits) -> Meshed {
        let start = Instant::now();
        std::fs::create_dir_all(&self.work_dir)
            .map_err(|e| FemError::io(format!("create {}", self.work_dir.display()), e))?;
        let opts = MeshOptions {
            size: self.h,
            local: self.local,
            curvature: self.curvature,
            element_cap: limits.element_cap,
            timeout: limits.timeout,
        };
        let mesh = mesh_geometry(tools, geometry, &opts, &self.work_dir)?;
        Ok((mesh, start.elapsed()))
    }
}

/// Solve `problem` once on the mesh of size `h` that `mesh` supplies; `classifier` answers
/// the [`crate::FacetSelector::External`] selectors.
pub(crate) fn solve_level(
    problem: &Problem<'_>,
    h: f64,
    mesh: impl FnOnce() -> Meshed,
    exclusion_distance: f64,
    timeout: Duration,
    classifier: &mut dyn FacetClassifier,
) -> Result<Solution, FemError> {
    let build_axis = check_material(problem.material, problem.print)?;
    crate::case::precheck(problem.case)?;
    if !(exclusion_distance.is_finite() && exclusion_distance >= 0.0) {
        return Err(FemError::invalid(format!(
            "fixture exclusion distance must be ≥ 0 mm, got {exclusion_distance}"
        )));
    }

    let (mesh, t_mesh) = mesh()?;
    let t1 = Instant::now();
    let facets = mesh.boundary_facets();
    let tri = |f: &BoundaryFacet| {
        [
            mesh.nodes[f.nodes[0] as usize],
            mesh.nodes[f.nodes[1] as usize],
            mesh.nodes[f.nodes[2] as usize],
        ]
    };
    let boundary = TriangleIndex::new(facets.iter().map(tri));
    let levels = shell_levels(&mesh, &boundary, problem.print.shell_depth());
    let resolved = resolve(problem.case, &mesh, &facets, classifier)?;
    let t_setup = t1.elapsed();

    let t2 = Instant::now();
    let raw = crate::native::solve(
        &mesh,
        &levels,
        &resolved,
        problem.material,
        problem.print,
        timeout,
    )?;
    let t_solve = t2.elapsed();

    let t3 = Instant::now();
    let seg = |[a, b]: [u32; 2]| [mesh.nodes[a as usize], mesh.nodes[b as usize]];
    let rims: Vec<[Vec3; 2]> = fixture_rim_edges(&facets, &resolved.fixture_facets)
        .into_iter()
        .map(seg)
        .collect();
    let corners: Vec<[Vec3; 2]> = reentrant_edges(&mesh.nodes, &facets, 0..facets.len())
        .into_iter()
        .map(seg)
        .collect();
    let edges = classify_edge_zone(
        &mesh.nodes,
        &[
            (SingularEdge::FixtureRim, rims),
            (SingularEdge::ReentrantCorner, corners),
        ],
        exclusion_distance,
        corner_zone_depth(problem.print),
    );

    post_process(
        PostInput {
            mesh,
            levels,
            ip_stress: raw.ip_stress,
            displacement: raw.displacement,
            edges,
            exclusion_distance,
            h,
            fixtures: resolved.fixtures,
            forces: resolved.forces,
        },
        problem.material,
        problem.print,
        build_axis,
        t3,
        (t_mesh, t_setup, t_solve),
    )
}

/// What [`post_process`] turns into a [`Solution`]: one body's mesh, its shell levels,
/// the solver's integration-point stresses and nodal displacements (the body's own
/// slices, local node / element numbering) and its singular-edge zones
/// ([`classify_edge_zone`]).
pub(crate) struct PostInput {
    pub mesh: TetMesh,
    pub levels: Vec<u8>,
    pub ip_stress: Vec<[[f64; 6]; 4]>,
    pub displacement: Vec<Vec3>,
    pub edges: EdgeZoneMap,
    pub exclusion_distance: f64,
    pub h: f64,
    pub fixtures: Vec<FixtureReport>,
    pub forces: Vec<ForceReport>,
}

/// Stress recovery and extrema of one body (see the module docs): the nodal material
/// stress, the three strength checks, the gated / edge-zone maxima, the safety factor
/// outside the edge zone, the edge peak inside it and the maximum displacement.
pub(crate) fn post_process(
    input: PostInput,
    material: &Material,
    print: &PrintModel,
    build_axis: Vec3,
    t3: Instant,
    (t_mesh, t_setup, t_solve): (Duration, Duration, Duration),
) -> Result<Solution, FemError> {
    let PostInput {
        mesh,
        levels,
        ip_stress,
        displacement,
        edges,
        exclusion_distance,
        h,
        fixtures,
        forces,
    } = input;
    let EdgeZoneMap {
        nodes: edges,
        groups,
    } = edges;
    let excluded: Vec<bool> = edges.iter().map(|e| e.zone.is_some()).collect();

    // Element-extrapolated stress → nodal material stress: the
    // stiffness-weighted mean of the elements' material stresses,
    // Σ ratio_e·σ*_e / Σ ratio_e = Σ σ_e / Σ ratio_e (σ_e smeared stress).
    let n = mesh.nodes.len();
    let mut acc = vec![[0.0f64; 6]; n];
    let mut weight = vec![0.0f64; n];
    let mut phi_sum = vec![0.0f64; n];
    let mut cnt = vec![0u32; n];
    const EDGES: [(usize, usize); 6] = [(0, 1), (1, 2), (2, 0), (0, 3), (1, 3), (2, 3)];
    for (e, el) in mesh.elements.iter().enumerate() {
        let phi = level_fraction(levels[e]);
        let ratio = print.stiffness_ratio(phi);
        let ips = &ip_stress[e];
        let mut corner = [[0.0f64; 6]; 4];
        for k in 0..6 {
            let sum: f64 = ips.iter().map(|s| s[k]).sum();
            for i in 0..4 {
                corner[i][k] = (ips[i][k] - IP_B * sum) / (IP_A - IP_B);
            }
        }
        for (j, &node) in el.iter().enumerate() {
            let v = if j < 4 {
                corner[j]
            } else {
                let (a, b) = EDGES[j - 4];
                let mut m = [0.0; 6];
                for k in 0..6 {
                    m[k] = 0.5 * (corner[a][k] + corner[b][k]);
                }
                m
            };
            let slot = &mut acc[node as usize];
            for k in 0..6 {
                slot[k] += v[k];
            }
            weight[node as usize] += ratio;
            phi_sum[node as usize] += phi;
            cnt[node as usize] += 1;
        }
    }

    let (s_xy, s_z) = (material.tensile_strength_xy, material.tensile_strength_z);
    let mut stress = vec![[0.0f64; 6]; n];
    let mut vm_field = vec![0.0f64; n];
    let mut ln_field = vec![0.0f64; n];
    let mut ls_field = vec![0.0f64; n];
    let mut il_field = vec![0.0f64; n];
    let mut sf_field = vec![f64::INFINITY; n];
    let mut gated = Peaks::default();
    let mut best_sf: Option<SafetyFactor> = None;
    // One accumulator per edge group (never per kind: each group is judged on its own).
    let mut zone_acc: Vec<ZoneAcc> = groups.iter().map(|_| ZoneAcc::default()).collect();
    for node in 0..n {
        let c = cnt[node].max(1) as f64;
        let mut s = acc[node];
        // σ* = Σσ_e / Σ(E_e/E): strain equivalence (see crate::material).
        let w = weight[node].max(f64::MIN_POSITIVE);
        for v in s.iter_mut() {
            *v /= w;
        }
        let zone = if 2.0 * phi_sum[node] >= c {
            Zone::Shell
        } else {
            Zone::Infill
        };
        let vm = von_mises(&s);
        let (sn, tau) = plane_stress(&s, build_axis);
        let il = interlayer_stress(sn, tau);
        let sf_vm = if vm > 0.0 { s_xy / vm } else { f64::INFINITY };
        let sf_il = if il > 0.0 { s_z / il } else { f64::INFINITY };
        stress[node] = s;
        vm_field[node] = vm;
        ln_field[node] = sn;
        ls_field[node] = tau;
        il_field[node] = il;
        sf_field[node] = sf_vm.min(sf_il);
        let loc = mesh.nodes[node];
        let at = edges.get(node).copied().unwrap_or_default();
        // A band node (outside every zone): a reference point of its nearest edge
        // group's hot spot.
        if let Some((slot, band, r, foot)) = at
            .band
            .and_then(|(g, band, r, foot)| Some((zone_acc.get_mut(g)?, band, r, foot)))
        {
            let b = &mut slot.bands[usize::from(band == 2)];
            if b.vm.is_none_or(|(e, _, _)| vm > e.value) {
                b.vm = Some((
                    Extremum {
                        value: vm,
                        location: loc,
                        zone: Some(zone),
                    },
                    r,
                    foot,
                ));
            }
            if b.layer.is_none_or(|(e, _, _)| il > e.value) {
                b.layer = Some((
                    LayerPeak {
                        value: il,
                        normal: sn,
                        shear: tau,
                        location: loc,
                        zone,
                    },
                    r,
                    foot,
                ));
            }
        }
        // (A zone index always names a group; were it ever out of range the node
        // would be judged like any other — the safe side.)
        let (peaks, best) = match at.zone.and_then(|g| zone_acc.get_mut(g)) {
            Some(slot) => {
                slot.nodes += 1;
                (&mut slot.peaks, &mut slot.sf)
            }
            None => (&mut gated, &mut best_sf),
        };
        peaks.add(loc, zone, vm, sn, tau, il);
        let layer_mode = LayerPeak {
            value: il,
            normal: sn,
            shear: tau,
            location: loc,
            zone,
        }
        .mode();
        for (sf, direction, st, strength) in [
            (sf_vm, StressDirection::InPlane, vm, s_xy),
            (sf_il, layer_mode, il, s_z),
        ] {
            if best.is_none_or(|b| sf < b.value) {
                *best = Some(SafetyFactor {
                    value: sf,
                    location: loc,
                    zone,
                    direction,
                    stress: st,
                    strength,
                });
            }
        }
    }
    let d = exclusion_distance;
    let mut edge_zones: Vec<EdgeZone> = zone_acc
        .into_iter()
        .zip(groups)
        .filter_map(|(z, group)| {
            let [b1, b2] = z.bands;
            // Located at the edge point nearest to the first band's peak.
            let hot_spot_von_mises = b1.vm.map(|(e, r1, foot)| Extremum {
                value: hot_spot(e.value, r1, b2.vm.map(|(e2, r2, _)| (e2.value, r2)), d),
                location: foot,
                zone: e.zone,
            });
            let hot_spot_interlayer = b1.layer.map(|(p, r1, foot)| {
                let v = hot_spot(p.value, r1, b2.layer.map(|(p2, r2, _)| (p2.value, r2)), d);
                let k = if p.value > 0.0 { v / p.value } else { 1.0 };
                LayerPeak {
                    value: v,
                    normal: p.normal * k,
                    shear: p.shear * k,
                    location: foot,
                    zone: p.zone,
                }
            });
            Some(EdgeZone {
                edge: group.edge,
                trace: group.trace,
                nodes: z.nodes,
                max_von_mises: z.peaks.vm?,
                max_interlayer: z.peaks.layer?,
                safety_factor: z.sf?,
                hot_spot_von_mises,
                hot_spot_interlayer,
            })
        })
        .collect();
    // By kind, then by location (stable: equal keys keep the group order).
    edge_zones.sort_by(|a, b| {
        a.edge
            .cmp(&b.edge)
            .then_with(|| cmp_point(a.trace.first(), b.trace.first()))
    });
    let (Some(max_von_mises), Some(max_interlayer), Some(max_layer_normal), Some(max_layer_shear)) =
        (gated.vm, gated.layer, gated.normal, gated.shear)
    else {
        return Err(FemError::ExclusionCoversModel {
            distance: exclusion_distance,
        });
    };
    let Some(safety_factor) = best_sf else {
        return Err(FemError::ExclusionCoversModel {
            distance: exclusion_distance,
        });
    };
    let mut max_deflection = Extremum {
        value: 0.0,
        location: mesh.nodes[0],
        zone: None,
    };
    for (i, u) in displacement.iter().enumerate() {
        let d = norm(*u);
        if d > max_deflection.value {
            max_deflection = Extremum {
                value: d,
                location: mesh.nodes[i],
                zone: None,
            };
        }
    }
    let full = SHELL_SAMPLES as u8;
    let shell_elements = levels.iter().filter(|&&k| k == full).count();
    let infill_elements = levels.iter().filter(|&&k| k == 0).count();
    let zones: Vec<Zone> = levels.iter().map(|&k| Zone::of_level(k)).collect();
    let t_post = t3.elapsed();

    Ok(Solution {
        mesh_size: h,
        nodes: mesh.nodes.len(),
        elements: mesh.elements.len(),
        shell_elements,
        infill_elements,
        mixed_elements: mesh.elements.len() - shell_elements - infill_elements,
        exclusion_distance,
        excluded_nodes: excluded.iter().filter(|x| **x).count(),
        max_von_mises,
        max_interlayer,
        max_layer_normal,
        max_layer_shear,
        safety_factor,
        edge_zones,
        max_deflection,
        fixtures,
        forces,
        timings: Timings {
            mesh: t_mesh,
            setup: t_setup,
            solve: t_solve,
            post: t_post,
        },
        field: Field {
            mesh,
            shell_level: levels,
            zones,
            displacement,
            stress,
            von_mises: vm_field,
            layer_normal: ln_field,
            layer_shear: ls_field,
            interlayer: il_field,
            safety_factor: sf_field,
            excluded,
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_reentrant_corner_zone_reaches_one_shell_depth_further_with_a_soft_infill() {
        let solid = PrintModel::solid();
        let soft = PrintModel {
            infill: 0.2,
            ..PrintModel::solid()
        };
        assert_eq!(corner_zone_depth(&solid), 0.0);
        assert!(
            (corner_zone_depth(&soft) - std::f64::consts::SQRT_2 * soft.shell_depth()).abs()
                < 1e-12
        );
        // A corner edge along x at the origin, a fixture rim along x at y = 10.
        let edges = [
            (
                SingularEdge::ReentrantCorner,
                vec![[[0.0, 0.0, 0.0], [10.0, 0.0, 0.0]]],
            ),
            (
                SingularEdge::FixtureRim,
                vec![[[0.0, 10.0, 0.0], [10.0, 10.0, 0.0]]],
            ),
        ];
        let pts = [[5.0, 1.5, 0.0], [5.0, 8.5, 0.0]];
        // h = 1 mm: 1.5 mm from either edge is outside both zones...
        let plain = classify_edge_zone(&pts, &edges, 1.0, 0.0);
        assert!(plain.nodes.iter().all(|e| e.zone.is_none()));
        // ...but within the corner's zone widened by a 0.9 mm shell (the rim's stays 1 mm).
        let wide = classify_edge_zone(&pts, &edges, 1.0, 0.9);
        let kind = |g: Option<usize>| g.and_then(|g| wide.groups.get(g)).map(|g| g.edge);
        assert_eq!(
            kind(wide.nodes[0].zone),
            Some(SingularEdge::ReentrantCorner)
        );
        assert!(wide.nodes[1].zone.is_none());
    }

    #[test]
    fn edges_of_a_kind_form_groups_and_each_band_node_refers_to_its_own_edge() {
        // Three corner edges along z: two touching segments at x = 0 (one corner), a
        // segment at x = 1.5 (within one zone width of it: the same group) and one at
        // x = 20 (its own group); a fixture rim far away.
        let seg = |x: f64, z0: f64, z1: f64| [[x, 0.0, z0], [x, 0.0, z1]];
        let edges = [
            (
                SingularEdge::FixtureRim,
                vec![[[0.0, 50.0, 0.0], [10.0, 50.0, 0.0]]],
            ),
            (
                SingularEdge::ReentrantCorner,
                vec![
                    seg(20.0, 0.0, 10.0),
                    seg(0.0, 0.0, 5.0),
                    seg(1.5, 0.0, 10.0),
                    seg(0.0, 5.0, 10.0),
                ],
            ),
        ];
        let pts = [
            [0.5, 1.0, 5.0],  // the x = 0 corner's zone
            [20.0, 1.0, 5.0], // the x = 20 corner's zone
            [20.0, 3.0, 5.0], // its first band, 3 mm from it
            [20.0, 5.0, 2.0], // its second band, 5 mm from it
            [10.0, 3.0, 5.0], // nothing within 6 mm
            [5.0, 51.0, 0.0], // the rim's zone
        ];
        let map = classify_edge_zone(&pts, &edges, 2.0, 0.0);
        let kinds: Vec<SingularEdge> = map.groups.iter().map(|g| g.edge).collect();
        assert_eq!(
            kinds,
            [
                SingularEdge::FixtureRim,
                SingularEdge::ReentrantCorner,
                SingularEdge::ReentrantCorner
            ]
        );
        // Groups numbered by their first segment: the x = 20 corner, then x = 0 / 1.5.
        let (rim, far, near) = (0, 1, 2);
        assert_eq!(map.nodes[0].zone, Some(near));
        assert_eq!(map.nodes[1].zone, Some(far));
        assert_eq!(map.nodes[2].band, Some((far, 1, 3.0, [20.0, 0.0, 5.0])));
        assert_eq!(map.nodes[3].band, Some((far, 2, 5.0, [20.0, 0.0, 2.0])));
        assert_eq!(map.nodes[4], NodeEdge::default());
        assert_eq!(map.nodes[5].zone, Some(rim));
        // Traces: one point per 1 mm cell along the group's edges, the lowest cell first.
        assert_eq!(map.groups[far].trace.first(), Some(&[20.0, 0.0, 0.0]));
        assert_eq!(map.groups[far].trace.len(), 11);
        assert_eq!(map.groups[near].trace.first(), Some(&[0.0, 0.0, 0.0]));
        assert_eq!(map.groups[near].trace.len(), 22);
        // No zones without an exclusion distance.
        let off = classify_edge_zone(&pts, &edges, 0.0, 0.0);
        assert!(off.groups.is_empty() && off.nodes.iter().all(|n| *n == NodeEdge::default()));
    }

    #[test]
    fn extrapolation_recovers_a_linear_field() {
        // f(L) = 1·L1 + 2·L2 + 3·L3 + 4·L4 sampled at the 4 integration points.
        let c = [1.0, 2.0, 3.0, 4.0];
        let f: Vec<f64> = (0..4)
            .map(|i| {
                (0..4)
                    .map(|j| c[j] * if i == j { IP_A } else { IP_B })
                    .sum()
            })
            .collect();
        let sum: f64 = f.iter().sum();
        for i in 0..4 {
            let back = (f[i] - IP_B * sum) / (IP_A - IP_B);
            assert!((back - c[i]).abs() < 1e-12);
        }
        assert!((IP_A + 3.0 * IP_B - 1.0).abs() < 1e-15);
    }

    #[test]
    fn stress_measures() {
        let uniaxial = [10.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert!((von_mises(&uniaxial) - 10.0).abs() < 1e-12);
        let shear = [0.0, 0.0, 0.0, 5.0, 0.0, 0.0];
        assert!((von_mises(&shear) - 5.0 * 3f64.sqrt()).abs() < 1e-12);
        let x = [1.0, 0.0, 0.0];
        let z = [0.0, 0.0, 1.0];
        assert_eq!(plane_stress(&uniaxial, x), (10.0, 0.0));
        assert_eq!(plane_stress(&uniaxial, z), (0.0, 0.0));
        let d = std::f64::consts::FRAC_1_SQRT_2;
        let (sn, tau) = plane_stress(&shear, [d, d, 0.0]);
        assert!((sn - 5.0).abs() < 1e-12 && tau.abs() < 1e-12);
    }

    #[test]
    fn layer_plane_shear_and_interlayer_criterion() {
        // Torsion-like state: τ_xz = 10 on a part printed along +Z.
        let s = [0.0, 0.0, 0.0, 0.0, 10.0, 0.0];
        let (sn, tau) = plane_stress(&s, [0.0, 0.0, 1.0]);
        assert_eq!((sn, tau), (0.0, 10.0));
        assert!((interlayer_stress(sn, tau) - 10.0 * 3f64.sqrt()).abs() < 1e-12);
        // Pure tension across the layers reduces to σn; compression is ignored.
        assert_eq!(interlayer_stress(7.0, 0.0), 7.0);
        assert_eq!(interlayer_stress(-7.0, 0.0), 0.0);
        let peak = |normal, shear| LayerPeak {
            value: interlayer_stress(normal, shear),
            normal,
            shear,
            location: [0.0; 3],
            zone: Zone::Shell,
        };
        assert_eq!(peak(10.0, 1.0).mode(), StressDirection::LayerNormal);
        assert_eq!(peak(1.0, 10.0).mode(), StressDirection::LayerShear);
    }

    #[test]
    fn rim_edges_of_a_fixture_patch() {
        // Two facets sharing the edge (1,2): the patch rim is the 4 outer edges.
        let f = |a: u32, b: u32, c: u32| BoundaryFacet {
            element: 0,
            nodes: [a, b, c, 0, 0, 0],
            centroid: [0.0; 3],
            normal: [0.0; 3],
            area: 1.0,
        };
        let facets = [f(0, 1, 2), f(2, 1, 3)];
        let rim = fixture_rim_edges(&facets, &[0, 1]);
        assert_eq!(rim, vec![[0, 1], [0, 2], [1, 3], [2, 3]]);
    }

    #[test]
    fn hot_spot_extrapolates_the_outside_field_linearly_to_the_edge() {
        // A linear field σ(r) = 12 − 0.6 r sampled at r = 2.1 and 4.1 (zone 2 mm):
        // the edge value 12 back.
        let s = |r: f64| 12.0 - 0.6 * r;
        let hs = hot_spot(s(2.1), 2.1, Some((s(4.1), 4.1)), 2.0);
        assert!((hs - 12.0).abs() < 1e-12, "{hs}");
        // A flat (or rising-outward) field: the first band's value, never below.
        assert_eq!(hot_spot(10.0, 2.1, Some((10.0, 4.1)), 2.0), 10.0);
        assert_eq!(hot_spot(10.0, 2.1, Some((11.0, 4.1)), 2.0), 10.0);
        // No second band: the first band's value.
        assert_eq!(hot_spot(10.0, 2.1, None, 2.0), 10.0);
        // Two reference points closer than d / 2 use d / 2 as spacing (bounded).
        let close = hot_spot(10.0, 3.9, Some((9.9, 4.0)), 2.0);
        assert!((close - (10.0 + 0.1 * 3.9 / 1.0)).abs() < 1e-12, "{close}");
    }

    #[test]
    fn sharp_reentrant_edges_are_concave_and_turn_more_than_the_threshold() {
        // The edge (0,1) along z at the origin; facet A in the plane y = 0 (x > 0),
        // facet B turned about the edge by `turn` from A, away from A's normal side.
        let nodes = |turn: f64| -> Vec<Vec3> {
            let t = turn.to_radians();
            vec![
                [0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0],
                [1.0, 0.0, 0.0],
                // B's far corner: A's direction (+x) rotated by 180° − turn toward +y.
                [-(t.cos()), t.sin(), 0.0],
            ]
        };
        let facet = |n: [u32; 3], normal: Vec3| BoundaryFacet {
            element: 0,
            nodes: [n[0], n[1], n[2], 0, 0, 0],
            centroid: [0.0; 3],
            normal,
            area: 1.0,
        };
        // Re-entrant (solid below A, i.e. y < 0, and behind B): outward normals +y on A and
        // B's normal pointing to A's side.
        let case = |turn: f64, sign: f64| {
            let p = nodes(turn);
            let t = turn.to_radians();
            // B lies along (−cos t, sin t); its normal perpendicular, toward +x side.
            let nb = [sign * t.sin(), sign * t.cos(), 0.0];
            let na = [0.0, sign, 0.0];
            let facets = [facet([0, 1, 2], na), facet([1, 0, 3], nb)];
            reentrant_edges(&p, &facets, 0..2)
        };
        // A 90° step (interior 270°): re-entrant.
        assert_eq!(case(90.0, 1.0), vec![[0, 1]]);
        // The same edge seen from the other side is convex: no singularity.
        assert!(case(90.0, -1.0).is_empty());
        // A fillet-like 45° turn stays below the threshold.
        assert!(case(45.0, 1.0).is_empty());
        // A 75° turn (a dovetail root) is above it.
        assert_eq!(case(75.0, 1.0), vec![[0, 1]]);
    }
}
