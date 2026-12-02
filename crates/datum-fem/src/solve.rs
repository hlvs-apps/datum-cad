//! One solve at one mesh size: mesh → shell fractions → load resolution →
//! `.inp` → ccx → stress recovery → extrema and safety factor.
//!
//! ## Stress recovery
//!
//! CalculiX reports the stress tensor at the four integration points of each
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
//! ## Fixture-rim exclusion (convergence gate only)
//!
//! An all-DOF fixture is an idealized clamp; only its **rim** — the edges
//! where the fixed region meets free surface — is singular. Nodes within the
//! exclusion distance of a rim edge are left out of the *gated* extrema
//! ([`Solution::max_von_mises`], [`Solution::max_interlayer`]) so the
//! singular rim cannot make every clamped part NON-CONVERGED. Their stresses
//! are never hidden: [`Solution::rim_max_von_mises`] /
//! [`Solution::rim_max_interlayer`] carry the maxima inside the zone, and
//! the safety factor is the minimum over **all** nodes
//! ([`SafetyFactor::at_fixture_rim`] says when the rim governs). The clamp
//! face interior is evaluated like any other surface. Deflection is never
//! excluded.

use std::path::Path;
use std::time::{Duration, Instant};

use crate::case::{resolve, FacetClassifier, FixtureReport, ForceReport, LoadCase};
use crate::ccx::{parse_dat, run_ccx, write_inp};
use crate::error::FemError;
use crate::geom::{norm, SegmentIndex, TriangleIndex, Vec3};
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

/// Default wall-clock limit per subprocess (A4; the plan's estimated value).
pub const DEFAULT_TIMEOUT: Duration = Duration::from_secs(600);

/// Barycentric coordinates of the C3D10 4-point integration rule: point `i`
/// has weight `A` on corner `i` and `B` on the other three (CalculiX
/// `gauss3d5` ordering: point `i` is nearest corner `i`).
const IP_A: f64 = 0.585_410_196_624_968_5;
const IP_B: f64 = 0.138_196_601_125_010_5;

/// Resource bounds applied to every gmsh and ccx run (A4).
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

/// Which nodes next to a fixture's rim the convergence gate skips (see the
/// module docs; their stresses are still reported).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum FixtureExclusion {
    /// Skip nodes within one (coarse) mesh size of a fixture rim edge. The
    /// default: the same zone at every refinement level of an analysis.
    MeshSize,
    /// Skip nodes within this distance (mm) of a fixture rim edge.
    Distance(f64),
    /// Gate everywhere (the clamp rim included).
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
    /// `true` when the governing node lies in the fixture-rim exclusion zone:
    /// an idealized-clamp value the convergence gate did not judge.
    pub at_fixture_rim: bool,
}

// gstack-shortcut(dec-1f1d6b27): no enforced budgets, upgrade when measured timings exceed the aims
/// Wall-clock timings of one solve (measured and reported only; no budget
/// is enforced besides the per-subprocess timeout).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Timings {
    /// gmsh run + parse.
    pub mesh: Duration,
    /// Zone assignment, load resolution, `.inp` writing.
    pub setup: Duration,
    /// ccx run + `.dat` parse.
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
    /// The fixture-rim exclusion distance used, mm.
    pub exclusion_distance: f64,
    /// Nodes in the fixture-rim exclusion zone.
    pub excluded_nodes: usize,
    /// Maximum von Mises material stress outside the rim zone, MPa (gated).
    pub max_von_mises: Extremum,
    /// Maximum interlayer equivalent stress outside the rim zone (gated).
    pub max_interlayer: LayerPeak,
    /// Maximum layer-normal stress outside the rim zone, MPa (`≤ 0`: no
    /// tension across the layers there).
    pub max_layer_normal: Extremum,
    /// Maximum layer-plane shear stress outside the rim zone, MPa.
    pub max_layer_shear: Extremum,
    /// Maximum von Mises stress inside the rim zone (`None`: zone empty).
    pub rim_max_von_mises: Option<Extremum>,
    /// Maximum interlayer equivalent stress inside the rim zone.
    pub rim_max_interlayer: Option<LayerPeak>,
    /// Governing safety factor over ALL nodes (rim zone included).
    pub safety_factor: SafetyFactor,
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
            rim_max_von_mises: self.rim_max_von_mises,
            rim_max_interlayer: self.rim_max_interlayer,
            safety_factor: self.safety_factor,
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

/// Solve `problem` once at mesh size `h` (refined to `local` in its boxes and
/// on curved faces by `curvature`) inside `work_dir`; `classifier` answers the
/// [`crate::FacetSelector::External`] selectors.
#[allow(clippy::too_many_arguments)]
pub(crate) fn solve_level(
    tools: &Toolchain,
    problem: &Problem<'_>,
    h: f64,
    local: &[LocalSize],
    curvature: Option<CurvatureSizing>,
    exclusion_distance: f64,
    limits: &Limits,
    work_dir: &Path,
    classifier: &mut dyn FacetClassifier,
) -> Result<Solution, FemError> {
    let build_axis = check_material(problem.material, problem.print)?;
    crate::case::precheck(problem.case)?;
    if !(exclusion_distance.is_finite() && exclusion_distance >= 0.0) {
        return Err(FemError::invalid(format!(
            "fixture exclusion distance must be ≥ 0 mm, got {exclusion_distance}"
        )));
    }

    let t0 = Instant::now();
    let opts = MeshOptions {
        size: h,
        local: local.to_vec(),
        curvature,
        element_cap: limits.element_cap,
        timeout: limits.timeout,
    };
    let mesh = mesh_geometry(tools, problem.geometry, &opts, work_dir)?;
    let t_mesh = t0.elapsed();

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
    let deck = write_inp(
        &mesh,
        &levels,
        &resolved,
        problem.material,
        problem.print,
        &problem.case.name,
    );
    let inp = work_dir.join("job.inp");
    std::fs::write(&inp, deck).map_err(|e| FemError::io(format!("write {}", inp.display()), e))?;
    let t_setup = t1.elapsed();

    let t2 = Instant::now();
    let dat = run_ccx(tools, work_dir, limits.timeout)?;
    let raw = parse_dat(&dat, mesh.nodes.len(), mesh.elements.len())?;
    let t_solve = t2.elapsed();

    let t3 = Instant::now();
    let excluded: Vec<bool> = if exclusion_distance > 0.0 {
        let rim = SegmentIndex::new(
            fixture_rim_edges(&facets, &resolved.fixture_facets)
                .into_iter()
                .map(|[a, b]| [mesh.nodes[a as usize], mesh.nodes[b as usize]]),
        );
        mesh.nodes
            .iter()
            .map(|&p| rim.within(p, exclusion_distance))
            .collect()
    } else {
        vec![false; mesh.nodes.len()]
    };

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
        let ratio = problem.print.stiffness_ratio(phi);
        let ips = &raw.ip_stress[e];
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

    let (s_xy, s_z) = (
        problem.material.tensile_strength_xy,
        problem.material.tensile_strength_z,
    );
    let mut stress = vec![[0.0f64; 6]; n];
    let mut vm_field = vec![0.0f64; n];
    let mut ln_field = vec![0.0f64; n];
    let mut ls_field = vec![0.0f64; n];
    let mut il_field = vec![0.0f64; n];
    let mut sf_field = vec![f64::INFINITY; n];
    let mut gated = Peaks::default();
    let mut rim = Peaks::default();
    let mut best_sf: Option<SafetyFactor> = None;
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
        let at_rim = excluded[node];
        if at_rim {
            rim.add(loc, zone, vm, sn, tau, il);
        } else {
            gated.add(loc, zone, vm, sn, tau, il);
        }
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
            if best_sf.is_none_or(|b| sf < b.value) {
                best_sf = Some(SafetyFactor {
                    value: sf,
                    location: loc,
                    zone,
                    direction,
                    stress: st,
                    strength,
                    at_fixture_rim: at_rim,
                });
            }
        }
    }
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
    for (i, u) in raw.displacement.iter().enumerate() {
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
        rim_max_von_mises: rim.vm,
        rim_max_interlayer: rim.layer,
        safety_factor,
        max_deflection,
        fixtures: resolved.fixtures,
        forces: resolved.forces,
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
            displacement: raw.displacement,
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
}
