//! One solve at one mesh size: mesh → shell fractions → load resolution →
//! `.inp` → ccx → stress recovery → extrema and safety factor.
//!
//! Stress recovery: CalculiX reports the stress tensor at the four
//! integration points of each C3D10. Within an element the four values
//! define a linear field exactly; it is extrapolated to the corners
//! (`c_i = (f_i − b·Σf) / (a − b)` with the 4-point rule's barycentric
//! coordinates `a = 0.5854…`, `b = 0.1382…`; mid-edge nodes take the edge
//! mean). The nodal material stress is the stiffness-weighted mean of the
//! sharing elements' material stresses `σ*_e = σ_e · E / E_e` (see
//! [`crate::material`]), i.e. `Σ σ_e / Σ (E_e / E)`: at a shell/infill
//! interface the load-carrying material dominates, so a coarse element
//! mostly made of soft infill cannot inflate the wall stress.
//! Extrapolation recovers surface peaks (bending) that the interior
//! integration points underestimate.
//!
//! Fixture exclusion: an all-DOF clamp is an idealization with a stress
//! singularity along its rim. Nodes within the exclusion distance of a
//! fixture facet are left out of the stress extrema and the safety factor
//! (St-Venant: the clamp's local disturbance decays within about one
//! cross-section); deflection is never excluded. The count of excluded nodes
//! is reported.

use std::path::Path;
use std::time::{Duration, Instant};

use crate::case::{resolve, FixtureReport, ForceReport, LoadCase};
use crate::ccx::{parse_dat, run_ccx, write_inp};
use crate::error::FemError;
use crate::geom::{norm, TriangleIndex, Vec3};
use crate::material::{
    check as check_material, level_fraction, sub_tet_centroids, Material, PrintModel, Zone,
    SHELL_SAMPLES,
};
use crate::mesh::{mesh_geometry, Geometry, MeshOptions, TetMesh};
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

/// Where stresses next to a fixture are not evaluated (see the module docs).
#[derive(Debug, Clone, Copy, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum FixtureExclusion {
    /// Exclude nodes within one (coarse) mesh size of a fixture facet. The
    /// default: the same zone at every refinement level of an analysis.
    MeshSize,
    /// Exclude nodes within this distance (mm) of a fixture facet.
    Distance(f64),
    /// Evaluate everywhere (clamp-rim singularities included).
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

/// Which strength check governs a safety factor.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum StressDirection {
    /// von Mises stress against the in-plane (XY) tensile strength.
    InPlane,
    /// Tensile normal stress along the build axis against the Z strength.
    LayerNormal,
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
    /// Against which strength.
    pub direction: StressDirection,
    /// The stress used, MPa.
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
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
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
    /// Material normal stress along the build axis per node, MPa.
    pub layer_normal: Vec<f64>,
    /// Safety factor per node, min over both directions.
    pub safety_factor: Vec<f64>,
    /// `true` for nodes inside the fixture exclusion zone.
    pub excluded: Vec<bool>,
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
    /// The fixture exclusion distance used, mm.
    pub exclusion_distance: f64,
    /// Nodes left out of stress extrema (fixture exclusion zone).
    pub excluded_nodes: usize,
    /// Maximum von Mises material stress, MPa (outside the exclusion zone).
    pub max_von_mises: Extremum,
    /// Maximum material normal stress along the build axis, MPa (outside
    /// the exclusion zone). `value ≤ 0` means no layer-normal tension anywhere.
    pub max_layer_normal: Extremum,
    /// Governing safety factor (min over nodes and both directions).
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

pub(crate) fn von_mises(s: &[f64; 6]) -> f64 {
    let [xx, yy, zz, xy, xz, yz] = *s;
    (0.5 * ((xx - yy).powi(2) + (yy - zz).powi(2) + (zz - xx).powi(2))
        + 3.0 * (xy * xy + xz * xz + yz * yz))
        .sqrt()
}

pub(crate) fn normal_stress(s: &[f64; 6], n: Vec3) -> f64 {
    let [xx, yy, zz, xy, xz, yz] = *s;
    xx * n[0] * n[0]
        + yy * n[1] * n[1]
        + zz * n[2] * n[2]
        + 2.0 * (xy * n[0] * n[1] + xz * n[0] * n[2] + yz * n[1] * n[2])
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

/// Solve `problem` once at mesh size `h` inside `work_dir`.
pub(crate) fn solve_level(
    tools: &Toolchain,
    problem: &Problem<'_>,
    h: f64,
    exclusion_distance: f64,
    limits: &Limits,
    work_dir: &Path,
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
        element_cap: limits.element_cap,
        timeout: limits.timeout,
    };
    let mesh = mesh_geometry(tools, problem.geometry, &opts, work_dir)?;
    let t_mesh = t0.elapsed();

    let t1 = Instant::now();
    let facets = mesh.boundary_facets();
    let tri = |f: &crate::mesh::BoundaryFacet| {
        [
            mesh.nodes[f.nodes[0] as usize],
            mesh.nodes[f.nodes[1] as usize],
            mesh.nodes[f.nodes[2] as usize],
        ]
    };
    let boundary = TriangleIndex::new(facets.iter().map(tri));
    let levels = shell_levels(&mesh, &boundary, problem.print.shell_depth());
    let resolved = resolve(problem.case, &mesh, &facets)?;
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
    let fixture_index =
        TriangleIndex::new(resolved.fixture_facets.iter().map(|&i| tri(&facets[i])));
    let excluded: Vec<bool> = if exclusion_distance > 0.0 {
        mesh.nodes
            .iter()
            .map(|&p| fixture_index.within(p, exclusion_distance))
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
    let mut sf_field = vec![f64::INFINITY; n];
    let mut best_vm: Option<Extremum> = None;
    let mut best_ln: Option<Extremum> = None;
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
        let sn = normal_stress(&s, build_axis);
        let sf_vm = if vm > 0.0 { s_xy / vm } else { f64::INFINITY };
        let sf_n = if sn > 0.0 { s_z / sn } else { f64::INFINITY };
        stress[node] = s;
        vm_field[node] = vm;
        ln_field[node] = sn;
        sf_field[node] = sf_vm.min(sf_n);
        if excluded[node] {
            continue;
        }
        let loc = mesh.nodes[node];
        if best_vm.is_none_or(|b| vm > b.value) {
            best_vm = Some(Extremum {
                value: vm,
                location: loc,
                zone: Some(zone),
            });
        }
        if best_ln.is_none_or(|b| sn > b.value) {
            best_ln = Some(Extremum {
                value: sn,
                location: loc,
                zone: Some(zone),
            });
        }
        for (sf, direction, st, strength) in [
            (sf_vm, StressDirection::InPlane, vm, s_xy),
            (sf_n, StressDirection::LayerNormal, sn, s_z),
        ] {
            if best_sf.is_none_or(|b| sf < b.value) {
                best_sf = Some(SafetyFactor {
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
    let (Some(max_von_mises), Some(max_layer_normal), Some(safety_factor)) =
        (best_vm, best_ln, best_sf)
    else {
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
        max_layer_normal,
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
        assert!((normal_stress(&uniaxial, [1.0, 0.0, 0.0]) - 10.0).abs() < 1e-12);
        assert!(normal_stress(&uniaxial, [0.0, 0.0, 1.0]).abs() < 1e-12);
        let d = std::f64::consts::FRAC_1_SQRT_2;
        assert!((normal_stress(&shear, [d, d, 0.0]) - 5.0).abs() < 1e-12);
    }
}
