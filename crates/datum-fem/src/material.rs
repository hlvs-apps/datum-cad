//! The approximate print-aware material model (scope record (b), D1: "FEM
//! approximate with print-setting assumptions such as perimeters + 20 %
//! infill"; slicer-exact structure is out of scope, R16 / D18).
//!
//! Two zones per part:
//!
//! * **Shell** — material within the shell depth (`perimeters × line_width`)
//!   of the part boundary: solid printed material, Young's modulus `E`.
//! * **Infill** — everything deeper: an isotropic smeared material with
//!   `E · infill^k` ([`PrintModel::infill_ratio`]).
//!
//! ## Per element: shell volume fraction
//!
//! Each tetrahedron gets the shell volume fraction `φ` it contains, measured
//! by sampling the centroids of its 64 equal-volume sub-tetrahedra (two
//! levels of red refinement) against the distance to the boundary, and the
//! Voigt (parallel) mix `E_e = E · (φ + (1 − φ) · infill^k)`
//! ([`PrintModel::stiffness_ratio`]). Where the mesh resolves the shell this
//! is exactly the two-zone model (φ is 0 or 1); where elements are coarser
//! than the shell depth it keeps the shell's stiffness in the boundary
//! element layer instead of dropping or inflating it.
//!
//! Why not "element centroid within the shell depth → solid": on a mesh
//! coarser than the shell depth (0.9 mm for two 0.45 mm perimeters) only a
//! few scattered boundary elements qualify, so the part's stiffness and peak
//! stresses swing by 30–60 % between `h` and `0.6·h` and the convergence
//! gate reports every infill < 100 % analysis as NON-CONVERGED (measured with
//! gmsh 4.12.1 / ccx 2.21 while building this crate). The volume fraction
//! converges to the same two-zone model under refinement.
//!
//! ## Strength: strain equivalence
//!
//! The material (wall / strand) stress of an element is its smeared stress
//! scaled back to solid: `σ* = σ · E / E_e` (= `E · ε`; in a pure-shell
//! element `σ* = σ`). The infill fails when its smeared strain reaches the
//! solid's failure strain, so one criterion holds for both zones:
//!
//! * in-plane: von Mises of `σ*` against the XY tensile strength;
//! * interlayer: the traction of `σ*` on the layer plane — normal `σn` and
//!   shear `τ` — as `√(max(σn, 0)² + 3τ²)` against the reduced Z tensile
//!   strength (layer-normal or layer-shear mode, see [`crate::solve`]).
//!
//! The reported stresses ([`crate::Solution::max_von_mises`],
//! [`crate::Solution::max_interlayer`], …) are these material stresses.

use crate::error::FemError;
use crate::geom::{norm, Vec3};

/// Default infill stiffness exponent `k` in `E_infill = E · infill^k`.
///
/// `2.0` is the Gibson–Ashby bending-dominated cellular-solid scaling
/// (`E*/E_s ≈ (ρ*/ρ_s)²`, L. J. Gibson & M. F. Ashby, *Cellular Solids*,
/// 2nd ed., Cambridge University Press 1997, ch. 5). Stretch-dominated infill
/// patterns (grid, triangles under in-plane load) are closer to `k ≈ 1`;
/// `2.0` is the conservative (more compliant) choice.
pub const DEFAULT_INFILL_STIFFNESS_EXPONENT: f64 = 2.0;

/// Smallest infill stiffness ratio used (stands in for an empty, 0 %
/// infill interior so the stiffness matrix stays non-singular; the shell
/// then carries the load).
pub const MIN_INFILL_STIFFNESS_RATIO: f64 = 1e-6;

/// Number of sub-tetrahedron samples per element for the shell volume
/// fraction; fractions are multiples of `1 / SHELL_SAMPLES`.
pub const SHELL_SAMPLES: usize = 64;

/// Isotropic linear-elastic bulk material with directional strength (MPa).
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Material {
    /// Name used in reports.
    pub name: String,
    /// Young's modulus of solid printed material, MPa.
    pub youngs_modulus: f64,
    /// Poisson's ratio (0 ≤ ν < 0.5).
    pub poisson_ratio: f64,
    /// Tensile strength in the layer plane (XY), MPa.
    pub tensile_strength_xy: f64,
    /// Tensile strength across layers (along build Z), MPa. Typically a
    /// fraction of the XY strength for FDM parts.
    pub tensile_strength_z: f64,
}

/// Print settings that drive the zone model.
#[derive(Debug, Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PrintModel {
    /// Number of perimeter (wall) lines, ≥ 1.
    pub perimeters: u32,
    /// Extrusion line width, mm (> 0).
    pub line_width: f64,
    /// Infill density, 0..=1 (1 = solid).
    pub infill: f64,
    /// Exponent `k` of the infill stiffness `E · infill^k`
    /// ([`DEFAULT_INFILL_STIFFNESS_EXPONENT`]).
    pub infill_exponent: f64,
    /// The build (layer-stacking) direction in the part frame, a unit vector
    /// (part-local +Z in datum).
    pub build_axis: Vec3,
}

impl PrintModel {
    /// A fully solid part (100 % infill) printed along +Z: the zone model
    /// reduces to one isotropic material (strength still directional).
    pub fn solid() -> PrintModel {
        PrintModel {
            perimeters: 1,
            line_width: 0.4,
            infill: 1.0,
            infill_exponent: DEFAULT_INFILL_STIFFNESS_EXPONENT,
            build_axis: [0.0, 0.0, 1.0],
        }
    }

    /// Shell depth `perimeters × line_width`, mm.
    pub fn shell_depth(&self) -> f64 {
        self.perimeters as f64 * self.line_width
    }

    /// Stiffness ratio of the infill zone, `max(infill^k, 1e-6)`.
    pub fn infill_ratio(&self) -> f64 {
        self.infill
            .powf(self.infill_exponent)
            .max(MIN_INFILL_STIFFNESS_RATIO)
    }

    /// Mesh-size guidance for parts with infill < 1: `1.2 × shell_depth`.
    ///
    /// The volume-fraction model converges from above (coarse meshes smear
    /// the shell inward: more deflection, more stress — the conservative
    /// side). Measured with gmsh 4.12.1 / ccx 2.21: a 12 mm box beam with a
    /// 1.5 mm shell changed 0.3 % in peak stress between h = 1.2·d and
    /// 0.72·d; a 10 mm beam with a 0.9 mm shell still changed 23 % between
    /// h = 1.67·d and 1.0·d. On coarser meshes the one-sided convergence
    /// gate reports the larger (base-mesh) value as a
    /// [`crate::Bound::MeshLimitedUpperBound`]; refining tightens it.
    pub fn resolving_mesh_size(&self) -> f64 {
        1.2 * self.shell_depth()
    }

    /// Stiffness ratio `E_e / E` of an element with shell volume fraction
    /// `phi` (Voigt mix): `phi + (1 − phi) · infill_ratio`.
    pub fn stiffness_ratio(&self, phi: f64) -> f64 {
        phi + (1.0 - phi) * self.infill_ratio()
    }
}

/// The material zone label of an element (for reports and VTU): shell when
/// at least half its volume is within the shell depth.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum Zone {
    /// Shell volume fraction ≥ 1/2: mostly solid walls.
    Shell,
    /// Shell volume fraction < 1/2: mostly infill.
    Infill,
}

impl Zone {
    /// Index used in the VTU `zone` cell array (0 shell, 1 infill).
    pub fn index(self) -> usize {
        match self {
            Zone::Shell => 0,
            Zone::Infill => 1,
        }
    }

    /// The label of a shell-fraction level `k / SHELL_SAMPLES`.
    pub fn of_level(k: u8) -> Zone {
        if 2 * k as usize >= SHELL_SAMPLES {
            Zone::Shell
        } else {
            Zone::Infill
        }
    }
}

/// The shell fraction of level `k` (`k / SHELL_SAMPLES`).
pub fn level_fraction(k: u8) -> f64 {
    k as f64 / SHELL_SAMPLES as f64
}

/// Barycentric centroids of the 64 equal-volume sub-tetrahedra of two levels
/// of red refinement of the reference tetrahedron (deterministic order).
pub(crate) fn sub_tet_centroids() -> Vec<[f64; 4]> {
    type Tet = [[f64; 4]; 4];
    fn mid(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
        [
            (a[0] + b[0]) / 2.0,
            (a[1] + b[1]) / 2.0,
            (a[2] + b[2]) / 2.0,
            (a[3] + b[3]) / 2.0,
        ]
    }
    fn split(t: &Tet) -> [Tet; 8] {
        let [v0, v1, v2, v3] = *t;
        let (m01, m02, m03) = (mid(v0, v1), mid(v0, v2), mid(v0, v3));
        let (m12, m13, m23) = (mid(v1, v2), mid(v1, v3), mid(v2, v3));
        [
            [v0, m01, m02, m03],
            [v1, m01, m12, m13],
            [v2, m02, m12, m23],
            [v3, m03, m13, m23],
            // Inner octahedron split along the m02–m13 diagonal.
            [m02, m13, m01, m12],
            [m02, m13, m12, m23],
            [m02, m13, m23, m03],
            [m02, m13, m03, m01],
        ]
    }
    let root: Tet = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [0.0, 0.0, 0.0, 1.0],
    ];
    let mut out = Vec::with_capacity(SHELL_SAMPLES);
    for child in split(&root) {
        for grand in split(&child) {
            let mut c = [0.0; 4];
            for v in grand {
                for k in 0..4 {
                    c[k] += v[k] / 4.0;
                }
            }
            out.push(c);
        }
    }
    out
}

/// Validate material + print settings; returns the normalized build axis.
pub(crate) fn check(material: &Material, print: &PrintModel) -> Result<Vec3, FemError> {
    let pos = |v: f64| v.is_finite() && v > 0.0;
    if !pos(material.youngs_modulus) {
        return Err(FemError::invalid(format!(
            "material `{}`: Young's modulus must be > 0 MPa",
            material.name
        )));
    }
    if !(material.poisson_ratio.is_finite() && (0.0..0.5).contains(&material.poisson_ratio)) {
        return Err(FemError::invalid(format!(
            "material `{}`: Poisson's ratio must be in [0, 0.5)",
            material.name
        )));
    }
    if !pos(material.tensile_strength_xy) || !pos(material.tensile_strength_z) {
        return Err(FemError::invalid(format!(
            "material `{}`: tensile strengths must be > 0 MPa",
            material.name
        )));
    }
    if print.perimeters < 1 {
        return Err(FemError::invalid("print settings: perimeters must be ≥ 1"));
    }
    if !pos(print.line_width) {
        return Err(FemError::invalid(
            "print settings: line width must be > 0 mm",
        ));
    }
    if !(print.infill.is_finite() && (0.0..=1.0).contains(&print.infill)) {
        return Err(FemError::invalid(format!(
            "print settings: infill must be in 0..=1, got {}",
            print.infill
        )));
    }
    if !pos(print.infill_exponent) {
        return Err(FemError::invalid(
            "print settings: infill stiffness exponent must be > 0",
        ));
    }
    let n = norm(print.build_axis);
    if !(n.is_finite() && (n - 1.0).abs() <= 1e-6) {
        return Err(FemError::invalid(format!(
            "print settings: build axis must be a unit vector, got {:?}",
            print.build_axis
        )));
    }
    Ok([
        print.build_axis[0] / n,
        print.build_axis[1] / n,
        print.build_axis[2] / n,
    ])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sub_tet_centroids_are_an_equal_volume_rule() {
        let pts = sub_tet_centroids();
        assert_eq!(pts.len(), SHELL_SAMPLES);
        // Mean of the centroids = element centroid (equal volumes).
        for k in 0..4 {
            let mean: f64 = pts.iter().map(|p| p[k]).sum::<f64>() / pts.len() as f64;
            assert!((mean - 0.25).abs() < 1e-12);
        }
        // Integrates linear and quadratic monomials exactly? Linear exactly:
        // ∫L1 dV / V = 1/4 (checked above). Every point is interior.
        for p in &pts {
            assert!(p.iter().all(|&c| c > 0.0 && c < 1.0));
            assert!((p.iter().sum::<f64>() - 1.0).abs() < 1e-12);
        }
    }

    #[test]
    fn stiffness_mix() {
        let p = PrintModel {
            infill: 0.2,
            ..PrintModel::solid()
        };
        assert!((p.infill_ratio() - 0.04).abs() < 1e-15);
        assert_eq!(p.stiffness_ratio(1.0), 1.0);
        assert!((p.stiffness_ratio(0.0) - 0.04).abs() < 1e-15);
        assert!((p.stiffness_ratio(0.5) - 0.52).abs() < 1e-15);
        let hollow = PrintModel {
            infill: 0.0,
            ..PrintModel::solid()
        };
        assert_eq!(hollow.infill_ratio(), MIN_INFILL_STIFFNESS_RATIO);
        assert_eq!(Zone::of_level(32), Zone::Shell);
        assert_eq!(Zone::of_level(31), Zone::Infill);
    }
}
