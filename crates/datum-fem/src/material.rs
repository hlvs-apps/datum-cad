//! The approximate print-aware material model (scope record (b), D1: "FEM
//! approximate with print-setting assumptions such as perimeters + 20 %
//! infill"; slicer-exact structure is out of scope, R16 / D18).
//!
//! Two zones per part:
//!
//! * **Shell** — elements whose centroid lies within the shell depth
//!   (`perimeters × line_width`) of the part boundary: solid material.
//! * **Infill** — all other elements: an isotropic smeared material with
//!   Young's modulus `E · infill^k`.
//!
//! Strength checks (see [`crate::Solution::safety_factor`]):
//!
//! * in-plane: von Mises stress against the XY tensile strength;
//! * layer-normal: the normal stress along the build axis (tension only)
//!   against the reduced Z tensile strength.
//!
//! In the infill zone both strengths are scaled by the same `infill^k` as the
//! stiffness. That is a strain-equivalence assumption: the smeared infill
//! fails when its smeared strain reaches the solid's failure strain
//! `σ_f / E` (its strands carry the solid stress at that strain).
//!
//! Caveat: the zone split is decided per element, so it is only as fine as
//! the mesh. With a mesh size much larger than the shell depth, the boundary
//! element layer stands in for the shell; [`crate::Solution`] reports the
//! shell / infill element counts so callers can see it.

use crate::error::FemError;
use crate::geom::{norm, Vec3};

/// Default infill stiffness exponent `k` in `E_infill = E · infill^k`.
///
/// `2.0` is the Gibson–Ashby bending-dominated cellular-solid scaling
/// (`E*/E_s ≈ (ρ*/ρ_s)²`, L. J. Gibson & M. F. Ashby, *Cellular Solids*,
/// 2nd ed., Cambridge University Press 1997, §5.3). Stretch-dominated infill
/// patterns (grid, triangles, gyroid under in-plane load) are closer to
/// `k ≈ 1`; `2.0` is the conservative (more compliant) choice.
pub const DEFAULT_INFILL_STIFFNESS_EXPONENT: f64 = 2.0;

/// Smallest infill stiffness ratio used (stands in for an empty, 0 %
/// infill interior so the stiffness matrix stays non-singular; the shell
/// then carries the load).
pub const MIN_INFILL_STIFFNESS_RATIO: f64 = 1e-6;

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

    /// Stiffness (and strength) ratio of the infill zone, `max(infill^k, 1e-6)`.
    pub fn infill_ratio(&self) -> f64 {
        self.infill
            .powf(self.infill_exponent)
            .max(MIN_INFILL_STIFFNESS_RATIO)
    }
}

/// The material zone of an element.
#[derive(
    Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum Zone {
    /// Within the shell depth of the boundary: solid material.
    Shell,
    /// Interior: smeared infill material.
    Infill,
}

impl Zone {
    /// Both zones, in element-set order.
    pub const ALL: [Zone; 2] = [Zone::Shell, Zone::Infill];

    /// Index used in per-zone arrays and the VTU `zone` cell array (0 shell, 1 infill).
    pub fn index(self) -> usize {
        match self {
            Zone::Shell => 0,
            Zone::Infill => 1,
        }
    }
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
