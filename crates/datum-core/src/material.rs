//! A small, cited table of engineering materials — density, relative cost, and
//! (W2) MECHANICAL properties for FEM, joint sizing and `part.material = petg;`.
//!
//! Milestone 5's optimizers turn a measured `volume` (mm³, via
//! [`crate::geom::GeometryBackend::volume`]) into a MASS (`mass = volume *
//! density`) and a relative COST, so they can choose a material from a mass /
//! cost constraint. This is the kernel-agnostic data the material-selection
//! optimizer reads; it lives in Rust (not `.datum` source) deliberately, so the
//! durable table survives the planned language-surface "v2" rewrite.
//!
//! ## Units (frozen, to match the rest of the IR)
//!
//! The IR canonicalizes lengths in **millimetres**, so a measured volume is in
//! **mm³**. To keep the mass arithmetic a single clean multiply, every density is
//! stored in **grams per cubic millimetre (g/mm³)** — i.e. the familiar g/cm³
//! figure divided by 1000 (since 1 cm³ = 1000 mm³). [`Material::density_g_per_cm3`]
//! reports the human-facing g/cm³ value; [`Material::density_g_per_mm3`] is what
//! the mass formula uses. So:
//!
//! ```text
//!   mass_g = volume_mm3 * density_g_per_mm3
//!          = volume_mm3 * (density_g_per_cm3 / 1000)
//! ```
//!
//! ## Cited densities (g/cm³)
//!
//! These are nominal handbook values for the common datum-cad fabrication /
//! purchased materials. Each citation is the source the figure is taken from:
//!
//!  - **PLA** ≈ 1.24 g/cm³ — a standard FDM thermoplastic. (Polylactic acid bulk
//!    density; NatureWorks Ingeo 3D850 technical data sheet lists 1.24 g/cm³.)
//!  - **ABS** ≈ 1.04 g/cm³ — a standard FDM thermoplastic. (Acrylonitrile
//!    butadiene styrene; typical grade ≈ 1.04 g/cm³, e.g. MatWeb "Overview of
//!    materials for ABS".)
//!  - **Aluminium 6061** ≈ 2.70 g/cm³ — a common wrought aluminium alloy.
//!    (ASM/MatWeb Aluminum 6061-T6 lists 2.70 g/cm³.)
//!  - **Steel (mild / low-carbon, e.g. AISI 1018)** ≈ 7.85 g/cm³.
//!    (MatWeb AISI 1018 steel lists 7.87 g/cm³; 7.85 is the textbook round figure.)
//!
//! ## Relative cost factor (dimensionless)
//!
//! `cost_factor` is a RELATIVE, dimensionless figure — NOT a currency price (real
//! prices swing with market, form, and quantity, so a hard price would be a guess
//! we refuse to encode). It is normalized so the cheapest tabulated material,
//! **PLA, is `1.0`**, and the others are an order-of-magnitude ratio of typical
//! per-kilogram material cost relative to PLA. These are deliberately coarse,
//! defensible ratios (a "PLA is cheap, aluminium is pricier, steel by weight is
//! cheap but dense" ordering), documented as approximate:
//!
//!  - PLA            1.0   (reference: a cheap consumer FDM filament)
//!  - ABS            1.0   (≈ PLA per kg)
//!  - Aluminium 6061 6.0   (≈ several× filament per kg as raw alloy stock)
//!  - Steel (mild)   2.0   (cheap per kg as raw stock, but see note)
//!
//! The optimizer can score either MASS (`volume * density`) or a relative MATERIAL
//! COST. A relative material-cost proxy is `mass_g * cost_factor` (more material ×
//! a pricier material = costlier); the table exposes both inputs and the
//! optimizer composes them. We are explicit that this is a coarse RELATIVE model,
//! not a quote.
//!
//! **PETG** (added in W2): 1.27 g/cm³ [unverified — the sheet's link is 404] (Prusament PETG technical data sheet,
//! Prusa Polymers 2020, *Specific Gravity*, ISO 1183); cost factor 1.0 (Prusament PLA
//! and PETG list at the same price per kg). It sits between PLA and aluminium in the
//! lightest-first order, so the material optimizer's choice for any MASS budget is
//! unchanged (ABS, the lightest and cheapest, still wins whenever anything fits). The
//! API-only `MinDensityGCm3` stub strength proxy DID change (W2 review): a minimum
//! density in `(1.24, 1.27]` g/cm³ now admits PETG, which then wins on mass and cost —
//! before W2 only the metals qualified there. Every tabulated material is a candidate
//! whatever the design's process (the proxy is process-blind by design; a metal on an
//! `fdm` part is the evaluator's E0708, not the optimizer's concern).
//!
//! ## Source idents
//!
//! `part.material = <ident>;` names a material by its [`Material::ident`]: `pla`,
//! `petg`, `abs`, `aluminium_6061`, `mild_steel`.
//!
//! ## Mechanical properties ([`Mechanical`], W2 / OV4)
//!
//! Typed [`Quantity`]s in the canonical mm–N–MPa system. The full table with every
//! source is `docs/MATERIALS.md`; in short:
//!
//! - **FDM filaments** (PLA, PETG, ABS) — values of PRINTED test specimens from one
//!   manufacturer data sheet each: Prusament PLA TDS v1.0 (2018-09-20) and Prusament
//!   PETG TDS (2020) (ISO 527-1, printed horizontal + vertical-Z), Polymaker PolyLite
//!   ABS TDS V5.2 (ISO 527, X-Y + Z). Elongation at break where the primary sheet has
//!   none: Ultimaker PLA TDS v3.006, Polymaker PolyLite PETG TDS V5.2.
//! - **`tensile_strength_z`** is the across-layer (build +Z) strength; FDM prints are
//!   weakest there.
//! - **`interlayer_shear_strength`** — no consistent published value: DERIVED
//!   conservatively as `tensile_strength_z / √3` (the von Mises shear/tension ratio),
//!   below the brittle-bond maximum-principal-stress estimate `τ = σ_z`; the same
//!   criterion `datum-fem` applies (`√(σn² + 3τ²) ≤ S_z`). [estimated]
//! - **Permissible snap strain** (OV4: an ELASTIC-limit value, never elongation at
//!   break): Bayer MaterialScience, *Snap-Fit Joints for Plastics — A Design Guide*
//!   (2005), p. 11: for a single brief snap, amorphous polymers to ~70 % of the yield
//!   strain; materials without a distinct yield point ~½ the elongation at break;
//!   Table 2: for frequent separation and rejoining use ~60 % of the single value.
//!   PLA/PETG: `0.7 × ε_yield` (printed horizontal); ABS (no yield point in its sheet):
//!   `0.5 × ε_break`. Metals: none tabulated (snap sizing is then Indeterminate).
//! - **`z_knockdown`** — the factor on an XY allowable for fibres crossing layers: the
//!   SMALLER of the Z/XY strength ratio and the Z/XY yield-strain ratio (where both are
//!   published), so it is safe for strength AND strain checks. Metals: 1.
//! - **Metals** are isotropic: `tensile_strength_xy = tensile_strength_z` = the
//!   YIELD strength (the design allowable), shear = yield / √3 (von Mises).
//!
//! These are typical values of the cited sheets, NOT design minima; cross-brand spread
//! is large (PolyLite PETG V5.2 reports 13.4 MPa across layers vs Prusament's 30 MPa).
//! Calibrate critical parts with test coupons.

use crate::units::{Dimension, Quantity};

/// A `Stress` in MPa, for the const table.
const fn mpa(value: f64) -> Quantity {
    Quantity {
        value,
        dim: Dimension::Stress,
    }
}

/// A unit-less ratio, for the const table.
const fn ratio(value: f64) -> Quantity {
    Quantity {
        value,
        dim: Dimension::Dimensionless,
    }
}

/// The across-layer single-snap strain is at most this fraction of the across-layer
/// elongation at break (the Bayer guide's "about half the elongation at break" for a
/// material without a distinct yield point — a layer bond has none).
pub const ACROSS_LAYER_BREAK_FRACTION: f64 = 0.5;

/// `1/√3` — the von Mises shear-to-tension strength ratio.
const INV_SQRT3: f64 = 0.577_350_269_189_625_8;

/// The MECHANICAL properties of a [`Material`] (W2), as typed [`Quantity`]s in
/// canonical units: stresses in MPa (`Stress`), strains/ratios `Dimensionless`
/// (`0.052` = 5.2 %). See the module docs for the sources and derivations.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Mechanical {
    /// Young's modulus `E` of the solid (printed) material.
    pub youngs_modulus: Quantity,
    /// Poisson's ratio `ν`.
    pub poisson_ratio: Quantity,
    /// Tensile strength in the layer plane (XY) — the design allowable (yield).
    pub tensile_strength_xy: Quantity,
    /// Tensile strength across layers (build +Z).
    pub tensile_strength_z: Quantity,
    /// Interlayer SHEAR strength (along the layer plane).
    pub interlayer_shear_strength: Quantity,
    /// Elongation at break (a FRACTURE strain — never a snap allowable), in the layer
    /// plane (XY) for a filament.
    pub elongation_at_break: Quantity,
    /// Elongation at break ACROSS layers (build +Z): the published Z value where the
    /// cited sheet has one, else [`Self::elongation_at_break`] × [`Self::z_knockdown`]
    /// [derived]. Metals: the isotropic value. Caps the across-layer snap strain.
    pub elongation_at_break_z: Quantity,
    /// Permissible (recoverable) strain of a snap joint assembled ONCE; `None` when
    /// no value is tabulated (metals).
    pub snap_strain_single: Option<Quantity>,
    /// Permissible strain of a snap joint separated and rejoined REPEATEDLY.
    pub snap_strain_repeated: Option<Quantity>,
    /// Factor on an XY allowable (strength or strain) for fibres crossing layers.
    pub z_knockdown: Quantity,
    /// Whether this is an FDM filament (an `fdm` part may only use one).
    pub fdm_filament: bool,
    /// Provenance of the mechanical values (for reports).
    pub source: &'static str,
}

/// The plain-number material inputs of the FEM engine — `datum_fem::Material`
/// field for field (MPa), plus the interlayer shear strength — so the FEM
/// integration is a straight mapping without `datum-core` depending on `datum-fem`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FemMaterialInputs {
    /// Report name (`Material::name`).
    pub name: &'static str,
    /// Young's modulus, MPa.
    pub youngs_modulus: f64,
    /// Poisson's ratio.
    pub poisson_ratio: f64,
    /// XY tensile strength, MPa.
    pub tensile_strength_xy: f64,
    /// Z (across-layer) tensile strength, MPa.
    pub tensile_strength_z: f64,
    /// Interlayer shear strength, MPa (`tensile_strength_z / √3` for the filaments).
    pub interlayer_shear_strength: f64,
}

/// The result of reading a material property by name ([`Material::property`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum PropertyValue {
    /// The tabulated value.
    Known(Quantity),
    /// A real property this material does not tabulate (a metal's snap strain).
    NotTabulated,
    /// No property of that name.
    NoSuchProperty,
}

/// A tabulated engineering material: a name, a density, and a relative cost
/// factor. All fields are plain data; the table ([`MATERIALS`]) is a `&'static`
/// slice in a fixed, deterministic order (never a `HashMap`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    /// A short, stable, human-readable name (e.g. `"PLA"`, `"Aluminium 6061"`).
    pub name: &'static str,
    /// The source ident naming it in `part.material = <ident>;` (`"petg"`).
    pub ident: &'static str,
    /// The material's nominal density in **grams per cubic centimetre (g/cm³)** —
    /// the familiar handbook figure. The mass formula uses
    /// [`Material::density_g_per_mm3`] (this / 1000) so a mm³ volume yields grams.
    pub density_g_cm3: f64,
    /// A RELATIVE, dimensionless cost factor, normalized so the cheapest tabulated
    /// material (PLA) is `1.0`. NOT a currency price — see the module docs.
    pub cost_factor: f64,
    /// A short provenance note citing the density's source (for reports).
    pub source: &'static str,
    /// The mechanical properties (W2). A `&'static` reference into the table keeps
    /// `Material` a small `Copy` value (it travels inside optimizer results).
    pub mechanical: &'static Mechanical,
}

impl Material {
    /// The density as a typed `Density` [`Quantity`] in the canonical t/mm³
    /// (1 g/cm³ = 1e-9 t/mm³) — what the language's `petg.density` reads.
    pub fn density(&self) -> Quantity {
        Quantity::new(self.density_g_cm3 * 1e-9, Dimension::Density)
    }

    /// Whether this is an FDM filament (an `fdm` part may only use one).
    pub fn fdm_filament(&self) -> bool {
        self.mechanical.fdm_filament
    }

    /// The FEM engine's material inputs (see [`FemMaterialInputs`]).
    pub fn fem_inputs(&self) -> FemMaterialInputs {
        let m = self.mechanical;
        FemMaterialInputs {
            name: self.name,
            youngs_modulus: m.youngs_modulus.value,
            poisson_ratio: m.poisson_ratio.value,
            tensile_strength_xy: m.tensile_strength_xy.value,
            tensile_strength_z: m.tensile_strength_z.value,
            interlayer_shear_strength: m.interlayer_shear_strength.value,
        }
    }

    /// The permissible snap strain for a joint assembled once (`repeated = false`)
    /// or repeatedly. When the finger's bending strain runs ACROSS layers the XY value
    /// is scaled by the Z knockdown AND capped so the single-snap value is at most
    /// [`ACROSS_LAYER_BREAK_FRACTION`] of the across-layer elongation at break (the
    /// repeated value keeps its ratio to the single one) — W2 review: PETG's
    /// `0.0357 × 0.490 = 1.75 %` exceeded its 1.3 % Z break strain. `None` when none is
    /// tabulated (metals).
    pub fn snap_strain(&self, repeated: bool, across_layers: bool) -> Option<Quantity> {
        let m = self.mechanical;
        let base = if repeated {
            m.snap_strain_repeated
        } else {
            m.snap_strain_single
        }?;
        let factor = if across_layers {
            let single = m.snap_strain_single?.value;
            let cap = ACROSS_LAYER_BREAK_FRACTION * m.elongation_at_break_z.value;
            m.z_knockdown.value.min(cap / single)
        } else {
            1.0
        };
        Some(Quantity::ratio(base.value * factor))
    }

    /// A language-readable property (`petg.youngs_modulus`), by name.
    pub fn property(&self, name: &str) -> PropertyValue {
        let m = self.mechanical;
        let value = match name {
            "density" => Some(self.density()),
            "youngs_modulus" => Some(m.youngs_modulus),
            "poisson_ratio" => Some(m.poisson_ratio),
            "tensile_strength_xy" => Some(m.tensile_strength_xy),
            "tensile_strength_z" => Some(m.tensile_strength_z),
            "interlayer_shear_strength" => Some(m.interlayer_shear_strength),
            "elongation_at_break" => Some(m.elongation_at_break),
            "elongation_at_break_z" => Some(m.elongation_at_break_z),
            "snap_strain_single" => m.snap_strain_single,
            "snap_strain_repeated" => m.snap_strain_repeated,
            "z_knockdown" => Some(m.z_knockdown),
            _ => return PropertyValue::NoSuchProperty,
        };
        match value {
            Some(q) => PropertyValue::Known(q),
            None => PropertyValue::NotTabulated,
        }
    }

    /// The density in g/cm³ (the human-facing handbook figure).
    pub fn density_g_per_cm3(&self) -> f64 {
        self.density_g_cm3
    }

    /// The density in **g/mm³** — the figure the mass formula multiplies a mm³
    /// volume by. `1 cm³ = 1000 mm³`, so this is `density_g_cm3 / 1000`.
    pub fn density_g_per_mm3(&self) -> f64 {
        self.density_g_cm3 / 1000.0
    }

    /// The mass in **grams** of a solid of `volume_mm3` cubic millimetres made of
    /// this material: `mass = volume * density`. Returns `None` for a non-finite
    /// or negative volume (never a fabricated number) — the optimizer treats a
    /// `None` mass as unavailable, exactly as it treats a backend measurement
    /// failure.
    pub fn mass_grams(&self, volume_mm3: f64) -> Option<f64> {
        if !volume_mm3.is_finite() || volume_mm3 < 0.0 {
            return None;
        }
        let m = volume_mm3 * self.density_g_per_mm3();
        if m.is_finite() {
            Some(m)
        } else {
            None
        }
    }

    /// A coarse RELATIVE material-cost proxy for a solid of `volume_mm3`:
    /// `mass_grams * cost_factor` (more material × a pricier material = costlier).
    /// Dimensionless and relative — NOT a currency figure (see the module docs).
    /// `None` mirrors [`Material::mass_grams`] (a bad volume yields no cost).
    pub fn relative_cost(&self, volume_mm3: f64) -> Option<f64> {
        self.mass_grams(volume_mm3).map(|m| m * self.cost_factor)
    }
}

/// The language-readable material properties and their dimensions, in
/// documentation order (`petg.<name>`; typeck reads the dimension from here).
pub const MATERIAL_PROPERTIES: [(&str, Dimension); 11] = [
    ("density", Dimension::Density),
    ("youngs_modulus", Dimension::Stress),
    ("poisson_ratio", Dimension::Dimensionless),
    ("tensile_strength_xy", Dimension::Stress),
    ("tensile_strength_z", Dimension::Stress),
    ("interlayer_shear_strength", Dimension::Stress),
    ("elongation_at_break", Dimension::Dimensionless),
    ("elongation_at_break_z", Dimension::Dimensionless),
    ("snap_strain_single", Dimension::Dimensionless),
    ("snap_strain_repeated", Dimension::Dimensionless),
    ("z_knockdown", Dimension::Dimensionless),
];

/// The dimension of the language-readable material property `name`, if any.
pub fn property_dimension(name: &str) -> Option<Dimension> {
    if name == "shear_modulus" {
        return Some(Dimension::Stress);
    }
    MATERIAL_PROPERTIES
        .iter()
        .find(|(n, _)| *n == name)
        .map(|(_, d)| *d)
}

/// The material table, in a fixed, deterministic order (lightest → densest, which
/// is also a stable, reproducible iteration order). A `&'static` slice, never a
/// `HashMap`, so any selection over it is reproducible.
///
/// The densities are nominal handbook figures (g/cm³) and the cost factors are
/// coarse RELATIVE ratios normalized to PLA = 1.0 — see the module docs for the
/// citation of each density and the meaning of the cost factor.
pub static MATERIALS: &[Material] = &[
    Material {
        name: "ABS",
        ident: "abs",
        // Acrylonitrile butadiene styrene, typical FDM grade.
        density_g_cm3: 1.04,
        cost_factor: 1.0,
        source: "ABS thermoplastic, ~1.04 g/cm³ (MatWeb 'Overview of materials for ABS')",
        // Polymaker PolyLite ABS TDS V5.2 (ISO 527, printed X-Y / Z): E 2174 MPa,
        // strength 33.3 / 25.4 MPa, elongation at break 2.7 % / 2.4 %. No yield point
        // in the sheet -> snap = 0.5 x elongation at break (Bayer guide).
        mechanical: &Mechanical {
            youngs_modulus: mpa(2174.0),
            poisson_ratio: ratio(0.35),
            tensile_strength_xy: mpa(33.3),
            tensile_strength_z: mpa(25.4),
            interlayer_shear_strength: mpa(25.4 * INV_SQRT3),
            elongation_at_break: ratio(0.027),
            // PolyLite ABS TDS V5.2, Z.
            elongation_at_break_z: ratio(0.024),
            snap_strain_single: Some(ratio(0.5 * 0.027)),
            snap_strain_repeated: Some(ratio(0.6 * 0.5 * 0.027)),
            // min(25.4 / 33.3 strength, 2.4 / 2.7 break strain)
            z_knockdown: ratio(25.4 / 33.3),
            fdm_filament: true,
            source: "Polymaker PolyLite ABS TDS V5.2; snap strain per Bayer snap-fit guide (2005)",
        },
    },
    Material {
        name: "PLA",
        ident: "pla",
        // Polylactic acid, a standard FDM thermoplastic.
        density_g_cm3: 1.24,
        cost_factor: 1.0,
        source: "PLA (polylactic acid), 1.24 g/cm³ (NatureWorks Ingeo 3D850 TDS)",
        // Prusament PLA TDS v1.0 (ISO 527-1, printed horizontal / vertical Z):
        // E 2.2 GPa, yield 50.8 / 37.6 MPa, yield strain 2.9 % / 1.9 %. Elongation at
        // break 5.2 % (Ultimaker PLA TDS v3.006). Snap = 0.7 x yield strain (Bayer).
        mechanical: &Mechanical {
            youngs_modulus: mpa(2200.0),
            poisson_ratio: ratio(0.36),
            tensile_strength_xy: mpa(50.8),
            tensile_strength_z: mpa(37.6),
            interlayer_shear_strength: mpa(37.6 * INV_SQRT3),
            elongation_at_break: ratio(0.052),
            // No Z break strain in the cited sheets: XY x z_knockdown [derived].
            elongation_at_break_z: ratio(0.052 * (1.9 / 2.9)),
            snap_strain_single: Some(ratio(0.7 * 0.029)),
            snap_strain_repeated: Some(ratio(0.6 * 0.7 * 0.029)),
            // min(37.6 / 50.8 strength, 1.9 / 2.9 yield strain)
            z_knockdown: ratio(1.9 / 2.9),
            fdm_filament: true,
            source: "Prusament PLA TDS v1.0 (2018); Ultimaker PLA TDS v3.006; Bayer snap-fit guide (2005)",
        },
    },
    Material {
        name: "PETG",
        ident: "petg",
        // Polyethylene terephthalate glycol, a standard FDM copolyester.
        density_g_cm3: 1.27,
        cost_factor: 1.0,
        source: "PETG, 1.27 g/cm³ (Prusament PETG TDS, ISO 1183) [unverified: datasheet link 404]",
        // Prusament PETG TDS (ISO 527-1, printed horizontal / vertical Z): E 1.5 GPa,
        // yield 47 / 30 MPa, yield strain 5.1 % / 2.5 %. Elongation at break 6.8 %
        // (Polymaker PolyLite PETG TDS V5.2). Snap = 0.7 x yield strain (Bayer).
        mechanical: &Mechanical {
            youngs_modulus: mpa(1500.0),
            poisson_ratio: ratio(0.38),
            tensile_strength_xy: mpa(47.0),
            tensile_strength_z: mpa(30.0),
            interlayer_shear_strength: mpa(30.0 * INV_SQRT3),
            elongation_at_break: ratio(0.068),
            // PolyLite PETG TDS V5.2, Z (the across-layer snap strain is capped at half).
            elongation_at_break_z: ratio(0.013),
            snap_strain_single: Some(ratio(0.7 * 0.051)),
            snap_strain_repeated: Some(ratio(0.6 * 0.7 * 0.051)),
            // min(30 / 47 strength, 2.5 / 5.1 yield strain)
            z_knockdown: ratio(2.5 / 5.1),
            fdm_filament: true,
            source: "Prusament PETG TDS (2020) [unverified: datasheet link 404]; Polymaker PolyLite PETG TDS V5.2; Bayer snap-fit guide (2005)",
        },
    },
    Material {
        name: "Aluminium 6061",
        ident: "aluminium_6061",
        // Common wrought aluminium alloy (6061-T6).
        density_g_cm3: 2.70,
        cost_factor: 6.0,
        source: "Aluminium 6061-T6, 2.70 g/cm³ (ASM / MatWeb)",
        // ASM Aerospace Specification Metals / MatWeb, 6061-T6: E 68.9 GPa, ν 0.33,
        // yield 276 MPa, elongation at break 12 %. Isotropic.
        mechanical: &Mechanical {
            youngs_modulus: mpa(68_900.0),
            poisson_ratio: ratio(0.33),
            tensile_strength_xy: mpa(276.0),
            tensile_strength_z: mpa(276.0),
            interlayer_shear_strength: mpa(276.0 * INV_SQRT3),
            elongation_at_break: ratio(0.12),
            elongation_at_break_z: ratio(0.12),
            snap_strain_single: None,
            snap_strain_repeated: None,
            z_knockdown: ratio(1.0),
            fdm_filament: false,
            source: "Aluminium 6061-T6 (ASM Aerospace Specification Metals / MatWeb)",
        },
    },
    Material {
        name: "Steel (mild)",
        ident: "mild_steel",
        // Low-carbon / mild steel, e.g. AISI 1018 (~7.87 g/cm³; 7.85 textbook).
        density_g_cm3: 7.85,
        cost_factor: 2.0,
        source: "Mild / low-carbon steel (AISI 1018), ~7.85 g/cm³ (MatWeb)",
        // MatWeb AISI 1018, cold drawn: E 205 GPa, ν 0.29, yield 370 MPa, elongation
        // at break 15 %. Isotropic.
        mechanical: &Mechanical {
            youngs_modulus: mpa(205_000.0),
            poisson_ratio: ratio(0.29),
            tensile_strength_xy: mpa(370.0),
            tensile_strength_z: mpa(370.0),
            interlayer_shear_strength: mpa(370.0 * INV_SQRT3),
            elongation_at_break: ratio(0.15),
            elongation_at_break_z: ratio(0.15),
            snap_strain_single: None,
            snap_strain_repeated: None,
            z_knockdown: ratio(1.0),
            fdm_filament: false,
            source: "AISI 1018 cold drawn (MatWeb)",
        },
    },
];

/// Look up a tabulated [`Material`] by its (case-insensitive) name. Deterministic
/// (linear scan over [`MATERIALS`] in table order); returns `None` for an unknown
/// name (never a panic). Matching is case-insensitive so `"pla"` and `"PLA"` both
/// resolve.
pub fn material_by_name(name: &str) -> Option<&'static Material> {
    MATERIALS.iter().find(|m| m.name.eq_ignore_ascii_case(name))
}

/// Look up a material by its exact source ident (`"petg"`, `"mild_steel"`) — what
/// `part.material = <ident>;` resolves. Deterministic; `None` for any other name.
pub fn material_by_ident(ident: &str) -> Option<&'static Material> {
    MATERIALS.iter().find(|m| m.ident == ident)
}

/// Whether `name` is a material source ident.
pub fn is_material(name: &str) -> bool {
    material_by_ident(name).is_some() || WireMaterialId::from_ident(name).is_some()
}

/// Every material ident, in table order, for diagnostics (`pla, petg, …`).
pub fn material_idents() -> String {
    MATERIALS
        .iter()
        .map(|m| m.ident)
        .collect::<Vec<_>>()
        .join(", ")
}

/// Stable identity of an explicitly selected spring wire, independent of the
/// general-purpose part materials and their optimizer ordering.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum WireMaterialId {
    /// EN 10270-1:2024, cold-drawn DH.
    Dh,
    /// EN 10270-3:2011, stainless 1.4310 in the NS strength class.
    Ns14310,
}

/// Room-temperature design moduli and stock data for cold-coiled round wire.
#[derive(Clone, Copy, Debug)]
pub struct WireMaterial {
    /// Source identifier.
    pub ident: &'static str,
    /// Young's modulus, MPa.
    pub youngs_modulus: f64,
    /// Shear modulus, MPa.
    pub shear_modulus: f64,
    /// Nominal density, g/cm³.
    pub density_g_cm3: f64,
    /// Datum's conservative corrected operating stress limit as a fraction of Rm.
    pub operating_stress_ratio: f64,
    min_diameter: f64,
    tensile_minima: &'static [(f64, f64)],
    tolerances: &'static [(f64, f64)],
}

/// Stock guarantees at a selected nominal wire diameter.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WireStock {
    /// Minimum tensile strength Rm, MPa.
    pub tensile_min: f64,
    /// Minimum actual wire diameter, mm.
    pub diameter_min: f64,
    /// Maximum actual wire diameter, mm.
    pub diameter_max: f64,
}

impl WireMaterialId {
    /// Resolve the datum source name of an explicit wire material.
    pub fn from_ident(ident: &str) -> Option<Self> {
        match ident {
            "spring_wire_dh" => Some(Self::Dh),
            "spring_wire_14310" => Some(Self::Ns14310),
            _ => None,
        }
    }

    /// The stock record for this wire.
    pub fn material(self) -> &'static WireMaterial {
        match self {
            Self::Dh => &WIRE_DH,
            Self::Ns14310 => &WIRE_14310,
        }
    }
}

impl WireMaterial {
    /// Read the strength minimum and diameter limits in the lower-open,
    /// upper-closed bands of the cited tables. Returns `None` outside the
    /// covered stock range or where the tolerance reaches zero diameter.
    pub fn stock(&self, diameter: f64) -> Option<WireStock> {
        if !diameter.is_finite() || diameter <= 0.0 || diameter < self.min_diameter {
            return None;
        }
        let (_, tensile_min) = *self.tensile_minima.get(
            self.tensile_minima
                .partition_point(|(hi, _)| *hi < diameter),
        )?;
        let (_, tolerance) = *self
            .tolerances
            .get(self.tolerances.partition_point(|(hi, _)| *hi < diameter))?;
        (diameter > tolerance).then_some(WireStock {
            tensile_min,
            diameter_min: diameter - tolerance,
            diameter_max: diameter + tolerance,
        })
    }

    /// Upper bound on the number of row comparisons in the two binary searches.
    pub(crate) fn stock_lookup_fuel(&self) -> u64 {
        u64::from(self.tensile_minima.len().ilog2() + self.tolerances.len().ilog2() + 4)
    }

    /// A property of the wire stock independent of diameter. Strength requires
    /// a diameter and is queried with [`Self::stock`].
    pub fn property(&self, name: &str) -> Option<Quantity> {
        match name {
            "density" => Some(Quantity::new(self.density_g_cm3 * 1e-9, Dimension::Density)),
            "youngs_modulus" => Some(mpa(self.youngs_modulus)),
            "shear_modulus" => Some(mpa(self.shear_modulus)),
            _ => None,
        }
    }
}

// EN 10270-1:2024 Table 3, DH minimum Rm and permissible diameter
// deviations for coiled stock. Adjacent bands with identical data are merged.
static WIRE_DH: WireMaterial = WireMaterial {
    ident: "spring_wire_dh",
    youngs_modulus: 206_000.0,
    shear_modulus: 81_500.0,
    density_g_cm3: 7.85,
    operating_stress_ratio: 0.45,
    min_diameter: 0.05,
    tensile_minima: &[
        (0.20, 2800.0),
        (0.22, 2770.0),
        (0.25, 2720.0),
        (0.28, 2680.0),
        (0.30, 2660.0),
        (0.32, 2640.0),
        (0.34, 2610.0),
        (0.36, 2590.0),
        (0.38, 2570.0),
        (0.40, 2560.0),
        (0.43, 2530.0),
        (0.45, 2510.0),
        (0.48, 2490.0),
        (0.50, 2480.0),
        (0.53, 2460.0),
        (0.56, 2440.0),
        (0.60, 2410.0),
        (0.63, 2390.0),
        (0.65, 2380.0),
        (0.70, 2360.0),
        (0.75, 2330.0),
        (0.80, 2310.0),
        (0.85, 2290.0),
        (0.90, 2270.0),
        (0.95, 2250.0),
        (1.00, 2230.0),
        (1.05, 2210.0),
        (1.10, 2200.0),
        (1.20, 2170.0),
        (1.25, 2150.0),
        (1.30, 2140.0),
        (1.40, 2110.0),
        (1.50, 2090.0),
        (1.60, 2060.0),
        (1.70, 2040.0),
        (1.80, 2020.0),
        (1.90, 2000.0),
        (2.00, 1980.0),
        (2.10, 1970.0),
        (2.25, 1940.0),
        (2.40, 1920.0),
        (2.50, 1900.0),
        (2.60, 1890.0),
        (2.80, 1860.0),
        (3.00, 1840.0),
        (3.20, 1820.0),
        (3.40, 1790.0),
        (3.60, 1770.0),
        (3.80, 1750.0),
        (4.00, 1740.0),
        (4.25, 1710.0),
        (4.50, 1690.0),
        (4.75, 1680.0),
        (5.00, 1660.0),
        (5.30, 1640.0),
        (5.60, 1620.0),
        (6.00, 1590.0),
        (6.30, 1570.0),
        (6.50, 1560.0),
        (7.00, 1540.0),
        (7.50, 1510.0),
        (8.00, 1490.0),
        (8.50, 1470.0),
        (9.00, 1450.0),
        (9.50, 1430.0),
        (10.00, 1410.0),
        (10.50, 1390.0),
        (11.00, 1380.0),
        (12.00, 1350.0),
        (12.50, 1330.0),
        (13.00, 1320.0),
        (14.00, 1290.0),
        (15.00, 1270.0),
        (16.00, 1240.0),
        (17.00, 1220.0),
        (18.00, 1200.0),
        (19.00, 1180.0),
        (20.00, 1160.0),
    ],
    tolerances: &[
        (0.09, 0.003),
        (0.16, 0.004),
        (0.25, 0.005),
        (0.63, 0.008),
        (0.75, 0.010),
        (1.00, 0.015),
        (1.70, 0.020),
        (2.60, 0.025),
        (4.00, 0.030),
        (5.60, 0.035),
        (7.00, 0.040),
        (9.00, 0.045),
        (10.00, 0.050),
        (11.00, 0.070),
        (14.00, 0.080),
        (18.00, 0.090),
        (20.00, 0.100),
    ],
};

// EN 10270-3:2011 Table 2 (1.4310 NS minimum Rm), Table 5 (T12, spools/coils).
static WIRE_14310: WireMaterial = WireMaterial {
    ident: "spring_wire_14310",
    youngs_modulus: 185_000.0,
    shear_modulus: 70_000.0,
    density_g_cm3: 7.9,
    operating_stress_ratio: 0.40,
    min_diameter: 0.0,
    tensile_minima: &[
        (0.20, 2200.0),
        (0.30, 2150.0),
        (0.40, 2100.0),
        (0.50, 2050.0),
        (0.65, 2000.0),
        (0.80, 1950.0),
        (1.00, 1900.0),
        (1.25, 1850.0),
        (1.50, 1800.0),
        (1.75, 1750.0),
        (2.00, 1700.0),
        (2.50, 1650.0),
        (3.00, 1600.0),
        (3.50, 1550.0),
        (4.25, 1500.0),
        (5.00, 1450.0),
        (6.00, 1400.0),
        (7.00, 1350.0),
        (8.50, 1300.0),
        (10.00, 1250.0),
    ],
    tolerances: &[
        (0.25, 0.010),
        (0.64, 0.015),
        (1.00, 0.020),
        (2.25, 0.025),
        (4.00, 0.030),
        (6.25, 0.035),
        (9.00, 0.040),
        (10.00, 0.045),
    ],
};

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn densities_are_in_the_cited_ballpark() {
        // Spot-check the cited handbook figures so a typo'd density is caught.
        assert!((material_by_name("PLA").unwrap().density_g_cm3 - 1.24).abs() < 1e-9);
        assert!((material_by_name("ABS").unwrap().density_g_cm3 - 1.04).abs() < 1e-9);
        assert!((material_by_name("Aluminium 6061").unwrap().density_g_cm3 - 2.70).abs() < 1e-9);
        assert!((material_by_name("Steel (mild)").unwrap().density_g_cm3 - 7.85).abs() < 1e-9);
    }

    #[test]
    fn density_unit_conversion_is_a_thousandth() {
        // g/mm³ = g/cm³ / 1000 (1 cm³ = 1000 mm³).
        let pla = material_by_name("PLA").unwrap();
        assert!((pla.density_g_per_mm3() - 0.00124).abs() < 1e-12);
    }

    #[test]
    fn mass_is_volume_times_density() {
        // A 1 cm³ (= 1000 mm³) PLA cube weighs ~1.24 g.
        let pla = material_by_name("PLA").unwrap();
        let m = pla.mass_grams(1000.0).expect("finite volume");
        assert!((m - 1.24).abs() < 1e-9, "1 cm³ PLA ~ 1.24 g, got {m}");
        // Aluminium of the same volume is heavier (denser).
        let al = material_by_name("Aluminium 6061").unwrap();
        assert!(al.mass_grams(1000.0).unwrap() > m);
    }

    #[test]
    fn a_bad_volume_yields_no_mass_never_a_fabricated_number() {
        let pla = material_by_name("PLA").unwrap();
        assert!(pla.mass_grams(f64::NAN).is_none());
        assert!(pla.mass_grams(f64::INFINITY).is_none());
        assert!(pla.mass_grams(-1.0).is_none());
        assert!(pla.relative_cost(f64::NAN).is_none());
    }

    #[test]
    fn pla_is_the_cheapest_relative_cost_reference() {
        // The cost factor is normalized so the cheapest tabulated material is 1.0.
        let min = MATERIALS
            .iter()
            .map(|m| m.cost_factor)
            .fold(f64::INFINITY, f64::min);
        assert!(
            (min - 1.0).abs() < 1e-9,
            "cheapest cost factor should be 1.0"
        );
    }

    #[test]
    fn lookup_is_case_insensitive_and_total() {
        assert!(material_by_name("pla").is_some());
        assert!(material_by_name("PLA").is_some());
        assert!(material_by_name("unobtainium").is_none());
    }

    #[test]
    fn existing_density_and_cost_are_unchanged() {
        // W2 must keep the pre-existing materials' density/cost byte-identical.
        let expect = [
            ("ABS", 1.04, 1.0),
            ("PLA", 1.24, 1.0),
            ("Aluminium 6061", 2.70, 6.0),
            ("Steel (mild)", 7.85, 2.0),
        ];
        for (name, d, c) in expect {
            let m = material_by_name(name).unwrap();
            assert_eq!(m.density_g_cm3.to_bits(), f64::to_bits(d), "{name}");
            assert_eq!(m.cost_factor.to_bits(), f64::to_bits(c), "{name}");
        }
    }

    #[test]
    fn idents_resolve_and_are_unique() {
        for m in MATERIALS {
            assert_eq!(material_by_ident(m.ident).map(|x| x.name), Some(m.name));
            assert!(is_material(m.ident));
        }
        assert_eq!(
            material_idents(),
            "abs, pla, petg, aluminium_6061, mild_steel"
        );
        assert!(
            material_by_ident("PETG").is_none(),
            "idents are exact (lowercase)"
        );
        assert!(material_by_ident("nylon").is_none());
    }

    #[test]
    fn mechanical_properties_are_typed_and_physically_ordered() {
        for m in MATERIALS {
            let k = m.mechanical;
            for q in [
                k.youngs_modulus,
                k.tensile_strength_xy,
                k.tensile_strength_z,
                k.interlayer_shear_strength,
            ] {
                assert_eq!(q.dim, Dimension::Stress, "{}", m.name);
                assert!(q.value > 0.0);
            }
            for q in [
                k.poisson_ratio,
                k.elongation_at_break,
                k.elongation_at_break_z,
                k.z_knockdown,
            ] {
                assert_eq!(q.dim, Dimension::Dimensionless, "{}", m.name);
            }
            assert!((0.0..0.5).contains(&k.poisson_ratio.value));
            // Across layers is never stronger than in-plane; shear = Z / √3.
            assert!(k.tensile_strength_z.value <= k.tensile_strength_xy.value);
            assert!(
                (k.interlayer_shear_strength.value * 3f64.sqrt() - k.tensile_strength_z.value)
                    .abs()
                    < 1e-9
            );
            assert!(k.z_knockdown.value > 0.0 && k.z_knockdown.value <= 1.0);
            // OV4: a snap allowable is an elastic-limit value — strictly below the
            // fracture strain, and the repeated value is 60 % of the single one.
            match (k.snap_strain_single, k.snap_strain_repeated) {
                (Some(s), Some(r)) => {
                    assert!(s.value < k.elongation_at_break.value, "{}", m.name);
                    assert!((r.value - 0.6 * s.value).abs() < 1e-12);
                    assert!(m.fdm_filament());
                }
                (None, None) => assert!(!m.fdm_filament()),
                _ => panic!("{}: single and repeated snap strain go together", m.name),
            }
        }
        let petg = material_by_ident("petg").unwrap();
        assert!((petg.mechanical.snap_strain_single.unwrap().value - 0.0357).abs() < 1e-12);
        assert!((petg.mechanical.z_knockdown.value - 2.5 / 5.1).abs() < 1e-12);
        // PETG's knocked-down 1.75 % would exceed its 1.3 % Z break strain: capped at
        // half of it, the repeated value keeping its 60 %.
        let single = petg.snap_strain(false, true).unwrap().value;
        assert!((single - 0.5 * 0.013).abs() < 1e-12, "{single}");
        let across = petg.snap_strain(true, true).unwrap().value;
        assert!((across - 0.6 * 0.5 * 0.013).abs() < 1e-12, "{across}");
        // ABS and PLA stay below the cap: plain knockdown.
        let abs = material_by_ident("abs").unwrap();
        assert!(
            (abs.snap_strain(false, true).unwrap().value - 0.5 * 0.027 * (25.4 / 33.3)).abs()
                < 1e-12
        );
        assert!(material_by_ident("mild_steel")
            .unwrap()
            .snap_strain(false, false)
            .is_none());
    }

    #[test]
    fn every_permissible_snap_strain_is_below_the_break_strain_in_its_direction() {
        // W2 review: a permissible (recoverable) strain above the fracture strain in
        // the same direction is physically meaningless — for every material, single
        // and repeated, in-plane and across layers.
        for m in MATERIALS {
            let k = m.mechanical;
            for repeated in [false, true] {
                if let Some(xy) = m.snap_strain(repeated, false) {
                    assert!(
                        xy.value < k.elongation_at_break.value,
                        "{} XY {repeated}: {} vs break {}",
                        m.name,
                        xy.value,
                        k.elongation_at_break.value
                    );
                }
                if let Some(z) = m.snap_strain(repeated, true) {
                    assert!(
                        z.value
                            <= ACROSS_LAYER_BREAK_FRACTION * k.elongation_at_break_z.value + 1e-15
                            && z.value < k.elongation_at_break_z.value,
                        "{} Z {repeated}: {} vs Z break {}",
                        m.name,
                        z.value,
                        k.elongation_at_break_z.value
                    );
                }
            }
            // The across-layer break strain never exceeds the in-plane one.
            assert!(
                k.elongation_at_break_z.value <= k.elongation_at_break.value,
                "{}",
                m.name
            );
        }
    }

    #[test]
    fn language_properties_cover_the_table_and_have_their_dimension() {
        let pla = material_by_ident("pla").unwrap();
        for (name, dim) in MATERIAL_PROPERTIES {
            let PropertyValue::Known(q) = pla.property(name) else {
                panic!("PLA tabulates {name}")
            };
            assert_eq!(q.dim, dim, "{name}");
            assert_eq!(property_dimension(name), Some(dim));
        }
        assert_eq!(pla.property("E"), PropertyValue::NoSuchProperty);
        let steel = material_by_ident("mild_steel").unwrap();
        assert_eq!(
            steel.property("snap_strain_single"),
            PropertyValue::NotTabulated
        );
        let PropertyValue::Known(rho) = steel.property("density") else {
            panic!("density")
        };
        assert!((rho.value - 7.85e-9).abs() < 1e-20);
        let fem = material_by_ident("petg").unwrap().fem_inputs();
        assert_eq!(fem.youngs_modulus, 1500.0);
        assert_eq!(fem.tensile_strength_z, 30.0);
    }

    #[test]
    fn table_order_is_stable_lightest_first() {
        // The table is iterated in a fixed order; densities are non-decreasing.
        let densities: Vec<f64> = MATERIALS.iter().map(|m| m.density_g_cm3).collect();
        let mut sorted = densities.clone();
        sorted.sort_by(|a, b| a.partial_cmp(b).unwrap());
        assert_eq!(densities, sorted, "table should be lightest-first");
    }
}
