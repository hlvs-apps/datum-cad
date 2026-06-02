//! A small, cited table of engineering materials — density + relative cost.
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

/// A tabulated engineering material: a name, a density, and a relative cost
/// factor. All fields are plain data; the table ([`MATERIALS`]) is a `&'static`
/// slice in a fixed, deterministic order (never a `HashMap`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Material {
    /// A short, stable, human-readable name (e.g. `"PLA"`, `"Aluminium 6061"`).
    pub name: &'static str,
    /// The material's nominal density in **grams per cubic centimetre (g/cm³)** —
    /// the familiar handbook figure. The mass formula uses
    /// [`Material::density_g_per_mm3`] (this / 1000) so a mm³ volume yields grams.
    pub density_g_cm3: f64,
    /// A RELATIVE, dimensionless cost factor, normalized so the cheapest tabulated
    /// material (PLA) is `1.0`. NOT a currency price — see the module docs.
    pub cost_factor: f64,
    /// A short provenance note citing the density's source (for reports).
    pub source: &'static str,
}

impl Material {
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
        // Acrylonitrile butadiene styrene, typical FDM grade.
        density_g_cm3: 1.04,
        cost_factor: 1.0,
        source: "ABS thermoplastic, ~1.04 g/cm³ (MatWeb 'Overview of materials for ABS')",
    },
    Material {
        name: "PLA",
        // Polylactic acid, a standard FDM thermoplastic.
        density_g_cm3: 1.24,
        cost_factor: 1.0,
        source: "PLA (polylactic acid), 1.24 g/cm³ (NatureWorks Ingeo 3D850 TDS)",
    },
    Material {
        name: "Aluminium 6061",
        // Common wrought aluminium alloy (6061-T6).
        density_g_cm3: 2.70,
        cost_factor: 6.0,
        source: "Aluminium 6061-T6, 2.70 g/cm³ (ASM / MatWeb)",
    },
    Material {
        name: "Steel (mild)",
        // Low-carbon / mild steel, e.g. AISI 1018 (~7.87 g/cm³; 7.85 textbook).
        density_g_cm3: 7.85,
        cost_factor: 2.0,
        source: "Mild / low-carbon steel (AISI 1018), ~7.85 g/cm³ (MatWeb)",
    },
];

/// Look up a tabulated [`Material`] by its (case-insensitive) name. Deterministic
/// (linear scan over [`MATERIALS`] in table order); returns `None` for an unknown
/// name (never a panic). Matching is case-insensitive so `"pla"` and `"PLA"` both
/// resolve.
pub fn material_by_name(name: &str) -> Option<&'static Material> {
    MATERIALS
        .iter()
        .find(|m| m.name.eq_ignore_ascii_case(name))
}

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
        assert!((min - 1.0).abs() < 1e-9, "cheapest cost factor should be 1.0");
    }

    #[test]
    fn lookup_is_case_insensitive_and_total() {
        assert!(material_by_name("pla").is_some());
        assert!(material_by_name("PLA").is_some());
        assert!(material_by_name("unobtainium").is_none());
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
