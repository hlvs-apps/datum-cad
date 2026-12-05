//! Single disc and gap-type wave spring laws, operating margins and posed IR.
//!
//! Lengths are in mm, stresses in MPa, forces in N and angles in radians.
//! Operating proofs take gaps between **finished** seat planes. Locator gaps
//! can be screened separately over their uncertainty interval.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::fmt;

use crate::assembly::Transform;
use crate::diag::{Diagnostic, Severity};
use crate::geom::{GeometryBackend, GeometryResult, Handle};
use crate::ir::{Design, Path, PointPathUp, Profile, ShapeId, ShapeKind};
use crate::span::Span;
use crate::spring_pose::Envelope;
use crate::units::{Dimension, Quantity};

use super::SEAT_LINEAR_TOLERANCE;

/// Radial/axial pad for the sinusoid's spline and the kernel's sweep fit.
/// Check that the finished body fits this envelope before relying on it.
const WAVE_PAD: f64 = 0.005;
const BEARING_EPS: f64 = 1e-6;

/// Formed flat stock specified by its modulus, Poisson ratio and minimum
/// 0.2% proof stress.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StripStock {
    youngs_modulus: f64,
    poisson_ratio: f64,
    proof_stress: f64,
}

impl StripStock {
    /// Validate the values supplied to `spring_strip`.
    pub fn new(
        youngs_modulus: f64,
        poisson_ratio: f64,
        proof_stress: f64,
    ) -> Result<Self, StripError> {
        if !positive(youngs_modulus)
            || !(-1.0 < poisson_ratio && poisson_ratio < 0.5)
            || !positive(proof_stress)
        {
            return Err(StripError::Stock);
        }
        Ok(Self {
            youngs_modulus,
            poisson_ratio,
            proof_stress,
        })
    }

    /// Young's modulus, MPa.
    pub fn youngs_modulus(self) -> f64 {
        self.youngs_modulus
    }

    /// Dimensionless Poisson ratio.
    pub fn poisson_ratio(self) -> f64 {
        self.poisson_ratio
    }

    /// Declared minimum 0.2% proof stress, MPa.
    pub fn proof_stress(self) -> f64 {
        self.proof_stress
    }

    /// Estimated allowable magnitude of the modeled stress, MPa.
    pub fn stress_limit(self) -> f64 {
        0.8 * self.proof_stress
    }
}

fn positive(x: f64) -> bool {
    x.is_finite() && x > 0.0
}

/// A single constant-axial-thickness disc, with no flats.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DiscSpring {
    outer_d: f64,
    inner_d: f64,
    thickness: f64,
    cone_h: f64,
    stock: StripStock,
    factors: [f64; 3],
    c: f64,
}

impl DiscSpring {
    /// Validate the relaxed dimensions and derive the DIN 2092 coefficients.
    pub fn new(
        outer_d: f64,
        inner_d: f64,
        thickness: f64,
        cone_h: f64,
        stock: StripStock,
    ) -> Result<Self, StripError> {
        if ![outer_d, inner_d, thickness, cone_h]
            .into_iter()
            .all(positive)
        {
            return Err(StripError::Dimensions);
        }
        let r = outer_d / inner_d;
        let a = cone_h / thickness;
        if !(1.3..=3.0).contains(&r) || thickness > 6.0 || !positive(a) || a > 1.3 {
            return Err(StripError::DiscDimensions);
        }
        let log_r = r.ln();
        let k1 = ((r - 1.0) / r).powi(2) / (PI * ((r + 1.0) / (r - 1.0) - 2.0 / log_r));
        let k2 = (6.0 / PI) * ((r - 1.0) / log_r - 1.0) / log_r;
        let k3 = 3.0 * (r - 1.0) / (PI * log_r);
        let nu = stock.poisson_ratio;
        let c =
            stock.youngs_modulus * ((thickness / outer_d).powi(2) * 4.0) / ((1.0 - nu * nu) * k1);
        let disc = Self {
            outer_d,
            inner_d,
            thickness,
            cone_h,
            stock,
            factors: [k1, k2, k3],
            c,
        };
        let spring = StripSpring::Disc(disc);
        if !positive(c)
            || spring.free_length() <= spring.min_length()
            || spring.min_length() <= thickness
            || !positive(spring.rate())
            || !positive(spring.force(spring.min_length()))
            || !spring.energy(spring.min_length()).is_finite()
            || !disc
                .stress_extrema([spring.min_length(), spring.free_length()])
                .iter()
                .flat_map(|r| [r.min.stress, r.max.stress])
                .all(f64::is_finite)
        {
            return Err(StripError::Numerics);
        }
        Ok(disc)
    }

    /// DIN 2092 geometry factors, in order K1, K2, K3.
    pub fn factors(self) -> [f64; 3] {
        self.factors
    }

    /// Relaxed cone height above the stock thickness, mm.
    pub fn cone_height(self) -> f64 {
        self.cone_h
    }

    fn stresses(self) -> [(StressPoint, f64, f64); 5] {
        let [_, k2, k3] = self.factors;
        let r = self.outer_d / self.inner_d;
        // Each stress has the form -C*x*(m*(a-x/2)+b).
        [
            (StressPoint::Om, 0.0, 3.0 / PI),
            (StressPoint::I, k2, k3),
            (StressPoint::Ii, k2, -k3),
            (StressPoint::Iii, (k2 - 2.0 * k3) / r, -k3 / r),
            (StressPoint::Iv, (k2 - 2.0 * k3) / r, k3 / r),
        ]
    }

    fn stress_extrema(self, [lo, hi]: [f64; 2]) -> Vec<StressRange> {
        let free = self.thickness + self.cone_h;
        let a = self.cone_h / self.thickness;
        let x_min = (free - hi) / self.thickness;
        let x_max = (free - lo) / self.thickness;
        self.stresses()
            .into_iter()
            .map(|(point, m, b)| {
                let at = |x, length| StressSample {
                    length,
                    stress: -self.c * x * (m * (a - x / 2.0) + b),
                };
                let mut range = StressRange::new(point, at(x_min, hi), at(x_max, lo));
                if m != 0.0 {
                    let stationary = a + b / m;
                    if x_min < stationary && stationary < x_max {
                        range.include(at(stationary, free - self.thickness * stationary));
                    }
                }
                range
            })
            .collect()
    }
}

/// A single-turn, open-seam, rectangular-wire wave spring.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WaveSpring {
    mean_d: f64,
    width: f64,
    thickness: f64,
    free: f64,
    waves: u32,
    gap: f64,
    stock: StripStock,
    rate: f64,
    stress_per_force: f64,
    free_arc: f64,
}

impl WaveSpring {
    /// Validate the relaxed geometry and derive the Smalley rate and stress factors.
    /// The count remains an f64 here so a DSL caller can pass it without rounding.
    pub fn new(
        mean_d: f64,
        width: f64,
        thickness: f64,
        free: f64,
        waves: f64,
        gap: f64,
        stock: StripStock,
    ) -> Result<Self, StripError> {
        if ![mean_d, width, thickness, free, gap]
            .into_iter()
            .all(positive)
        {
            return Err(StripError::Dimensions);
        }
        if mean_d <= width
            || free <= thickness
            || !(2.0..=10.0).contains(&waves)
            || waves.fract() != 0.0
            || gap > PI / 6.0
        {
            return Err(StripError::WaveDimensions);
        }
        let wave_count = waves as u32;
        let radius = mean_d / 2.0;
        let rate = stock.youngs_modulus * width * (thickness / mean_d).powi(3) * waves.powi(4)
            / wave_factor(wave_count)
            * ((mean_d + width) / (mean_d - width));
        let stress_per_force =
            (3.0 * PI / 4.0) * (mean_d / width) / thickness / thickness / waves.powi(2);
        let amplitude = (free - thickness) / 2.0;
        // The point-path frame needs at least one degree between its tangent and up.
        if amplitude * waves / radius >= (PI / 180.0).tan().recip() {
            return Err(StripError::WaveFrame);
        }
        let free_arc = wave_arc(radius, amplitude * waves, waves, gap);
        let wave = Self {
            mean_d,
            width,
            thickness,
            free,
            waves: wave_count,
            gap,
            stock,
            rate,
            stress_per_force,
            free_arc,
        };
        let spring = StripSpring::Wave(wave);
        let min = spring.min_length();
        if min >= free
            || min <= thickness
            || !positive(rate)
            || !positive(stress_per_force)
            || !positive(free_arc)
            || !positive(stress_per_force * spring.force(min))
            || !spring.energy(min).is_finite()
        {
            return Err(StripError::Numerics);
        }
        // Installation uses the relaxed spring. Its seam and fold margins
        // also bound all compressed poses as the amplitude falls and radius grows.
        wave.geometry_margins(free, radius).check()?;
        Ok(wave)
    }

    /// Number of waves in the uncut turn.
    pub fn waves(self) -> u32 {
        self.waves
    }

    /// Angular width of the open seam, radians.
    pub fn gap(self) -> f64 {
        self.gap
    }

    /// Relaxed mean diameter, mm.
    pub fn mean_diameter(self) -> f64 {
        self.mean_d
    }

    /// Radial strip width, mm.
    pub fn width(self) -> f64 {
        self.width
    }

    /// Smalley's multiple-wave coefficient K.
    pub fn factor(self) -> f64 {
        wave_factor(self.waves)
    }

    /// Analytic centerline length conserved by the loaded-radius solve, mm.
    pub fn free_arc_length(self) -> f64 {
        self.free_arc
    }

    fn amplitude(self, length: f64) -> f64 {
        (length - self.thickness) / 2.0
    }

    fn radius(self, length: f64) -> Result<f64, StripError> {
        let mut lo = self.mean_d / 2.0;
        if length == self.free {
            return Ok(lo);
        }
        // The arc length grows strictly with radius and is at least R*(2pi-gap).
        let mut hi = self.free_arc / (TAU - self.gap);
        if !hi.is_finite() {
            return Err(StripError::Numerics);
        }
        hi = hi.max(lo);
        let n = f64::from(self.waves);
        for _ in 0..52 {
            let mid = lo.midpoint(hi);
            let arc = wave_arc(mid, self.amplitude(length) * n, n, self.gap);
            if arc < self.free_arc {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        Ok(lo.midpoint(hi))
    }

    fn geometry_margins(self, longest: f64, smallest_radius: f64) -> WaveMargins {
        let n = f64::from(self.waves);
        let amplitude = self.amplitude(longest);
        let slope = amplitude * n;
        let r = smallest_radius;
        let half_gap = self.gap / 2.0;
        let inner = r - self.width / 2.0;
        // The ends are symmetric about the missing zero crossing. A radial
        // plane separates their cap sections if the inward tangential reach
        // of both projected-up thickness offsets clears the gap.
        let mut seam = inner * half_gap.sin()
            - self.thickness / 2.0 * (slope / r.hypot(slope)) * half_gap.cos();
        // When the seam lies within the first quarter-wave, we can also use
        // a plane normal to the two end sections' common up vector in the
        // tangential/axial plane. Axial rise across the seam only adds clearance.
        if n * half_gap <= FRAC_PI_2 {
            seam = seam.max(inner * half_gap.sin() * (r / r.hypot(slope)));
        }
        // In the radial/projected-up frame the ideal spine's curvature
        // components are bounded by 1/R and A*N^2/R^2 respectively.
        let fold = 1.0 - (self.width / 2.0) / r - ((self.thickness / 2.0) / r) * (slope / r) * n;
        WaveMargins {
            seam_clearance: 2.0 * (seam - WAVE_PAD),
            fold_margin: fold,
        }
    }

    fn crests(self) -> impl Iterator<Item = (f64, bool)> {
        let n = f64::from(self.waves);
        let lo = self.gap / 2.0;
        let hi = TAU - lo;
        (0..2 * self.waves).filter_map(move |i| {
            let angle = (f64::from(i) + 0.5) * PI / n;
            (angle >= lo && angle <= hi).then_some((angle, i % 2 == 1))
        })
    }
}

fn wave_factor(waves: u32) -> f64 {
    match waves {
        2..=4 => 3.88,
        5..=6 => 2.90,
        7..=9 => 2.30,
        _ => 2.13, // Validated count 10.
    }
}

// Integral over the retained arc, using the symmetry of hypot(R, slope*cos(N*theta)).
fn wave_arc(radius: f64, slope: f64, n: f64, gap: f64) -> f64 {
    let speed = |u: f64| 1.0_f64.hypot((slope / radius) * u.cos());
    let quarter = integrate_quarter(0.0, FRAC_PI_2, speed);
    let half_gap = n * gap / 2.0;
    let missing = if half_gap <= FRAC_PI_2 {
        integrate_quarter(0.0, half_gap, speed)
    } else {
        quarter + integrate_quarter(FRAC_PI_2, half_gap, speed)
    };
    radius * (4.0 * quarter - 2.0 * missing / n)
}

// Composite eight-point Gauss-Legendre on at most a quarter-wave per call.
// The frame limit caps slope/R at cot(1 degree), including the relaxed pose.
fn integrate_quarter(lo: f64, hi: f64, f: impl Fn(f64) -> f64) -> f64 {
    const GAUSS: [(f64, f64); 4] = [
        (0.183_434_642_495_649_8, 0.362_683_783_378_362),
        (0.525_532_409_916_329, 0.313_706_645_877_887_3),
        (0.796_666_477_413_626_7, 0.222_381_034_453_374_5),
        (0.960_289_856_497_536_3, 0.101_228_536_290_376_3),
    ];
    const PANELS: u32 = 32;
    let half = (hi - lo) / (2.0 * f64::from(PANELS));
    let mut sum = 0.0;
    for panel in 0..PANELS {
        let center = lo + half * (2.0 * f64::from(panel) + 1.0);
        for (x, weight) in GAUSS {
            sum += weight * (f(center - half * x) + f(center + half * x));
        }
    }
    sum * half
}

/// Common axial dispatch for disc and wave springs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum StripSpring {
    /// Disc with low outer rim on A and high inner rim on B.
    Disc(DiscSpring),
    /// Open wave spring clocked in A's frame.
    Wave(WaveSpring),
}

impl StripSpring {
    /// A relaxed, kind-specific property in its canonical dimension.
    pub fn property(self, field: &str) -> Option<Quantity> {
        let value = match field {
            "free_length" => self.free_length(),
            "solid_length" => self.solid_length(),
            "min_length" => self.min_length(),
            "outer_d" => self.outer_d(),
            "inner_d" => self.inner_d(),
            "rate" => self.rate(),
            _ => return None,
        };
        Some(Quantity::new(value, super::property_dimension(field)?))
    }

    /// Relaxed height, mm.
    pub fn free_length(self) -> f64 {
        match self {
            Self::Disc(d) => d.thickness + d.cone_h,
            Self::Wave(w) => w.free,
        }
    }

    /// Nominal flat (fully collapsed) height, mm.
    pub fn solid_length(self) -> f64 {
        match self {
            Self::Disc(d) => d.thickness,
            Self::Wave(w) => w.thickness,
        }
    }

    /// Geometric working limit, before the stock stress check, mm.
    pub fn min_length(self) -> f64 {
        self.free_length() - self.max_deflection()
    }

    fn max_deflection(self) -> f64 {
        match self {
            Self::Disc(d) => 0.75 * d.cone_h,
            Self::Wave(w) => 0.60 * (w.free - w.thickness),
        }
    }

    /// Relaxed outside diameter, mm.
    pub fn outer_d(self) -> f64 {
        match self {
            Self::Disc(d) => d.outer_d,
            Self::Wave(w) => w.mean_d + w.width,
        }
    }

    /// Relaxed inside diameter, mm.
    pub fn inner_d(self) -> f64 {
        match self {
            Self::Disc(d) => d.inner_d,
            Self::Wave(w) => w.mean_d - w.width,
        }
    }

    /// Stock identity used for the strength screen and relaxed BOM grouping.
    pub fn stock(self) -> StripStock {
        match self {
            Self::Disc(d) => d.stock,
            Self::Wave(w) => w.stock,
        }
    }

    /// Tangent at the relaxed length, N/mm.
    pub fn rate(self) -> f64 {
        self.tangent(self.free_length())
    }

    /// Signed force as a function of seat gap. The formula is valid from
    /// `min_length` through `free_length`. Use a unilateral zero outside
    /// the wide end for a first-touch statics trial.
    pub fn force(self, length: f64) -> f64 {
        let s = self.free_length() - length;
        match self {
            Self::Disc(d) => {
                let a = d.cone_h / d.thickness;
                let x = s / d.thickness;
                (d.c * d.thickness) * s * (1.0 + (a - x) * (a - x / 2.0))
            }
            Self::Wave(w) => w.rate * s,
        }
    }

    /// Force derivative with respect to compression, N/mm, on the same
    /// branch as [Self::force].
    pub fn tangent(self, length: f64) -> f64 {
        let s = self.free_length() - length;
        match self {
            Self::Disc(d) => {
                let a = d.cone_h / d.thickness;
                let x = s / d.thickness;
                (d.c * d.thickness) * (1.0 + a * a - 3.0 * a * x + 1.5 * x * x)
            }
            Self::Wave(w) => w.rate,
        }
    }

    /// Unilateral stored energy in N·mm. Vanishes at and above free length.
    /// Check the short end of the gap domain separately as for [Self::force].
    pub fn energy(self, length: f64) -> f64 {
        let s = self.free_length() - length;
        if s <= 0.0 {
            return 0.0;
        }
        match self {
            Self::Disc(d) => {
                let a = d.cone_h / d.thickness;
                let x = s / d.thickness;
                (d.c * d.thickness) * s * s * (0.5 * (1.0 + a * a) - 0.5 * a * x + x * x / 8.0)
            }
            Self::Wave(w) => 0.5 * w.rate * s * s,
        }
    }

    pub(crate) fn max_operating_length(self) -> f64 {
        self.free_length() - SEAT_LINEAR_TOLERANCE
    }

    fn check_lengths(self, [lo, hi]: [f64; 2], mode: LengthUse) -> Result<(), StripError> {
        if !lo.is_finite() || !hi.is_finite() || lo > hi {
            return Err(StripError::LengthRange);
        }
        if lo < self.min_length() {
            return Err(StripError::Travel {
                length: lo,
                minimum: self.min_length(),
            });
        }
        let maximum = match mode {
            LengthUse::Operating => self.max_operating_length(),
            LengthUse::Installation => self.free_length(),
        };
        if hi > maximum {
            return Err(StripError::Preload {
                length: hi,
                maximum,
            });
        }
        Ok(())
    }

    /// Bound force, tangent, signed stresses and geometric margins over
    /// sorted finished lengths `[shortest, longest]`. Use a degenerate
    /// interval for a pose and [StripProof::check] for the verdict.
    pub fn prove(self, lengths: [f64; 2], mode: LengthUse) -> Result<StripProof, StripError> {
        self.check_lengths(lengths, mode)?;
        let [lo, hi] = lengths;
        // On this branch disc tangent decreases with compression
        // (its derivative in x is 3*(x-a)), and wave tangent is constant.
        let min_tangent = self.tangent(lo);
        if !positive(min_tangent) {
            return Err(StripError::Tangent {
                tangent: min_tangent,
            });
        }
        let force = [self.force(hi), self.force(lo)];
        let (stresses, wave) = match self {
            Self::Disc(d) => (d.stress_extrema(lengths), None),
            Self::Wave(w) => {
                let sample = |f, length| StressSample {
                    length,
                    stress: f * w.stress_per_force,
                };
                let [min, max] = force;
                (
                    vec![StressRange::new(
                        StressPoint::Wave,
                        sample(min, hi),
                        sample(max, lo),
                    )],
                    Some(w.geometry_margins(hi, w.radius(hi)?)),
                )
            }
        };
        Ok(StripProof {
            travel_margin: lo - self.min_length(),
            preload_margin: self.free_length() - hi,
            force,
            tangent: [min_tangent, self.tangent(hi)],
            stress_limit: self.stock().stress_limit(),
            stresses,
            wave,
        })
    }

    /// Prepare a geometry recipe at a finished gap or the relaxed insertion
    /// length. Strength and operating preload are checked separately via [Self::prove].
    pub fn pose(self, length: f64) -> Result<StripPose, StripError> {
        self.check_lengths([length; 2], LengthUse::Installation)?;
        let radius = match self {
            Self::Disc(_) => 0.0,
            Self::Wave(w) => {
                let r = w.radius(length)?;
                w.geometry_margins(length, r).check()?;
                r
            }
        };
        Ok(StripPose {
            spring: self,
            length,
            radius,
        })
    }

    /// Annular envelope over sorted finished gaps, including the free end
    /// for mounting. Disc bounds are exact. Wave bounds pad the modeled
    /// sweep and require finished-solid containment measurements.
    pub fn envelope(self, lengths: [f64; 2]) -> Result<StripEnvelope, StripError> {
        self.check_lengths(lengths, LengthUse::Installation)?;
        let [lo, hi] = lengths;
        Ok(match self {
            Self::Disc(d) => disc_envelope(d, hi),
            Self::Wave(w) => wave_envelope(w, hi, w.radius(hi)?, w.radius(lo)?),
        })
    }
}

/// Whether a gap needs positive preload or is part of installation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LengthUse {
    /// Compression is strictly positive.
    Operating,
    /// The relaxed insertion pose at zero load is allowed.
    Installation,
}

/// Location of a modeled normal stress.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StressPoint {
    /// Disc cross-section point OM.
    Om,
    /// Disc cross-section point I.
    I,
    /// Disc cross-section point II.
    Ii,
    /// Disc cross-section point III.
    Iii,
    /// Disc cross-section point IV.
    Iv,
    /// Peak wave bending stress.
    Wave,
}

/// Signed stress at a finished axial gap.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StressSample {
    /// Axial length, mm.
    pub length: f64,
    /// Signed stress, MPa.
    pub stress: f64,
}

/// Both signed extrema at one stress point.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StressRange {
    /// Position on the section or wave.
    pub point: StressPoint,
    /// Most compressive sample.
    pub min: StressSample,
    /// Most tensile sample.
    pub max: StressSample,
}

impl StressRange {
    fn new(point: StressPoint, a: StressSample, b: StressSample) -> Self {
        let mut range = Self {
            point,
            min: a,
            max: a,
        };
        range.include(b);
        range
    }

    fn include(&mut self, sample: StressSample) {
        if sample.stress < self.min.stress {
            self.min = sample;
        }
        if sample.stress > self.max.stress {
            self.max = sample;
        }
    }

    /// The governing signed stress and its length, by absolute magnitude.
    pub fn peak(self) -> StressSample {
        if self.min.stress.abs() >= self.max.stress.abs() {
            self.min
        } else {
            self.max
        }
    }
}

/// Gap-type wave geometry screens for the analytic rectangular sweep.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct WaveMargins {
    /// Lower bound on the separating-plane gap between the end sections,
    /// after the spline allowance, mm.
    pub seam_clearance: f64,
    /// Dimensionless lower bound on 1 minus the section's curvature reach.
    pub fold_margin: f64,
}

impl WaveMargins {
    fn check(self) -> Result<(), StripError> {
        if !positive(self.seam_clearance) {
            return Err(StripError::Seam {
                clearance: self.seam_clearance,
            });
        }
        if !positive(self.fold_margin) {
            return Err(StripError::Fold {
                margin: self.fold_margin,
            });
        }
        Ok(())
    }
}

/// Closed-interval bounds from a validated length range. No bearing or
/// obstruction verdict is inferred from these analytic margins.
#[derive(Clone, Debug, PartialEq)]
pub struct StripProof {
    /// Remaining compression travel, mm, at the shortest gap.
    pub travel_margin: f64,
    /// Compression at the longest gap, mm.
    pub preload_margin: f64,
    /// Minimum and maximum force, N.
    pub force: [f64; 2],
    /// Minimum and maximum tangent stiffness, N/mm.
    pub tangent: [f64; 2],
    /// Estimated allowable absolute stress, MPa.
    pub stress_limit: f64,
    /// Signed extrema in OM/I/II/III/IV order for disc, one range for wave.
    pub stresses: Vec<StressRange>,
    /// Seam and local fold margins for a wave spring.
    pub wave: Option<WaveMargins>,
}

impl StripProof {
    /// Signed MPa reserve to the allowable at the governing stress point.
    pub fn stress_margin(&self) -> f64 {
        self.stress_limit
            - self
                .stresses
                .iter()
                .map(|r| r.peak().stress.abs())
                .fold(0.0, f64::max)
    }

    /// Fail if seam, local sweep fold or peak stress breaches its limit.
    pub fn check(&self) -> Result<(), StripError> {
        if let Some(w) = self.wave {
            w.check()?;
        }
        if let Some((point, sample)) = self
            .stresses
            .iter()
            .map(|r| (r.point, r.peak()))
            .max_by(|(_, a), (_, b)| a.stress.abs().total_cmp(&b.stress.abs()))
            .filter(|(_, s)| s.stress.abs() > self.stress_limit)
        {
            return Err(StripError::Stress {
                point,
                sample,
                limit: self.stress_limit,
            });
        }
        Ok(())
    }
}

/// Disc/wave failure with the source-independent evidence needed for a
/// builder, site or motion diagnostic.
#[derive(Clone, Debug, PartialEq)]
pub enum StripError {
    /// Invalid formed stock.
    Stock,
    /// Non-finite or non-positive nominal dimensions.
    Dimensions,
    /// Invalid relaxed disc dimensions.
    DiscDimensions,
    /// Invalid relaxed wave dimensions, count or angle.
    WaveDimensions,
    /// Wave spine turns too close to the fixed up direction.
    WaveFrame,
    /// Unsupported numerical scale for a derived dimension or law.
    Numerics,
    /// Non-finite or reversed gap interval.
    LengthRange,
    /// The modeled gap is too short.
    Travel { length: f64, minimum: f64 },
    /// The modeled gap exceeds the permitted operating or installation length.
    Preload { length: f64, maximum: f64 },
    /// Disc tangent is non-positive.
    Tangent { tangent: f64 },
    /// The wave end sections cannot be kept apart in the seam screen.
    Seam { clearance: f64 },
    /// The wave section exceeds the supported local curvature reach.
    Fold { margin: f64 },
    /// The estimated stress allowance is exceeded.
    Stress {
        point: StressPoint,
        sample: StressSample,
        limit: f64,
    },
    /// The geometry cannot be produced as one valid solid.
    Geometry(String),
    /// A required finished bearing is absent.
    Bearing(String),
    /// The kernel cannot establish the finished bearing or envelope.
    Unmeasured(String),
}

impl StripError {
    /// The code to attach to the source operand or site driving this failure.
    pub fn code(&self) -> &'static str {
        match self {
            Self::Stock | Self::Dimensions => "E0830",
            Self::DiscDimensions
            | Self::WaveDimensions
            | Self::WaveFrame
            | Self::Numerics
            | Self::LengthRange => "E0850",
            Self::Travel { .. } | Self::Tangent { .. } | Self::Seam { .. } | Self::Fold { .. } => {
                "E0833"
            }
            Self::Preload { .. } => "E0834",
            Self::Stress { .. } => "E0835",
            Self::Geometry(_) => "E0845",
            Self::Bearing(_) => "E0838",
            Self::Unmeasured(_) => "W0831",
        }
    }

    /// A diagnostic localized to the supplied builder or site span.
    /// Callers may add the two seat labels using the shared site diagnostics.
    pub fn diagnostic(&self, span: Span) -> Diagnostic {
        let mut diag = Diagnostic::error(self.to_string(), span).with_code(self.code());
        if matches!(self, Self::Unmeasured(_)) {
            diag.severity = Severity::Warning;
        }
        diag
    }
}

impl fmt::Display for StripError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Stock => write!(f, "spring strip needs finite positive E and proof stress and -1 < Poisson ratio < 0.5"),
            Self::Dimensions => write!(f, "spring strip dimensions must be finite and positive"),
            Self::DiscDimensions => write!(f, "disc spring needs 0 < thickness <= 6 mm, 1.3 <= OD/ID <= 3 and 0 < cone height/thickness <= 1.3"),
            Self::WaveDimensions => write!(f, "wave spring needs D > width > 0, free height > thickness > 0, 2 to 10 whole waves and 0 < gap <= 30 degrees"),
            Self::WaveFrame => write!(f, "wave spring centerline approaches the sweep up direction within one degree"),
            Self::Numerics => write!(f, "spring dimensions or stock exceed the numeric range of the strip model"),
            Self::LengthRange => write!(f, "strip spring requires a finite ordered length interval"),
            Self::Travel { length, minimum } => write!(f, "gap {length:.6} mm is below the working minimum {minimum:.6} mm"),
            Self::Preload { length, maximum } => write!(f, "gap {length:.6} mm exceeds the maximum {maximum:.6} mm for this pose"),
            Self::Tangent { tangent } => write!(f, "strip spring tangent {tangent:.6} N/mm is non-positive"),
            Self::Seam { clearance } => write!(f, "wave spring seam fails the separation screen ({clearance:.6} mm margin)"),
            Self::Fold { margin } => write!(f, "wave spring sweep fails the local fold screen ({margin:.6} margin)"),
            Self::Stress { point, sample, limit } => write!(f, "{point:?} stress {:.6} MPa at {:.6} mm exceeds the absolute allowance {limit:.6} MPa", sample.stress, sample.length),
            Self::Geometry(why) | Self::Bearing(why) | Self::Unmeasured(why) => f.write_str(why),
        }
    }
}

impl std::error::Error for StripError {}

/// Annular envelope and axial offset of its base relative to finished seat A.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StripEnvelope {
    /// Bounding annulus.
    pub tube: Envelope,
    /// Base z in A's local frame, mm.
    pub base_z: f64,
}

impl StripEnvelope {
    /// Place the annulus relative to seat A.
    pub fn build(
        self,
        backend: &mut impl GeometryBackend,
        a: &Transform,
    ) -> GeometryResult<Handle> {
        self.tube.build(
            backend,
            &a.compose(&Transform::translation(0.0, 0.0, self.base_z)),
        )
    }
}

fn disc_envelope(d: DiscSpring, length: f64) -> StripEnvelope {
    StripEnvelope {
        tube: Envelope {
            inner_radius: d.inner_d / 2.0,
            outer_radius: d.outer_d / 2.0,
            length,
        },
        base_z: 0.0,
    }
}

fn wave_envelope(w: WaveSpring, longest: f64, min_r: f64, max_r: f64) -> StripEnvelope {
    let slope = w.amplitude(longest) * f64::from(w.waves);
    let sideways = w.thickness / 2.0 * (slope / min_r.hypot(slope));
    StripEnvelope {
        tube: Envelope {
            inner_radius: (min_r - w.width / 2.0 - WAVE_PAD).max(0.0),
            outer_radius: (max_r + w.width / 2.0).hypot(sideways) + WAVE_PAD,
            length: longest + 2.0 * WAVE_PAD,
        },
        base_z: -WAVE_PAD,
    }
}

/// Validated local geometry recipe at a single gap. Disc and wave geometry is
/// clocked about +Z from A's frame, with B nominally at z = length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct StripPose {
    spring: StripSpring,
    length: f64,
    radius: f64,
}

impl StripPose {
    /// Loaded wave mean radius, or None for a disc whose rim radii are fixed.
    pub fn loaded_radius(self) -> Option<f64> {
        matches!(self.spring, StripSpring::Wave(_)).then_some(self.radius)
    }

    /// Annular envelope of this pose, padded for approximation on the wave.
    pub fn envelope(self) -> StripEnvelope {
        match self.spring {
            StripSpring::Disc(d) => disc_envelope(d, self.length),
            StripSpring::Wave(w) => wave_envelope(w, self.length, self.radius, self.radius),
        }
    }

    /// Confirm the actual wave shape stays within the padded envelope before
    /// using annular clearance. A disc's exact revolve already fixes its bounds.
    /// `body` must be the posed solid expressed in the supplied A frame.
    pub fn measure_envelope(
        self,
        backend: &mut impl GeometryBackend,
        body: Handle,
        a: &Transform,
    ) -> Result<StripEnvelope, StripError> {
        let envelope = self.envelope();
        if matches!(self.spring, StripSpring::Wave(_)) {
            let measured = (|| {
                let tube = envelope.build(backend, a)?;
                Ok((backend.volume(body)?, backend.common_volume(body, tube)?))
            })();
            let (total, inside) = measurement(measured)?;
            if !positive(total) || !positive(inside) || (total - inside).abs() > 1e-6 {
                return Err(StripError::Unmeasured(
                    "wave sweep containment in its padded envelope could not be established".into(),
                ));
            }
        }
        Ok(envelope)
    }

    /// Append the local relaxed or loaded body using existing geometry IR.
    /// Lower with `geom::lower_shape_to` and place in the finished A frame.
    pub fn append_geometry(self, scratch: &mut Design, span: Span) -> Result<ShapeId, StripError> {
        match self.spring {
            StripSpring::Disc(d) => {
                let (ri, ro) = (d.inner_d / 2.0, d.outer_d / 2.0);
                let rise = self.length - d.thickness;
                let profile = scratch.add_profile(Profile::Polygon {
                    points: [(ro, 0.0), (ri, rise), (ri, self.length), (ro, d.thickness)]
                        .into_iter()
                        .map(|(r, z)| (mm(r), mm(z)))
                        .collect(),
                });
                Ok(scratch.add_shape(
                    ShapeKind::RevolveProfile {
                        profile,
                        angle: Quantity::new(TAU, Dimension::Angle),
                        axis_offset: mm(0.0),
                    },
                    span,
                    vec![],
                ))
            }
            StripSpring::Wave(w) => {
                let points = wave_points(w, self.radius, self.length)?;
                let scalar = |v| Quantity::new(v, Dimension::Dimensionless);
                let path = scratch.add_path(Path::Points {
                    points,
                    closed: false,
                    up: PointPathUp::Fixed((scalar(0.0), scalar(0.0), scalar(1.0))),
                });
                let profile = scratch.add_profile(Profile::Rect {
                    w: mm(w.width),
                    h: mm(w.thickness),
                });
                Ok(scratch.add_shape(ShapeKind::Sweep { profile, path }, span, vec![]))
            }
        }
    }

    /// Intended bearing footprints ordered A then B. Use them to discover
    /// finished heights, rebuild at the measured gap and verify the resulting contacts.
    pub fn contacts(self) -> [StripContact; 2] {
        let footprints = match self.spring {
            StripSpring::Disc(d) => {
                let half_width = SEAT_LINEAR_TOLERANCE.min(d.inner_d / 4.0);
                [d.outer_d / 2.0, d.inner_d / 2.0]
                    .map(|radius| BearingFootprint::Rim { radius, half_width })
            }
            StripSpring::Wave(w) => [true, false].map(|low| BearingFootprint::Crests {
                radius: self.radius,
                width: w.width,
                angles: w
                    .crests()
                    .filter_map(|(angle, is_low)| (is_low == low).then_some(angle))
                    .collect(),
            }),
        };
        let [a, b] = footprints;
        [
            StripContact {
                z: 0.0,
                outward: -1.0,
                footprint: a,
            },
            StripContact {
                z: self.length,
                outward: 1.0,
                footprint: b,
            },
        ]
    }
}

fn mm(value: f64) -> Quantity {
    Quantity::new(value, Dimension::Length)
}

type PathPoints = Vec<(Quantity, Quantity, Quantity)>;

fn wave_points(w: WaveSpring, radius: f64, length: f64) -> Result<PathPoints, StripError> {
    const MAX_SEGMENTS: usize = 2048;
    let n = f64::from(w.waves);
    let amplitude = w.amplitude(length);
    let start = w.gap / 2.0;
    let end = TAU - start;
    let min_step = 2.0 * crate::geom::POINT_PATH_MIN_SPACING / radius;
    // Include the surviving crests and limit chord sag using |p''|, with
    // at least 16 segments per wave before clipping the missing arc.
    let max_step = (PI / (8.0 * n)).min((8.0 * WAVE_PAD / radius.hypot(amplitude * n * n)).sqrt());
    let point = |angle: f64| {
        let (sin, cos) = angle.sin_cos();
        // Equivalent to cos(N*theta) with the seam centered at a zero crossing.
        (
            mm(radius * cos),
            mm(radius * sin),
            mm(length / 2.0 + amplitude * (n * angle).sin()),
        )
    };
    let mut points = vec![point(start)];
    let mut prev = start;
    for angle in w
        .crests()
        .map(|(angle, _)| angle)
        .filter(|&angle| angle - start > min_step && end - angle > min_step)
        .chain(std::iter::once(end))
    {
        let step = angle - prev;
        let wanted = (step / max_step).ceil();
        if !positive(wanted)
            || wanted > (MAX_SEGMENTS + 1).saturating_sub(points.len()) as f64
            || step / wanted < min_step
        {
            return Err(StripError::Geometry(
                "wave spring point path exceeds the supported spacing or segment count".into(),
            ));
        }
        let count = wanted as u32;
        points.extend((1..=count).map(|i| {
            let t = f64::from(i) / f64::from(count);
            point(if i == count { angle } else { prev + step * t })
        }));
        prev = angle;
    }
    Ok(points)
}

/// An ideal line contact widened only for a localized kernel support probe.
#[derive(Clone, Debug, PartialEq)]
pub enum BearingFootprint {
    /// An axisymmetric disc rim.
    Rim { radius: f64, half_width: f64 },
    /// Radial line contacts at the surviving sine extrema, clocked in A.
    Crests {
        radius: f64,
        width: f64,
        angles: Vec<f64>,
    },
}

/// A rim or set of crest contacts on one axial end.
#[derive(Clone, Debug, PartialEq)]
pub struct StripContact {
    /// Contact plane height above A in the posed geometry, mm.
    pub z: f64,
    /// Outward normal sign along A's local +Z, also the inward seat direction.
    pub outward: f64,
    /// Required bearing on this end.
    pub footprint: BearingFootprint,
}

/// Measured support of all contact lines on one finished spring seat.
#[derive(Clone, Debug, PartialEq)]
pub struct StripBearing {
    /// Measured area of the finite support probes, mm².
    pub probe_area: f64,
    /// Largest measured distance from the posed body to a supported probe, mm.
    pub max_gap: f64,
}

impl StripContact {
    fn probes(
        &self,
        backend: &mut impl GeometryBackend,
        frame: &Transform,
    ) -> GeometryResult<Vec<(Handle, f64)>> {
        let depth = SEAT_LINEAR_TOLERANCE;
        let z = if self.outward < 0.0 { 0.0 } else { -depth };
        match &self.footprint {
            BearingFootprint::Rim { radius, half_width } => {
                let band = Envelope {
                    inner_radius: radius - half_width,
                    outer_radius: radius + half_width,
                    length: depth,
                };
                let p = band.build(
                    backend,
                    &frame.compose(&Transform::translation(0.0, 0.0, z)),
                )?;
                Ok(vec![(p, 4.0 * PI * radius * half_width)])
            }
            BearingFootprint::Crests {
                radius,
                width,
                angles,
            } => {
                let tangential = depth.min(*width);
                let base = backend.box3(*width, tangential, depth)?;
                let mut probes = Vec::with_capacity(angles.len());
                for &angle in angles {
                    let (sin, cos) = angle.sin_cos();
                    let rot = Transform {
                        rot: [[cos, -sin, 0.0], [sin, cos, 0.0], [0.0, 0.0, 1.0]],
                        trans: [0.0; 3],
                    };
                    let at = frame.compose(&rot).compose(&Transform::translation(
                        radius - width / 2.0,
                        -tangential / 2.0,
                        z,
                    ));
                    let p = crate::mechanism::place(backend, base, &at)?;
                    probes.push((p, width * tangential));
                }
                Ok(probes)
            }
        }
    }

    /// Measure this seat's finished offset from a candidate plane, with
    /// positive offset into the seat. The frame origin is on that plane.
    /// Orient X/Y as in seat A for both ends so the wave clocking stays fixed.
    /// Every contact line requires backing from the same parallel seat plane.
    pub fn finished_offset(
        &self,
        backend: &mut impl GeometryBackend,
        seat: Handle,
        frame: &Transform,
    ) -> Result<f64, StripError> {
        let probes = measurement(self.probes(backend, frame))?;
        self.support(backend, seat, frame, &probes)
            .map(|(_, offset)| offset)
    }

    /// Verify that the actual rim/crests reach their measured, backed plane.
    /// The supplied frame is on the rebuilt pose's finished plane with A's
    /// clocking. Run interpenetration separately against the exact posed solid.
    pub fn measure(
        &self,
        backend: &mut impl GeometryBackend,
        body: Handle,
        seat: Handle,
        frame: &Transform,
    ) -> Result<StripBearing, StripError> {
        let probes = measurement(self.probes(backend, frame))?;
        let (probe_area, offset) = self.support(backend, seat, frame, &probes)?;
        if offset.abs() > BEARING_EPS {
            return Err(StripError::Unmeasured(
                "strip pose plane and finished bearing height differ".into(),
            ));
        }
        let tol = match self.footprint {
            BearingFootprint::Rim { .. } => BEARING_EPS,
            BearingFootprint::Crests { .. } => WAVE_PAD,
        };
        let shift = frame
            .z_axis()
            .map(|x| x * self.outward * SEAT_LINEAR_TOLERANCE);
        let mut max_gap: f64 = 0.0;
        for (probe, _) in probes {
            // Search the support side only. A probe extending into the
            // spring would hide a gap to its intended bearing plane.
            let p = measurement(crate::mechanism::place(
                backend,
                probe,
                &Transform {
                    trans: shift,
                    ..Transform::IDENTITY
                },
            ))?;
            let gap = measurement(backend.distance(body, p))?;
            if !gap.is_finite() || gap < 0.0 {
                return Err(StripError::Unmeasured(
                    "invalid strip bearing distance".into(),
                ));
            }
            if gap > tol {
                return Err(StripError::Bearing(format!(
                    "strip spring misses its supported bearing by {gap:.6} mm"
                )));
            }
            max_gap = max_gap.max(gap);
        }
        Ok(StripBearing {
            probe_area,
            max_gap,
        })
    }

    fn support(
        &self,
        backend: &mut impl GeometryBackend,
        seat: Handle,
        frame: &Transform,
        probes: &[(Handle, f64)],
    ) -> Result<(f64, f64), StripError> {
        let normal = frame.z_axis().map(|x| self.outward * x);
        let mut offset: Option<f64> = None;
        let mut area = 0.0;
        for &(probe, required) in probes {
            let result = measurement(backend.planar_bearing(
                probe,
                seat,
                frame.trans,
                normal,
                normal,
                SEAT_LINEAR_TOLERANCE,
            ))?;
            let Some((covered, _, delta)) = result else {
                return Err(StripError::Bearing(
                    "strip contact has no finished planar support".into(),
                ));
            };
            if !positive(covered) || !delta.is_finite() || covered < required * (1.0 - 1e-6) {
                return Err(StripError::Bearing(
                    "finished seat does not cover the strip contact footprint".into(),
                ));
            }
            if offset.is_some_and(|prior| (delta - prior).abs() > BEARING_EPS) {
                return Err(StripError::Unmeasured(
                    "strip contacts meet more than one finished seat height".into(),
                ));
            }
            offset = Some(delta);
            area += covered;
        }
        offset.map(|delta| (area, delta)).ok_or_else(|| {
            StripError::Bearing("wave spring has no surviving crest on this end".into())
        })
    }
}

fn measurement<T>(result: GeometryResult<T>) -> Result<T, StripError> {
    result.map_err(|e| StripError::Unmeasured(e.message))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn stock(proof: f64) -> StripStock {
        StripStock::new(206_000.0, 0.30, proof).unwrap()
    }

    fn close(actual: f64, expected: f64, tolerance: f64) {
        assert!(
            (actual - expected).abs() <= tolerance,
            "{actual} != {expected}"
        );
    }

    #[test]
    fn din_disc_golden_and_working_limits() {
        let disc = DiscSpring::new(25.0, 12.5, 1.25, 0.5, stock(1600.0)).unwrap();
        let spring = StripSpring::Disc(disc);
        let [k1, _, _] = disc.factors();
        close(k1, 0.6943332, 1e-7);
        let pose = spring.prove([1.5; 2], LengthUse::Operating).unwrap();
        pose.check().unwrap();
        close(pose.force[0], 1079.975197, 1e-6);
        close(pose.tangent[0], 3993.870542, 1e-6);
        let [om, i, ii, iii, iv] = pose.stresses.as_slice() else {
            panic!("expected all five disc points");
        };
        assert_eq!(
            [om.point, i.point, ii.point, iii.point, iv.point],
            [
                StressPoint::Om,
                StressPoint::I,
                StressPoint::Ii,
                StressPoint::Iii,
                StressPoint::Iv
            ]
        );
        close(i.min.stress, -1136.936265, 1e-6);
        close(ii.max.stress, 659.715081, 1e-6);
        let full = spring
            .prove(
                [spring.min_length(), spring.free_length()],
                LengthUse::Installation,
            )
            .unwrap();
        assert_eq!(full.travel_margin, 0.0);
        assert_eq!(full.preload_margin, 0.0);
        assert!(full.tangent[0] > 0.0 && full.tangent[0] < full.tangent[1]);
        assert_eq!(full.tangent[1], spring.rate());
        assert_eq!(full.check().unwrap_err().code(), "E0835");
        assert_eq!(
            spring
                .prove([spring.free_length(); 2], LengthUse::Operating)
                .unwrap_err()
                .code(),
            "E0834"
        );
        assert_eq!(
            spring.pose(spring.min_length() - 0.001).unwrap_err().code(),
            "E0833"
        );
        let delta = 1e-5;
        close(
            (spring.energy(1.5 - delta) - spring.energy(1.5 + delta)) / (2.0 * delta),
            pose.force[0],
            1e-6,
        );
    }

    #[test]
    fn disc_range_preserves_interior_stationary_stresses_and_tangent_extremes() {
        for ratio in [1.3, 3.0] {
            let outer = 20.0 * ratio;
            let disc = DiscSpring::new(outer, 20.0, 2.0, 2.6, stock(1600.0)).unwrap();
            let spring = StripSpring::Disc(disc);
            let lo = spring.min_length();
            let hi = spring.free_length();
            let full = spring.prove([lo, hi], LengthUse::Installation).unwrap();
            let a = 1.3_f64;
            let scale = disc.c * 2.0;
            close(full.tangent[0] / scale, 1.0 - 0.40625 * a * a, 1e-12);
            close(full.tangent[1] / scale, 1.0 + a * a, 1e-12);
            let ii = full
                .stresses
                .iter()
                .find(|r| r.point == StressPoint::Ii)
                .unwrap();
            let [_, k2, k3] = disc.factors();
            let stationary = a - k3 / k2;
            assert!(lo < ii.min.length && ii.min.length < hi);
            close(ii.min.length, hi - 2.0 * stationary, 1e-12);
            close(ii.min.stress, -0.5 * disc.c * k2 * stationary.powi(2), 1e-9);
        }
    }

    #[test]
    fn smalley_wave_golden_and_centerline_length() {
        let wave =
            WaveSpring::new(20.0, 3.0, 0.6, 1.8, 3.0, 10_f64.to_radians(), stock(1600.0)).unwrap();
        let spring = StripSpring::Wave(wave);
        let pose = spring.prove([1.55; 2], LengthUse::Operating).unwrap();
        pose.check().unwrap();
        close(wave.factor(), 3.88, 0.0);
        close(spring.rate(), 471.285901, 1e-6);
        close(pose.force[0], 117.821475, 1e-6);
        close(pose.stresses[0].max.stress, 571.214631, 1e-6);
        let radius = spring.pose(1.55).unwrap().loaded_radius().unwrap();
        let radius_at_limit = spring
            .pose(spring.min_length())
            .unwrap()
            .loaded_radius()
            .unwrap();
        assert!(10.0 < radius && radius < radius_at_limit);
        let seam = wave.gap() / 2.0;
        // Independent composite midpoint rule on the full retained arc.
        let step = (TAU - 2.0 * seam) / 8192.0;
        let length: f64 = (0..8192)
            .map(|i| {
                radius.hypot(
                    wave.amplitude(1.55) * 3.0 * (3.0 * (seam + (f64::from(i) + 0.5) * step)).cos(),
                )
            })
            .sum::<f64>()
            * step;
        close(length, wave.free_arc_length(), 2e-8);
        assert_eq!(
            spring.pose(spring.min_length() - 0.001).unwrap_err().code(),
            "E0833"
        );
    }

    #[test]
    fn wave_manufacturer_example_and_factor_bands() {
        let manufacturer_stock = StripStock::new(206_843.0, 0.3, 2000.0).unwrap();
        let wave = WaveSpring::new(
            36.37,
            3.63,
            0.46,
            4.85,
            3.0,
            10_f64.to_radians(),
            manufacturer_stock,
        )
        .unwrap();
        let s = 111.2 / wave.rate;
        close(s, 2.87, 0.01);
        close(111.2 * wave.stress_per_force, 1378.0, 1.0);
        for (n, k) in [
            (2, 3.88),
            (4, 3.88),
            (5, 2.90),
            (6, 2.90),
            (7, 2.30),
            (9, 2.30),
            (10, 2.13),
        ] {
            let w = WaveSpring::new(
                30.0,
                3.0,
                0.4,
                1.6,
                f64::from(n),
                30_f64.to_radians(),
                stock(1600.0),
            )
            .unwrap();
            close(w.factor(), k, 0.0);
        }
    }

    #[test]
    fn strip_builder_domains_and_wave_seam_and_fold() {
        assert_eq!(
            StripStock::new(206_000.0, 0.5, 1600.0).unwrap_err().code(),
            "E0830"
        );
        assert_eq!(
            DiscSpring::new(30.1, 10.0, 2.0, 1.0, stock(1600.0))
                .unwrap_err()
                .code(),
            "E0850"
        );
        let w =
            |n, gap| WaveSpring::new(20.0, 3.0, 0.6, 1.8, n, f64::to_radians(gap), stock(1600.0));
        assert_eq!(w(3.1, 10.0).unwrap_err().code(), "E0850");
        assert_eq!(w(3.0, 30.001).unwrap_err().code(), "E0850");
        assert!(matches!(w(3.0, 0.05), Err(StripError::Seam { clearance }) if clearance < 0.0));
        let spring = StripSpring::Wave(w(3.0, 0.1).unwrap());
        let range = spring.prove([1.4, 1.8], LengthUse::Installation).unwrap();
        assert!(range.wave.unwrap().seam_clearance > 0.0);
        assert!(
            matches!(WaveSpring::new(20.0, 4.0, 2.0, 10.0, 9.0, PI / 6.0, stock(1600.0)), Err(StripError::Fold { margin }) if margin < 0.0)
        );
    }
}
