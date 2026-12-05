//! EN 13906-2 extension and EN 13906-3 torsion spring models and their end forms.
//!
//! Lengths are in mm, angles in radians, forces in N, torques in N·mm and stresses
//! in MPa. Geometry is local to the spring; the assembly supplies the finished
//! bearing frames, signed pivot coordinate, and verified support geometry.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::fmt;

use super::{AxialGap, GuideKind, Wire, SEAT_ANGLE_TOLERANCE, SEAT_LINEAR_TOLERANCE};
use crate::assembly::Transform;
use crate::diag::Diagnostic;
use crate::geom::{BBox, MAX_POINT_PATH_POINTS, PATH_ARC_SEGMENTS_PER_QUARTER};
use crate::ir::{Design, Path, PointPathUp, Profile, ShapeId, ShapeKind};
use crate::material::WireStock;
use crate::span::Span;
use crate::units::{Dimension, Quantity};

const MAX_PITCH_RATIO: f64 = 0.1;
const MAX_LEG_DEFLECTION_RATIO: f64 = 0.1;
const SEAM: f64 = 1e-4;
const STATIONS_PER_TURN: usize = 4 * PATH_ARC_SEGMENTS_PER_QUARTER as usize;
pub(crate) const END_STATIONS: usize = 64;
const HOOK_START: f64 = FRAC_PI_2;
const HOOK_END: f64 = 7.0 * PI / 4.0;

type Point = [f64; 3];

/// A quantitative check. Its signed margin is positive on the acceptable side.
/// A zero margin is accepted unless the check explicitly requires clearance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Limit {
    pub name: &'static str,
    pub value: f64,
    pub bound: f64,
    pub sense: Sense,
    pub code: &'static str,
}

/// Which side of the bound is acceptable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Sense {
    AtLeast,
    AtMost,
    Greater,
}

impl Limit {
    fn new(name: &'static str, value: f64, bound: f64, sense: Sense, code: &'static str) -> Self {
        Self {
            name,
            value,
            bound,
            sense,
            code,
        }
    }

    /// Positive spare distance, effort, angle or stress in the check's units.
    pub fn margin(self) -> f64 {
        match self.sense {
            Sense::AtLeast | Sense::Greater => self.value - self.bound,
            Sense::AtMost => self.bound - self.value,
        }
    }

    /// Accept a finite value on the specified side of a finite bound.
    pub fn passes(self) -> bool {
        self.value.is_finite()
            && self.bound.is_finite()
            && match self.sense {
                Sense::Greater => self.margin() > 0.0,
                Sense::AtLeast | Sense::AtMost => self.margin() >= 0.0,
            }
    }
}

impl fmt::Display for Limit {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let op = match self.sense {
            Sense::AtLeast => "at least",
            Sense::AtMost => "at most",
            Sense::Greater => "greater than",
        };
        write!(
            f,
            "{} is {:.6}; require {op} {:.6}",
            self.name, self.value, self.bound
        )
    }
}

/// A builder, pose or measurement failure. A caller can add the relevant
/// builder, pin, axis or slot labels to its diagnostic.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Error {
    Dimensions(&'static str),
    Stock,
    Alignment,
    Domain(Limit),
    Geometry(&'static str),
    Unmeasured(&'static str),
}

impl Error {
    /// Diagnostic code for this failure.
    pub fn code(self) -> &'static str {
        match self {
            Self::Dimensions(_) | Self::Stock => "E0830",
            Self::Alignment => "E0832",
            Self::Domain(limit) => limit.code,
            Self::Geometry(_) => "E0845",
            Self::Unmeasured(_) => "W0831",
        }
    }

    /// Localize the diagnostic at the builder or site.
    pub fn diagnostic(self, span: Span) -> Diagnostic {
        let d = if matches!(self, Self::Unmeasured(_)) {
            Diagnostic::warning(self.to_string(), span)
        } else {
            Diagnostic::error(self.to_string(), span)
        };
        d.with_code(self.code())
    }
}

impl fmt::Display for Error {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Dimensions(why) | Self::Geometry(why) | Self::Unmeasured(why) => f.write_str(why),
            Self::Stock => f.write_str("wire diameter is outside the tabulated stock range"),
            Self::Alignment => f.write_str(
                "finished spring bearing frames do not meet the position or axis tolerances",
            ),
            Self::Domain(limit) => fmt::Display::fmt(limit, f),
        }
    }
}

fn wire_stock(wire: Wire, turns: f64) -> Result<WireStock, Error> {
    let index = wire.mean_d / wire.d;
    if !wire.d.is_finite()
        || wire.d <= 0.0
        || wire.d > 20.0
        || !turns.is_finite()
        || turns < 2.0
        || !(4.0..=20.0).contains(&index)
    {
        return Err(Error::Dimensions("require finite wire diameter in (0, 20] mm, at least two body turns and spring index D/d in [4, 20]"));
    }
    wire.material.material().stock(wire.d).ok_or(Error::Stock)
}

fn allowed(limit: Limit) -> Result<(), Error> {
    if limit.passes() {
        Ok(())
    } else {
        Err(Error::Domain(limit))
    }
}

fn stress(name: &'static str, value: f64, bound: f64) -> Limit {
    Limit::new(name, value, bound, Sense::AtMost, "E0835")
}

fn ordered([lo, hi]: [f64; 2]) -> Result<(), Error> {
    if lo.is_finite() && hi.is_finite() && hi >= lo {
        Ok(())
    } else {
        Err(Error::Domain(Limit::new(
            "interval width",
            hi - lo,
            0.0,
            Sense::AtLeast,
            "E0850",
        )))
    }
}

/// A relaxed close-wound spring with two full machine hooks.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Extension {
    wire: Wire,
    stock: WireStock,
    turns: f64,
    initial_tension: f64,
    bend_r: f64,
    free_length: f64,
    rate: f64,
}

impl Extension {
    /// Validate dimensions, tabulated stock and the automatic-coiling initial-tension screen.
    pub fn new(wire: Wire, turns: f64, initial_tension: f64, bend_r: f64) -> Result<Self, Error> {
        let stock = wire_stock(wire, turns)?;
        if !bend_r.is_finite()
            || bend_r <= wire.d / 2.0
            || !initial_tension.is_finite()
            || initial_tension < 0.0
        {
            return Err(Error::Dimensions("require nonnegative finite initial tension and a finite hook bend radius greater than d/2"));
        }
        let material = wire.material.material();
        let free_length = (turns + 1.0) * wire.d + 2.0 * (wire.mean_d - wire.d);
        let effective = turns + material.shear_modulus / material.youngs_modulus;
        let rate =
            material.shear_modulus * wire.d.powi(4) / (8.0 * wire.mean_d.powi(3) * effective);
        if !free_length.is_finite() || !rate.is_finite() || rate <= 0.0 {
            return Err(Error::Dimensions(
                "extension spring length or rate is outside numeric range",
            ));
        }
        let spec = Self {
            wire,
            stock,
            turns,
            initial_tension,
            bend_r,
            free_length,
            rate,
        };
        allowed(spec.initial_tension_screen())?;
        Ok(spec)
    }

    /// Nominal diameters and stock identity.
    pub fn wire(self) -> Wire {
        self.wire
    }
    /// Guaranteed wire diameters and minimum tensile strength.
    pub fn stock(self) -> WireStock {
        self.stock
    }
    /// Number of body turns used by the geometry.
    pub fn body_turns(self) -> f64 {
        self.turns
    }
    /// Bend radius r2 at the hook root.
    pub fn bend_radius(self) -> f64 {
        self.bend_r
    }
    /// Inside bearing point to inside bearing point at rest.
    pub fn free_length(self) -> f64 {
        self.free_length
    }
    /// Nominal relaxed outside diameter of the body.
    pub fn outer_d(self) -> f64 {
        self.wire.mean_d + self.wire.d
    }
    /// Nominal relaxed inside diameter of the body.
    pub fn inner_d(self) -> f64 {
        self.wire.mean_d - self.wire.d
    }
    /// Effective turns, including end compliance.
    pub fn active_coils(self) -> f64 {
        let material = self.wire.material.material();
        self.turns + material.shear_modulus / material.youngs_modulus
    }
    /// Stiffness in N/mm.
    pub fn rate(self) -> f64 {
        self.rate
    }
    /// Force needed to begin separating the coils.
    pub fn initial_tension(self) -> f64 {
        self.initial_tension
    }

    /// Prove the initial tension against the automatic-coiling strength screen (E0847).
    pub fn initial_tension_screen(self) -> Limit {
        let w = self.wire.mean_d / self.wire.d;
        Limit::new(
            "initial-tension shear (MPa)",
            super::nominal_stress(self.wire, self.initial_tension),
            (0.075 - 0.00375 * w) * self.stock.tensile_min,
            Sense::AtMost,
            "E0847",
        )
    }

    /// Measure length from finished pin-bearing frames and screen both pin axes.
    /// Both local +Y axes name the pin axes, and both +Z point from A toward B.
    pub fn pin_gap(a: Transform, b: Transform) -> Result<AxialGap, Error> {
        let gap = AxialGap::between(a, b);
        let y_a = a.apply_dir([0.0, 1.0, 0.0]);
        let y_b = b.apply_dir([0.0, 1.0, 0.0]);
        for limit in [
            Limit::new(
                "axial bearing separation (mm)",
                gap.length,
                0.0,
                Sense::Greater,
                "E0832",
            ),
            Limit::new(
                "lateral bearing offset (mm)",
                gap.lateral,
                SEAT_LINEAR_TOLERANCE,
                Sense::AtMost,
                "E0832",
            ),
            Limit::new(
                "pull-axis tilt (rad)",
                gap.tilt,
                SEAT_ANGLE_TOLERANCE,
                Sense::AtMost,
                "E0832",
            ),
            Limit::new(
                "pin-axis tilt (rad)",
                norm(cross(y_a, y_b)).atan2(dot(y_a, y_b)),
                SEAT_ANGLE_TOLERANCE,
                Sense::AtMost,
                "E0832",
            ),
        ] {
            allowed(limit)?;
        }
        Ok(gap)
    }

    /// The tensile branch, including its loaded-side limit F0 at L0. A slack
    /// pose is outside the law. Check the returned preload and strength margins
    /// for operation, or check only strength on a relaxed-to-loaded mount path.
    pub fn at(self, length: f64) -> Result<ExtensionPose, Error> {
        let x = length - self.free_length;
        allowed(Limit::new(
            "extension (mm)",
            x,
            0.0,
            Sense::AtLeast,
            "E0834",
        ))?;
        let d = self.wire.d;
        let mean = self.wire.mean_d;
        let pitch = d + x / self.turns;
        let mean_d = (mean * mean - (pitch - d) * (pitch + d) / (PI * PI)).sqrt();
        allowed(Limit::new(
            "pitch/(πD)",
            pitch / (PI * mean_d),
            MAX_PITCH_RATIO,
            Sense::AtMost,
            "E0850",
        ))?;
        let force = self.initial_tension + self.rate * x;
        let w = mean / d;
        let c2 = 2.0 * self.bend_r / d;
        let ka = (4.0 * w * w - w - 1.0) / (4.0 * w * (w - 1.0));
        let kb = 1.0 + 0.75 / (c2 - 1.0);
        let shear = super::nominal_stress(self.wire, force);
        let rm = self.stock.tensile_min;
        Ok(ExtensionPose {
            spec: self,
            length,
            pitch,
            mean_d,
            force,
            preload: Limit::new(
                "operating bearing separation (mm)",
                length,
                self.free_length + SEAT_LINEAR_TOLERANCE,
                Sense::AtLeast,
                "E0834",
            ),
            strength: [
                stress(
                    "corrected body shear (MPa)",
                    (w + 0.5) / (w - 0.75) * shear,
                    self.wire.material.material().operating_stress_ratio * rm,
                ),
                stress(
                    "hook A bending (MPa)",
                    (2.0 * ka + d / (2.0 * mean)) * shear,
                    0.50 * rm,
                ),
                stress("hook B shear (MPa)", kb * shear, 0.35 * rm),
            ],
        })
    }

    /// Endpoints bound the tensile effort, stress, pitch and body diameter on
    /// an independently certified length interval. Check preload at the low
    /// end, strength at the high end, and capture/clearance over the interval.
    pub fn range(self, length: [f64; 2]) -> Result<[ExtensionPose; 2], Error> {
        ordered(length)?;
        let [lo, hi] = length;
        Ok([self.at(lo)?, self.at(hi)?])
    }
}

/// Evaluated extension branch. Both ends experience the same hook stress
/// screens, and the spring pulls A along +Z and B along −Z.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ExtensionPose {
    spec: Extension,
    length: f64,
    pitch: f64,
    mean_d: f64,
    force: f64,
    /// E0834 when the close-wound body lacks operating extension.
    pub preload: Limit,
    /// E0835 screens in order: body shear, hook bending, hook shear.
    pub strength: [Limit; 3],
}

impl ExtensionPose {
    /// Spring specification, including relaxed dimensions.
    pub fn spec(self) -> Extension {
        self.spec
    }
    /// Finished bearing separation.
    pub fn length(self) -> f64 {
        self.length
    }
    /// Nominal body pitch, before numerical seam clearance.
    pub fn pitch(self) -> f64 {
        self.pitch
    }
    /// Loaded mean body diameter.
    pub fn mean_d(self) -> f64 {
        self.mean_d
    }
    /// Tensile force magnitude in N.
    pub fn force(self) -> f64 {
        self.force
    }
    /// Loaded inside and outside body diameters using the largest stock wire.
    pub fn body_diameters(self) -> [f64; 2] {
        let d = self.spec.stock.diameter_max;
        [self.mean_d - d, self.mean_d + d]
    }

    /// Two local hook contacts, with bearing origin as in the finished pin
    /// frame, and the spring/outward pull axis along its +Z.
    pub fn hooks(self) -> [Hook; 2] {
        let wire = self.spec.wire;
        let coil = self.coil();
        [End::A, End::B].map(|end| {
            let arc = self.hook_arc(coil, end);
            Hook {
                bearing: [0.0, 0.0, self.length * end.fraction()],
                pull: [0.0, 0.0, -end.sign()],
                axis: [0.0, 1.0, 0.0],
                max_wire_radius: self.spec.stock.diameter_max / 2.0,
                eye_inner_d: wire.mean_d - self.spec.stock.diameter_max,
                mouth: [arc.point(HOOK_START), arc.point(HOOK_END)],
            }
        })
    }
}

/// A relaxed coil with two tangential legs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Torsion {
    wire: Wire,
    stock: WireStock,
    turns: f64,
    legs: [f64; 2],
    body_compliance: f64,
    leg_compliances: [f64; 2],
    rate: f64,
}

impl Torsion {
    /// Validate body dimensions, positive leg lengths and tabulated stock.
    pub fn new(wire: Wire, turns: f64, legs: [f64; 2]) -> Result<Self, Error> {
        let stock = wire_stock(wire, turns)?;
        if legs.into_iter().any(|l| !l.is_finite() || l <= 0.0) {
            return Err(Error::Dimensions(
                "require finite positive tangential leg lengths",
            ));
        }
        let e = wire.material.material().youngs_modulus;
        let i = PI * wire.d.powi(4) / 64.0;
        let body_compliance = 64.0 * wire.mean_d * turns / (e * wire.d.powi(4));
        let leg_compliances = legs.map(|l| {
            let r = arm(wire, l);
            (l / r).powi(2) * l / (3.0 * e * i)
        });
        let [ca, cb] = leg_compliances;
        let rate = 1.0 / (body_compliance + ca + cb);
        if !rate.is_finite() || rate <= 0.0 {
            return Err(Error::Dimensions(
                "torsion spring compliance is outside numeric range",
            ));
        }
        Ok(Self {
            wire,
            stock,
            turns,
            legs,
            body_compliance,
            leg_compliances,
            rate,
        })
    }

    /// Nominal diameters and stock identity.
    pub fn wire(self) -> Wire {
        self.wire
    }
    /// Guaranteed wire diameters and minimum tensile strength.
    pub fn stock(self) -> WireStock {
        self.stock
    }
    /// Nominal relaxed outside diameter.
    pub fn outer_d(self) -> f64 {
        self.wire.mean_d + self.wire.d
    }
    /// Nominal relaxed inside diameter.
    pub fn inner_d(self) -> f64 {
        self.wire.mean_d - self.wire.d
    }
    /// Relaxed body turns.
    pub fn active_coils(self) -> f64 {
        self.turns
    }
    /// Tangential leg lengths ordered A, B.
    pub fn leg_lengths(self) -> [f64; 2] {
        self.legs
    }
    /// Right-hand angle from relaxed leg A's tip ray to leg B's, in radians.
    pub fn free_leg_angle(self) -> f64 {
        let [a, b] = self.legs;
        let radius = self.wire.mean_d / 2.0;
        (TAU * self.turns.rem_euclid(1.0) + a.atan2(radius) + b.atan2(radius)).rem_euclid(TAU)
    }

    /// Spring rate including both legs, in N·mm/rad.
    pub fn angular_rate(self) -> f64 {
        self.rate
    }

    /// Evaluate closing wind from the signed, unwrapped pivot coordinate.
    /// The spring moment on the hub opposes increasing q.
    pub fn at_pivot(self, wind0: f64, q: f64) -> Result<TorsionPose, Error> {
        self.at(wind0 + q)
    }

    /// Evaluate a closing wind angle. Zero is evaluable for mounting and is
    /// rejected by the operating preload check.
    pub fn at(self, wind: f64) -> Result<TorsionPose, Error> {
        allowed(Limit::new(
            "closing wind (rad)",
            wind,
            0.0,
            Sense::AtLeast,
            "E0834",
        ))?;
        let moment = self.rate * wind;
        let body_angle = moment * self.body_compliance;
        let turns = self.turns + body_angle / TAU;
        let mean_d = self.wire.mean_d * (self.turns / turns);
        let d = self.wire.d;
        let w = self.wire.mean_d / d;
        let pitch = build_pitch(mean_d, d, d);
        allowed(Limit::new(
            "pitch/(πD)",
            pitch / (PI * mean_d),
            MAX_PITCH_RATIO,
            Sense::AtMost,
            "E0850",
        ))?;
        let bend = 32.0 * moment / (PI * d.powi(3));
        let limit = 0.70 * self.stock.tensile_min;
        let [a, b] = self.legs.map(|l| bend * l / arm(self.wire, l));
        let [la, lb] = self.legs;
        let [ca, cb] = self.leg_compliances;
        let da = moment * ca * arm(self.wire, la);
        let db = moment * cb * arm(self.wire, lb);
        allowed(Limit::new(
            "maximum leg deflection / leg length",
            (da / la).max(db / lb),
            MAX_LEG_DEFLECTION_RATIO,
            Sense::AtMost,
            "E0850",
        ))?;
        // The modeled leads straighten after leaving the helix. The two
        // axial offsets together are at most pitch / TAU.
        let d_max = self.stock.diameter_max;
        let axial_max = ((turns + 1.5) * d_max).max((turns + 1.0 / TAU) * pitch + d_max);
        Ok(TorsionPose {
            spec: self,
            wind,
            moment,
            body_angle,
            turns,
            mean_d,
            pitch,
            axial_max,
            leg_deflections: [da, db],
            preload: Limit::new(
                "operating closing wind (rad)",
                wind,
                // The radius of either tip is at least its tangential leg
                // length, even when bending and mandrel shrink reduce the
                // radial component. Use the shorter arm for a safe arc margin.
                SEAT_LINEAR_TOLERANCE / la.min(lb),
                Sense::AtLeast,
                "E0834",
            ),
            strength: [
                stress(
                    "corrected body bending (MPa)",
                    (w + 0.07) / (w - 0.75) * bend,
                    limit,
                ),
                stress("first leg root bending (MPa)", a, limit),
                stress("second leg root bending (MPa)", b, limit),
            ],
        })
    }

    /// Endpoints bound moment, stress, body diameter and axial growth for an
    /// independently certified unwrapped angle interval. Leg clearance and
    /// capture need a separate swept proof.
    pub fn range(self, wind: [f64; 2]) -> Result<[TorsionPose; 2], Error> {
        ordered(wind)?;
        let [lo, hi] = wind;
        Ok([self.at(lo)?, self.at(hi)?])
    }
}

fn arm(wire: Wire, length: f64) -> f64 {
    (wire.mean_d / 2.0).hypot(length)
}

/// Evaluated closing branch. Geometry starts at the lower coil-center plane
/// with the first leg's root at +X. The signed pivot axis is +Z.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TorsionPose {
    spec: Torsion,
    wind: f64,
    moment: f64,
    body_angle: f64,
    turns: f64,
    mean_d: f64,
    pitch: f64,
    axial_max: f64,
    leg_deflections: [f64; 2],
    /// E0834 below the minimum operating tip arc; negative wind is outside the law.
    pub preload: Limit,
    /// E0835 screens in order: body bending, A leg root, B leg root.
    pub strength: [Limit; 3],
}

impl TorsionPose {
    /// Relaxed specification.
    pub fn spec(self) -> Torsion {
        self.spec
    }
    /// Total closing angle in radians, including the legs.
    pub fn wind(self) -> f64 {
        self.wind
    }
    /// Torque magnitude in N·mm.
    pub fn torque(self) -> f64 {
        self.moment
    }
    /// Wind angle absorbed by the body (radians).
    pub fn body_angle(self) -> f64 {
        self.body_angle
    }
    /// Loaded body turns.
    pub fn turns(self) -> f64 {
        self.turns
    }
    /// Loaded mean diameter.
    pub fn mean_d(self) -> f64 {
        self.mean_d
    }
    /// Nominal loaded body ID and OD.
    pub fn body_diameters(self) -> [f64; 2] {
        let d = self.spec.wire.d;
        [self.mean_d - d, self.mean_d + d]
    }
    /// Largest working axial span including end allowance.
    pub fn axial_span_max(self) -> f64 {
        self.axial_max
    }
}

fn dot([x, y, z]: Point, [a, b, c]: Point) -> f64 {
    x * a + y * b + z * c
}
fn cross([x, y, z]: Point, [a, b, c]: Point) -> Point {
    [y * c - z * b, z * a - x * c, x * b - y * a]
}
fn norm([x, y, z]: Point) -> f64 {
    x.hypot(y).hypot(z)
}
fn add([x, y, z]: Point, [a, b, c]: Point) -> Point {
    [x + a, y + b, z + c]
}
fn sub([x, y, z]: Point, [a, b, c]: Point) -> Point {
    [x - a, y - b, z - c]
}
fn scale(p: Point, k: f64) -> Point {
    p.map(|x| x * k)
}

/// Widths, span and contact of an extension hook in the spring-local frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hook {
    /// Inside bearing point on the pin.
    pub bearing: Point,
    /// Direction of force applied to the pin.
    pub pull: Point,
    /// Pin centerline direction, along A's +Y.
    pub axis: Point,
    /// Largest wire radius, including stock tolerance.
    pub max_wire_radius: f64,
    /// Largest pin diameter that fits the ideal round eye at max wire size.
    pub eye_inner_d: f64,
    /// Centerline points at the mouth of the ideal arc. Use these to seed a
    /// throat measurement on the finished posed solid.
    pub mouth: [Point; 2],
}

/// Finished pin/hook measurements, in the coordinates of the hook descriptor.
/// The dispatcher has to measure the continuous pin and its two axial
/// restraints, and disregard any material outside the local bearing allowance.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PinFit {
    /// Measured minimum/maximum pin diameter.
    pub diameter: [f64; 2],
    /// Uninterrupted cylindrical pin span relative to the hook's +Y = 0 plane.
    pub span: [f64; 2],
    /// True if both finished end restraints block out-of-plane escape.
    pub axial_retention: [bool; 2],
    /// Certified largest throat for the permitted tilt and stock tolerance.
    pub throat_max: f64,
    /// Signed gap of the actual local contact locus, with overlap negative.
    pub bearing_gap: f64,
}

impl Hook {
    /// Center of a pin tangent to the inside bearing point under load.
    pub fn pin_center(self, radius: f64) -> Point {
        add(self.bearing, scale(self.pull, radius))
    }

    /// Check pin fit, span, radial and axial retention (E0847) and the reached
    /// bearing locus (E0838). Use the exact pose for obstacle clearance.
    pub fn capture(self, fit: PinFit) -> Result<[Limit; 7], Error> {
        let PinFit {
            diameter: [d_min, d_max],
            span: [lo, hi],
            axial_retention: [a, b],
            throat_max,
            bearing_gap,
        } = fit;
        if ![d_min, d_max, lo, hi, throat_max, bearing_gap]
            .into_iter()
            .all(f64::is_finite)
            || d_min <= 0.0
            || d_min > d_max
            || lo > hi
            || throat_max < 0.0
        {
            return Err(Error::Unmeasured(
                "invalid or unavailable finished pin/hook measurements",
            ));
        }
        Ok([
            Limit::new(
                "pin diameter (mm)",
                d_max,
                self.eye_inner_d,
                Sense::AtMost,
                "E0847",
            ),
            Limit::new(
                "pin span before hook plane (mm)",
                -lo,
                self.max_wire_radius,
                Sense::AtLeast,
                "E0847",
            ),
            Limit::new(
                "pin span after hook plane (mm)",
                hi,
                self.max_wire_radius,
                Sense::AtLeast,
                "E0847",
            ),
            Limit::new(
                "pin diameter at throat (mm)",
                d_min,
                throat_max,
                Sense::Greater,
                "E0847",
            ),
            Limit::new(
                "upper axial restraint",
                f64::from(a),
                1.0,
                Sense::AtLeast,
                "E0847",
            ),
            Limit::new(
                "lower axial restraint",
                f64::from(b),
                1.0,
                Sense::AtLeast,
                "E0847",
            ),
            contact(bearing_gap, "E0838"),
        ])
    }
}

fn contact(gap: f64, code: &'static str) -> Limit {
    Limit::new(
        "local bearing gap magnitude (mm)",
        gap.abs(),
        SEAT_LINEAR_TOLERANCE,
        Sense::AtMost,
        code,
    )
}

/// A tangential leg's terminal section in the spring-local frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Leg {
    /// Center of the end section, at the nominal deflected bearing target.
    pub tip: Point,
    /// Azimuthal direction of load applied to this leg's owner.
    pub load_dir: Point,
    /// Radial clearance/capture direction at the tip.
    pub radial: Point,
    /// Axis of the winding coil.
    pub axis: Point,
    /// Radius used for radial and axial containment.
    pub max_wire_radius: f64,
    /// Smallest wire diameter, used to judge escape openings.
    pub min_wire_d: f64,
}

/// Measured terminal-slot bounds, resolved in the leg's radial/axial directions.
/// A capture length must come from the finished walls and the engaged part of
/// the leg. The caller also checks the leg's entire sweep against its owner.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SlotFit {
    /// Signed radial limits relative to the posed tip.
    pub radial: [f64; 2],
    /// Signed axial limits relative to the posed tip.
    pub axial: [f64; 2],
    /// Signed contact gap at the tangential bearing locus.
    pub bearing_gap: f64,
}

impl Leg {
    pub(crate) fn slot_capacity(
        self,
        [r0, r1]: [f64; 2],
        [z0, z1]: [f64; 2],
    ) -> Result<[Limit; 4], Error> {
        if ![r0, r1, z0, z1].into_iter().all(f64::is_finite) || r0 > r1 || z0 > z1 {
            return Err(Error::Unmeasured(
                "invalid or unavailable finished leg-slot measurements",
            ));
        }
        let limit =
            |name, value| Limit::new(name, value, self.max_wire_radius, Sense::AtLeast, "E0847");
        Ok([
            limit("slot inward radial capacity (mm)", -r0),
            limit("slot outward radial capacity (mm)", r1),
            limit("slot lower axial capacity (mm)", -z0),
            limit("slot upper axial capacity (mm)", z1),
        ])
    }

    /// Check clearance to the four slot planes (E0847) and operating bearing
    /// (E0834). The kernel separately witnesses that the walls are backed.
    pub fn capture(self, fit: SlotFit) -> Result<[Limit; 5], Error> {
        if !fit.bearing_gap.is_finite() {
            return Err(Error::Unmeasured(
                "invalid or unavailable finished leg bearing gap",
            ));
        }
        let [left, right, bottom, top] = self.slot_capacity(fit.radial, fit.axial)?;
        Ok([left, right, bottom, top, contact(fit.bearing_gap, "E0834")])
    }
}

/// Finished radial and axial limits around a pivot's torsion coil. The axial
/// origin is the coil's lower centerline plane. A guide's radius and drift
/// must bound the entire measured cylindrical span.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuideFit {
    /// Minimum and maximum finished rod (external) or bore (internal) radii.
    pub radius: [f64; 2],
    /// Maximum relative eccentricity including tilt over the body.
    pub drift: f64,
    /// Available continuous cylindrical span in the spring frame.
    pub covered_span: [f64; 2],
    /// Required minimum radial clearance.
    pub running_clearance: f64,
    /// Optional maximum radial play from a declared guide.
    pub max_play: Option<f64>,
}

impl TorsionPose {
    /// Check axle fit and axial growth across the interval, including
    /// available room between finished axial restraints. All margins are E0837.
    pub fn mandrel(
        self,
        least: TorsionPose,
        fit: GuideFit,
        axial_room: f64,
    ) -> Result<Vec<Limit>, Error> {
        if !axial_room.is_finite() {
            return Err(Error::Unmeasured(
                "axial room at the torsion coil could not be measured",
            ));
        }
        let mut limits = self.guide(least, GuideKind::Rod, fit)?;
        limits.push(Limit::new(
            "axial room (mm)",
            axial_room,
            self.axial_max,
            Sense::AtLeast,
            "E0837",
        ));
        Ok(limits)
    }

    pub(crate) fn guide_band(self) -> [f64; 2] {
        let wire = self.spec.stock.diameter_max;
        [-wire / 2.0, self.turns * self.pitch.max(wire) + wire / 2.0]
    }

    pub(crate) fn guide_span(self, [least, most]: [Self; 2], [low, high]: [f64; 2]) -> [f64; 2] {
        // With leg A held at fixed height, its increasingly steep lead raises
        // the coil origin monotonically as the coil shrinks and pitch grows.
        let lift = |p: Self| -p.leg_curves()[0].point(1.0)[2];
        [
            low + lift(self) - lift(least),
            high + lift(self) - lift(most),
        ]
    }

    /// Check continuous rod or bore fit across an independently bounded wind
    /// interval. Call on the most wound endpoint. All margins are E0837.
    pub fn guide(
        self,
        least: TorsionPose,
        kind: GuideKind,
        fit: GuideFit,
    ) -> Result<Vec<Limit>, Error> {
        let GuideFit {
            radius: [r0, r1],
            drift,
            covered_span: [lo, hi],
            running_clearance,
            max_play,
        } = fit;
        if self.spec != least.spec || least.wind > self.wind {
            return Err(Error::Dimensions(
                "guide interval must use endpoints of one spring in increasing wind order",
            ));
        }
        if ![r0, r1, drift, lo, hi, running_clearance]
            .into_iter()
            .all(f64::is_finite)
            || r0 <= 0.0
            || r0 > r1
            || drift < 0.0
            || lo > hi
            || running_clearance < 0.0
            || max_play.is_some_and(|p| !p.is_finite() || p < 0.0)
        {
            return Err(Error::Unmeasured(
                "invalid or unavailable finished cylindrical guide measurements",
            ));
        }
        let stock = self.spec.stock;
        let (gap, play) = match kind {
            GuideKind::Rod => (
                (self.mean_d - stock.diameter_max) / 2.0 - r1 - drift,
                (least.mean_d - stock.diameter_min) / 2.0 - r0 + drift,
            ),
            GuideKind::Bore => (
                r0 - (least.mean_d + stock.diameter_max) / 2.0 - drift,
                r1 - (self.mean_d + stock.diameter_min) / 2.0 + drift,
            ),
        };
        let [bottom, top] = self.guide_band();
        let mut limits = vec![
            Limit::new(
                "minimum guide gap (mm)",
                gap,
                running_clearance,
                Sense::AtLeast,
                "E0837",
            ),
            Limit::new("positive guide gap (mm)", gap, 0.0, Sense::Greater, "E0837"),
            Limit::new(
                "guide coverage below coil origin (mm)",
                -lo,
                -bottom,
                Sense::AtLeast,
                "E0837",
            ),
            Limit::new(
                "guide coverage above coil origin (mm)",
                hi,
                top,
                Sense::AtLeast,
                "E0837",
            ),
        ];
        if let Some(max_play) = max_play {
            limits.push(Limit::new(
                "maximum guide play (mm)",
                play,
                max_play,
                Sense::AtMost,
                "E0837",
            ));
        }
        Ok(limits)
    }

    /// Clock and shift the coil on the finished axle to meet leg A's
    /// bearing target in azimuth and height. Radius remains set by the spring.
    /// The caller checks radial fit and both slots against the posed legs.
    pub fn frame_for_leg_a(self, axle: Transform, target: Point) -> Result<Transform, Error> {
        let [a, _] = self.legs();
        let [x, y, z] = axle.inverse().apply(target);
        if ![x, y, z].into_iter().all(f64::is_finite) || x.hypot(y) <= 0.0 {
            return Err(Error::Alignment);
        }
        let [tx, ty, tz] = a.tip;
        let angle = y.atan2(x) - ty.atan2(tx);
        let turn = Transform::rotation(0.0, 0.0, 1.0, angle).ok_or(Error::Alignment)?;
        Ok(axle
            .compose(&Transform::translation(0.0, 0.0, z - tz))
            .compose(&turn))
    }

    /// The two leg bearing targets at the posed wind, ordered A, B.
    pub fn legs(self) -> [Leg; 2] {
        let [a, b] = self.leg_curves();
        [a.bearing(self.spec.stock), b.bearing(self.spec.stock)]
    }

    fn leg_curves(self) -> [LegCurve; 2] {
        let [a, b] = self.spec.legs;
        let [da, db] = self.leg_deflections;
        let coil = Coil {
            radius: self.mean_d / 2.0,
            pitch: self.pitch,
            turns: self.turns,
            phase: 0.0,
            z: 0.0,
        };
        [
            LegCurve {
                coil,
                end: End::A,
                length: a,
                deflection: da,
            },
            LegCurve {
                coil,
                end: End::B,
                length: b,
                deflection: db,
            },
        ]
    }
}

/// A candidate extension installation sequence. Each axial slide is along
/// the corresponding pin, while its closing-side restraint is absent.
/// The insertion planner supplies the insertion side, available slide and
/// a swept clearance proof, then secures the restraints before release.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct HookOn {
    pub pin_axes: [Point; 2],
    pub length: [f64; 2],
    pub stroke: f64,
    pub peak_force: f64,
}

impl ExtensionPose {
    /// Relaxed A engagement, stretch to length, then B engagement along its pin.
    /// E0835 / E0850 apply over the stroke. A blocked entry is E0840 and an
    /// entry without a certified transition is W0832, assigned by the planner.
    pub fn hook_on(self) -> Result<HookOn, Error> {
        self.strength.into_iter().try_for_each(allowed)?;
        let [a, b] = self.hooks();
        Ok(HookOn {
            pin_axes: [a.axis, b.axis],
            length: [self.spec.free_length, self.length],
            stroke: self.length - self.spec.free_length,
            peak_force: self.force,
        })
    }
}

/// A candidate torsion installation sequence, in the coil frame. Slide the
/// relaxed body onto the axle, engage A, and wind through the signed interval
/// before engaging B. The planner supplies the entry side, actual stroke,
/// swept clearance and a restraint to hold the wind until B is secured.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LegWind {
    pub axle_axis: Point,
    pub wind: [f64; 2],
    pub peak_torque: f64,
    pub relaxed_a: Leg,
    pub wound_b: Leg,
}

impl TorsionPose {
    /// Construct the enter/engage/wind candidate, checking its strength screen.
    /// Each transient pose can be built with the same geometry recipe. E0840
    /// and W0832 are assigned by the planner after checking the actual path.
    pub fn leg_wind(self) -> Result<LegWind, Error> {
        self.strength.into_iter().try_for_each(allowed)?;
        let [relaxed_a, _] = self.spec.at(0.0)?.legs();
        let [_, wound_b] = self.legs();
        Ok(LegWind {
            axle_axis: [0.0, 0.0, 1.0],
            wind: [0.0, self.wind],
            peak_torque: self.moment,
            relaxed_a,
            wound_b,
        })
    }
}

/// Annular body and separate local bounds of the two ends of a posed spring.
/// The body includes stock tolerance. End boxes enclose the model's swept
/// recipe with padding and are suitable for broad phase. Exact kernel bounds
/// are needed where a proof depends on the interpolated end geometry.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Envelope {
    pub inner_radius: f64,
    pub outer_radius: f64,
    pub axial: [f64; 2],
    pub ends: [BBox; 2],
}

#[derive(Clone, Copy)]
enum End {
    A,
    B,
}

impl End {
    fn sign(self) -> f64 {
        match self {
            Self::A => -1.0,
            Self::B => 1.0,
        }
    }
    fn fraction(self) -> f64 {
        match self {
            Self::A => 0.0,
            Self::B => 1.0,
        }
    }
}

#[derive(Clone, Copy)]
struct Coil {
    radius: f64,
    pitch: f64,
    turns: f64,
    phase: f64,
    z: f64,
}

impl Coil {
    fn azimuth(self, u: f64) -> f64 {
        self.phase + TAU * self.turns * u
    }
    fn point(self, u: f64) -> Point {
        let (s, c) = self.azimuth(u).sin_cos();
        [
            self.radius * c,
            self.radius * s,
            self.z + self.turns * self.pitch * u,
        ]
    }
    fn outward(self, end: End) -> Point {
        let (s, c) = self.azimuth(end.fraction()).sin_cos();
        scale([-s, c, self.pitch / (TAU * self.radius)], end.sign())
    }
    fn stations(self) -> Result<usize, Error> {
        let count = (self.turns * STATIONS_PER_TURN as f64).ceil();
        if count + (4 * END_STATIONS + 1) as f64 > MAX_POINT_PATH_POINTS as f64 {
            return Err(Error::Geometry(
                "body and end sweeps exceed the point-path construction limit",
            ));
        }
        Ok(count as usize)
    }
}

// Adjacent turns are tilted relative to the axis. Give the *normal*
// separation a seam as well, using the conservative pitch projection.
fn build_pitch(mean_d: f64, d: f64, pitch: f64) -> f64 {
    let spaced = d + SEAM + 0.002 * d;
    let fraction = spaced / (PI * mean_d);
    pitch.max(spaced / (1.0 - fraction * fraction).sqrt())
}

impl ExtensionPose {
    fn coil(self) -> Coil {
        let d = self.spec.wire.d;
        let pitch = build_pitch(self.mean_d, d, self.pitch);
        let phase_shift = ((self.spec.turns + 0.25).rem_euclid(0.5) - 0.25) * TAU;
        Coil {
            radius: self.mean_d / 2.0,
            pitch,
            turns: self.spec.turns,
            phase: FRAC_PI_2 - phase_shift / 2.0,
            z: self.spec.wire.mean_d - d / 2.0 - (pitch - self.pitch) * self.spec.turns / 2.0,
        }
    }

    fn model(self) -> Result<Model, Error> {
        let coil = self.coil();
        let ends = [End::A, End::B].map(|end| hook_curve(self, coil, end));
        Model::new(coil, ends, self.spec.wire.d, self.spec.stock.diameter_max)
    }

    /// Append the posed body and machine hooks as one existing circular-profile
    /// point-path sweep. Place its local origin at A's finished pin-bearing
    /// point. The caller lowers it and verifies one valid solid (E0845).
    pub fn pose_geometry(self, scratch: &mut Design, span: Span) -> Result<ShapeId, Error> {
        self.model()?.append(scratch, span)
    }

    /// Largest-stock wire swept along the same working spine. Keep this
    /// clearance view separate from the nominal solid used for export.
    pub(crate) fn stock_geometry(self, scratch: &mut Design, span: Span) -> Result<ShapeId, Error> {
        let mut model = self.model()?;
        model.d = model.d_max;
        model.append(scratch, span)
    }

    /// Compute the body and individual hook clearance envelopes.
    pub fn envelope(self) -> Result<Envelope, Error> {
        Ok(self.model()?.envelope())
    }
}

#[derive(Clone, Copy)]
struct LegCurve {
    coil: Coil,
    end: End,
    length: f64,
    deflection: f64,
}

impl LegCurve {
    fn point(self, u: f64) -> Point {
        let root = self.coil.point(self.end.fraction());
        let [dx, dy, dz] = self.coil.outward(self.end);
        let [x, y, _] = root;
        let inward = [-x / self.coil.radius, -y / self.coil.radius, 0.0];
        let lateral = self.deflection * (u * u * (3.0 - u) / 2.0);
        let run = u * self.length;
        let lead = self.coil.radius / 2.0;
        let axial = dz * lead * (run / lead).tanh();
        add(
            add(root, [dx * run, dy * run, axial]),
            scale(inward, lateral),
        )
    }

    fn bearing(self, stock: WireStock) -> Leg {
        let tip = self.point(1.0);
        let [x, y, _] = tip;
        let r = x.hypot(y);
        let radial = [x / r, y / r, 0.0];
        Leg {
            tip,
            radial,
            load_dir: scale(cross([0.0, 0.0, 1.0], radial), -self.end.sign()),
            axis: [0.0, 0.0, 1.0],
            max_wire_radius: stock.diameter_max / 2.0,
            min_wire_d: stock.diameter_min,
        }
    }
}

impl TorsionPose {
    fn stations(self) -> Result<usize, Error> {
        // One knot count for the entire wind family keeps the interpolation topology fixed.
        Coil {
            turns: self.spec.turns + 1.0,
            ..self.leg_curves()[0].coil
        }
        .stations()
    }

    fn model(self) -> Result<Model, Error> {
        let curves = self.leg_curves();
        let [a, _] = curves;
        let ends = curves.map(|c| {
            (1..=END_STATIONS)
                .map(|i| c.point(i as f64 / END_STATIONS as f64))
                .collect()
        });
        let mut model = Model::new(a.coil, ends, self.spec.wire.d, self.spec.stock.diameter_max)?;
        model.stations = self.stations()?;
        Ok(model)
    }

    /// Append one coil/legs point-path sweep in the signed axle frame.
    /// Clock the +X root of leg A to its finished slot when placing the shape.
    /// The caller lowers the shape and checks one valid solid (E0845).
    pub fn pose_geometry(self, scratch: &mut Design, span: Span) -> Result<ShapeId, Error> {
        self.model()?.append(scratch, span)
    }

    /// Compute the body and individual leg clearance envelopes.
    pub fn envelope(self) -> Result<Envelope, Error> {
        Ok(self.model()?.envelope())
    }
}

/// Encloses every circular section of the modeled point-path sweep over a wind interval.
/// The reference axis has its origin at the height of tip A and +X through that tip.
pub(crate) struct TorsionSpan {
    pub(crate) ends: [TorsionPose; 2],
    pub(crate) mid: TorsionPose,
    radius: [f64; 2],
    pitch: [f64; 2],
    lift: [[f64; 2]; 2],
    radial_rate: [f64; 2],
    clock_rate: [f64; 2],
    coil_spline: f64,
    leg_spline: [[f64; END_STATIONS]; 2],
    leg_tilt: [[f64; END_STATIONS]; 2],
    half_step: f64,
    cap_tilt: [f64; 2],
}

// The interpolation tolerance used for the circular pipe sections. Reserve extra
// room for the kernel's spline and solid tolerances at transitions between sections.
pub(crate) const PIPE_MARGIN: f64 = 0.0002;

impl TorsionSpan {
    pub(crate) fn new(spec: Torsion, wind: [f64; 2]) -> Result<Self, Error> {
        let [lo, hi] = spec.range(wind)?;
        let mid = spec.at((lo.wind + hi.wind) / 2.0)?;
        let radius = [hi.mean_d / 2.0, lo.mean_d / 2.0];
        let pitch = [lo.pitch, hi.pitch];
        let lift = spec.legs.map(|l| {
            let [r0, r1] = radius;
            let [p0, p1] = pitch;
            [
                p0 / (2.0 * TAU) * (2.0 * l / r1).tanh(),
                p1 / (2.0 * TAU) * (2.0 * l / r0).tanh(),
            ]
        });
        let [a, b] = spec.legs;
        let [da, _] = spec.leg_compliances;
        let r_tip = [
            radius[0] - hi.leg_deflections[0],
            radius[1] - lo.leg_deflections[0],
        ];
        if r_tip[0] <= 0.0 {
            return Err(Error::Unmeasured(
                "torsion leg A folds across the coil axis",
            ));
        }
        let body_rate = spec.rate * spec.body_compliance;
        let radial_rate = [hi.turns, lo.turns]
            .map(|n| spec.wire.mean_d * spec.turns * body_rate / (2.0 * TAU * n * n));
        let clock_rate = [0, 1].map(|i| {
            a * (radial_rate[i] + spec.rate * da * arm(spec.wire, a))
                / (r_tip[1 - i].powi(2) + a * a)
        });
        let n = lo.stations()? as f64;
        let turn = TAU * hi.turns / n;
        let coil_chord = radius[1].hypot(pitch[1] / TAU) * turn;
        let coil_min = 2.0 * radius[0] * (PI * lo.turns / n).sin();
        let chord = [a, b].map(|l| l / END_STATIONS as f64);
        let [sa, sb] = std::array::from_fn(|i| {
            let slope = 1.5 * hi.leg_deflections[i] / spec.legs[i];
            (1.0 + slope.powi(2) + (pitch[1] / (TAU * radius[0])).powi(2)).sqrt()
        });
        let bend = |i: usize, first: usize| {
            let l = spec.legs[i];
            let u = first as f64 / END_STATIONS as f64;
            // The path has a constant tangential component l. Bound the
            // curvature from the lateral cantilever and the axial tanh lead.
            let dz = 2.0 * l * u / radius[1];
            let axial = 4.0 * pitch[1] * l / (TAU * radius[0].powi(2) * dz.cosh().powi(2));
            (3.0 * hi.leg_deflections[i] * (1.0 - u) / l + axial) / END_STATIONS as f64
        };
        // At an end, the clamped slope is the four-point Lagrange derivative.
        // Its coefficients on the three chord directions sum to 1, with total
        // absolute weight under 4 for leg chord ratios in 1..1.03.
        if sa > 1.03 || sb > 1.03 || turn >= FRAC_PI_2 || coil_min <= 0.0 {
            return Err(Error::Unmeasured(
                "torsion spine interval is outside the interpolation bound",
            ));
        }
        let terminal_bend = [0, 1].map(|i| bend(i, END_STATIONS - 3));
        let end_tilt = terminal_bend.map(|v| 12.0 * v);
        let q_coil = 6.0 * turn / coil_min;
        let global = [0, 1].into_iter().fold(q_coil, |max, i| {
            max.max(6.0 * bend(i, 0) / chord[i])
                .max(6.0 * end_tilt[i] / chord[i])
                .max(6.0 * (turn + bend(i, 0)) / (coil_min + chord[i]))
        });
        // After dividing each moment equation by its chord sum, the diagonal
        // is 2 and the off-diagonal weights sum to 1. A local RHS bound plus
        // the global bound attenuated by 1/2 per outward step bounds a moment.
        // This keeps the sharply bending root from padding the straight tip.
        let moments: [[f64; END_STATIONS]; 2] = std::array::from_fn(|i| {
            std::array::from_fn(|k| {
                let first = k.saturating_sub(12);
                if first < 2 {
                    global
                } else {
                    let local =
                        (6.0 * bend(i, first - 2) / chord[i]).max(6.0 * end_tilt[i] / chord[i]);
                    global.min(local + global / 4096.0)
                }
            })
        });
        let [ca, cb] = chord;
        let h = [sa * ca, sb * cb];
        let leg_spline = std::array::from_fn(|i| moments[i].map(|m| m * h[i].powi(2) / 8.0));
        // The chord slope is the average spline derivative. Its difference
        // from the derivative anywhere on this span is at most h*M/2, by
        // integrating the moment bound. Normalizing costs at most a factor 2.
        let leg_tilt =
            std::array::from_fn(|i| std::array::from_fn(|k| h[i] * moments[i][k] + bend(i, k)));
        let cap_tilt = std::array::from_fn(|i| 15.0 * terminal_bend[i]);
        Ok(Self {
            ends: [lo, hi],
            mid,
            radius,
            pitch,
            lift,
            radial_rate,
            clock_rate,
            coil_spline: global * coil_chord.powi(2) / 8.0,
            leg_spline,
            leg_tilt,
            half_step: turn / 2.0,
            cap_tilt,
        })
    }

    pub(crate) fn axis(pose: TorsionPose, frame: Transform) -> Transform {
        let [a, _] = pose.legs();
        frame
            .compose(&Transform::translation(0.0, 0.0, a.tip[2]))
            .compose(&crate::mechanism::rot_z_transform(a.tip[1].atan2(a.tip[0])))
    }

    pub(crate) fn root_phase(&self, end: usize) -> f64 {
        let [a, _] = self.mid.legs();
        -a.tip[1].atan2(a.tip[0]) + if end == 0 { 0.0 } else { TAU * self.mid.turns }
    }

    pub(crate) fn coil(&self) -> ([f64; 2], [f64; 2]) {
        let [_, hi] = self.ends;
        let pad = hi.spec.stock.diameter_max / 2.0 + self.coil_spline + PIPE_MARGIN;
        (
            [
                (self.radius[0] * self.half_step.cos() - pad).max(0.0),
                self.radius[1] + pad,
            ],
            [
                self.lift[0][0] - pad,
                self.lift[0][1] + hi.turns * self.pitch[1] + pad,
            ],
        )
    }

    /// Box in `relative` coordinates. `spin` is the frame's signed pivot rate
    /// relative to the axle, so the hub's rotation cancels most of leg B's.
    pub(crate) fn leg_box(
        &self,
        end: usize,
        [first, last]: [usize; 2],
        spin: f64,
        relative: Transform,
    ) -> Option<BBox> {
        let [_, hi] = self.ends;
        let data = self.leg_data(end, spin)?;
        let u = [first, last].map(|i| i as f64 / END_STATIONS as f64);
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        for i in first..=last {
            let t = i as f64 / END_STATIONS as f64;
            let f = t * t * (3.0 - t) / 2.0;
            let x = self.leg_x(end, f)?;
            let y = data.sign * t * data.length;
            let lift = self.lift_at(t * data.length);
            let mut z = plus(data.axial, ordered_pair(lift.map(|z| data.sign * z)));
            let closest = if x[0] <= 0.0 && x[1] >= 0.0 {
                0.0
            } else {
                x[0].abs().min(x[1].abs())
            };
            let radius = [y.hypot(closest), y.hypot(x[0].abs().max(x[1].abs()))];
            let angle = if end == 0 && i == END_STATIONS {
                // A defines the reference azimuth and height. In this frame
                // its tip moves radially, even when the root rotates.
                z = [0.0; 2];
                self.phases(0.0, [-spin; 2])
            } else {
                let mid_x = self.mid.mean_d / 2.0 - self.mid.leg_deflections.get(end)? * f;
                let mid_angle = data.phase + y.atan2(mid_x);
                let bend_rate = hi.spec.rate
                    * hi.spec.leg_compliances.get(end)?
                    * arm(hi.spec.wire, data.length);
                let offset_rate = product(
                    self.radial_rate.map(|r| r + bend_rate * f),
                    ordered_pair(radius.map(|r| y / r.powi(2))),
                );
                self.phases(mid_angle, plus(data.rate, offset_rate))
            };
            for (j, row) in relative.rot.into_iter().enumerate() {
                let [low, high] = project_leg(angle, row, [radius, [0.0; 2], z]);
                min[j] = min[j].min(low + relative.trans[j]);
                max[j] = max[j].max(high + relative.trans[j]);
            }
        }
        let mut bounds = BBox { min, max };
        if first != last {
            let spline = self.leg_spline.get(end)?.get(first..last)?;
            let tilt = self.leg_tilt.get(end)?.get(first..last)?;
            let max_bound = |bounds: &[f64]| bounds.iter().copied().fold(0.0, f64::max);
            let radius = hi.spec.stock.diameter_max / 2.0;
            for (i, row) in relative.rot.into_iter().enumerate() {
                let (tangent, speed) = self.tangent_projection(end, &data, u, row)?;
                let closest = if tangent[0] <= 0.0 && tangent[1] >= 0.0 {
                    0.0
                } else {
                    tangent[0].abs().min(tangent[1].abs())
                };
                let normal = (closest / speed - max_bound(tilt)).clamp(0.0, 1.0);
                let pad = radius * (1.0 - normal * normal).sqrt() + max_bound(spline) + PIPE_MARGIN;
                bounds.min[i] -= pad;
                bounds.max[i] += pad;
            }
        }
        Some(bounds)
    }

    fn leg_x(&self, end: usize, shape: f64) -> Option<[f64; 2]> {
        let [lo, hi] = self.ends;
        Some([
            self.radius[0] - hi.leg_deflections.get(end)? * shape,
            self.radius[1] - lo.leg_deflections.get(end)? * shape,
        ])
    }

    pub(crate) fn farthest_tip_radius(&self, end: usize) -> Option<f64> {
        let [left, right] = self.leg_x(end, 1.0)?;
        Some(
            left.abs()
                .max(right.abs())
                .hypot(*self.mid.spec.legs.get(end)?),
        )
    }

    fn lift_at(&self, run: f64) -> [f64; 2] {
        let [r0, r1] = self.radius;
        let [p0, p1] = self.pitch;
        [
            p0 / (2.0 * TAU) * (2.0 * run / r1).tanh(),
            p1 / (2.0 * TAU) * (2.0 * run / r0).tanh(),
        ]
    }

    fn leg_data(&self, end: usize, spin: f64) -> Option<EndData> {
        let [lo, hi] = self.ends;
        let length = *lo.spec.legs.get(end)?;
        let body = if end == 0 {
            0.0
        } else {
            lo.spec.rate * lo.spec.body_compliance
        };
        let phase = if end == 0 { 0.0 } else { lo.spec.turns * TAU } + body * self.mid.wind;
        let clock_mid = lo.spec.legs[0].atan2(self.mid.mean_d / 2.0 - self.mid.leg_deflections[0]);
        let sign = if end == 0 { -1.0 } else { 1.0 };
        let rate = self.clock_rate.map(|r| r + body - spin);
        let axial = if end == 0 {
            self.lift[0]
        } else {
            plus(self.lift[0], [lo.turns * lo.pitch, hi.turns * hi.pitch])
        };
        Some(EndData {
            phase: phase + clock_mid,
            rate,
            length,
            sign,
            axial,
        })
    }

    fn phases(&self, phase: f64, rate: [f64; 2]) -> [f64; 2] {
        let half = (self.ends[1].wind - self.ends[0].wind) / 2.0;
        plus([phase; 2], product(rate, [-half, half]))
    }

    fn tangent_projection(
        &self,
        end: usize,
        data: &EndData,
        [first, last]: [f64; 2],
        row: Point,
    ) -> Option<([f64; 2], f64)> {
        let [lo, hi] = self.ends;
        let slope = |u: f64| 1.5 * u * (2.0 - u);
        let x = [
            -hi.leg_deflections.get(end)? * slope(last) / data.length,
            -lo.leg_deflections.get(end)? * slope(first) / data.length,
        ];
        let [r0, r1] = self.radius;
        let [p0, p1] = self.pitch;
        let axial = |u: f64, r: f64| (2.0 * u * data.length / r).cosh().recip().powi(2);
        let z = ordered_pair([
            data.sign * p0 / (TAU * r1) * axial(last, r0),
            data.sign * p1 / (TAU * r0) * axial(first, r1),
        ]);
        let angle = self.phases(data.phase, data.rate);
        let projection = project_leg(angle, row, [x, [data.sign; 2], z]);
        let speed = x[0].hypot(1.0).hypot(z[0].abs().max(z[1].abs()));
        Some((projection, speed))
    }

    /// Disk support at the terminal spine station, in the slot's X direction.
    pub(crate) fn bearing_reach(&self, end: usize, relative: Transform, spin: f64) -> Option<f64> {
        let data = self.leg_data(end, spin)?;
        let ([lo, hi], _) = self.tangent_projection(end, &data, [1.0; 2], relative.rot[0])?;
        // The tangent has speed at least 1 from its tangential run term.
        let tilt = lo.abs().max(hi.abs()) + self.cap_tilt.get(end)?;
        Some(self.mid.spec.wire.d / 2.0 * (1.0 - tilt.min(1.0).powi(2)).sqrt() - PIPE_MARGIN)
    }
}

struct EndData {
    phase: f64,
    rate: [f64; 2],
    length: f64,
    sign: f64,
    axial: [f64; 2],
}

fn ordered_pair([a, b]: [f64; 2]) -> [f64; 2] {
    [a.min(b), a.max(b)]
}

fn plus([a, b]: [f64; 2], [c, d]: [f64; 2]) -> [f64; 2] {
    [a + c, b + d]
}

fn product([a, b]: [f64; 2], [c, d]: [f64; 2]) -> [f64; 2] {
    let corners = [a * c, a * d, b * c, b * d];
    [
        corners.into_iter().fold(f64::INFINITY, f64::min),
        corners.into_iter().fold(f64::NEG_INFINITY, f64::max),
    ]
}

/// Projection of a leg-local interval after its bounded azimuth rotation.
fn project_leg(angle: [f64; 2], [rx, ry, rz]: Point, [x, y, z]: [[f64; 2]; 3]) -> [f64; 2] {
    let heading = ry.atan2(rx);
    let [s, c] = sin_cos_bounds(plus(angle, [-heading; 2]));
    let xy = plus(product(c, x), product(s, [-y[1], -y[0]]));
    plus(product([rx.hypot(ry); 2], xy), product([rz; 2], z))
}

fn sin_cos_bounds([a, b]: [f64; 2]) -> [[f64; 2]; 2] {
    let bound = |a: f64, b: f64| {
        let [mut lo, mut hi] = ordered_pair([a.sin(), b.sin()]);
        if ((a - FRAC_PI_2) / TAU).ceil() <= ((b - FRAC_PI_2) / TAU).floor() {
            hi = 1.0;
        }
        if ((a + FRAC_PI_2) / TAU).ceil() <= ((b + FRAC_PI_2) / TAU).floor() {
            lo = -1.0;
        }
        [lo, hi]
    };
    [bound(a, b), bound(a + FRAC_PI_2, b + FRAC_PI_2)]
}

#[derive(Clone, Copy)]
struct HookArc {
    radius: f64,
    side: f64,
    axial_sign: f64,
    center_z: f64,
}

impl HookArc {
    fn point(self, theta: f64) -> Point {
        let (s, c) = theta.sin_cos();
        [
            self.side * self.radius * s,
            0.0,
            self.center_z - self.axial_sign * self.radius * c,
        ]
    }
}

impl ExtensionPose {
    fn hook_arc(self, coil: Coil, end: End) -> HookArc {
        let r = self.spec.wire.mean_d / 2.0;
        let inside = r - self.spec.wire.d / 2.0;
        let [outward_x, ..] = coil.outward(end);
        HookArc {
            radius: r,
            side: outward_x.signum(),
            axial_sign: end.sign(),
            center_z: if matches!(end, End::A) {
                inside
            } else {
                self.length - inside
            },
        }
    }
}

// Form the stress-screened r2 bend at the end of the coil and blend to the
// planar r1 arc. The quintic matches the endpoint directions and curvatures.
fn hook_curve(pose: ExtensionPose, coil: Coil, end: End) -> Vec<Point> {
    let curve = pose.hook_arc(coil, end);
    let root = coil.point(end.fraction());
    let outward = coil.outward(end);
    let entry = curve.point(HOOK_START);
    let speed = norm(sub(entry, root));
    let t0 = scale(outward, 1.0 / norm(outward));
    let axis = [0.0, 0.0, curve.axial_sign];
    let start_curvature = scale(
        unit(sub(axis, scale(t0, dot(t0, axis)))),
        1.0 / pose.spec.bend_r,
    );
    let end_curvature = [-curve.side / curve.radius, 0.0, 0.0];
    let v0 = scale(t0, speed);
    let v1 = scale(axis, speed);
    let a0 = scale(start_curvature, speed * speed);
    let a1 = scale(end_curvature, speed * speed);
    let controls = [
        root,
        add(root, scale(v0, 0.2)),
        add(add(root, scale(v0, 0.4)), scale(a0, 0.05)),
        add(sub(entry, scale(v1, 0.4)), scale(a1, 0.05)),
        sub(entry, scale(v1, 0.2)),
        entry,
    ];
    (1..=END_STATIONS)
        .map(|i| {
            let u = i as f64 / END_STATIONS as f64;
            let v = 1.0 - u;
            let weights = [
                v.powi(5),
                5.0 * u * v.powi(4),
                10.0 * u.powi(2) * v.powi(3),
                10.0 * u.powi(3) * v.powi(2),
                5.0 * u.powi(4) * v,
                u.powi(5),
            ];
            controls
                .into_iter()
                .zip(weights)
                .fold([0.0; 3], |p, (q, w)| add(p, scale(q, w)))
        })
        .chain((1..=END_STATIONS).map(|i| {
            curve.point(HOOK_START + (HOOK_END - HOOK_START) * (i as f64 / END_STATIONS as f64))
        }))
        .collect()
}

fn unit(p: Point) -> Point {
    scale(p, 1.0 / norm(p))
}

struct Model {
    coil: Coil,
    ends: [Vec<Point>; 2],
    stations: usize,
    d: f64,
    d_max: f64,
}

impl Model {
    fn new(coil: Coil, ends: [Vec<Point>; 2], d: f64, d_max: f64) -> Result<Self, Error> {
        let stations = coil.stations()?;
        if ![coil.z, coil.radius, coil.pitch]
            .into_iter()
            .all(f64::is_finite)
            || ends.iter().flatten().flatten().any(|v| !v.is_finite())
        {
            return Err(Error::Geometry("spring spine has a non-finite position"));
        }
        Ok(Self {
            coil,
            ends,
            stations,
            d,
            d_max,
        })
    }

    fn envelope(&self) -> Envelope {
        let [a, b] = &self.ends;
        // Bound clearance away from the interpolated end boxes with a full
        // station spacing on every side. The kernel supplies the final bounds.
        let mut radius = self.d_max / 2.0 + SEAM;
        let ends = [(a, End::A), (b, End::B)].map(|(points, end)| {
            let root = self.coil.point(end.fraction());
            let mut min = root;
            let mut max = root;
            let mut spacing: f64 = 0.0;
            let mut prev = root;
            for &p in points {
                spacing = spacing.max(norm(sub(p, prev)));
                prev = p;
                for ((lo, hi), x) in min.iter_mut().zip(&mut max).zip(p) {
                    *lo = lo.min(x);
                    *hi = hi.max(x);
                }
            }
            let pad = radius + spacing;
            BBox {
                min: min.map(|v| v - pad),
                max: max.map(|v| v + pad),
            }
        });
        // Pad the engineering prefilter at the end/helix blends, where the
        // spline deviates from the ideal helix.
        radius += PI * self.coil.radius / STATIONS_PER_TURN as f64;
        let [_, _, upper] = self.coil.point(1.0);
        Envelope {
            inner_radius: (self.coil.radius - radius).max(0.0),
            outer_radius: self.coil.radius + radius,
            axial: [self.coil.z - radius, upper + radius],
            ends,
        }
    }

    fn append(self, scratch: &mut Design, span: Span) -> Result<ShapeId, Error> {
        let [a, b] = self.ends;
        let points: Vec<_> = a
            .into_iter()
            .rev()
            .chain((0..=self.stations).map(|i| self.coil.point(i as f64 / self.stations as f64)))
            .chain(b)
            .collect();
        let Some((&first, remaining)) = points.split_first() else {
            return Err(Error::Geometry("spring point path is empty"));
        };
        let mut before = first;
        let mut up = [0.0, 1.0, 0.0];
        let mut dirs = Vec::with_capacity(points.len());
        for (&p, &after) in points.iter().zip(remaining.iter().chain(points.last())) {
            let tangent = unit(sub(after, before));
            if dirs.is_empty() && dot(up, tangent).abs() > 0.8 {
                up = [0.0, 0.0, 1.0];
            }
            up = unit(sub(up, scale(tangent, dot(up, tangent))));
            dirs.push(tuple(
                up.map(|v| Quantity::new(v, Dimension::Dimensionless)),
            ));
            before = p;
        }
        let points: Vec<_> = points.into_iter().map(|p| tuple(p.map(mm))).collect();
        let up = PointPathUp::PerPoint(dirs);
        let spec = crate::modeling::point_path_spec(&points, false, &up);
        if crate::geom::validate_point_path(&spec).is_err() {
            return Err(Error::Geometry(
                "spring does not form an admissible point path",
            ));
        }
        let path_data = Path::Points {
            points,
            closed: false,
            up,
        };
        let profile = scratch.add_profile(Profile::Circle { d: mm(self.d) });
        let path = scratch.add_path(path_data);
        Ok(scratch.add_shape(ShapeKind::Sweep { profile, path }, span, vec![]))
    }
}

fn tuple<T>([a, b, c]: [T; 3]) -> (T, T, T) {
    (a, b, c)
}
fn mm(x: f64) -> Quantity {
    Quantity::new(x, Dimension::Length)
}
