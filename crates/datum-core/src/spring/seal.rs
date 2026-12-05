//! Geometry-only O-rings for static, rectangular axial face glands.
//!
//! The gland retains the ring by its ID on a cylindrical spigot. The finished
//! groove is in the floor member and the lid closes along its axis. All lengths
//! are in mm and all ratios are fractions.

use std::f64::consts::{PI, TAU};
use std::fmt;

use crate::assembly::Transform;
use crate::diag::Diagnostic;
use crate::geom::{
    self, CylindricalSpan, GeometryBackend, GeometryError, Handle, MAX_POLYGON_POINTS,
};
use crate::ir::{Design, Profile, ShapeId, ShapeKind};
use crate::mechanism::place;
use crate::span::Span;
use crate::spring::{AxialGap, SEAT_LINEAR_TOLERANCE};
use crate::spring_pose::Envelope;
use crate::units::{Dimension, Quantity};

const MEASURE_EPS: f64 = 1e-6;
const CHORD_LIMIT: f64 = 0.005;
const MIN_SQUEEZE: f64 = 0.15;
const MAX_STRETCH: f64 = 0.05;

/// Cause of a failed or indeterminate seal proof.
#[derive(Clone, Debug, PartialEq)]
pub enum SealError {
    /// Invalid builder argument.
    Input(&'static str),
    /// Dimensions or deformation exceed the numeric model.
    Domain(&'static str),
    /// The floor and lid locators have an inverted or misaligned gap.
    Alignment(AxialGap),
    /// A required finished wall or bearing surface is missing.
    Surface(String),
    /// Finished material occupies the rectangular gland cavity.
    Intrusion { member: &'static str, volume: f64 },
    /// A kernel query could not resolve the required evidence.
    Unmeasured(String),
    /// The revolved section could not be built as one valid solid.
    Geometry(String),
    /// A measured quantity falls outside its screen.
    Limit { kind: GlandLimit, screen: Screen },
}

impl SealError {
    /// Stable diagnostic code for this failure.
    pub fn code(&self) -> &'static str {
        match self {
            Self::Input(_) => "E0830",
            Self::Domain(_) => "E0850",
            Self::Alignment(_) => "E0832",
            Self::Surface(_) => "E0838",
            Self::Intrusion { .. } => "E0839",
            Self::Unmeasured(_) => "W0831",
            Self::Geometry(_) => "E0845",
            Self::Limit { .. } => "E0849",
        }
    }

    /// Localize the error to the builder or site span. The caller can label
    /// the two locators and their owning members.
    pub fn diagnostic(&self, span: Span) -> Diagnostic {
        let diagnostic = if matches!(self, Self::Unmeasured(_)) {
            Diagnostic::warning(self.to_string(), span)
        } else {
            Diagnostic::error(self.to_string(), span)
        };
        diagnostic.with_code(self.code())
    }
}

impl fmt::Display for SealError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Input(why) | Self::Domain(why) => f.write_str(why),
            Self::Alignment(gap) => {
                write!(
                f,
                "O-ring gland gap {:.6} mm, lateral offset {:.6} mm and tilt {:.6}° do not align",
                gap.length, gap.lateral, gap.tilt.to_degrees()
            )
            }
            Self::Surface(why) => write!(f, "finished O-ring gland: {why}"),
            Self::Intrusion { member, volume } => write!(
                f,
                "finished O-ring gland {member} occupies {volume:.6} mm³ of the gland cavity"
            ),
            Self::Unmeasured(why) => write!(f, "could not measure O-ring gland: {why}"),
            Self::Geometry(why) => write!(f, "could not build O-ring section: {why}"),
            Self::Limit { kind, screen } => {
                let (name, scale, unit) = match kind {
                    GlandLimit::Stretch => ("stretch", 100.0, "%"),
                    GlandLimit::Squeeze => ("squeeze", 100.0, "%"),
                    GlandLimit::Fill => ("fill", 100.0, "%"),
                    GlandLimit::Spill => ("remaining radial spill space", 1.0, " mm"),
                };
                write!(
                    f,
                    "O-ring gland {name} is {:.6}{unit}",
                    screen.value * scale
                )?;
                match (screen.min, screen.max) {
                    (Some(lo), Some(hi)) => {
                        write!(f, ", require {:.6}..{:.6}{unit}", lo * scale, hi * scale)
                    }
                    (Some(lo), None) => write!(f, ", require at least {:.6}{unit}", lo * scale),
                    (None, Some(hi)) => write!(f, ", require at most {:.6}{unit}", hi * scale),
                    (None, None) => Ok(()),
                }
            }
        }
    }
}

impl std::error::Error for SealError {}

/// Relaxed specification of a circular-section O-ring.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Ring {
    inner_d: f64,
    cord: f64,
    volume_factor: f64,
}

impl Ring {
    /// Validate the free inside diameter and cord diameter.
    pub fn new(inner_d: f64, cord: f64) -> Result<Self, SealError> {
        if !positive(inner_d) || !positive(cord) {
            return Err(SealError::Input(
                "O-ring ID and cord must be finite and positive",
            ));
        }
        let volume_factor = (inner_d + cord) * cord * cord;
        if !positive(volume_factor) || !positive(volume_factor * (PI * PI / 4.0)) {
            return Err(SealError::Domain(
                "O-ring volume is outside the numeric domain",
            ));
        }
        Ok(Self {
            inner_d,
            cord,
            volume_factor,
        })
    }

    /// Free inside diameter, for the `inner_d` accessor and the BOM.
    pub fn inner_d(self) -> f64 {
        self.inner_d
    }

    /// Free cord diameter, for the `cord` accessor and the BOM.
    pub fn cord(self) -> f64 {
        self.cord
    }

    /// Free torus volume in mm³.
    pub fn volume(self) -> f64 {
        self.volume_factor * (PI * PI / 4.0)
    }

    /// Free circular section for handling before stretching onto the spigot.
    pub fn free_section(self) -> Section {
        Section {
            wall_d: self.inner_d,
            width: self.cord,
            height: self.cord,
        }
    }
}

/// Declared gland dimensions and maximum fractional volume increase in service.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gland {
    inner_wall_d: f64,
    width: f64,
    swell: f64,
}

impl Gland {
    /// Validate the declared inner-wall diameter, radial width and swell.
    pub fn new(inner_wall_d: f64, width: f64, swell: f64) -> Result<Self, SealError> {
        if !positive(inner_wall_d) || !positive(width) || !swell.is_finite() || swell < 0.0 {
            return Err(SealError::Input(
                "O-ring gland diameter and width must be finite and positive, and swell finite and nonnegative",
            ));
        }
        if !positive(inner_wall_d + 2.0 * width) {
            return Err(SealError::Domain(
                "O-ring gland outer diameter is outside the numeric domain",
            ));
        }
        Ok(Self {
            inner_wall_d,
            width,
            swell: swell + 0.0,
        })
    }

    /// Inside wall diameter in mm.
    pub fn inner_wall_d(self) -> f64 {
        self.inner_wall_d
    }

    /// Radial groove width in mm.
    pub fn width(self) -> f64 {
        self.width
    }

    /// Maximum fractional volume increase in service.
    pub fn swell(self) -> f64 {
        self.swell
    }

    /// Calculate the screens and both ellipse sections at a given height.
    /// Use declared dimensions only for static estimates. A finished pose
    /// must call [`MeasuredGland::proof`]. Inspect [`GlandProof::violations`]
    /// before accepting either result.
    pub fn proof(self, ring: Ring, height: f64) -> Result<GlandProof, SealError> {
        if !positive(height) {
            return Err(SealError::Domain(
                "O-ring gland height must be finite and positive",
            ));
        }
        let wall = self.inner_wall_d;
        let installed_cord = installed_cord(wall, ring.volume_factor)?;
        let service_factor = ring.volume_factor * (1.0 + self.swell);
        let gland_volume = PI * height * self.width * (wall + self.width);
        let service_volume = service_factor * (PI * PI / 4.0);
        if !positive(gland_volume) || !positive(service_volume) {
            return Err(SealError::Domain(
                "O-ring service or gland volume is outside the numeric domain",
            ));
        }
        let nominal = squeezed_section(wall, height, ring.volume_factor)?;
        let service = squeezed_section(wall, height, service_factor)?;
        let stretch = (wall - ring.inner_d) / ring.inner_d;
        let squeeze = 1.0 - height / installed_cord;
        let fill = service_volume / gland_volume;
        if ![stretch, squeeze, fill].into_iter().all(f64::is_finite) {
            return Err(SealError::Domain(
                "O-ring gland ratios are outside the numeric domain",
            ));
        }
        Ok(GlandProof {
            installed_cord,
            stretch: Screen {
                value: stretch,
                min: Some(0.0),
                max: Some(MAX_STRETCH),
            },
            squeeze: Screen {
                value: squeeze,
                min: Some(MIN_SQUEEZE),
                max: Some(0.30),
            },
            fill: Screen {
                value: fill,
                min: None,
                max: Some(0.85),
            },
            spill: Screen {
                value: self.width - service.width,
                min: Some(0.0),
                max: None,
            },
            nominal,
            service,
        })
    }

    /// Reject only when the locator and dimensional tolerances cannot pass.
    pub(crate) fn check_possible_height(
        self,
        ring: Ring,
        [lo, hi]: [f64; 2],
    ) -> Result<(), SealError> {
        // Finished radial walls can differ from their nominal radii by the
        // locator tolerance. Keep the whole interval that could pass stretch,
        // rounding outwards past the proof's ratio tolerance.
        let tolerance = 16.0 * f64::EPSILON;
        let diameter_tolerance = 2.0 * SEAT_LINEAR_TOLERANCE;
        let wall_lo = self.inner_wall_d - diameter_tolerance;
        let wall_hi = self.inner_wall_d + diameter_tolerance;
        let closest = ring.inner_d.clamp(wall_lo, wall_hi);
        let stretch = (closest - ring.inner_d) / ring.inner_d;
        if stretch < -tolerance || stretch > MAX_STRETCH + tolerance {
            return Err(SealError::Limit {
                kind: GlandLimit::Stretch,
                screen: Screen {
                    value: stretch,
                    min: Some(0.0),
                    max: Some(MAX_STRETCH),
                },
            });
        }
        let smallest_wall = wall_lo.max(ring.inner_d * (1.0 - tolerance));
        let largest_wall = wall_hi.min(ring.inner_d * (1.0 + MAX_STRETCH + tolerance));
        let fattest_cord = installed_cord(smallest_wall, ring.volume_factor)?;
        let squeeze_ceiling = fattest_cord * (1.0 - MIN_SQUEEZE + tolerance);
        if lo > squeeze_ceiling {
            return Err(SealError::Limit {
                kind: GlandLimit::Squeeze,
                screen: Screen {
                    value: 1.0 - lo / fattest_cord,
                    min: Some(MIN_SQUEEZE),
                    max: Some(0.30),
                },
            });
        }
        // Fill, spill and maximum squeeze all improve with height, wall
        // diameter and width. Combine their most favorable allowed bounds.
        let optimistic = Self {
            inner_wall_d: largest_wall,
            width: self.width + SEAT_LINEAR_TOLERANCE,
            ..self
        }
        .proof(ring, hi.min(squeeze_ceiling))?;
        for failure in optimistic.violations() {
            match failure {
                SealError::Limit {
                    kind: GlandLimit::Stretch,
                    ..
                } => {}
                SealError::Limit {
                    kind: GlandLimit::Squeeze,
                    screen,
                } if screen.value < MIN_SQUEEZE => {}
                _ => return Err(failure),
            }
        }
        Ok(())
    }

    /// Measure the finished gland at this pose. The two member handles are
    /// already placed in world coordinates, ordered floor then lid. Both
    /// cylindrical walls must belong to the floor member. This proves an
    /// unobstructed rectangular annulus between the two finished planes.
    pub fn measure(
        self,
        backend: &mut impl GeometryBackend,
        frames: [Transform; 2],
        members: [Handle; 2],
    ) -> Result<MeasuredGland, SealError> {
        let [floor, lid] = frames;
        let gap = AxialGap::between(floor, lid);
        if !gap.is_aligned() {
            return Err(SealError::Alignment(gap));
        }
        let mark = backend.arena_mark();
        let result = measure_gland(backend, self, floor, gap.length, members);
        let cleanup = backend.arena_truncate(mark).map_err(unmeasured);
        let measured = result?;
        cleanup?;
        Ok(measured)
    }
}

/// One bounded gland quantity, with limits expressed in the same units as its value.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Screen {
    /// Measured ratio or, for spill, radial clearance in mm.
    pub value: f64,
    /// Inclusive lower limit, when applicable.
    pub min: Option<f64>,
    /// Inclusive upper limit, when applicable.
    pub max: Option<f64>,
}

impl Screen {
    /// Signed margins to the lower and upper limits. Negative means outside.
    pub fn margins(self) -> [Option<f64>; 2] {
        [
            self.min.map(|min| self.value - min),
            self.max.map(|max| max - self.value),
        ]
    }
}

/// Identifier for a gland screen in a report or diagnostic.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum GlandLimit {
    Stretch,
    Squeeze,
    Fill,
    Spill,
}

/// Analytic evidence at one floor-to-lid gap.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GlandProof {
    /// Round cord diameter after stretching onto the inner wall and before squeeze.
    pub installed_cord: f64,
    /// ID stretch relative to the free part.
    pub stretch: Screen,
    /// Squeeze relative to the installed round section.
    pub squeeze: Screen,
    /// Volume fraction occupied at maximum service swell.
    pub fill: Screen,
    /// Radial room remaining beside the service ellipse, in mm.
    pub spill: Screen,
    nominal: Section,
    service: Section,
}

impl GlandProof {
    /// All failed screens in stable report order. A few ulps of arithmetic
    /// roundoff are allowed at their inclusive bounds.
    pub fn violations(&self) -> impl Iterator<Item = SealError> + '_ {
        [
            (GlandLimit::Stretch, self.stretch),
            (GlandLimit::Squeeze, self.squeeze),
            (GlandLimit::Fill, self.fill),
            (GlandLimit::Spill, self.spill),
        ]
        .into_iter()
        .filter_map(|(kind, screen)| {
            let scale = if kind == GlandLimit::Spill {
                self.service.width
            } else {
                1.0
            };
            let tolerance = 8.0 * f64::EPSILON * scale;
            screen
                .margins()
                .into_iter()
                .flatten()
                .any(|margin| margin < -tolerance)
                .then_some(SealError::Limit { kind, screen })
        })
    }

    /// Dry working ellipse for the displayed and exported solid.
    pub fn nominal(&self) -> Section {
        self.nominal
    }

    /// Swell-inflated ellipse for clearance and fit checks.
    pub fn service(&self) -> Section {
        self.service
    }
}

/// Finished gland measurements. All measurement handles are released before return.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MeasuredGland {
    gland: Gland,
    height: f64,
    frame: Transform,
    lip_height: f64,
}

impl MeasuredGland {
    /// Measured wall diameter and width, with the original service swell.
    pub fn gland(self) -> Gland {
        self.gland
    }

    /// Measured floor-to-lid height.
    pub fn height(self) -> f64 {
        self.height
    }

    /// World frame on the finished floor with +Z toward the lid.
    pub fn frame(self) -> Transform {
        self.frame
    }

    /// Screen the actual gland size and calculate its working geometry.
    pub fn proof(self, ring: Ring) -> Result<GlandProof, SealError> {
        self.gland.proof(ring, self.height)
    }

    /// Describe straight groove insertion followed by axial lid closure, after
    /// screening the finished gland. The caller proves clearance to obstacles
    /// and availability of the closing stroke in the actual assembly order.
    pub fn mounting_path(self, ring: Ring) -> Result<MountingPath, SealError> {
        let proof = self.proof(ring)?;
        if let Some(error) = proof.violations().next() {
            return Err(error);
        }
        Ok(MountingPath {
            frame: self.frame,
            entry_height: self.lip_height,
            stretch: proof.stretch.value,
            round: Section {
                wall_d: self.gland.inner_wall_d,
                width: proof.installed_cord,
                height: proof.installed_cord,
            },
            closed: proof.nominal(),
            volume_factor: ring.volume_factor,
        })
    }
}

/// Proposed straight axial insertion of the stretched round ring into the
/// open groove, then lid squeeze. All axial coordinates are in the floor frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MountingPath {
    /// World frame at the measured floor.
    pub frame: Transform,
    /// Starting height of the bottom of the round ring, at the higher wall lip.
    pub entry_height: f64,
    /// ID expansion needed before inserting the round section.
    pub stretch: f64,
    round: Section,
    closed: Section,
    volume_factor: f64,
}

impl MountingPath {
    /// Approach direction toward the floor, for both insertion and closure.
    pub fn approach(self) -> [f64; 3] {
        self.frame.z_axis().map(|z| -z)
    }

    /// Round section already stretched onto the spigot diameter.
    pub fn round_section(self) -> Section {
        self.round
    }

    /// Required lid travel after first touching the round section.
    pub fn lid_stroke(self) -> f64 {
        self.round.height - self.closed.height
    }

    /// Dry section during lid closure at an actual height between first
    /// contact and final seating. The ring's bottom stays on the floor.
    pub fn section_at(self, height: f64) -> Result<Section, SealError> {
        if !(self.closed.height..=self.round.height).contains(&height) {
            return Err(SealError::Domain(
                "O-ring closure height is outside the mounting stroke",
            ));
        }
        if height == self.round.height {
            return Ok(self.round);
        }
        squeezed_section(self.round.wall_d, height, self.volume_factor)
    }
}

/// Meridional ellipse spanning local Z = 0 to its height, with its inner edge
/// on the retaining wall. Revolving this section gives the working solid.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Section {
    wall_d: f64,
    width: f64,
    height: f64,
}

impl Section {
    /// Diameter at the inner edge of the section in mm.
    pub fn inner_d(self) -> f64 {
        self.wall_d
    }

    /// Full radial width of the section in mm.
    pub fn width(self) -> f64 {
        self.width
    }

    /// Axial height of the section in mm.
    pub fn height(self) -> f64 {
        self.height
    }

    /// Append the bounded ellipse polygon and its full revolution to scratch
    /// IR. The result is local to the floor or temporary installation frame.
    pub fn pose_geometry(self, scratch: &mut Design, span: Span) -> Result<ShapeId, SealError> {
        let (sides, _) = self.tessellation()?;
        let mm = |value| Quantity::new(value, Dimension::Length);
        let points = (0..sides)
            .map(|i| {
                let angle = TAU * i as f64 / sides as f64;
                let (sin, cos) = angle.sin_cos();
                (
                    mm(self.width / 2.0 * cos),
                    mm(self.height / 2.0 * (1.0 + sin)),
                )
            })
            .collect();
        let profile = scratch.add_profile(Profile::Polygon { points });
        Ok(scratch.add_shape(
            ShapeKind::RevolveProfile {
                profile,
                angle: Quantity::new(TAU, Dimension::Angle),
                axis_offset: mm(self.wall_d / 2.0 + self.width / 2.0),
            },
            span,
            vec![],
        ))
    }

    /// Lower the same pose IR as export, validate one solid and place it in
    /// the supplied frame. The caller owns the returned arena handle.
    pub fn build(
        self,
        backend: &mut impl GeometryBackend,
        frame: Transform,
        span: Span,
    ) -> Result<Handle, SealError> {
        let mut scratch = Design::default();
        let shape = self.pose_geometry(&mut scratch, span)?;
        let (body, _) = geom::lower_shape_to(&scratch, backend, shape).map_err(|diagnostics| {
            SealError::Geometry(diagnostics.first().map_or_else(
                || "section lowering failed".into(),
                |diagnostic| diagnostic.message.clone(),
            ))
        })?;
        if !backend.valid_single_solid(body).map_err(unmeasured)? {
            return Err(SealError::Geometry(
                "revolution is not one valid solid".into(),
            ));
        }
        place(backend, body, &frame).map_err(unmeasured)
    }

    /// Conservative annular bounding tube and its frame. The radial bounds
    /// and both axial ends include the ellipse's chord error. Use the service
    /// section here for working clearance and the dry section for mounting.
    /// The pad can overlap the gland's intended contact faces. Use the
    /// measured cavity and section fit to evaluate those faces at a pose.
    pub fn padded_envelope(self, frame: Transform) -> Result<(Envelope, Transform), SealError> {
        let (_, error) = self.tessellation()?;
        let tube = Envelope {
            inner_radius: (self.wall_d / 2.0 - error).max(0.0),
            outer_radius: self.wall_d / 2.0 + self.width + error,
            length: self.height + 2.0 * error,
        };
        Ok((
            tube,
            frame.compose(&Transform::translation(0.0, 0.0, -error)),
        ))
    }

    fn tessellation(self) -> Result<(usize, f64), SealError> {
        for power in 3..=MAX_POLYGON_POINTS.ilog2() {
            let sides = 1 << power;
            // Map the unit circle to the ellipse. Its largest semi-axis
            // bounds the scale of every unit-circle chord error.
            let error = self.width.max(self.height) * (PI / (2.0 * sides as f64)).sin().powi(2);
            if error <= CHORD_LIMIT {
                return Ok((sides, error));
            }
        }
        Err(SealError::Geometry(
            "ellipse exceeds the polygon chord-error budget".into(),
        ))
    }
}

fn positive(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

fn installed_cord(wall: f64, factor: f64) -> Result<f64, SealError> {
    // Each positive term of (wall + c) * c² gives an upper bound. The
    // smaller bound stays close to the root even for a very thin cord.
    let mut lo = 0.0_f64;
    let mut hi = factor.cbrt().min(factor.sqrt() / wall.sqrt());
    for _ in 0..64 {
        let mid = lo.midpoint(hi);
        if (wall + mid) * mid * mid < factor {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let cord = lo.midpoint(hi);
    if !positive(cord) || hi - lo > cord * 1e-12 {
        return Err(SealError::Domain(
            "installed O-ring cord could not be resolved",
        ));
    }
    Ok(cord)
}

fn squeezed_section(wall_d: f64, height: f64, factor: f64) -> Result<Section, SealError> {
    // Positive root of v² + wall_d*v = factor/height, rationalized to avoid
    // subtracting nearly equal terms for thin sections.
    let root = (factor / height).sqrt();
    let half = wall_d / 2.0;
    let width = root * (root / (half + half.hypot(root)));
    if !positive(width) || !positive(wall_d / 2.0 + width) {
        return Err(SealError::Domain(
            "squeezed O-ring width is outside the numeric domain",
        ));
    }
    Ok(Section {
        wall_d,
        width,
        height,
    })
}

fn unmeasured(error: GeometryError) -> SealError {
    SealError::Unmeasured(error.message)
}

fn annulus(
    backend: &mut impl GeometryBackend,
    inner: f64,
    outer: f64,
    z: f64,
    height: f64,
) -> Result<Handle, SealError> {
    let a = backend.cylinder(2.0 * outer, height).map_err(unmeasured)?;
    let b = backend.cylinder(2.0 * inner, height).map_err(unmeasured)?;
    let band = backend.cut(a, b).map_err(unmeasured)?;
    backend.translate(band, 0.0, 0.0, z).map_err(unmeasured)
}

fn measure_gland(
    backend: &mut impl GeometryBackend,
    spec: Gland,
    frame: Transform,
    locator_gap: f64,
    [floor, lid]: [Handle; 2],
) -> Result<MeasuredGland, SealError> {
    let local = frame.inverse();
    let floor = place(backend, floor, &local).map_err(unmeasured)?;
    let lid = place(backend, lid, &local).map_err(unmeasured)?;
    let inner = spec.inner_wall_d / 2.0;
    let [inner, outer] = [
        finished_wall(backend, floor, inner, locator_gap, false)?,
        finished_wall(backend, floor, inner + spec.width, locator_gap, true)?,
    ];
    let width = outer.radius - inner.radius;
    let wall_d = 2.0 * inner.radius;
    if !positive(width) || (width - spec.width).abs() > SEAT_LINEAR_TOLERANCE {
        return Err(SealError::Surface(format!(
            "measured radial width {width:.6} mm differs from declared {:.6} mm",
            spec.width
        )));
    }
    let area = PI * width * (wall_d + width);
    if !positive(area) {
        return Err(SealError::Unmeasured(
            "gland floor area is outside the numeric domain".into(),
        ));
    }
    let mut planes = [0.0; 2];
    let mut incomplete = None;
    for (plane, (name, body, z, sign)) in planes
        .iter_mut()
        .zip([("floor", floor, 0.0, -1.0), ("lid", lid, locator_gap, 1.0)])
    {
        let thickness = SEAT_LINEAR_TOLERANCE;
        let start = if sign < 0.0 { z } else { z - thickness };
        let probe = annulus(backend, inner.radius, outer.radius, start, thickness)?;
        let normal = [0.0, 0.0, sign];
        let bearing = backend
            .planar_bearing(probe, body, [0.0, 0.0, z], normal, normal, thickness)
            .map_err(unmeasured)?;
        let Some((covered, _, delta)) = bearing else {
            return Err(SealError::Surface(format!(
                "{name} has no planar annular bearing"
            )));
        };
        if !covered.is_finite() || !delta.is_finite() || covered > area * (1.0 + MEASURE_EPS) {
            return Err(SealError::Unmeasured(format!(
                "{name} bearing measurement is ambiguous"
            )));
        }
        if covered < area * (1.0 - MEASURE_EPS) {
            incomplete.get_or_insert_with(|| {
                SealError::Surface(format!(
                    "{name} covers {covered:.6} mm² of the required {area:.6} mm² annulus"
                ))
            });
        }
        *plane = z + sign * delta;
    }
    let [bottom, top] = planes;
    let height = top - bottom;
    if !positive(height) {
        return Err(SealError::Surface(format!(
            "finished floor-to-lid gap is {height:.6} mm"
        )));
    }
    for (name, wall) in [("inner", inner), ("outer", outer)] {
        let [lo, hi] = wall.axial;
        if lo > bottom + MEASURE_EPS || hi < top - MEASURE_EPS {
            return Err(SealError::Surface(format!(
                "{name} wall span {lo:.6}..{hi:.6} mm does not cover the finished gap {bottom:.6}..{top:.6} mm"
            )));
        }
    }
    let cavity = annulus(backend, inner.radius, outer.radius, bottom, height)?;
    let capacity = height * area;
    if !positive(capacity) {
        return Err(SealError::Unmeasured(
            "gland cavity volume is outside the numeric domain".into(),
        ));
    }
    let tolerance = crate::assembly_collision::SPRING_OVERLAP_EPS.min(capacity * MEASURE_EPS);
    for (member, body) in [("floor", floor), ("lid", lid)] {
        let volume = backend.common_volume(cavity, body).map_err(unmeasured)?;
        if !volume.is_finite() || volume < 0.0 {
            return Err(SealError::Unmeasured(format!(
                "{member} cavity overlap is invalid"
            )));
        }
        if volume > tolerance {
            return Err(SealError::Intrusion { member, volume });
        }
    }
    // A boss fused to the lid interrupts its planar face. Prefer a witnessed
    // cavity intrusion over the secondary loss of planar bearing area.
    if let Some(error) = incomplete {
        return Err(error);
    }
    Ok(MeasuredGland {
        gland: Gland::new(wall_d, width, spec.swell)?,
        height,
        frame: frame.compose(&Transform::translation(0.0, 0.0, bottom)),
        lip_height: inner.axial[1].max(outer.axial[1]) - bottom,
    })
}

fn finished_wall(
    backend: &mut impl GeometryBackend,
    floor: Handle,
    nominal: f64,
    gap: f64,
    bore: bool,
) -> Result<CylindricalSpan, SealError> {
    let name = if bore { "outer" } else { "inner" };
    let tol = SEAT_LINEAR_TOLERANCE;
    let mut candidates = backend
        .cylindrical_spans(floor, nominal, bore)
        .map_err(unmeasured)?
        .into_iter()
        .filter(|wall| {
            let [lo, hi] = wall.axial;
            let [x, y, _] = wall.origin;
            let [nx, ny, nz] = wall.axis;
            // A seal tangent to the inner wall needs a concentric frame.
            let drift = x.hypot(y) + hi.abs().max(lo.abs()) * nx.hypot(ny) / nz;
            positive(wall.radius)
                && positive(nz)
                && lo <= tol
                && hi >= gap - tol
                && (wall.radius - nominal).abs() <= tol
                && drift <= MEASURE_EPS
        });
    let wall = candidates.next().ok_or_else(|| {
        SealError::Surface(format!(
            "{name} wall has no continuous concentric cylinder near radius {nominal:.6} mm"
        ))
    })?;
    if candidates.next().is_some() {
        return Err(SealError::Unmeasured(format!(
            "more than one candidate for the {name} wall"
        )));
    }
    Ok(wall)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(got: f64, expected: f64) {
        assert!((got - expected).abs() < 5e-7, "{got} vs {expected}");
    }

    fn proof(wall: f64, width: f64, height: f64, swell: f64) -> GlandProof {
        Gland::new(wall, width, swell)
            .unwrap()
            .proof(Ring::new(20.0, 2.0).unwrap(), height)
            .unwrap()
    }

    fn failed(proof: &GlandProof) -> Vec<GlandLimit> {
        proof
            .violations()
            .map(|error| {
                assert_eq!(error.code(), "E0849");
                let SealError::Limit { kind, .. } = error else {
                    panic!("{error:?}")
                };
                kind
            })
            .collect()
    }

    #[test]
    fn static_gland_screen_allows_a_tolerated_height_and_wall() {
        let ring = Ring::new(20.0, 2.0).unwrap();
        let gland = Gland::new(21.01, 3.1, 0.0).unwrap();
        assert!(gland
            .proof(ring, 1.73)
            .unwrap()
            .violations()
            .next()
            .is_some());
        assert!(gland.check_possible_height(ring, [1.63, 1.73]).is_ok());
        assert!(matches!(
            gland.check_possible_height(ring, [1.81, 1.91]),
            Err(SealError::Limit {
                kind: GlandLimit::Squeeze,
                ..
            })
        ));
    }

    #[test]
    fn golden_gland() {
        let fit = proof(20.5, 3.1, 1.55, 0.0);
        near(fit.installed_cord, 1.978594);
        near(fit.nominal().width(), 2.471505);
        near(fit.stretch.value, 0.025);
        near(fit.squeeze.value, 0.216616);
        near(fit.fill.value, 0.609491);
        assert!(failed(&fit).is_empty());
    }

    #[test]
    fn stretch_squeeze_and_fill_fail_independently() {
        assert_eq!(failed(&proof(21.1, 3.1, 1.55, 0.0)), [GlandLimit::Stretch]);
        assert_eq!(failed(&proof(20.5, 3.1, 1.85, 0.0)), [GlandLimit::Squeeze]);
        // A fill above 85% also exceeds the ellipse's available radial width.
        assert_eq!(
            failed(&proof(20.5, 2.2, 1.55, 0.0)),
            [GlandLimit::Fill, GlandLimit::Spill]
        );
    }

    #[test]
    fn swell_inflates_fit_and_envelope_but_not_nominal_shape() {
        let dry = proof(20.5, 3.1, 1.55, 0.0);
        let wet = proof(20.5, 3.1, 1.55, 0.20);
        assert!(failed(&wet).is_empty());
        near(wet.fill.value, dry.fill.value * 1.2);
        assert_eq!(wet.squeeze, dry.squeeze);
        assert_eq!(wet.nominal(), dry.nominal());
        assert!(wet.service().width() > dry.service().width());
        let section = wet.service();
        let (_, chord) = section.tessellation().unwrap();
        assert!((0.0..=CHORD_LIMIT).contains(&chord));
        let (envelope, frame) = section.padded_envelope(Transform::IDENTITY).unwrap();
        near(envelope.outer_radius, 10.25 + section.width() + chord);
        near(envelope.inner_radius, 10.25 - chord);
        near(envelope.length, 1.55 + 2.0 * chord);
        near(frame.trans[2], -chord);
        assert_eq!(failed(&proof(20.5, 3.1, 1.55, 0.30)), [GlandLimit::Spill]);
    }

    #[test]
    fn invalid_arguments_have_localized_errors() {
        let span = Span::new(12, 19);
        let diagnostic = Ring::new(20.0, 0.0).unwrap_err().diagnostic(span);
        assert_eq!(diagnostic.code.as_deref(), Some("E0830"));
        assert_eq!(diagnostic.span, span);
        assert!(Gland::new(20.5, 3.1, -0.01).is_err());
        assert!(Gland::new(20.5, f64::INFINITY, 0.0).is_err());
        assert_eq!(Ring::new(20.0, f64::MAX).unwrap_err().code(), "E0850");
    }
}
