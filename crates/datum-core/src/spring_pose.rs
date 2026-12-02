//! Per-deliverable spring poses, using the same coil recipe for proofs and export.
//!
//! Resolve the sites against the deliverable's graph and finished member geometry with
//! [`resolve_finished_poses`]. The resulting IDs index the original design even in a scoped
//! copy. [`pose_geometry`] appends a local solid to scratch IR, and
//! [`measure_pose`] checks its finished bearings and any guide in the kernel.

use std::collections::BTreeMap;
use std::f64::consts::TAU;

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::diag::{Diagnostic, Severity};
use crate::discharge::Status;
use crate::geom::{BBox, CylindricalSpan, GeometryBackend, Handle};
use crate::ir::{Design, Path, Profile, ShapeId, ShapeKind};
use crate::span::Span;
use crate::spring::{
    AxialGap, Compression, GuideKind, SpringBindings, SpringEnd, SpringGuide, SpringId, SpringKind,
    SpringMembers, SpringSiteId, BUCKLING_MARGIN, SEAT_ANGLE_TOLERANCE, SEAT_LINEAR_TOLERANCE,
};
use crate::units::{Dimension, Quantity};

pub(crate) mod general;
pub(crate) mod printed;
pub use general::GeneralPose;

const END_SEAM: f64 = 1e-4;
const MEASURE_EPS: f64 = 1e-6;

fn guide_running_clearance(design: &Design, shape: ShapeId) -> f64 {
    design
        .part_manufacturing(shape)
        .fdm
        .map_or(MEASURE_EPS, |fdm| {
            fdm.running_clearance.value.max(MEASURE_EPS)
        })
}

/// Deformation and measured seat alignment in canonical units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Deformation {
    /// Compression is positive and length is the projection along A's +Z.
    Axial { gap: AxialGap, compression: f64 },
}

/// Effort in the measured pose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Effort {
    /// Axial force magnitude, N.
    Force(f64),
    /// Torsional effort in N·mm, for rotational spring kinds.
    Torque(f64),
    /// A geometry-only element carries no inferred effort.
    GeometryOnly,
}

/// Wrench about the local seat origin, expressed in the seat's own axes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct LocalWrench {
    /// Force components in N.
    pub force: [f64; 3],
    /// Moment components in N·mm about the seat origin.
    pub moment: [f64; 3],
}

/// Annular tube in A's frame. The bounds include stock tolerance and, once
/// verified, the guide's allowed lateral bow. Both ends are ground at the seat planes.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Envelope {
    /// Guaranteed central void radius in mm, or zero for a full cylinder.
    pub inner_radius: f64,
    /// Maximum radial extent in mm.
    pub outer_radius: f64,
    /// Axial span in mm, measured from the envelope frame's origin.
    pub length: f64,
}

impl Envelope {
    /// Enclosing box in an arbitrary frame relative to the coil.
    pub fn bounds(self, frame: &Transform) -> BBox {
        let axis = frame.z_axis();
        let other = frame.apply([0.0, 0.0, self.length]);
        let reach = axis.map(|z| self.outer_radius * (1.0 - z * z).max(0.0).sqrt());
        BBox {
            min: std::array::from_fn(|i| frame.trans[i].min(other[i]) - reach[i]),
            max: std::array::from_fn(|i| frame.trans[i].max(other[i]) + reach[i]),
        }
    }

    /// Build the tube for a clearance/mounting proof, in the supplied frame.
    pub fn build(
        self,
        backend: &mut impl GeometryBackend,
        frame: &Transform,
    ) -> crate::geom::GeometryResult<Handle> {
        let outer = backend.cylinder(2.0 * self.outer_radius, self.length)?;
        let tube = if self.inner_radius > 0.0 {
            let inner = backend.cylinder(2.0 * self.inner_radius, self.length)?;
            backend.cut(outer, inner)?
        } else {
            outer
        };
        crate::mechanism::place(backend, tube, frame)
    }
}

/// Intended terminal contact. The frame is in world coordinates with +Z along
/// the spring. Only a kernel-verified [`BearingContact`] grants an exemption.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ContactPatch {
    /// The bearing member's index in the scoped graph.
    pub member: usize,
    /// The ground coil plane, with its +Z along A's axis.
    pub frame: Transform,
    /// World-space normal pointing out of the coil at the terminal plane.
    pub coil_outward: [f64; 3],
    /// World-space normal pointing into the supporting member.
    pub seat_inward: [f64; 3],
}

/// The measured seat contact and the exact localized allowance solid. The
/// handle lives in the same backend arena as the posed coil.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BearingContact {
    /// The terminal and its supporting member.
    pub patch: ContactPatch,
    /// Positive measured bearing area in mm².
    pub area: f64,
    /// The verified footprint extruded through the seat tolerance slab.
    pub allowance: Handle,
}

/// Optional guide in the world frame, as resolved from the locator.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuidePose {
    pub spec: SpringGuide,
    pub member: usize,
    pub shape: ShapeId,
    pub frame: Transform,
}

/// Measured guide fit. The bounds already include wire tolerance, unloaded-to-solid
/// diameter growth, and guide axis drift. Span is in the coil frame.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GuideFit {
    pub clearance: [f64; 2],
    pub span: [f64; 2],
    pub radius: f64,
    pub axis_drift: f64,
}

impl GuideFit {
    /// Add allowed bow, capping the guide-side radius only when the finished
    /// cylinder covers even the inactive ends of this envelope.
    pub fn guided_envelope(self, pose: &ElementPose, guide: GuidePose) -> Envelope {
        self.bow_envelope(
            pose.envelope,
            guide,
            self.span[0] <= 0.0 && self.span[1] >= pose.length(),
        )
    }

    /// Conservative occupied band for the active turns under the allowed bow.
    /// The frame is in world coordinates. Its guide side is bounded by the
    /// verified continuous cylindrical surface.
    pub fn active_envelope(self, pose: &ElementPose, guide: GuidePose) -> (Envelope, Transform) {
        let end = pose.coil.wire().d + END_SEAM;
        let frame = pose.mount_frames[0].compose(&Transform::translation(0.0, 0.0, end));
        let envelope = Envelope {
            length: pose.length() - 2.0 * end,
            ..pose.envelope
        };
        (self.bow_envelope(envelope, guide, true), frame)
    }

    fn bow_envelope(self, mut env: Envelope, guide: GuidePose, covers: bool) -> Envelope {
        let bow = guide.spec.max_play;
        env.inner_radius = (env.inner_radius - bow).max(0.0);
        env.outer_radius += bow;
        if covers {
            match guide.spec.kind {
                GuideKind::Rod => {
                    env.inner_radius = env.inner_radius.max(self.radius - self.axis_drift)
                }
                GuideKind::Bore => {
                    env.outer_radius = env.outer_radius.min(self.radius + self.axis_drift)
                }
            }
        }
        env
    }
}

/// Analytic limits at the sample. Positive buckling margin means the spring
/// passes without a guide. A candidate guide must be kernel-verified for credit.
#[derive(Clone, Debug, PartialEq)]
pub struct PoseProof {
    pub corrected_stress: f64,
    pub stress_limit: f64,
    pub bind_margin: f64,
    pub preload_margin: f64,
    pub unguided_buckling_margin: Option<f64>,
    /// The unguided screen is exhausted and a declared guide needs measurement.
    pub needs_verified_guide: bool,
    pub diagnostic: Option<Diagnostic>,
}

impl PoseProof {
    /// Verdict before finished bearing, guide and clearance measurements.
    pub fn status(&self) -> Status {
        if self.diagnostic.is_none() && self.needs_verified_guide {
            Status::Indeterminate
        } else {
            status(self.diagnostic.iter())
        }
    }
}

/// One physical coil at one solved pose, in stable site order.
#[derive(Clone, Debug, PartialEq)]
pub struct ElementPose {
    /// Stable source application ID, shared across views of the same assembly.
    pub site: SpringSiteId,
    /// Relaxed spring specification for this body.
    pub spring: SpringId,
    /// Seat A, seat B, and optional guide member indices.
    pub members: SpringMembers,
    /// World-space seat frames, ordered A then B. Kernel consumers use finished planes.
    pub mount_frames: [Transform; 2],
    /// Gap, compression and alignment for this pose.
    pub deformation: Deformation,
    /// Elastic effort from the stock law at the evaluated deformation.
    pub effort: Effort,
    /// Wrenches on the two seat members in their own locator frames.
    pub local_wrenches: [LocalWrench; 2],
    /// Intended terminal patches, ordered A then B.
    pub contacts: [ContactPatch; 2],
    /// Stock-tolerance tube before taking credit for finished guide geometry.
    pub envelope: Envelope,
    /// Operating limits before the kernel checks the finished geometry.
    pub proof: PoseProof,
    /// The optional located guide to measure in this pose.
    pub guide: Option<GuidePose>,
    /// Compression law used for deformation, stock bounds and shape construction.
    pub coil: Compression,
    span: Span,
}

impl ElementPose {
    /// Source span of the spring application.
    pub fn span(&self) -> Span {
        self.span
    }

    /// Axial length in mm.
    pub fn length(&self) -> f64 {
        let Deformation::Axial { gap, .. } = self.deformation;
        gap.length
    }

    /// Stock-tolerance tube at this length, prior to any lateral guide play.
    pub(crate) fn stock_envelope(&self) -> Envelope {
        let radius = self.coil.loaded_mean_d(self.length()) / 2.0;
        let wire_radius = self.coil.stock().diameter_max / 2.0;
        Envelope {
            inner_radius: radius - wire_radius,
            outer_radius: radius + wire_radius,
            length: self.length(),
        }
    }

    /// Length change of the nominal swept coil plus its radial diameter change.
    /// This bounds corresponding section points over a monotone length span.
    pub fn deformation_travel(&self, length_travel: f64) -> f64 {
        let radial_slope = self.coil.solid_diameter_growth()
            / (2.0 * (self.coil.free_length() - self.coil.solid_length()));
        (1.0 + radial_slope) * length_travel.abs()
    }

    pub(crate) fn diagnostic(
        &self,
        design: &Design,
        message: impl Into<String>,
        code: &str,
    ) -> Diagnostic {
        let message = format!(
            "spring #{} at {:.6} mm: {}",
            self.site.0,
            self.length(),
            message.into()
        );
        let mut d = if let Some(site) = design.spring_sites.get(self.site.0) {
            site.diagnostic(design, message, code)
        } else {
            Diagnostic::error(message, self.span).with_code(code)
        };
        if code.starts_with('W') {
            d.severity = Severity::Warning;
        }
        d
    }
}

/// Resolved bodies and any unplaceable sites in one deliverable. A site with
/// either seat absent is absent from both lists.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PoseSet {
    pub elements: Vec<ElementPose>,
    pub general: Vec<GeneralPose>,
    pub diagnostics: Vec<Diagnostic>,
}

/// Resolve the nominal locator poses without a kernel. Use
/// [`resolve_finished_poses`] for geometry, load and operating verdicts.
pub fn resolve_poses(design: &Design, graph: &AssemblyGraph, solved: &SolveResult) -> PoseSet {
    resolve(design, graph, solved, None)
}

/// Signed offsets along each locator's +Z, fixed in its own member frame.
#[derive(Default)]
pub(crate) struct FinishedSeats {
    pub(crate) offsets: BTreeMap<SpringSiteId, [f64; 2]>,
    diagnostics: Vec<Diagnostic>,
}

fn resolve(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    finished: Option<&FinishedSeats>,
) -> PoseSet {
    let mut result = PoseSet::default();
    if design.spring_sites.is_empty() {
        return result;
    }
    if let Some(finished) = finished {
        result.diagnostics.clone_from(&finished.diagnostics);
    }
    let bindings = SpringBindings::new(design, graph);
    for (i, site) in design.spring_sites.iter().enumerate() {
        let members = match bindings.resolve(site) {
            Ok(Some(members)) => members,
            Ok(None) => continue,
            Err(d) => {
                result.diagnostics.push(d);
                continue;
            }
        };
        let id = SpringSiteId(i);
        match general::resolve(design, solved, &bindings, id, site, members) {
            Ok(Some(pose)) => {
                if let Some(finished) = finished {
                    if finished.offsets.contains_key(&id)
                        || !matches!(
                            pose.body,
                            general::Body::Strip(..)
                                | general::Body::Extension(_)
                                | general::Body::Leaf(_)
                                | general::Body::PrintedCoil(_)
                        )
                    {
                        result.general.push(pose);
                    }
                } else {
                    result.general.push(pose);
                }
                continue;
            }
            Err(d) => {
                result.diagnostics.push(d);
                continue;
            }
            Ok(None) => {}
        }
        let SpringEnd::Located(a) = site.a;
        let guide = site.mount.guide();
        let Some(frames) = bindings
            .world_frame(solved, a, members.a)
            .zip(bindings.world_frame(solved, site.b, members.b))
            .map(|(a, b)| [a, b])
        else {
            result.diagnostics.push(site.diagnostic(
                design,
                "spring seat frame is unplaced",
                "E0831",
            ));
            continue;
        };
        let [a, b] = if let Some(finished) = finished {
            let Some(&[offset_a, offset_b]) = finished.offsets.get(&SpringSiteId(i)) else {
                continue;
            };
            let offset = |frame: Transform, delta| {
                if delta == 0.0 {
                    frame
                } else {
                    frame.compose(&Transform::translation(0.0, 0.0, delta))
                }
            };
            let [a, b] = frames;
            [offset(a, offset_a), offset(b, offset_b)]
        } else {
            frames
        };
        let guide = match guide {
            Some(spec) => {
                let Some((member, frame)) = members.guide.and_then(|m| {
                    bindings
                        .world_frame(solved, spec.frame, m)
                        .map(|frame| (m, frame))
                }) else {
                    result.diagnostics.push(site.diagnostic(
                        design,
                        "spring guide frame is unplaced",
                        "E0831",
                    ));
                    continue;
                };
                let Some(shape) = graph.parts.get(member).map(|p| p.shape) else {
                    result.diagnostics.push(site.diagnostic(
                        design,
                        "spring guide member is missing",
                        "E0831",
                    ));
                    continue;
                };
                Some(GuidePose {
                    spec,
                    member,
                    shape,
                    frame,
                })
            }
            None => None,
        };
        let Some(spec) = design.springs.get(site.spring.0) else {
            result.diagnostics.push(site.diagnostic(
                design,
                "spring specification is missing",
                "E0831",
            ));
            continue;
        };
        let SpringKind::Compression(coil) = spec.kind else {
            continue;
        };
        let gap = AxialGap::between(a, b);
        let compression = (coil.free_length() - gap.length).max(0.0);
        let force = coil.force(gap.length).max(0.0);
        let axis = a.z_axis();
        let seat_b_force = b.inverse().apply_dir(axis.map(|x| x * force));
        // For x = L0 - dot(p_b - p_a, u), virtual work adds
        // -F * (p_b - p_a) × u about the first seat.
        let [x, y, _] = a.inverse().apply(b.trans);
        let buckling = coil
            .critical_deflection()
            .map(|limit| limit - BUCKLING_MARGIN * compression);
        let mut element = ElementPose {
            site: SpringSiteId(i),
            spring: site.spring,
            members,
            mount_frames: [a, b],
            deformation: Deformation::Axial { gap, compression },
            effort: Effort::Force(force),
            local_wrenches: [
                LocalWrench {
                    force: [0.0, 0.0, -force],
                    moment: [-force * y, force * x, 0.0],
                },
                LocalWrench {
                    force: seat_b_force,
                    moment: [0.0; 3],
                },
            ],
            contacts: [
                ContactPatch {
                    member: members.a,
                    frame: a,
                    coil_outward: axis.map(|x| -x),
                    seat_inward: axis.map(|x| -x),
                },
                ContactPatch {
                    member: members.b,
                    frame: a.compose(&Transform::translation(0.0, 0.0, gap.length)),
                    coil_outward: axis,
                    seat_inward: b.z_axis(),
                },
            ],
            envelope: Envelope {
                inner_radius: coil.inner_d_bounds()[0] / 2.0,
                outer_radius: coil.outer_d_bounds()[1] / 2.0,
                length: gap.length,
            },
            proof: PoseProof {
                corrected_stress: coil.corrected_stress(gap.length).max(0.0),
                stress_limit: coil.operating_stress_limit(),
                bind_margin: gap.length - coil.min_length(),
                preload_margin: coil.max_operating_length() - gap.length,
                unguided_buckling_margin: buckling,
                needs_verified_guide: buckling.is_some_and(|margin| margin <= 0.0),
                diagnostic: None,
            },
            guide,
            coil,
            span: site.span,
        };
        element.proof.diagnostic = operating_failure(design, &element, gap);
        result.elements.push(element);
    }
    result
}

impl FinishedSeats {
    pub(crate) fn measure(
        design: &Design,
        poses: &PoseSet,
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Self {
        let mut finished = Self::default();
        for pose in &poses.elements {
            let mark = backend.arena_mark();
            let result = finished_offsets(design, pose, members, backend);
            if let Err(e) = backend.arena_truncate(mark) {
                finished
                    .diagnostics
                    .push(pose.diagnostic(design, e.message, "W0831"));
            }
            match result {
                Ok(offsets) => {
                    finished.offsets.insert(pose.site, offsets);
                }
                Err(d) => finished.diagnostics.push(d),
            }
        }
        for pose in &poses.general {
            let mark = backend.arena_mark();
            match general::seat_offsets(design, pose, members, backend) {
                Ok(offsets) => {
                    finished.offsets.insert(pose.site, offsets);
                }
                Err(diagnostic) => finished.diagnostics.push(diagnostic),
            }
            if let Err(e) = backend.arena_truncate(mark) {
                finished
                    .diagnostics
                    .push(pose.diagnostic(design, e.message, "W0831"));
            }
        }
        finished
    }

    /// Rebuild general spring poses on the measured bearings. A moving gland
    /// is measured at each sampled pose because its finished cavity can change.
    pub(crate) fn finish_general(
        &self,
        design: &Design,
        poses: &mut PoseSet,
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) {
        poses.general.retain_mut(|pose| {
            let offsets = self.offsets.get(&pose.site).copied().unwrap_or_default();
            let mark = backend.arena_mark();
            let result = general::finish(design, pose, offsets, members, backend);
            if let Err(e) = backend.arena_truncate(mark) {
                poses
                    .diagnostics
                    .push(pose.diagnostic(design, e.message, "W0831"));
            }
            if let Err(d) = result {
                poses.diagnostics.push(d);
                return false;
            }
            true
        });
    }

    pub(crate) fn resolve(
        &self,
        design: &Design,
        graph: &AssemblyGraph,
        solved: &SolveResult,
    ) -> PoseSet {
        resolve(design, graph, solved, Some(self))
    }
}

/// Resolve spring poses from the finished seats of one deliverable.
pub fn resolve_finished_poses(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    members: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> PoseSet {
    let nominal = resolve_poses(design, graph, solved);
    let seats = FinishedSeats::measure(design, &nominal, members, backend);
    let mut poses = seats.resolve(design, graph, solved);
    seats.finish_general(design, &mut poses, members, backend);
    poses
}

fn finished_offsets(
    design: &Design,
    pose: &ElementPose,
    members: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Result<[f64; 2], Diagnostic> {
    let tol = SEAT_LINEAR_TOLERANCE;
    let band = Envelope {
        length: 2.0 * tol,
        ..pose.envelope
    };
    let mut offsets = [0.0; 2];
    for (i, ((offset, frame), member)) in offsets
        .iter_mut()
        .zip(pose.mount_frames)
        .zip([pose.members.a, pose.members.b])
        .enumerate()
    {
        let unmeasured = |why| {
            pose.diagnostic(
                design,
                format!("finished bearing {}: {why}", i + 1),
                "W0831",
            )
        };
        let seat = members
            .get(member)
            .copied()
            .flatten()
            .ok_or_else(|| unmeasured("member solid is unavailable".to_string()))?;
        // The entire terminal band is a search region, independent of length
        // and clocking. The actual ground pad is checked after seating the coil.
        let sign = if i == 0 { -1.0 } else { 1.0 };
        let normal = frame.z_axis().map(|x| sign * x);
        let pad_frame = if i == 0 {
            frame
        } else {
            frame.compose(&Transform::translation(0.0, 0.0, -band.length))
        };
        let pad = band
            .build(backend, &pad_frame)
            .map_err(|e| unmeasured(e.message))?;
        let Some((_, _, delta)) = backend
            .planar_bearing(pad, seat, frame.trans, normal, normal, tol)
            .map_err(|e| unmeasured(e.message))?
        else {
            return Err(pose.diagnostic(
                design,
                format!("finished seat {} has no usable ground bearing area", i + 1),
                "E0838",
            ));
        };
        *offset = if delta.abs() < 1e-10 {
            0.0
        } else {
            sign * delta
        };
    }
    Ok(offsets)
}

/// Verify that the actual ground pad bears on its finished plane.
pub(crate) fn seated_bearing(
    backend: &mut impl GeometryBackend,
    body: Handle,
    seat: Handle,
    center: [f64; 3],
    outward: [f64; 3],
    inward: [f64; 3],
) -> crate::geom::GeometryResult<Option<(f64, Handle)>> {
    backend
        .planar_bearing(body, seat, center, outward, inward, SEAT_LINEAR_TOLERANCE)
        .map(|bearing| {
            bearing
                .filter(|&(_, _, offset)| offset.abs() <= MEASURE_EPS)
                .map(|(area, mask, _)| (area, mask))
        })
}

fn operating_failure(design: &Design, e: &ElementPose, gap: AxialGap) -> Option<Diagnostic> {
    let d = |code, message| Some(e.diagnostic(design, message, code));
    if !gap.is_aligned() {
        return d("E0832", format!("seat offset {:.6} mm and tilt {:.6}° must be within {SEAT_LINEAR_TOLERANCE} mm and {:.6}°, with a positive gap", gap.lateral, gap.tilt.to_degrees(), SEAT_ANGLE_TOLERANCE.to_degrees()));
    }
    if e.proof.bind_margin < 0.0 {
        return d(
            "E0833",
            format!("below working minimum {:.6} mm", e.coil.min_length()),
        );
    }
    if e.proof.preload_margin < 0.0 {
        return d(
            "E0834",
            format!(
                "above preloaded maximum {:.6} mm",
                e.coil.max_operating_length()
            ),
        );
    }
    if e.proof.corrected_stress > e.proof.stress_limit {
        return d(
            "E0835",
            format!(
                "corrected shear stress {:.6} MPa exceeds {:.6} MPa",
                e.proof.corrected_stress, e.proof.stress_limit
            ),
        );
    }
    if e.proof.unguided_buckling_margin.is_some_and(|m| m <= 0.0)
        && e.guide
            .is_none_or(|g| g.spec.max_play > e.coil.guided_play_limit())
    {
        return d("E0836", format!("buckling margin {:.6} mm requires a verified guide with radial play at most {:.6} mm", e.proof.unguided_buckling_margin.unwrap_or_default(), e.coil.guided_play_limit()));
    }
    None
}

/// Append the closed-and-ground coil for this pose to existing shape/profile/path
/// arenas. The returned shape is LOCAL to A. Place it using `pose.mount_frames[0]`.
/// No emit, connector or source member is modified.
pub fn pose_geometry(scratch: &mut Design, pose: &ElementPose) -> Result<ShapeId, Diagnostic> {
    coil_geometry(scratch, pose, pose.length())
}

/// Append the same coil recipe at a specified installation length, including
/// the relaxed length. This checks the geometry domain. The caller proves
/// installation clearance, guide entry and operating/installation limits.
pub fn coil_geometry(
    scratch: &mut Design,
    pose: &ElementPose,
    length: f64,
) -> Result<ShapeId, Diagnostic> {
    let coil = pose.coil;
    let d = coil.wire().d;
    let end = d + END_SEAM;
    let active = coil.active_coils();
    let pitch = (length - 2.0 * end) / active;
    let radius = coil.loaded_mean_d(length) / 2.0;
    let error = |message| pose.diagnostic(scratch, message, "E0845");
    if !length.is_finite() || length > coil.free_length() || pitch <= d || !radius.is_finite() {
        return Err(error(format!(
            "length {length:.6} mm is outside the coil geometry domain"
        )));
    }
    let segments = crate::geom::MAX_PATH_SEGMENTS as f64;
    let per_turn = (crate::geom::PATH_ARC_SEGMENTS_PER_QUARTER * 4) as f64;
    if active * per_turn > segments {
        return Err(error(format!(
            "{active} active turns exceed the helix construction limit"
        )));
    }
    let span = pose.span;
    let profile = scratch.add_profile(Profile::Circle { d: mm(d) });
    let sweeps = [
        (end, 1.0, 0.0, 0.0),
        (pitch, active, end, 0.0),
        (end, 1.0, length - end, active.rem_euclid(1.0) * TAU),
    ]
    .into_iter()
    .map(|(pitch, turns, z, angle)| {
        let path = scratch.add_path(Path::Helix {
            radius: mm(radius),
            pitch: mm(pitch),
            turns: Quantity::new(turns, Dimension::Count),
        });
        let sweep = scratch.add_shape(ShapeKind::Sweep { profile, path }, span, vec![]);
        let centered = translate(scratch, sweep, [radius, 0.0, z], span);
        if angle == 0.0 {
            centered
        } else {
            scratch.add_shape(
                ShapeKind::Rotate {
                    ax: scalar(0.0),
                    ay: scalar(0.0),
                    az: scalar(1.0),
                    angle: Quantity::new(angle, Dimension::Angle),
                },
                span,
                vec![centered],
            )
        }
    })
    .collect();
    let unground = scratch.add_shape(ShapeKind::Fuse, span, sweeps);
    let extent = radius + d;
    let cutter = |scratch: &mut Design, z| {
        let block = scratch.add_shape(
            ShapeKind::Box {
                dx: mm(2.0 * extent),
                dy: mm(2.0 * extent),
                dz: mm(d),
            },
            span,
            vec![],
        );
        translate(scratch, block, [-extent, -extent, z], span)
    };
    let below = cutter(scratch, -d);
    let ground_a = scratch.add_shape(ShapeKind::Cut, span, vec![unground, below]);
    let above = cutter(scratch, length);
    Ok(scratch.add_shape(ShapeKind::Cut, span, vec![ground_a, above]))
}

fn mm(value: f64) -> Quantity {
    Quantity::new(value, Dimension::Length)
}

fn scalar(value: f64) -> Quantity {
    Quantity::new(value, Dimension::Dimensionless)
}

fn translate(design: &mut Design, shape: ShapeId, [x, y, z]: [f64; 3], span: Span) -> ShapeId {
    design.add_shape(
        ShapeKind::Translate {
            dx: mm(x),
            dy: mm(y),
            dz: mm(z),
        },
        span,
        vec![shape],
    )
}

/// Finished spring measurements at the sample. Kernel handles are in world
/// coordinates and live until the caller rolls back their backend arena.
#[derive(Clone, Debug, PartialEq)]
pub struct MeasuredPose {
    /// Validated posed solid, when the kernel could build and check it.
    pub body: Option<Handle>,
    /// Verified local patches and allowance masks, ordered A then B.
    pub bearings: [Option<BearingContact>; 2],
    /// Finished guide fit, when declared and proven.
    pub guide: Option<GuideFit>,
    /// Tube adjusted for the verified guide's bow allowance.
    pub envelope: Envelope,
    /// Pose verdicts. Assembly clearance checks also compare this body to obstacles.
    pub diagnostics: Vec<Diagnostic>,
}

impl MeasuredPose {
    /// Worst bearing, guide, operating or solid-validity verdict.
    pub fn status(&self) -> Status {
        status(&self.diagnostics)
    }
}

pub(crate) fn status<'a>(diagnostics: impl IntoIterator<Item = &'a Diagnostic>) -> Status {
    diagnostics.into_iter().fold(Status::Pass, |st, d| {
        crate::joint::worst(
            st,
            if d.severity == Severity::Error {
                Status::Fail
            } else {
                Status::Indeterminate
            },
        )
    })
}

/// Build and validate one coil in the kernel and check finished bearings and
/// guide. `members` indexes the graph's world-space solid handles. The coil,
/// contact allowances, and adjusted envelope can be reused by mounting and
/// clearance checks while the arena stays live.
pub fn measure_pose(
    design: &Design,
    pose: &ElementPose,
    members: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> MeasuredPose {
    let mut out = MeasuredPose {
        body: None,
        bearings: [None; 2],
        guide: None,
        envelope: pose.envelope,
        diagnostics: pose.proof.diagnostic.iter().cloned().collect(),
    };
    if out.status() == Status::Fail {
        return out;
    }
    if let Some(guide) = pose.guide {
        match measure_guide(design, pose, guide, members, backend) {
            Ok(fit) => {
                out.envelope = fit.guided_envelope(pose, guide);
                out.guide = Some(fit);
            }
            Err(d) => out.diagnostics.push(d),
        }
    }
    if out.status() == Status::Fail {
        return out;
    }
    let mut scratch = Design::default();
    let shape = match pose_geometry(&mut scratch, pose) {
        Ok(shape) => shape,
        Err(d) => {
            out.diagnostics.push(d);
            return out;
        }
    };
    let body = crate::geom::lower_shape_to(&scratch, backend, shape)
        .map_err(|d| {
            d.first()
                .map_or_else(|| "coil lowering failed".into(), |d| d.message.clone())
        })
        .and_then(|(h, _)| {
            crate::mechanism::place(backend, h, &pose.mount_frames[0]).map_err(|e| e.message)
        });
    let body = match body {
        Ok(h) => h,
        Err(why) => {
            out.diagnostics.push(pose.diagnostic(design, why, "E0845"));
            return out;
        }
    };
    match backend.valid_single_solid(body) {
        Ok(true) => out.body = Some(body),
        Ok(false) => out.diagnostics.push(pose.diagnostic(
            design,
            "ground coil is not one valid solid",
            "E0845",
        )),
        Err(e) => out
            .diagnostics
            .push(pose.diagnostic(design, e.message, "W0831")),
    }
    if out.body.is_none() {
        return out;
    }
    for (slot, (i, patch)) in out
        .bearings
        .iter_mut()
        .zip(pose.contacts.into_iter().enumerate())
    {
        let Some(seat) = members.get(patch.member).copied().flatten() else {
            out.diagnostics.push(pose.diagnostic(
                design,
                format!("finished seat {} is unavailable", i + 1),
                "W0831",
            ));
            continue;
        };
        match seated_bearing(
            backend,
            body,
            seat,
            patch.frame.trans,
            patch.coil_outward,
            patch.seat_inward,
        ) {
            Ok(Some((area, allowance))) => {
                *slot = Some(BearingContact {
                    patch,
                    area,
                    allowance,
                })
            }
            Ok(None) => out.diagnostics.push(pose.diagnostic(
                design,
                format!("finished seat {} has no usable ground bearing area", i + 1),
                "E0838",
            )),
            Err(e) => out.diagnostics.push(pose.diagnostic(
                design,
                format!("could not measure bearing {}: {}", i + 1, e.message),
                "W0831",
            )),
        }
    }
    out
}

pub(crate) fn measure_guide(
    design: &Design,
    pose: &ElementPose,
    guide: GuidePose,
    members: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Result<GuideFit, Diagnostic> {
    let d = |code, why| pose.diagnostic(design, why, code);
    let iface = guide.spec.frame.interface;
    let unmeasured = |why: &str| d("W0831", format!("could not measure finished guide: {why}"));
    let diameter = crate::mechanism::locator_diameter(design, iface)
        .ok_or_else(|| unmeasured("locator is not a cylinder"))?;
    let (lo, hi) = crate::mechanism::engaged_span(design, iface)
        .ok_or_else(|| unmeasured("locator has no resolvable axial span"))?;
    let member = members
        .get(guide.member)
        .copied()
        .flatten()
        .ok_or_else(|| unmeasured("member solid is unavailable"))?;
    let local = crate::mechanism::place(backend, member, &guide.frame.inverse())
        .map_err(|e| unmeasured(&e.message))?;
    let spans = backend
        .cylindrical_spans(local, diameter / 2.0, guide.spec.kind == GuideKind::Bore)
        .map_err(|e| unmeasured(&e.message))?;
    let a_from_guide = pose.mount_frames[0].inverse().compose(&guide.frame);
    let end = pose.coil.wire().d + END_SEAM;
    let active = [end, pose.length() - end];
    let running = guide_running_clearance(design, guide.shape);
    let mut coverage = None;
    for CylindricalSpan {
        radius,
        origin,
        axis,
        axial,
    } in spans
    {
        let lo = lo.max(axial[0]);
        let hi = hi.min(axial[1]);
        if lo >= hi {
            continue;
        }
        let points = [lo, hi].map(|z| {
            a_from_guide.apply([
                origin[0] + axis[0] * z / axis[2],
                origin[1] + axis[1] * z / axis[2],
                z,
            ])
        });
        let axis_in_a = a_from_guide.apply_dir(axis);
        let sin_tilt = axis_in_a[0].hypot(axis_in_a[1]);
        if sin_tilt > SEAT_ANGLE_TOLERANCE.sin() {
            continue;
        }
        let rim = radius * sin_tilt;
        let span = [
            points[0][2].min(points[1][2]) + rim,
            points[0][2].max(points[1][2]) - rim,
        ];
        if span[0] > active[0] + MEASURE_EPS || span[1] < active[1] - MEASURE_EPS {
            coverage = Some(span);
            continue;
        }
        let drift = points
            .into_iter()
            .map(|p| p[0].hypot(p[1]))
            .fold(0.0, f64::max)
            + radius * (1.0 - axis_in_a[2].abs());
        if drift > SEAT_LINEAR_TOLERANCE {
            return Err(d(
                "E0837",
                format!("guide axis drifts {drift:.6} mm, above {SEAT_LINEAR_TOLERANCE} mm"),
            ));
        }
        let [low, high] = match guide.spec.kind {
            GuideKind::Rod => pose.coil.inner_d_bounds().map(|d| d / 2.0 - radius),
            GuideKind::Bore => {
                let [min, max] = pose.coil.outer_d_bounds();
                [radius - max / 2.0, radius - min / 2.0]
            }
        };
        let clearance = [low - drift, high + drift];
        if clearance[0] < running || clearance[1] > guide.spec.max_play {
            return Err(d("E0837", format!("guide Ø{:.6} mm gives radial clearance {:.6}..{:.6} mm, require {:.6}..{:.6} mm", 2.0 * radius, clearance[0], clearance[1], running, guide.spec.max_play)));
        }
        return Ok(GuideFit {
            clearance,
            span,
            radius,
            axis_drift: drift,
        });
    }
    Err(d("E0837", format!("finished cylindrical guide span {coverage:?} does not cover active coils at {:.6}..{:.6} mm", active[0], active[1])))
}
