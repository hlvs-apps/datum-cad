//! Working poses of the general spring kinds. The finished geometry and
//! the assembled exports share the same local shape recipe.
use super::printed::{self, CoilPose, LeafPose};
use super::{Effort, LocalWrench};
use crate::assembly::{SolveResult, Transform};
use crate::diag::Diagnostic;
use crate::geom::{lower_shape_to, BBox, GeometryBackend, Handle};
use crate::ir::{Design, ShapeId};
use crate::mechanism::place;
use crate::span::Span;
use crate::spring::{
    seal::{GlandProof, MeasuredGland, Ring},
    strip::{LengthUse, StripPose, StripSpring},
    wire_ends::{self, Extension, ExtensionPose, Limit, TorsionPose},
    AxialGap, GuideKind, SpringBindings, SpringEnd, SpringKind, SpringMembers, SpringMount,
    SpringSite, SpringSiteId, SEAT_LINEAR_TOLERANCE,
};

#[derive(Clone, Debug, PartialEq)]
pub struct GeneralPose {
    pub site: SpringSiteId,
    pub members: SpringMembers,
    pub frames: [Transform; 2],
    pub frame: Transform,
    pub length: f64,
    pub effort: Effort,
    pub local_wrenches: [LocalWrench; 2],
    pub stress: Option<(f64, f64)>,
    pub(crate) body: Body,
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum Body {
    Extension(ExtensionPose),
    Leaf(LeafPose),
    PrintedCoil(CoilPose),
    Flexure {
        hinge: crate::spring::flexure::Hinge,
        up: [f64; 3],
        load: Option<f64>,
    },
    Torsion {
        pose: Box<TorsionPose>,
        legs: [Transform; 2],
        guide_frame: Option<Transform>,
        slot_members: Box<[Vec<usize>; 2]>,
    },
    Strip(StripPose, StripSpring),
    Ring {
        ring: Ring,
        proof: GlandProof,
        measured: Option<MeasuredGland>,
    },
}

impl GeneralPose {
    pub(crate) fn diagnostic(
        &self,
        design: &Design,
        message: impl Into<String>,
        code: &str,
    ) -> Diagnostic {
        diagnostic(design, self.site, message, code)
    }

    fn geometry(&self, scratch: &mut Design, design: &Design) -> Result<ShapeId, Diagnostic> {
        let span = design
            .spring_sites
            .get(self.site.0)
            .map(|site| site.span)
            .unwrap_or(Span::new(0, 0));
        match self.body {
            Body::Leaf(p) => Ok(p
                .leaf
                .working_span(scratch, p.leaf.nose - self.length, span)),
            Body::Flexure { hinge, .. } => Ok(hinge.geometry(scratch, self.length, span)),
            Body::PrintedCoil(p) => Ok(p.coil.geometry(scratch, self.length, span)),
            Body::Extension(pose) => pose
                .pose_geometry(scratch, span)
                .map_err(|e| e.diagnostic(span)),
            Body::Torsion { ref pose, .. } => pose
                .pose_geometry(scratch, span)
                .map_err(|e| e.diagnostic(span)),
            Body::Strip(pose, _) => pose
                .append_geometry(scratch, span)
                .map_err(|e| e.diagnostic(span)),
            Body::Ring { proof, .. } => proof
                .nominal()
                .pose_geometry(scratch, span)
                .map_err(|e| e.diagnostic(span)),
        }
        .map_err(|d| self.diagnostic(design, d.message, "E0845"))
    }

    pub(crate) fn lower_local(
        &self,
        design: &Design,
        backend: &mut impl GeometryBackend,
    ) -> Result<Handle, Diagnostic> {
        let mut scratch = Design::default();
        let id = self.geometry(&mut scratch, design)?;
        let (body, _) = lower_shape_to(&scratch, backend, id).map_err(|d| {
            self.diagnostic(
                design,
                d.first()
                    .map_or("spring solid could not be built", |d| &d.message),
                "E0845",
            )
        })?;
        match backend.valid_single_solid(body) {
            Ok(true) => Ok(body),
            Ok(false) => Err(self.diagnostic(
                design,
                "working spring geometry is not one valid solid",
                "E0845",
            )),
            Err(e) => Err(self.diagnostic(design, e.message, "W0831")),
        }
    }

    pub(crate) fn lower_world(
        &self,
        design: &Design,
        backend: &mut impl GeometryBackend,
    ) -> Result<Handle, Diagnostic> {
        let body = self.lower_local(design, backend)?;
        place(backend, body, &self.frame).map_err(|e| self.diagnostic(design, e.message, "E0845"))
    }

    /// The service section covers the nominal ring as well as allowed swell.
    pub(crate) fn clearance_body(
        &self,
        body: Handle,
        backend: &mut impl GeometryBackend,
    ) -> crate::geom::GeometryResult<Handle> {
        if let Body::Ring { proof, .. } = self.body {
            let (tube, frame) = proof
                .service()
                .padded_envelope(self.frame)
                .map_err(|e| crate::geom::GeometryError::new(e.to_string()))?;
            tube.build(backend, &frame)
        } else {
            Ok(body)
        }
    }

    /// Compare the installed solid with the measured terminal bearings.
    pub(crate) fn bearing(
        &self,
        design: &Design,
        body: Handle,
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Result<(), Diagnostic> {
        let pair = member_pair(design, self.site, self.members, members)?;
        match self.body {
            Body::Strip(pose, _) => {
                let top = self
                    .frame
                    .compose(&Transform::translation(0.0, 0.0, self.length));
                for ((contact, seat), frame) in
                    pose.contacts().iter().zip(pair).zip([self.frame, top])
                {
                    contact
                        .measure(backend, body, seat, &frame)
                        .map_err(|e| self.diagnostic(design, e.to_string(), e.code()))?;
                }
                pose.measure_envelope(backend, body, &self.frame)
                    .map(|_| ())
                    .map_err(|e| self.diagnostic(design, e.to_string(), e.code()))
            }
            Body::Leaf(leaf) => {
                let offset = leaf.pad_offset(design, self, pair[1], backend)?;
                let measure =
                    |e: crate::geom::GeometryError| self.diagnostic(design, e.message, "W0831");
                if offset.abs() > 1e-5 || backend.distance(body, pair[1]).map_err(measure)? > 1e-5 {
                    return Err(self.diagnostic(
                        design,
                        "working leaf crown misses its finished pad",
                        "E0838",
                    ));
                }
                Ok(())
            }
            Body::Flexure { hinge, .. } => {
                let site = design.spring_sites.get(self.site.0).ok_or_else(|| {
                    self.diagnostic(design, "living-hinge site is missing", "E0831")
                })?;
                hinge.prove_roots(site, design, self.frames, body, pair, backend)
            }
            Body::PrintedCoil(coil) => coil.bearing(design, self, body, pair, members, backend),
            Body::Ring {
                measured: Some(_), ..
            } => Ok(()),
            Body::Extension(pose) => extension_capture(design, self, pose, body, members, backend),
            Body::Torsion {
                ref pose,
                legs,
                guide_frame,
                ..
            } => torsion_capture(
                design,
                self,
                **pose,
                legs,
                guide_frame,
                body,
                members,
                backend,
            ),
            Body::Ring { .. } => {
                Err(self.diagnostic(design, "finished gland was not measured", "W0831"))
            }
        }
    }
}

fn diagnostic(
    design: &Design,
    id: SpringSiteId,
    message: impl Into<String>,
    code: &str,
) -> Diagnostic {
    let message = message.into();
    if let Some(site) = design.spring_sites.get(id.0) {
        site.diagnostic(design, message, code)
    } else {
        Diagnostic::error(message, Span::new(0, 0)).with_code(code)
    }
}

fn member_pair(
    design: &Design,
    id: SpringSiteId,
    m: SpringMembers,
    handles: &[Option<Handle>],
) -> Result<[Handle; 2], Diagnostic> {
    let [Some(a), Some(b)] = [m.a, m.b].map(|i| handles.get(i).copied().flatten()) else {
        return Err(diagnostic(
            design,
            id,
            "finished spring seat solid is unavailable",
            "W0831",
        ));
    };
    Ok([a, b])
}

pub(crate) fn resolve(
    design: &Design,
    solved: &SolveResult,
    bindings: &SpringBindings<'_>,
    id: SpringSiteId,
    site: &SpringSite,
    members: SpringMembers,
) -> Result<Option<GeneralPose>, Diagnostic> {
    let fail = |message, code| diagnostic(design, id, message, code);
    let Some(spec) = design.springs.get(site.spring.0) else {
        return Err(fail("spring specification is missing".to_owned(), "E0831"));
    };
    if matches!(spec.kind, SpringKind::Compression(_)) {
        return Ok(None);
    }
    let SpringEnd::Located(a) = site.a;
    let [Some(a), Some(b)] =
        [(a, members.a), (site.b, members.b)].map(|(f, m)| bindings.world_frame(solved, f, m))
    else {
        return Err(fail("spring seat frame is unplaced".to_owned(), "E0831"));
    };
    let frames = [a, b];
    let gap = AxialGap::between(a, b);
    let (frame, length, body, effort, stress) = match (spec.kind, site.mount) {
        (SpringKind::Flexure(hinge), SpringMount::Flexure { .. }) => {
            let local = a.inverse().compose(&b);
            let q = local.rot[1][0].atan2(local.rot[0][0]);
            let (gap, tilt) = crate::mechanism::closure_residual(
                crate::ir::ConnectorKind::Flexure { joint: 0 },
                &hinge.motion(q),
                &local,
            );
            if gap > 1e-3 || tilt > 1e-6 {
                return Err(fail(
                    format!(
                        "living-hinge arc closure differs by {gap:.6} mm and {:.6}°",
                        tilt.to_degrees()
                    ),
                    "E0776",
                ));
            }
            let up = crate::spring::flexure::print_up(design, bindings, site, members, hinge)?;
            let stress = hinge
                .limits(q, up, 0.0, 0.0)
                .map_err(|(code, why)| fail(why, code))?;
            let load =
                crate::spring::flexure::reaction_bound(design, bindings, site, members, a, q);
            (
                a,
                q,
                Body::Flexure { hinge, up, load },
                Effort::Torque(hinge.rate() * q),
                Some(stress),
            )
        }
        (SpringKind::Leaf(leaf), SpringMount::Leaf) => {
            let height = printed::gap_check(site, design, a, b, true)?;
            let p = LeafPose::new(design, solved, bindings, site, members, a, leaf)?;
            (
                a,
                height,
                Body::Leaf(p),
                p.effort(height),
                p.check(height).ok(),
            )
        }
        (SpringKind::PrintedCoil(coil), SpringMount::Axial { .. }) => {
            let length = printed::gap_check(site, design, a, b, false)?;
            let p = CoilPose::new(design, solved, bindings, site, members, coil)?;
            (
                a,
                length,
                Body::PrintedCoil(p),
                Effort::Force(coil.force(length).max(0.0)),
                coil.limits(p.fdm, length).ok(),
            )
        }
        (SpringKind::Extension(spring), SpringMount::Axial { .. }) => {
            Extension::pin_gap(a, b).map_err(|e| fail(e.to_string(), e.code()))?;
            let p = spring
                .at(gap.length.max(spring.free_length()))
                .or_else(|_| spring.at(spring.free_length()))
                .map_err(|e| fail(e.to_string(), e.code()))?;
            (
                a,
                gap.length,
                Body::Extension(p),
                Effort::Force(p.force()),
                None,
            )
        }
        (SpringKind::Strip(spring), SpringMount::Axial { .. }) => {
            if !gap.is_aligned() {
                return Err(fail(
                    "strip spring bearing planes are misaligned".into(),
                    "E0832",
                ));
            }
            // The final operating limit is checked after measuring the planes.
            let p = spring
                .pose(
                    gap.length
                        .max(spring.min_length())
                        .min(spring.free_length()),
                )
                .map_err(|e| fail(e.to_string(), e.code()))?;
            (
                a,
                gap.length,
                Body::Strip(p, spring),
                Effort::Force(spring.force(gap.length)),
                None,
            )
        }
        (
            SpringKind::Torsion(spring),
            SpringMount::Pivot {
                legs,
                wind_at_zero,
                guide,
            },
        ) => {
            let joint = bindings.pivot(site)?;
            let q = solved
                .coords
                .get(joint)
                .and_then(|row| row.first())
                .copied()
                .or_else(|| design.mech_joints.get(joint).and_then(|j| j.at))
                .ok_or_else(|| fail("signed pivot coordinate is unavailable".into(), "E0831"))?;
            let p = spring
                .at_pivot(wind_at_zero, q)
                .map_err(|e| fail(e.to_string(), e.code()))?;
            let stress =
                wire_limits(p.preload, p.strength).map_err(|e| fail(e.to_string(), e.code()))?;
            let [leg_a, leg_b] = legs;
            let [Some(la), Some(lb)] = [
                bindings.world_frame(solved, leg_a, members.a),
                bindings.world_frame(solved, leg_b, members.b),
            ] else {
                return Err(fail("torsion leg slot frame is unplaced".into(), "E0831"));
            };
            let guide_frame = guide
                .zip(members.guide)
                .and_then(|(g, m)| bindings.world_frame(solved, g.frame, m));
            if guide.is_some() && guide_frame.is_none() {
                return Err(fail("torsion guide frame is unplaced".into(), "E0831"));
            }
            let frame = p
                .frame_for_leg_a(a, la.trans)
                .map_err(|e| fail(e.to_string(), e.code()))?;
            (
                frame,
                p.wind(),
                Body::Torsion {
                    pose: Box::new(p),
                    legs: [la, lb],
                    guide_frame,
                    slot_members: Box::new(bindings.torsion_slot_members(members)),
                },
                Effort::Torque(p.torque()),
                Some(stress),
            )
        }
        (SpringKind::Ring(ring), SpringMount::Gland(gland)) => {
            if !gap.is_aligned() {
                return Err(fail(
                    "O-ring gland floor and lid are misaligned".into(),
                    "E0832",
                ));
            }
            let proof = gland
                .proof(ring, gap.length)
                .map_err(|e| fail(e.to_string(), e.code()))?;
            (
                a,
                gap.length,
                Body::Ring {
                    ring,
                    proof,
                    measured: None,
                },
                Effort::GeometryOnly,
                None,
            )
        }
        _ => {
            return Err(fail(
                "spring specification and its mount are incompatible".into(),
                "E0831",
            ))
        }
    };
    let local_wrenches = wrenches(frames, &body, length, effort);
    Ok(Some(GeneralPose {
        site: id,
        members,
        frames,
        frame,
        length,
        effort,
        local_wrenches,
        stress,
        body,
    }))
}

fn wrenches([a, b]: [Transform; 2], body: &Body, length: f64, effort: Effort) -> [LocalWrench; 2] {
    let zero = LocalWrench {
        force: [0.0; 3],
        moment: [0.0; 3],
    };
    match effort {
        Effort::Force(force) => {
            if let Body::Leaf(p) = body {
                let point = a.apply([p.leaf.length, 0.0, length]);
                let arm = b.inverse().apply(point);
                let on_pad = b.inverse().apply_dir(a.z_axis().map(|z| force * z));
                return [
                    LocalWrench {
                        force: [0.0, 0.0, -force],
                        moment: [0.0, force * p.leaf.length, 0.0],
                    },
                    LocalWrench {
                        force: on_pad,
                        moment: std::array::from_fn(|i| {
                            arm[(i + 1) % 3] * on_pad[(i + 2) % 3]
                                - arm[(i + 2) % 3] * on_pad[(i + 1) % 3]
                        }),
                    },
                ];
            }
            let f = if matches!(body, Body::Extension(_)) {
                -force
            } else {
                force
            };
            let [x, y, _] = a.inverse().apply(b.trans);
            [
                LocalWrench {
                    force: [0.0, 0.0, -f],
                    moment: [-f * y, f * x, 0.0],
                },
                LocalWrench {
                    force: b.inverse().apply_dir(a.z_axis().map(|x| f * x)),
                    ..zero
                },
            ]
        }
        Effort::Torque(torque) => [
            LocalWrench {
                moment: [0.0, 0.0, torque],
                ..zero
            },
            LocalWrench {
                moment: b.inverse().apply_dir(a.z_axis().map(|x| -torque * x)),
                ..zero
            },
        ],
        Effort::GeometryOnly => [zero; 2],
    }
}

fn wire_limits(preload: Limit, strength: [Limit; 3]) -> Result<(f64, f64), wire_ends::Error> {
    for limit in std::iter::once(preload).chain(strength) {
        if !limit.passes() {
            return Err(wire_ends::Error::Domain(limit));
        }
    }
    Ok(strength
        .into_iter()
        .max_by(|a, b| (a.value / a.bound).total_cmp(&(b.value / b.bound)))
        .map_or((0.0, 0.0), |l| (l.value, l.bound)))
}

pub(crate) fn seat_offsets(
    design: &Design,
    p: &GeneralPose,
    handles: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Result<[f64; 2], Diagnostic> {
    if let Body::Extension(pose) = p.body {
        let pins = extension_pins(design, p, pose, handles, backend)?;
        return Ok(std::array::from_fn(|i| {
            dot(
                sub(pins[i].bearing.trans, p.frames[i].trans),
                p.frames[i].z_axis(),
            )
        }));
    }
    if let Body::Leaf(leaf) = p.body {
        let [_, pad] = member_pair(design, p.site, p.members, handles)?;
        return Ok([0.0, leaf.pad_offset(design, p, pad, backend)?]);
    }
    if let Body::PrintedCoil(coil) = p.body {
        let seats = member_pair(design, p.site, p.members, handles)?;
        return coil.offsets(design, p, seats, backend);
    }
    let Body::Strip(pose, _) = p.body else {
        return Ok([0.0; 2]);
    };
    let [a, b] = member_pair(design, p.site, p.members, handles)?;
    let [ca, cb] = pose.contacts();
    let top = p.frame.compose(&Transform::translation(0.0, 0.0, p.length));
    let offset =
        |err: crate::spring::strip::StripError| p.diagnostic(design, err.to_string(), err.code());
    Ok([
        ca.finished_offset(backend, a, &p.frame).map_err(offset)?,
        cb.finished_offset(backend, b, &top).map_err(offset)?,
    ])
}

pub(crate) fn finish(
    design: &Design,
    p: &mut GeneralPose,
    offsets: [f64; 2],
    handles: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Result<(), Diagnostic> {
    let [a, b] = p.frames;
    match p.body {
        Body::Flexure { hinge, up, load } => {
            let Some(load) = load else {
                return Err(p.diagnostic(
                    design,
                    "living-hinge reactions lack a bounded planar load path",
                    "W0833",
                ));
            };
            p.stress = Some(
                hinge
                    .limits(p.length, up, load, load)
                    .map_err(|(code, why)| p.diagnostic(design, why, code))?,
            );
        }
        Body::Leaf(leaf) => {
            let [_, pad] = member_pair(design, p.site, p.members, handles)?;
            let offset = leaf.pad_offset(design, p, pad, backend)?;
            p.length += offset;
            p.frames[1] = b.compose(&Transform::translation(0.0, 0.0, offset));
            p.stress = Some(
                leaf.check(p.length)
                    .map_err(|(code, why)| p.diagnostic(design, why, code))?,
            );
            p.effort = leaf.effort(p.length);
        }
        Body::PrintedCoil(coil) => {
            let [lo, hi] = offsets;
            p.length += hi - lo;
            p.frame = a.compose(&Transform::translation(0.0, 0.0, lo));
            p.frames = [p.frame, b.compose(&Transform::translation(0.0, 0.0, hi))];
            p.stress = Some(
                coil.coil
                    .limits(coil.fdm, p.length)
                    .map_err(|(code, why)| p.diagnostic(design, why, code))?,
            );
            p.effort = Effort::Force(coil.coil.force(p.length));
        }
        Body::Strip(_, spec) => {
            let [lo, hi] = offsets;
            p.length += hi - lo;
            p.frame = a.compose(&Transform::translation(0.0, 0.0, lo));
            p.frames = [p.frame, b.compose(&Transform::translation(0.0, 0.0, hi))];
            let failure =
                |e: crate::spring::strip::StripError| p.diagnostic(design, e.to_string(), e.code());
            let proof = spec
                .prove([p.length; 2], LengthUse::Operating)
                .map_err(failure)?;
            proof.check().map_err(failure)?;
            let pose = spec.pose(p.length).map_err(failure)?;
            p.effort = Effort::Force(proof.force[0]);
            p.stress = Some((
                proof.stress_limit - proof.stress_margin(),
                proof.stress_limit,
            ));
            p.body = Body::Strip(pose, spec);
        }
        Body::Ring { ring, .. } => {
            let Some(SpringMount::Gland(gland)) =
                design.spring_sites.get(p.site.0).map(|s| s.mount)
            else {
                return Err(p.diagnostic(design, "O-ring gland binding is missing", "E0831"));
            };
            let handles = member_pair(design, p.site, p.members, handles)?;
            let failure =
                |e: crate::spring::seal::SealError| p.diagnostic(design, e.to_string(), e.code());
            let measured = gland.measure(backend, p.frames, handles).map_err(failure)?;
            let proof = measured.proof(ring).map_err(failure)?;
            if let Some(e) = proof.violations().next() {
                return Err(failure(e));
            }
            p.frame = measured.frame();
            p.length = measured.height();
            p.body = Body::Ring {
                ring,
                proof,
                measured: Some(measured),
            };
        }
        Body::Extension(pose) => {
            let [lo, hi] = offsets;
            p.frames = [
                a.compose(&Transform::translation(0.0, 0.0, lo)),
                b.compose(&Transform::translation(0.0, 0.0, hi)),
            ];
            p.frame = p.frames[0];
            p.length = Extension::pin_gap(p.frames[0], p.frames[1])
                .map_err(|e| p.diagnostic(design, e.to_string(), e.code()))?
                .length;
            let posed = pose
                .spec()
                .at(p.length)
                .map_err(|e| p.diagnostic(design, e.to_string(), e.code()))?;
            p.stress = Some(
                wire_limits(posed.preload, posed.strength)
                    .map_err(|e| p.diagnostic(design, e.to_string(), e.code()))?,
            );
            p.effort = Effort::Force(posed.force());
            p.body = Body::Extension(posed);
        }
        Body::Torsion { ref pose, legs, .. } => {
            let Some(site) = design.spring_sites.get(p.site.0) else {
                return Err(p.diagnostic(design, "torsion application is missing", "E0831"));
            };
            let SpringEnd::Located(axle) = site.a;
            let [seat, _] = member_pair(design, p.site, p.members, handles)?;
            let unmeasured =
                |e: crate::geom::GeometryError| p.diagnostic(design, e.message, "W0831");
            let diameter =
                crate::mechanism::locator_diameter(design, axle.interface).ok_or_else(|| {
                    p.diagnostic(design, "torsion axle needs a cylindrical locator", "E0831")
                })?;
            let local = place(backend, seat, &a.inverse()).map_err(unmeasured)?;
            let spans = backend
                .cylindrical_spans(local, diameter / 2.0, false)
                .map_err(unmeasured)?;
            let Some(span) = spans
                .into_iter()
                .filter(|s| s.axis[0].hypot(s.axis[1]) <= 1e-8)
                .max_by(|a, b| (a.axial[1] - a.axial[0]).total_cmp(&(b.axial[1] - b.axial[0])))
            else {
                return Err(p.diagnostic(design, "no finished coaxial torsion axle", "E0837"));
            };
            let axle = Transform {
                trans: a.apply(span.origin),
                ..a
            };
            p.frame = pose
                .frame_for_leg_a(axle, legs[0].trans)
                .map_err(|e| p.diagnostic(design, e.to_string(), e.code()))?;
        }
    }
    p.local_wrenches = wrenches(p.frames, &p.body, p.length, p.effort);
    Ok(())
}

fn check_limits(
    limits: impl IntoIterator<Item = Limit>,
    fail: impl Fn(String, &'static str) -> Diagnostic,
) -> Result<(), Diagnostic> {
    for limit in limits {
        if !limit.passes() {
            return Err(fail(limit.to_string(), limit.code));
        }
    }
    Ok(())
}

pub(crate) struct Pin {
    pub frame: Transform,
    pub radius: f64,
    pub span: [f64; 2],
    pub bearing: Transform,
}

fn pin(
    design: &Design,
    p: &GeneralPose,
    seat: Handle,
    index: usize,
    hook: wire_ends::Hook,
    backend: &mut impl GeometryBackend,
) -> Result<Pin, Diagnostic> {
    let fail = |why, code| p.diagnostic(design, format!("pin {}: {why}", index + 1), code);
    let Some(site) = design.spring_sites.get(p.site.0) else {
        return Err(fail("missing site".into(), "E0831"));
    };
    let SpringEnd::Located(a) = site.a;
    let [interface_a, interface_b] = [a.interface, site.b.interface];
    let (interface, marking) = if index == 0 {
        (interface_a, p.frames[0])
    } else {
        (interface_b, p.frames[1])
    };
    let r = crate::mechanism::locator_diameter(design, interface).ok_or_else(|| {
        fail(
            "use a cylindrical bearing-point locator with the pin diameter".into(),
            "E0831",
        )
    })? / 2.0;
    let axis = marking.apply_dir([0.0, 1.0, 0.0]);
    let pull = p.frame.apply_dir(hook.pull);
    let frame = Transform {
        rot: [
            [marking.rot[0][0], -marking.rot[0][2], axis[0]],
            [marking.rot[1][0], -marking.rot[1][2], axis[1]],
            [marking.rot[2][0], -marking.rot[2][2], axis[2]],
        ],
        trans: add(marking.trans, scale(pull, r)),
    };
    let local = place(backend, seat, &frame.inverse()).map_err(|e| fail(e.message, "W0831"))?;
    let spans = backend
        .cylindrical_spans(local, r, false)
        .map_err(|e| fail(e.message, "W0831"))?;
    let span = spans
        .into_iter()
        .find(|s| s.axial[0] <= 0.0 && s.axial[1] >= 0.0)
        .ok_or_else(|| {
            fail(
                "no finished continuous cylindrical pin crosses the hook plane".into(),
                "E0838",
            )
        })?;
    // Restrict pin fit to parallel cylinders. An eccentric bearing point can
    // be re-seated in the same authored clocking as long as it lies in tolerance.
    if span.axis[0].hypot(span.axis[1]) > 1e-8 {
        return Err(fail(
            "finished pin is tilted relative to the hook plane".into(),
            "W0831",
        ));
    }
    let center = frame.apply(span.origin);
    let bearing = Transform {
        trans: add(center, scale(pull, -span.radius)),
        ..marking
    };
    if norm(sub(marking.trans, bearing.trans)) > SEAT_LINEAR_TOLERANCE {
        return Err(fail(
            "finished pin bearing lies outside the locator tolerance".into(),
            "E0838",
        ));
    }
    Ok(Pin {
        frame: Transform {
            trans: center,
            ..frame
        },
        radius: span.radius,
        span: span.axial,
        bearing,
    })
}

pub(crate) fn extension_pins(
    design: &Design,
    p: &GeneralPose,
    pose: ExtensionPose,
    handles: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Result<[Pin; 2], Diagnostic> {
    let [a, b] = member_pair(design, p.site, p.members, handles)?;
    let [ha, hb] = pose.hooks();
    Ok([
        pin(design, p, a, 0, ha, backend)?,
        pin(design, p, b, 1, hb, backend)?,
    ])
}

pub(crate) fn pin_keepers(
    hardware: &[Option<Handle>],
    pin: &Pin,
    hook: wire_ends::Hook,
    backend: &mut impl GeometryBackend,
) -> crate::geom::GeometryResult<[Option<usize>; 2]> {
    // A solid disk wider than the full eye blocks axial escape. Measure full
    // backing through a thin slice just beyond each measured shoulder.
    let thickness = 0.01;
    let radius = hook.eye_inner_d / 2.0 + 2.0 * hook.max_wire_radius + pin.radius;
    let disk = backend.cylinder(2.0 * radius, thickness)?;
    let nominal = std::f64::consts::PI * radius * radius * thickness;
    let mut keepers = [None; 2];
    for ((keeper, end), sign) in keepers.iter_mut().zip(pin.span).zip([-1.0, 1.0]) {
        let start = if sign < 0.0 {
            end - 2.0 * thickness
        } else {
            end + thickness
        };
        let probe = place(
            backend,
            disk,
            &pin.frame.compose(&Transform::translation(0.0, 0.0, start)),
        )?;
        for (i, body) in hardware.iter().enumerate() {
            let Some(body) = *body else {
                continue;
            };
            if backend.common_volume(probe, body)? >= nominal * (1.0 - 1e-6) {
                *keeper = Some(i);
                break;
            }
        }
    }
    Ok(keepers)
}

fn extension_capture(
    design: &Design,
    p: &GeneralPose,
    pose: ExtensionPose,
    body: Handle,
    handles: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Result<(), Diagnostic> {
    let fail = |why, code| p.diagnostic(design, why, code);
    let seats = member_pair(design, p.site, p.members, handles)?;
    for (((pin, hook), frame), seat) in extension_pins(design, p, pose, handles, backend)?
        .iter()
        .zip(pose.hooks())
        .zip(p.frames)
        .zip(seats)
    {
        let keepers =
            pin_keepers(handles, pin, hook, backend).map_err(|e| fail(e.message, "W0831"))?;
        let stock = pose.spec().stock();
        // The chord between the seated arc ends, less the minimum wire,
        // upper bounds the opening of the round planar hook.
        let throat = (norm(sub(hook.mouth[0], hook.mouth[1])) - stock.diameter_min
            + 2.0 * SEAT_LINEAR_TOLERANCE)
            .max(0.0);
        let measure = |e: crate::geom::GeometryError| fail(e.message, "W0831");
        let probe = backend
            .sphere(2.0 * SEAT_LINEAR_TOLERANCE)
            .map_err(measure)?;
        let [x, y, z] = pin.bearing.trans;
        let probe = backend.translate(probe, x, y, z).map_err(measure)?;
        let nub = backend.intersect(probe, seat).map_err(measure)?;
        let gap = backend.distance(body, nub).map_err(measure)?;
        let limits = hook
            .capture(wire_ends::PinFit {
                diameter: [2.0 * pin.radius; 2],
                span: pin.span,
                axial_retention: keepers.map(|k| k.is_some()),
                throat_max: throat,
                bearing_gap: norm(sub(pin.bearing.trans, frame.trans)).max(gap),
            })
            .map_err(|e| fail(e.to_string(), e.code()))?;
        check_limits(limits, fail)?;
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn torsion_capture(
    design: &Design,
    p: &GeneralPose,
    pose: TorsionPose,
    slots: [Transform; 2],
    guide_frame: Option<Transform>,
    body: Handle,
    handles: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Result<(), Diagnostic> {
    let fail = |why, code| p.diagnostic(design, why, code);
    let Some(site) = design.spring_sites.get(p.site.0) else {
        return Err(fail("torsion application is missing".into(), "E0831"));
    };
    let SpringEnd::Located(axle) = site.a;
    let [a, _] = member_pair(design, p.site, p.members, handles)?;
    let guide_fit = |backend: &mut _, claim, frame: Transform, body, kind, play| {
        finished_guide(design, backend, p, claim, frame, body, kind, play, 1e-6)
    };
    let (fit, room) = guide_fit(
        backend,
        axle.interface,
        p.frames[0],
        a,
        GuideKind::Rod,
        None,
    )?;
    check_limits(
        pose.mandrel(pose, fit, room)
            .map_err(|e| fail(e.to_string(), e.code()))?,
        fail,
    )?;
    if let Some((guide, frame)) = site.mount.guide().zip(guide_frame) {
        let body = p
            .members
            .guide
            .and_then(|m| handles.get(m).copied().flatten())
            .ok_or_else(|| fail("finished torsion guide is unavailable".into(), "W0831"))?;
        let (fit, _) = guide_fit(
            backend,
            guide.frame.interface,
            frame,
            body,
            guide.kind,
            Some(guide.max_play),
        )?;
        check_limits(
            pose.guide(pose, guide.kind, fit)
                .map_err(|e| fail(e.to_string(), e.code()))?,
            fail,
        )?;
    }
    for ((leg, frame), seat) in pose
        .legs()
        .into_iter()
        .zip(slots)
        .zip(p.torsion_slot_bodies(design, handles, backend)?)
    {
        let limits = slot_fit(backend, p, leg, frame, [body, seat])
            .map_err(|(code, message)| fail(message, code))?;
        check_limits(
            leg.capture(limits)
                .map_err(|e| fail(e.to_string(), e.code()))?,
            fail,
        )?;
    }
    Ok(())
}

#[allow(clippy::too_many_arguments)]
fn finished_guide(
    design: &Design,
    backend: &mut impl GeometryBackend,
    p: &GeneralPose,
    claim: usize,
    frame: Transform,
    body: Handle,
    kind: GuideKind,
    max_play: Option<f64>,
    running: f64,
) -> Result<(wire_ends::GuideFit, f64), Diagnostic> {
    let fail = |why, code| p.diagnostic(design, why, code);
    let r = crate::mechanism::locator_diameter(design, claim).ok_or_else(|| {
        fail(
            "torsion axle and guide need cylindrical locators".into(),
            "E0831",
        )
    })? / 2.0;
    let local = place(backend, body, &frame.inverse()).map_err(|e| fail(e.message, "W0831"))?;
    let spans = backend
        .cylindrical_spans(local, r, kind == GuideKind::Bore)
        .map_err(|e| fail(e.message, "W0831"))?;
    let into_coil = p.frame.inverse().compose(&frame);
    let Some((radius, covered_span, drift)) = spans
        .into_iter()
        .filter_map(|s| {
            let axis = into_coil.apply_dir(s.axis);
            if axis[0].hypot(axis[1]) > 1e-8 || s.axis[2].abs() < 0.999 {
                return None;
            }
            let [lo, hi] = s
                .axial
                .map(|z| into_coil.apply(add(s.origin, scale(s.axis, z / s.axis[2]))));
            let span = [lo[2].min(hi[2]), lo[2].max(hi[2])];
            let drift = lo[0].hypot(lo[1]).max(hi[0].hypot(hi[1]));
            Some((s.radius, span, drift))
        })
        .max_by(|a, b| (a.1[1] - a.1[0]).total_cmp(&(b.1[1] - b.1[0])))
    else {
        return Err(fail(
            "no finished coaxial cylinder covers the torsion coil".into(),
            "E0837",
        ));
    };
    Ok((
        wire_ends::GuideFit {
            radius: [radius; 2],
            drift,
            covered_span,
            running_clearance: running,
            max_play,
        },
        covered_span[1] - covered_span[0],
    ))
}

impl GeneralPose {
    pub(crate) fn torsion_slot_bodies<B: GeometryBackend>(
        &self,
        design: &Design,
        members: &[Option<Handle>],
        backend: &mut B,
    ) -> Result<[Handle; 2], Diagnostic> {
        let Body::Torsion {
            ref slot_members, ..
        } = self.body
        else {
            return Err(self.diagnostic(design, "torsion application is missing", "E0831"));
        };
        let collect = |side: &[usize], backend: &mut B| {
            let shells = side
                .iter()
                .map(|&m| members.get(m).copied().flatten())
                .collect::<Option<Vec<_>>>()
                .ok_or_else(|| {
                    self.diagnostic(
                        design,
                        "finished torsion slot member is unavailable",
                        "W0831",
                    )
                })?;
            match shells.as_slice() {
                [only] => Ok(*only),
                _ => backend
                    .compound(&shells)
                    .map_err(|e| self.diagnostic(design, e.message, "W0831")),
            }
        };
        let [a, b] = slot_members.as_ref();
        Ok([collect(a, backend)?, collect(b, backend)?])
    }

    pub(crate) fn torsion_guide_range(
        &self,
        design: &Design,
        members: &[Option<Handle>],
        span: &wire_ends::TorsionSpan,
        backend: &mut impl GeometryBackend,
    ) -> Result<(), Diagnostic> {
        let Body::Torsion { guide_frame, .. } = self.body else {
            return Err(self.diagnostic(design, "torsion application is missing", "E0831"));
        };
        let [lo, hi] = span.ends;
        let fail = |why, code| self.diagnostic(design, why, code);
        let Some(site) = design.spring_sites.get(self.site.0) else {
            return Err(fail("torsion application is missing".into(), "E0831"));
        };
        let SpringEnd::Located(axle) = site.a;
        let [seat, _] = member_pair(design, self.site, self.members, members)?;
        let (mut fit, room) = finished_guide(
            design,
            backend,
            self,
            axle.interface,
            self.frames[0],
            seat,
            GuideKind::Rod,
            None,
            1e-6,
        )?;
        // The modeled lower coil plane moves with the lead as A remains at
        // fixed height. Use the smallest available span at either endpoint.
        let Body::Torsion { ref pose, .. } = self.body else {
            return Err(fail("torsion application is missing".into(), "E0831"));
        };
        fit.covered_span = span.guide_span(**pose, fit.covered_span);
        check_limits(
            hi.mandrel(lo, fit, room)
                .map_err(|e| fail(e.to_string(), e.code()))?,
            fail,
        )?;
        if let Some((guide, frame)) = site.mount.guide().zip(guide_frame) {
            let body = self
                .members
                .guide
                .and_then(|m| members.get(m).copied().flatten())
                .ok_or_else(|| fail("finished torsion guide is unavailable".into(), "W0831"))?;
            let (mut fit, _) = finished_guide(
                design,
                backend,
                self,
                guide.frame.interface,
                frame,
                body,
                guide.kind,
                Some(guide.max_play),
                1e-6,
            )?;
            fit.covered_span = span.guide_span(**pose, fit.covered_span);
            check_limits(
                hi.guide(lo, guide.kind, fit)
                    .map_err(|e| fail(e.to_string(), e.code()))?,
                fail,
            )?;
        }
        Ok(())
    }

    pub(crate) fn torsion_slots_clear(
        &self,
        span: &wire_ends::TorsionSpan,
        axis: Transform,
        seats: [Handle; 2],
        backend: &mut impl GeometryBackend,
    ) -> bool {
        let Body::Torsion { legs, .. } = self.body else {
            return false;
        };
        let [lo, _] = span.ends;
        legs.into_iter()
            .zip(seats)
            .zip(span.mid.legs())
            .enumerate()
            .all(|(end, ((marker, seat), leg))| {
                let spin = end as f64;
                let turn =
                    crate::mechanism::rot_z_transform(-spin * (span.mid.wind() - self.length));
                let relative = marker.inverse().compose(&axis).compose(&turn);
                if norm(sub(relative.z_axis(), [0., 0., 1.])) > 1e-8 {
                    return false;
                }
                let Some(tip) = span.leg_box(end, [1.0; 2], spin, relative) else {
                    return false;
                };
                let Some(reach) = span.bearing_reach(end, relative, spin) else {
                    return false;
                };
                let [yl, yh] = [tip.min[1], tip.max[1]].map(|y| y - relative.trans[1]);
                let radial = lo.spec().outer_d() / 2.0
                    + lo.spec().leg_lengths().into_iter().fold(0.0, f64::max);
                let load = if end == 0 { [-yh, -yl] } else { [yl, yh] };
                let wall = if load[0] > 0.25 * radial {
                    1
                } else if load[1] < -0.25 * radial {
                    0
                } else {
                    return false;
                };
                let Ok(slot) = LegSlot::measure(backend, seat, marker, 2.0 * leg.max_wire_radius)
                else {
                    return false;
                };
                let [[left, right], _] = slot.walls;
                let gap = if wall == 1 {
                    right - tip.min[0]
                } else {
                    tip.max[0] - left
                };
                gap - reach <= SEAT_LINEAR_TOLERANCE
                    && slot.witness(backend, seat, tip, leg, wall, reach).is_ok()
            })
    }
}

const LEG_CLEAR_CHUNKS: usize = 8;

/// A concentric annulus bounds all helix clockings. The two leads need their
/// own bounds, in the stationary frame of each obstacle. Only the small
/// boxes that meet the obstacle's kernel box require an intersection test.
pub(crate) fn torsion_clear(
    backend: &mut impl GeometryBackend,
    span: &wire_ends::TorsionSpan,
    axis: Transform,
    spin: f64,
    motion: [f64; 2],
    obstacle: Handle,
) -> crate::geom::GeometryResult<bool> {
    let [turn, slide] = motion;
    let (radial, [low, high]) = span.coil();
    let axial = [low + slide.min(0.0), high + slide.max(0.0)];
    let tube = super::Envelope {
        inner_radius: radial[0],
        outer_radius: radial[1],
        length: axial[1] - axial[0],
    }
    .build(
        backend,
        &axis.compose(&Transform::translation(0.0, 0.0, axial[0])),
    )?;
    if !clear_of(backend, tube, obstacle)? {
        return Ok(false);
    }
    let turn = crate::mechanism::rot_z_transform(turn);
    for end in 0..2 {
        let phase = span.root_phase(end);
        let frame = axis
            .compose(&turn)
            .compose(&crate::mechanism::rot_z_transform(phase));
        let local = place(backend, obstacle, &frame.inverse())?;
        let obstacle_box = backend.measure_bbox_tight(local)?;
        let relative = crate::mechanism::rot_z_transform(-phase);
        for i in 0..LEG_CLEAR_CHUNKS {
            let u = [i, i + 1].map(|n| n as f64 / LEG_CLEAR_CHUNKS as f64);
            let Some(mut bounds) = span.leg_box(end, u, spin, relative) else {
                return Err(crate::geom::GeometryError::new(
                    "could not enclose torsion leg",
                ));
            };
            bounds.min[2] += slide.min(0.0);
            bounds.max[2] += slide.max(0.0);
            if (0..3)
                .any(|j| bounds.max[j] < obstacle_box.min[j] || bounds.min[j] > obstacle_box.max[j])
            {
                continue;
            }
            let probe = box_at(backend, bounds, Transform::IDENTITY)?;
            if !clear_of(backend, probe, local)? {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

fn clear_of(
    backend: &mut impl GeometryBackend,
    a: Handle,
    b: Handle,
) -> crate::geom::GeometryResult<bool> {
    // There are at most two series of leg boxes and one body annulus.
    // Allocate the overlap allowance across them for their complete union.
    let allowance =
        crate::assembly_collision::SPRING_OVERLAP_EPS / (2 * LEG_CLEAR_CHUNKS + 1) as f64;
    Ok((0.0..=allowance).contains(&backend.common_volume(a, b)?))
}

/// A finished rectangular slot. The locator fixes the four witness planes
/// while the leg can move within the slot and along its open end.
struct LegSlot {
    frame: Transform,
    walls: [[f64; 2]; 2],
}

impl LegSlot {
    fn measure(
        backend: &mut impl GeometryBackend,
        seat: Handle,
        frame: Transform,
        wire: f64,
    ) -> Result<Self, (&'static str, String)> {
        let [x, y, z] = frame.trans;
        let rays = [[-1., 0., 0.], [1., 0., 0.], [0., 0., -1.], [0., 0., 1.]].map(|dir| {
            let [dx, dy, dz] = frame.apply_dir(dir);
            [x, y, z, dx, dy, dz]
        });
        let hits = backend.ray_hits(seat, &rays).map_err(slot_unknown)?;
        let distances = hits
            .iter()
            .map(|ts| {
                ts.iter()
                    .copied()
                    .filter(|t| *t > 1e-7 && *t <= 8.0 * wire)
                    .min_by(f64::total_cmp)
            })
            .collect::<Option<Vec<_>>>();
        let Some([x0, x1, z0, z1]) = distances.and_then(|ds| <[f64; 4]>::try_from(ds).ok()) else {
            return Err(slot_escape(
                "torsion slot lacks a finished retaining or bearing wall",
            ));
        };
        Ok(Self {
            frame,
            walls: [[-x0, x1], [-z0, z1]],
        })
    }

    fn witness(
        &self,
        backend: &mut impl GeometryBackend,
        seat: Handle,
        tip: BBox,
        leg: wire_ends::Leg,
        loaded: usize,
        reach: f64,
    ) -> Result<Handle, (&'static str, String)> {
        let [[x0, x1], [z0, z1]] = self.walls;
        let [xl, yl, zl] = tip.min;
        let [xh, yh, zh] = tip.max;
        let r = leg.max_wire_radius;
        let cap = wire_ends::SlotFit {
            radial: [x0 - xl, x1 - xh],
            axial: [z0 - zl, z1 - zh],
            engagement: leg.min_wire_d / 4.0,
            throat_max: 0.0,
            bearing_gap: 0.0,
        };
        for limit in leg.capture(cap).map_err(|e| (e.code(), e.to_string()))? {
            if !limit.passes() {
                return Err(("E0847", limit.to_string()));
            }
        }
        let wall = 0.015;
        let along = leg.min_wire_d / 8.0;
        let across = leg.min_wire_d / 12.0;
        // A terminal disk's extremum along X can shift slightly along Y/Z
        // when its tangent tilts. Enlarge the loaded wall witness accordingly.
        let margin = (r * r - reach.max(0.0).powi(2)).max(0.0).sqrt();
        let width = across.max(margin);
        let y0 = yl - along.max(margin);
        let y1 = yh + along.max(margin);
        let witnesses = [
            BBox {
                min: [x0 - wall, y0, zl - width],
                max: [x0, y1, zh + width],
            },
            BBox {
                min: [x1, y0, zl - width],
                max: [x1 + wall, y1, zh + width],
            },
            BBox {
                min: [xl - across, yl - along, z0 - wall],
                max: [xh + across, yh + along, z0],
            },
            BBox {
                min: [xl - across, yl - along, z1],
                max: [xh + across, yh + along, z1 + wall],
            },
        ];
        let mut bearing = None;
        for (i, bounds) in witnesses.into_iter().enumerate() {
            let [dx, dy, dz] = sub(bounds.max, bounds.min);
            let probe = box_at(backend, bounds, self.frame).map_err(slot_unknown)?;
            let volume = backend.common_volume(probe, seat).map_err(slot_unknown)?;
            if !volume.is_finite() || volume < dx * dy * dz * (1.0 - 1e-7) {
                return Err(slot_escape(
                    "torsion slot has an interrupted retaining or bearing wall",
                ));
            }
            if i == loaded {
                bearing = Some(probe);
            }
        }
        bearing.ok_or(("W0831", "loaded leg wall could not be measured".into()))
    }
}

fn slot_unknown(e: crate::geom::GeometryError) -> (&'static str, String) {
    ("W0831", e.message)
}

fn slot_escape(message: &str) -> (&'static str, String) {
    ("E0847", message.to_owned())
}

fn box_at(
    backend: &mut impl GeometryBackend,
    bounds: BBox,
    frame: Transform,
) -> crate::geom::GeometryResult<Handle> {
    let [x, y, z] = sub(bounds.max, bounds.min);
    let [dx, dy, dz] = bounds.min;
    let body = backend.box3(x, y, z)?;
    place(
        backend,
        body,
        &frame.compose(&Transform::translation(dx, dy, dz)),
    )
}

fn slot_fit(
    backend: &mut impl GeometryBackend,
    p: &GeneralPose,
    leg: wire_ends::Leg,
    marker: Transform,
    [body, seat]: [Handle; 2],
) -> Result<wire_ends::SlotFit, (&'static str, String)> {
    let axis = p.frame.apply_dir(leg.axis);
    let transverse = marker.apply_dir([1.0, 0.0, 0.0]);
    let load = p.frame.apply_dir(leg.load_dir);
    let projection = dot(load, transverse);
    if norm(sub(marker.z_axis(), axis)) > crate::spring::SEAT_ANGLE_TOLERANCE
        || projection.abs() < 0.25
    {
        return Err(slot_escape(
            "leg slot needs axial +Z and transverse walls that oppose its tangential load",
        ));
    }
    let slot = LegSlot::measure(backend, seat, marker, 2.0 * leg.max_wire_radius)?;
    let [x, y, z] = marker.inverse().apply(p.frame.apply(leg.tip));
    let probe = slot.witness(
        backend,
        seat,
        BBox {
            min: [x, y, z],
            max: [x, y, z],
        },
        leg,
        usize::from(projection > 0.0),
        leg.max_wire_radius,
    )?;
    let [[x0, x1], [z0, z1]] = slot.walls;
    Ok(wire_ends::SlotFit {
        radial: [x0 - x, x1 - x],
        axial: [z0 - z, z1 - z],
        engagement: leg.min_wire_d / 4.0,
        throat_max: 0.0,
        bearing_gap: backend.distance(body, probe).map_err(slot_unknown)?,
    })
}

pub(crate) fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] + b[i])
}

pub(crate) fn sub(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}

pub(crate) fn scale(a: [f64; 3], factor: f64) -> [f64; 3] {
    a.map(|v| v * factor)
}

pub(crate) fn norm(a: [f64; 3]) -> f64 {
    dot(a, a).sqrt()
}

pub(crate) fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}

/// Only reject axial tolerances statically when all possible finished
/// bearing distances are inadmissible. The kernel checks the actual pose.
pub(crate) fn static_limits(
    design: &Design,
    kind: SpringKind,
    pose: Option<&GeneralPose>,
) -> Result<(), Diagnostic> {
    let Some(p) = pose else {
        return Ok(());
    };
    let span = 2.0 * SEAT_LINEAR_TOLERANCE;
    let [lo, hi] = [p.length - span, p.length + span];
    let failure = |why, code| p.diagnostic(design, why, code);
    match kind {
        SpringKind::Leaf(_) => {
            if let Body::Leaf(leaf) = p.body {
                if lo >= leaf.leaf.nose {
                    leaf.check(lo).map_err(|(code, why)| failure(why, code))?;
                } else if hi < leaf.leaf.nose {
                    leaf.check(hi).map_err(|(code, why)| failure(why, code))?;
                }
            }
        }
        SpringKind::PrintedCoil(coil) => {
            if let Body::PrintedCoil(mount) = p.body {
                if lo >= coil.free {
                    coil.limits(mount.fdm, lo)
                        .map_err(|(code, why)| failure(why, code))?;
                } else if hi < coil.free {
                    coil.limits(mount.fdm, hi)
                        .map_err(|(code, why)| failure(why, code))?;
                }
            }
        }
        SpringKind::Strip(s) if hi < s.min_length() || lo >= s.free_length() => {
            let nearest = if hi < s.min_length() { hi } else { lo };
            s.prove([nearest; 2], LengthUse::Operating)
                .map_err(|e| failure(e.to_string(), e.code()))?;
        }
        SpringKind::Strip(s) => {
            // Stress can have interior extrema. The two endpoints alone
            // cannot prove that all tolerated finished lengths fail.
            if let Ok(proof) = s.prove([lo, hi], LengthUse::Operating) {
                if proof.stresses.iter().any(|r| {
                    let [min, max] = [r.min.stress, r.max.stress];
                    min > proof.stress_limit || max < -proof.stress_limit
                }) {
                    proof
                        .check()
                        .map_err(|e| failure(e.to_string(), e.code()))?;
                }
            }
        }
        SpringKind::Extension(s) => {
            let high = s.at(hi).map_err(|e| failure(e.to_string(), e.code()));
            if hi < s.free_length() + SEAT_LINEAR_TOLERANCE {
                let p = high?;
                check_limits([p.preload], failure)?;
            } else if lo >= s.free_length() {
                let p = s.at(lo).map_err(|e| failure(e.to_string(), e.code()))?;
                check_limits(p.strength, failure)?;
            }
        }
        _ => {}
    }
    Ok(())
}
