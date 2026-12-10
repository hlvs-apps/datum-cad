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
        running_clearance: [f64; 2],
        slot_members: Box<[Vec<usize>; 2]>,
    },
    Strip(StripPose, StripSpring),
    Ring {
        ring: Ring,
        proof: GlandProof,
        measured: Option<MeasuredGland>,
    },
}

/// The content digest ([`crate::geom::memo::shape_digests`]) of shape `id` of a spring's
/// scratch design, when the backend's geometry memo is on.
fn local_digest(
    scratch: &Design,
    id: ShapeId,
    backend: &mut impl GeometryBackend,
) -> Option<crate::geom::memo::GeomDigest> {
    if !backend.geom_memo().is_some_and(|memo| memo.enabled()) {
        return None;
    }
    crate::geom::memo::shape_digests(scratch)
        .get(id.0)
        .copied()
        .flatten()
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
            Body::Leaf(p) => {
                let bend = p.leaf.bend(self.length).ok_or_else(|| {
                    self.diagnostic(
                        design,
                        "printed leaf has no converged large-deflection equilibrium at this pose",
                        "E0851",
                    )
                })?;
                Ok(p.leaf.working_span(scratch, &bend, span))
            }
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
        // Three equal coils, or one coil at the same length in every check of a run, are the
        // same solid: checked once ([`crate::geom::GeomMemo::single_solid`]).
        let digest = local_digest(&scratch, id, backend);
        let known = digest.and_then(|d| backend.geom_memo().and_then(|m| m.single_solid(&d)));
        let valid = match known {
            Some(valid) => Ok(valid),
            None => backend.valid_single_solid(body),
        };
        if let (Some(d), Ok(v), None) = (digest, &valid, known) {
            if let Some(memo) = backend.geom_memo() {
                memo.record_single_solid(d, *v);
            }
        }
        match valid {
            Ok(true) => Ok(body),
            Ok(false) => Err(self.diagnostic(
                design,
                "working spring geometry is not one valid solid",
                "E0845",
            )),
            Err(e) => Err(self.diagnostic(design, e.message, "W0831")),
        }
    }

    /// The content digest of the solid [`Self::lower_local`] builds, without building it:
    /// `None` when the geometry memo is off or the geometry has no digest.
    pub(crate) fn local_digest(
        &self,
        design: &Design,
        backend: &mut impl GeometryBackend,
    ) -> Option<crate::geom::memo::GeomDigest> {
        let mut scratch = Design::default();
        let id = self.geometry(&mut scratch, design).ok()?;
        local_digest(&scratch, id, backend)
    }

    pub(crate) fn lower_world(
        &self,
        design: &Design,
        backend: &mut impl GeometryBackend,
    ) -> Result<Handle, Diagnostic> {
        let body = self.lower_local(design, backend)?;
        place(backend, body, &self.frame).map_err(|e| self.diagnostic(design, e.message, "E0845"))
    }

    pub(crate) fn wire_growth(&self) -> f64 {
        let (stock, nominal) = match self.body {
            Body::Extension(pose) => (pose.spec().stock(), pose.spec().wire().d),
            Body::Torsion { ref pose, .. } => (pose.spec().stock(), pose.spec().wire().d),
            _ => return 0.0,
        };
        (stock.diameter_max - nominal) / 2.0 + wire_ends::PIPE_MARGIN
    }

    pub(crate) fn extension_stock_body(
        &self,
        backend: &mut impl GeometryBackend,
    ) -> crate::geom::GeometryResult<Handle> {
        use crate::geom::GeometryError;
        let Body::Extension(pose) = self.body else {
            return Err(GeometryError::new("spring is not an extension coil"));
        };
        let mut scratch = Design::default();
        let id = pose
            .stock_geometry(&mut scratch, Span::new(0, 0))
            .map_err(|e| GeometryError::new(e.to_string()))?;
        let (h, _) = lower_shape_to(&scratch, backend, id).map_err(|d| {
            GeometryError::new(
                d.first()
                    .map_or("could not sweep largest-stock wire", |d| &d.message),
            )
        })?;
        if !backend.valid_single_solid(h)? {
            return Err(GeometryError::new(
                "largest-stock wire sweep is not a single solid",
            ));
        }
        place(backend, h, &self.frame)
    }

    pub(crate) fn extension_stock_pin_masks(
        &self,
        design: &Design,
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Result<[Handle; 2], Diagnostic> {
        let Body::Extension(pose) = self.body else {
            return Err(self.diagnostic(
                design,
                "extension spring application is missing",
                "E0831",
            ));
        };
        let [a, b] = extension_pins(design, self, pose, members, backend)?;
        let mut make = |pin: Pin| {
            let [lo, hi] = pin.span;
            let frame = pin.frame.compose(&Transform::translation(0.0, 0.0, lo));
            let cylinder = backend
                .cylinder(2.0 * pin.radius, hi - lo)
                .map_err(|e| self.diagnostic(design, e.message, "W0831"))?;
            place(backend, cylinder, &frame)
                .map_err(|e| self.diagnostic(design, e.message, "W0831"))
        };
        Ok([make(a)?, make(b)?])
    }

    /// The torsion coil's nominal pitch can be tighter than its largest
    /// stock wire. Enclose individual sections even when their envelopes
    /// overlap each other and cannot form a single swept solid.
    pub(crate) fn torsion_stock_clear(
        &self,
        backend: &mut impl GeometryBackend,
        obstacle: Handle,
        member: Option<usize>,
    ) -> crate::geom::GeometryResult<bool> {
        use crate::geom::GeometryError;
        let Body::Torsion {
            ref pose,
            legs,
            ref slot_members,
            ..
        } = self.body
        else {
            return Err(GeometryError::new("torsion spring application is missing"));
        };
        let slot = member
            .and_then(|m| slot_members.iter().position(|side| side.contains(&m)))
            .and_then(|side| legs.get(side).copied().map(|frame| (side, frame)));
        let span = wire_ends::TorsionSpan::new(pose.spec(), [pose.wind(); 2])
            .map_err(|e| GeometryError::new(e.to_string()))?;
        let axis = wire_ends::TorsionSpan::axis(**pose, self.frame);
        torsion_clear(backend, &span, axis, 0.0, [0.0; 2], obstacle, slot)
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

    /// Compare the installed solid with the measured terminal bearings. `body` is the solid
    /// [`Self::lower_world`] built for this pose (a printed coil's fit is memoized on that:
    /// [`super::printed::CoilPose::bearing`]).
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
            Body::Torsion { ref pose, legs, .. } => {
                self.torsion_guides(design, members, [**pose; 2], backend)?;
                let seats = self.torsion_slot_bodies(design, members, backend)?;
                let failure = |why, code| self.diagnostic(design, why, code);
                for ((leg, frame), seat) in pose.legs().into_iter().zip(legs).zip(seats) {
                    let fit = slot_fit(backend, self, leg, frame, [body, seat])
                        .map_err(|(code, message)| failure(message, code))?;
                    check_limits(
                        leg.capture(fit)
                            .map_err(|e| failure(e.to_string(), e.code()))?,
                        failure,
                    )?;
                }
                Ok(())
            }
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

pub(crate) fn member_pair(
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
            let load =
                crate::spring::flexure::reaction_bound(design, bindings, site, members, a, q);
            let bound = load.unwrap_or(0.0);
            let stress = hinge
                .limits(q, up, bound, bound)
                .map_err(|(code, why)| fail(why, code))?;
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
            let running = |member| {
                bindings
                    .member_shape(member)
                    .map(|shape| super::guide_running_clearance(design, shape))
                    .ok_or_else(|| fail("torsion axle or guide member is missing".into(), "E0831"))
            };
            let running_clearance = [
                running(members.a)?,
                members
                    .guide
                    .map(running)
                    .transpose()?
                    .unwrap_or(super::MEASURE_EPS),
            ];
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
                    running_clearance,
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
                // The frictionless pad force acts through the crown centre.
                let lever = p.leaf.state(length).crown[0];
                let point = a.apply([lever, 0.0, length]);
                let arm = b.inverse().apply(point);
                let on_pad = b.inverse().apply_dir(a.z_axis().map(|z| force * z));
                return [
                    LocalWrench {
                        force: [0.0, 0.0, -force],
                        moment: [0.0, force * lever, 0.0],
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

/// Every pose's [`GeneralPose::lower_world`] and then its [`GeneralPose::bearing`]: each
/// pose's solid, or the first of the two failures — the verdicts of measuring one pose after
/// the other, with the printed coils' kernel measurements batched
/// ([`printed::CoilBearings`]). The other poses' bearings follow in their order (they read
/// nothing a coil's bearing writes: only that coil's own edges).
pub(crate) fn lower_and_bear(
    design: &Design,
    poses: &[GeneralPose],
    handles: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Vec<Result<Handle, Diagnostic>> {
    let bodies: Vec<Result<Handle, Diagnostic>> = poses
        .iter()
        .map(|pose| pose.lower_world(design, backend))
        .collect();
    let items: Vec<(&GeneralPose, Handle)> = poses
        .iter()
        .zip(&bodies)
        .filter_map(|(pose, body)| Some((pose, *body.as_ref().ok()?)))
        .collect();
    let coils = printed::CoilBearings::start(design, &items, handles, backend);
    let answers = crate::geom::measure_jobs(backend, &coils.jobs);
    let mut verdicts = coils.finish(design, &answers, backend).into_iter();
    poses
        .iter()
        .zip(bodies)
        .map(|(pose, body)| {
            let body = body?;
            match verdicts.next().flatten() {
                Some(verdict) => verdict,
                None => pose.bearing(design, body, handles, backend),
            }
            .map(|()| body)
        })
        .collect()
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
        Body::Flexure { load: None, .. } => {
            return Err(p.diagnostic(
                design,
                "living-hinge reactions lack a bounded planar load path",
                "W0833",
            ));
        }
        Body::Flexure { .. } => {}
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
            let measured = finished_guide(
                design,
                backend,
                p,
                axle.interface,
                a,
                seat,
                GuideKind::Rod,
                [**pose; 2],
            )?;
            let axle = Transform {
                trans: measured.origin,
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

struct FinishedGuide {
    fit: wire_ends::GuideFit,
    origin: [f64; 3],
    room: f64,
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
    winds: [TorsionPose; 2],
) -> Result<FinishedGuide, Diagnostic> {
    let fail = |why, code| p.diagnostic(design, why, code);
    let Body::Torsion { ref pose, .. } = p.body else {
        return Err(fail("torsion application is missing".into(), "E0831"));
    };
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
    let [_, highest] = winds;
    let [bottom, top] = highest.guide_band();
    let measured = spans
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
            let covered_span = pose.guide_span(winds, span);
            if covered_span[0] > bottom || covered_span[1] < top {
                return None;
            }
            let drift = lo[0].hypot(lo[1]).max(hi[0].hypot(hi[1]));
            Some(FinishedGuide {
                fit: wire_ends::GuideFit {
                    radius: [s.radius; 2],
                    drift,
                    covered_span,
                    running_clearance: super::MEASURE_EPS,
                    max_play: None,
                },
                origin: frame.apply(s.origin),
                room: span[1] - span[0],
            })
        })
        .min_by(|a, b| {
            let near = |g: &FinishedGuide| (g.fit.radius[0] - r).abs();
            near(a)
                .total_cmp(&near(b))
                .then(a.fit.drift.total_cmp(&b.fit.drift))
        });
    let measured = measured.ok_or_else(|| {
        fail(
            "no finished coaxial cylinder covers the torsion coil".into(),
            "E0837",
        )
    })?;
    let [radius, _] = measured.fit.radius;
    if (2.0 * (radius - r)).abs() > SEAT_LINEAR_TOLERANCE {
        return Err(fail(
            format!("finished torsion guide diameter {:.6} mm differs from its locator diameter {:.6} mm", 2.0 * radius, 2.0 * r),
            "E0837",
        ));
    }
    Ok(measured)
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

    pub(crate) fn torsion_guides(
        &self,
        design: &Design,
        members: &[Option<Handle>],
        winds: [TorsionPose; 2],
        backend: &mut impl GeometryBackend,
    ) -> Result<(), Diagnostic> {
        let fail = |why, code| self.diagnostic(design, why, code);
        let Body::Torsion {
            guide_frame,
            running_clearance,
            ..
        } = self.body
        else {
            return Err(fail("torsion application is missing".into(), "E0831"));
        };
        let [lo, hi] = winds;
        let [axle_clearance, guide_clearance] = running_clearance;
        let Some(site) = design.spring_sites.get(self.site.0) else {
            return Err(fail("torsion application is missing".into(), "E0831"));
        };
        let SpringEnd::Located(axle) = site.a;
        let [seat, _] = member_pair(design, self.site, self.members, members)?;
        let FinishedGuide { mut fit, room, .. } = finished_guide(
            design,
            backend,
            self,
            axle.interface,
            self.frames[0],
            seat,
            GuideKind::Rod,
            winds,
        )?;
        fit.running_clearance = axle_clearance;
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
            let FinishedGuide { mut fit, .. } = finished_guide(
                design,
                backend,
                self,
                guide.frame.interface,
                frame,
                body,
                guide.kind,
                winds,
            )?;
            fit.running_clearance = guide_clearance;
            fit.max_play = Some(guide.max_play);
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
        legs.into_iter()
            .zip(seats)
            .zip(span.mid.legs())
            .enumerate()
            .all(|(end, ((marker, seat), leg))| {
                let spin = end as f64;
                let turn =
                    crate::mechanism::rot_z_transform(-spin * (span.mid.wind() - self.length));
                let relative = marker.inverse().compose(&axis).compose(&turn);
                if !torsion_slot_axis(relative.z_axis()) {
                    return false;
                }
                let Some(tip) = span.leg_box(end, [wire_ends::END_STATIONS; 2], spin, relative)
                else {
                    return false;
                };
                let Some(reach) = span.bearing_reach(end, relative, spin) else {
                    return false;
                };
                let [yl, yh] = [tip.min[1], tip.max[1]].map(|y| y - relative.trans[1]);
                let Some(radial) = span.farthest_tip_radius(end) else {
                    return false;
                };
                // The slot's Y is horizontal. The horizontal projection of
                // its X has length equal to the cosine of the slot's tilt.
                let load_leverage = 0.25 * radial / relative.z_axis()[2];
                let load = if end == 0 { [-yh, -yl] } else { [yl, yh] };
                let wall = if load[0] > load_leverage {
                    1
                } else if load[1] < -load_leverage {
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
    slot: Option<(usize, Transform)>,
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
        let at = axis.compose(&turn);
        let frame = slot
            .filter(|&(leg, _)| leg == end)
            .map(|(_, frame)| frame)
            .unwrap_or_else(|| {
                at.compose(&crate::mechanism::rot_z_transform(span.root_phase(end)))
            });
        let inverse = frame.inverse();
        let local = place(backend, obstacle, &inverse)?;
        let obstacle_box = backend.measure_bbox_tight(local)?;
        let relative = inverse.compose(&at);
        let offset = relative.apply_dir([0.0, 0.0, slide]);
        let sloped = offset[0].hypot(offset[1]) > 1e-8;
        let stations = wire_ends::END_STATIONS;
        let group = stations / LEG_CLEAR_CHUNKS;
        let mut sections: Vec<_> = (0..LEG_CLEAR_CHUNKS)
            .rev()
            .map(|j| (j * group, (j + 1) * group))
            .collect();
        while let Some((first, last)) = sections.pop() {
            let Some(bounds) = span.leg_box(end, [first, last], spin, relative) else {
                return Err(crate::geom::GeometryError::new(
                    "could not enclose torsion leg",
                ));
            };
            if leg_translation_clear(backend, bounds, offset, local, obstacle_box, sloped)? {
                continue;
            }
            if last - first == 1 {
                return Ok(false);
            }
            let mid = (first + last) / 2;
            sections.extend([(mid, last), (first, mid)]);
        }
    }
    Ok(true)
}

/// Enclose a straight translation by boxes in the slot frame. An inclined
/// slot needs subdivisions to preserve the coupling of transverse and axial
/// travel. A midpoint interference rejects only this enclosure.
fn leg_translation_clear(
    backend: &mut impl GeometryBackend,
    bounds: BBox,
    delta: [f64; 3],
    obstacle: Handle,
    obstacle_box: BBox,
    sloped: bool,
) -> crate::geom::GeometryResult<bool> {
    let mut work = vec![([0.0, 1.0], 0)];
    for _ in 0..256 {
        let Some(([lo, hi], depth)) = work.pop() else {
            return Ok(true);
        };
        let hull = |lo: f64, hi: f64| BBox {
            min: std::array::from_fn(|i| bounds.min[i] + (lo * delta[i]).min(hi * delta[i])),
            max: std::array::from_fn(|i| bounds.max[i] + (lo * delta[i]).max(hi * delta[i])),
        };
        let swept = hull(lo, hi);
        if (0..3).any(|i| swept.max[i] < obstacle_box.min[i] || swept.min[i] > obstacle_box.max[i])
        {
            continue;
        }
        let probe = box_at(backend, swept, Transform::IDENTITY)?;
        if clear_of(backend, probe, obstacle)? {
            continue;
        }
        if !sloped || depth == 12 {
            return Ok(false);
        }
        let mid = 0.5 * (lo + hi);
        let witness = box_at(backend, hull(mid, mid), Transform::IDENTITY)?;
        if !clear_of(backend, witness, obstacle)? {
            return Ok(false);
        }
        work.extend([([mid, hi], depth + 1), ([lo, mid], depth + 1)]);
    }
    Ok(work.is_empty())
}

fn clear_of(
    backend: &mut impl GeometryBackend,
    a: Handle,
    b: Handle,
) -> crate::geom::GeometryResult<bool> {
    // There are at most two series of leg boxes and one body annulus.
    // Allocate the overlap allowance across them for their complete union.
    let allowance =
        crate::assembly_collision::SPRING_OVERLAP_EPS / (2 * wire_ends::END_STATIONS + 1) as f64;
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
        let capacity = leg
            .slot_capacity([x0 - xl, x1 - xh], [z0 - zl, z1 - zh])
            .map_err(|e| (e.code(), e.to_string()))?;
        for limit in capacity {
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

// Permit a wall to slope in the axle's axial direction. Its longitudinal
// axis stays perpendicular to the axle, and +Z still points toward the hub.
fn torsion_slot_axis([_, y, z]: [f64; 3]) -> bool {
    y.abs() <= 1e-8 && z > 0.0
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
    let local_axis = marker.inverse().apply_dir(axis);
    let aligned = norm(sub(local_axis, [0.0, 0.0, 1.0])) <= crate::spring::SEAT_ANGLE_TOLERANCE;
    if !(aligned || torsion_slot_axis(local_axis)) || projection.abs() < 0.25 {
        return Err(slot_escape(
            "leg slot needs a horizontal +Y, an upward +Z and a wall that opposes tangential load",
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
        SpringKind::Flexure(_) => {
            if let Body::Flexure { hinge, up, load } = p.body {
                let Some(SpringMount::Flexure { joint }) =
                    design.spring_sites.get(p.site.0).map(|site| site.mount)
                else {
                    return Err(failure(
                        "living-hinge coordinate is unavailable".into(),
                        "E0831",
                    ));
                };
                let Some((lo, hi)) = design.mech_joints.get(joint).and_then(|j| j.range) else {
                    return Err(failure("living-hinge range is unavailable".into(), "E0831"));
                };
                let bound = load.unwrap_or(0.0);
                for angle in [lo, hi] {
                    hinge
                        .limits(angle, up, bound, bound)
                        .map_err(|(code, why)| failure(why, code))?;
                }
            }
        }
        SpringKind::Leaf(_) => {
            if let Body::Leaf(leaf) = p.body {
                if lo >= leaf.leaf.free_height() {
                    leaf.check(lo).map_err(|(code, why)| failure(why, code))?;
                } else if hi < leaf.leaf.free_height() {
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
        SpringKind::Strip(s) if hi < s.min_length() || lo > s.max_operating_length() => {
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
        SpringKind::Ring(ring) => {
            if let Some(SpringMount::Gland(gland)) =
                design.spring_sites.get(p.site.0).map(|site| site.mount)
            {
                gland
                    .check_possible_height(ring, [lo, hi])
                    .map_err(|e| failure(e.to_string(), e.code()))?;
            }
        }
        _ => {}
    }
    Ok(())
}
