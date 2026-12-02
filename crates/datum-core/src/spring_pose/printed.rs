//! Finished bearings, printable roots and working views for printed springs.

use crate::assembly::{AssemblyGraph, SolveResult, Transform};
use crate::diag::Diagnostic;
use crate::geom::{lower_shape_to, GeometryBackend, GeometryError, Handle, Placements};
use crate::ir::{Design, ShapeId, ShapeKind};
use crate::material::Material;
use crate::mechanism::place;
use crate::process::FdmSettings;
use crate::span::Span;
use crate::spring::{
    printed::{self, Coil, Leaf},
    GuideKind, SpringBindings, SpringEnd, SpringMembers, SpringSite, SEAT_ANGLE_TOLERANCE,
    SEAT_LINEAR_TOLERANCE,
};
use crate::units::Quantity;

use super::{Effort, Envelope, GeneralPose, GuidePose};

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct LeafPose {
    pub leaf: Leaf,
    pub host: ShapeId,
    pub placed: ShapeId,
    pub material: &'static Material,
    pub up: [f64; 3],
    pub fdm: FdmSettings,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct CoilPose {
    pub coil: Coil,
    pub fdm: FdmSettings,
    pub guide: GuidePose,
}

impl LeafPose {
    pub(crate) fn new(
        design: &Design,
        solved: &SolveResult,
        bindings: &SpringBindings<'_>,
        site: &SpringSite,
        members: SpringMembers,
        frame: Transform,
        leaf: Leaf,
    ) -> Result<Self, Diagnostic> {
        let fail = |why| site.diagnostic(design, why, "E0848");
        let SpringEnd::Located(a) = site.a;
        let placed = design
            .interfaces
            .get(a.interface)
            .map(|i| i.face.shape)
            .ok_or_else(|| fail("printed leaf feature is missing"))?;
        let host = bindings
            .member_shape(members.a)
            .ok_or_else(|| fail("printed leaf host is missing"))?;
        let mfg = design.part_manufacturing(host);
        let (Some(material), Some(fdm), Some(host_frame)) =
            (mfg.material, mfg.fdm, solved.placement(members.a))
        else {
            return Err(fail(
                "printed leaf host needs FDM practice and an assigned filament",
            ));
        };
        if !material.mechanical.fdm_filament || leaf.thickness < printed::printable_wall() {
            return Err(fail("printed leaf host needs an FDM filament and the leaf must meet the FDM minimum wall"));
        }
        let up = frame
            .inverse()
            .apply_dir(host_frame.apply_dir(mfg.print_up));
        Ok(Self {
            leaf,
            host,
            placed,
            material,
            up,
            fdm,
        })
    }

    pub(crate) fn check(self, height: f64) -> Result<(f64, f64), (&'static str, String)> {
        self.leaf.limits(self.material, self.up, height)
    }

    pub(crate) fn effort(self, height: f64) -> Effort {
        Effort::Force(self.leaf.rate(self.material) * (self.leaf.nose - height).max(0.0))
    }

    pub(crate) fn pad_offset(
        self,
        design: &Design,
        p: &GeneralPose,
        pad: Handle,
        backend: &mut impl GeometryBackend,
    ) -> Result<f64, Diagnostic> {
        let tol = SEAT_LINEAR_TOLERANCE;
        let unmeasured = |e: GeometryError| p.diagnostic(design, e.message, "W0831");
        // A backed disk establishes the finished plane and the edge margin
        // around the zero-area crown contact.
        let mut frame = p.frames[1];
        frame.trans = p.frame.apply([self.leaf.length, 0.0, p.length]);
        let disk = backend.cylinder(2.0 * tol, 2.0 * tol).map_err(unmeasured)?;
        let disk = place(
            backend,
            disk,
            &frame.compose(&Transform::translation(0.0, 0.0, -2.0 * tol)),
        )
        .map_err(unmeasured)?;
        let normal = frame.z_axis();
        let bearing = backend
            .planar_bearing(disk, pad, frame.trans, normal, normal, tol)
            .map_err(unmeasured)?;
        if let Some((area, _, depth)) = bearing {
            if area >= std::f64::consts::PI * tol * tol * (1.0 - 1e-5) && depth.is_finite() {
                return Ok(depth);
            }
        }
        Err(p.diagnostic(
            design,
            "finished pad does not cover the leaf crown with 0.025 mm edge margin",
            "E0838",
        ))
    }
}

impl CoilPose {
    pub(crate) fn new(
        design: &Design,
        solved: &SolveResult,
        bindings: &SpringBindings<'_>,
        site: &SpringSite,
        members: SpringMembers,
        coil: Coil,
    ) -> Result<Self, Diagnostic> {
        let Some(fdm) = design.default_manufacturing().fdm else {
            return Err(site.diagnostic(
                design,
                "printed coil needs a design-level FDM process",
                "E0848",
            ));
        };
        if coil.thickness < printed::printable_wall() || coil.free <= coil.min_length(fdm) {
            return Err(site.diagnostic(design, "printed coil needs the FDM minimum wall and a free length above the working minimum", "E0848"));
        }
        let guide = site
            .mount
            .guide()
            .zip(members.guide)
            .and_then(|(spec, member)| {
                Some(GuidePose {
                    spec,
                    member,
                    shape: bindings.member_shape(member)?,
                    frame: bindings.world_frame(solved, spec.frame, member)?,
                })
            })
            .ok_or_else(|| {
                site.diagnostic(
                    design,
                    "printed coil needs a located capture rod or bore",
                    "E0836",
                )
            })?;
        Ok(Self { coil, fdm, guide })
    }

    pub(crate) fn envelope(self, length: f64) -> Envelope {
        let max_r = self.coil.radius(self.coil.min_length(self.fdm));
        Envelope {
            inner_radius: self.coil.diameter / 2.0 - self.coil.width / 2.0 - 0.005,
            outer_radius: max_r + self.coil.width / 2.0 + 0.005,
            length,
        }
    }

    pub(crate) fn offsets(
        self,
        design: &Design,
        p: &GeneralPose,
        seats: [Handle; 2],
        backend: &mut impl GeometryBackend,
    ) -> Result<[f64; 2], Diagnostic> {
        let tol = SEAT_LINEAR_TOLERANCE;
        let band = self.envelope(2.0 * tol);
        let measure = |e: GeometryError| p.diagnostic(design, e.message, "W0831");
        let mut offsets = [0.0; 2];
        for (i, ((output, seat), frame)) in offsets.iter_mut().zip(seats).zip(p.frames).enumerate()
        {
            let sign = if i == 0 { -1.0 } else { 1.0 };
            let normal = frame.z_axis().map(|x| sign * x);
            let probe = if i == 0 {
                frame
            } else {
                frame.compose(&Transform::translation(0.0, 0.0, -band.length))
            };
            let probe = band.build(backend, &probe).map_err(measure)?;
            let Some((area, _, offset)) = backend
                .planar_bearing(probe, seat, frame.trans, normal, normal, tol)
                .map_err(measure)?
            else {
                return Err(p.diagnostic(
                    design,
                    "printed coil has no finished flat seat",
                    "E0838",
                ));
            };
            if area <= 0.0 || !offset.is_finite() {
                return Err(p.diagnostic(design, "printed coil bearing is unmeasured", "W0831"));
            }
            *output = if offset.abs() < 1e-10 {
                0.0
            } else {
                sign * offset
            };
        }
        Ok(offsets)
    }

    pub(crate) fn bearing(
        self,
        design: &Design,
        p: &GeneralPose,
        body: Handle,
        seats: [Handle; 2],
        handles: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Result<(), Diagnostic> {
        let measure = |e: GeometryError| p.diagnostic(design, e.message, "W0831");
        for (i, (seat, frame)) in seats.into_iter().zip(p.frames).enumerate() {
            let normal = frame.z_axis().map(|x| if i == 0 { -x } else { x });
            let bearing = backend
                .planar_bearing(
                    body,
                    seat,
                    frame.trans,
                    normal,
                    normal,
                    SEAT_LINEAR_TOLERANCE,
                )
                .map_err(measure)?;
            if !bearing.is_some_and(|(area, _, offset)| area > 0.0 && offset.abs() <= 1e-5) {
                return Err(p.diagnostic(
                    design,
                    "printed coil ground end misses its finished bearing",
                    "E0838",
                ));
            }
        }
        let envelope = self.envelope(p.length);
        let local = place(backend, body, &p.frame.inverse()).map_err(measure)?;
        let bounds = backend.measure_bbox_tight(local).map_err(measure)?;
        if bounds.min[2] < -1e-5 || bounds.max[2] > p.length + 1e-5 {
            return Err(p.diagnostic(
                design,
                "printed coil extends beyond its end planes",
                "E0845",
            ));
        }
        let band = envelope.build(backend, &p.frame).map_err(measure)?;
        if backend.volume(body).map_err(measure)?
            - backend.common_volume(body, band).map_err(measure)?
            > 1e-4
        {
            return Err(p.diagnostic(
                design,
                "printed coil does not fit its radial envelope",
                "E0845",
            ));
        }
        self.guide_fit(design, p, handles, backend)
    }

    fn guide_fit(
        self,
        design: &Design,
        p: &GeneralPose,
        handles: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Result<(), Diagnostic> {
        let guide = self.guide;
        let fail = |why| p.diagnostic(design, why, "E0837");
        let measure = |e: GeometryError| p.diagnostic(design, e.message, "W0831");
        let dia = crate::mechanism::locator_diameter(design, guide.spec.frame.interface)
            .ok_or_else(|| fail("printed coil guide needs a cylindrical locator"))?;
        let handle = handles
            .get(guide.member)
            .copied()
            .flatten()
            .ok_or_else(|| {
                p.diagnostic(design, "printed coil guide solid is unavailable", "W0831")
            })?;
        let local = place(backend, handle, &guide.frame.inverse()).map_err(measure)?;
        let bore = guide.spec.kind == GuideKind::Bore;
        let rel = p.frame.inverse().compose(&guide.frame);
        if rel.z_axis()[0].hypot(rel.z_axis()[1]) > 1e-7 {
            return Err(fail("printed coil capture guide is not coaxial"));
        }
        let band = self.envelope(p.length);
        let end = self.coil.thickness + 0.002 * self.coil.thickness + 0.0001;
        let valid = backend
            .cylindrical_spans(local, dia / 2.0, bore)
            .map_err(measure)?
            .into_iter()
            .any(|span| {
                let axis = rel.apply_dir(span.axis);
                if axis[0].hypot(axis[1]) > 1e-7 {
                    return false;
                }
                let origin = rel.apply(span.origin);
                let mut z = span.axial.map(|z| rel.apply([0.0, 0.0, z])[2]);
                z.sort_by(f64::total_cmp);
                let drift = origin[0].hypot(origin[1]);
                let ranges = if bore {
                    [
                        span.radius - band.outer_radius,
                        span.radius - (self.coil.diameter + self.coil.width) / 2.0,
                    ]
                } else {
                    [
                        band.inner_radius - span.radius,
                        self.coil.radius(self.coil.min_length(self.fdm))
                            - self.coil.width / 2.0
                            - span.radius,
                    ]
                };
                z[0] <= end + 1e-6
                    && z[1] >= p.length - end - 1e-6
                    && ranges[0] - drift >= self.fdm.running_clearance.value
                    && ranges[1] + drift <= guide.spec.max_play.min(self.coil.thickness / 2.0)
            });
        if !valid {
            return Err(fail("finished guide does not cover the active turns within the required running clearance and maximum radial play"));
        }
        Ok(())
    }
}

pub(crate) fn gap_check(
    site: &SpringSite,
    design: &Design,
    a: Transform,
    b: Transform,
    leaf: bool,
) -> Result<f64, Diagnostic> {
    let gap = crate::spring::AxialGap::between(a, b);
    if !gap.length.is_finite()
        || gap.tilt > SEAT_ANGLE_TOLERANCE
        || (!leaf && (gap.length <= 0.0 || gap.lateral > SEAT_LINEAR_TOLERANCE))
    {
        return Err(site.diagnostic(
            design,
            "printed spring bearing frames are misaligned",
            "E0832",
        ));
    }
    Ok(gap.length)
}

pub(crate) fn is_leaf(pose: &GeneralPose) -> bool {
    matches!(pose.body, super::general::Body::Leaf(_))
}

/// Verify an intact rectangular root extending from `-overlap` to zero in its
/// own frame, with host backing along both bending faces over the full overlap.
pub(crate) fn prove_integral_root(
    backend: &mut impl GeometryBackend,
    rigid: Handle,
    fixed: Handle,
    frame: &Transform,
    [overlap, width, thickness]: [f64; 3],
    span: Span,
) -> Result<(), Diagnostic> {
    let measure = |e: GeometryError| Diagnostic::warning(e.message, span).with_code("W0831");
    let fail = |why: String| Diagnostic::error(why, span).with_code("E0741");
    let volume = backend.volume(fixed).map_err(measure)?;
    let common = backend.common_volume(rigid, fixed).map_err(measure)?;
    if !(volume > 0.0 && common >= volume * (1.0 - 1e-6)) {
        return Err(fail("finished host cuts the embedded root".into()));
    }

    // Probe a thin layer of the host immediately outside each broad face. The
    // root itself and contact at its far end contribute no volume to either probe.
    let depth = 0.01;
    let backing = backend.box3(overlap, width, depth).map_err(measure)?;
    let area = overlap * width;
    for z in [-thickness / 2.0 - depth, thickness / 2.0] {
        let frame = frame.compose(&Transform::translation(-overlap, -width / 2.0, z));
        let face = place(backend, backing, &frame).map_err(measure)?;
        let backed = backend.common_volume(rigid, face).map_err(measure)? / depth;
        if !(backed.is_finite() && backed >= area * (1.0 - 1e-6)) {
            return Err(fail(format!(
                "root is not embedded: host backs {backed:.6} mm² and requires {area:.6} mm² on each broad face"
            )));
        }
    }
    Ok(())
}

#[derive(Clone, Copy)]
pub(crate) struct LeafView {
    pub member: usize,
    pub host: ShapeId,
    pub host_span: Span,
    pub rigid: Handle,
    pub working: Handle,
}

/// Split only the posed leaf features out of the host's construction. The
/// finished relaxed solid is the reference for the root and gauge checks.
pub(crate) fn leaf_views(
    design: &Design,
    frames: &[Option<Transform>],
    general: &[GeneralPose],
    members: &[Option<Handle>],
    backend: &mut impl GeometryBackend,
) -> Result<Vec<LeafView>, Diagnostic> {
    let mut groups = std::collections::BTreeMap::<_, Vec<_>>::new();
    for p in general {
        if let super::general::Body::Leaf(leaf) = p.body {
            groups.entry(p.members.a).or_default().push((p, leaf));
        }
    }
    let mut views = Vec::new();
    for (member, leaves) in groups {
        let Some(&(first, lf)) = leaves.first() else {
            continue;
        };
        let fail = |why, code| first.diagnostic(design, why, code);
        let measure = |e: GeometryError| fail(e.message, "W0831");
        let host_span = design
            .shapes
            .get(lf.host.0)
            .ok_or_else(|| fail("leaf host source is unavailable".into(), "E0831"))?
            .span;
        let host = members
            .get(member)
            .copied()
            .flatten()
            .ok_or_else(|| fail("finished leaf host is unavailable".into(), "W0831"))?;
        if backend.connected_pieces(host).map_err(measure)? != 1 {
            return Err(fail(
                "integral leaf host prints as separate pieces".into(),
                "E0740",
            ));
        }
        let host_frame = frames
            .get(member)
            .copied()
            .flatten()
            .ok_or_else(|| fail("integral leaf host placement is missing".into(), "W0831"))?;
        let mut scratch = design.clone();
        let mut ns = Vec::new();
        for &(pose, leaf) in &leaves {
            let (base, _, _) = printed::trace(design, leaf.placed).ok_or_else(|| {
                fail(
                    "printed leaf construction frame is unavailable".into(),
                    "E0831",
                )
            })?;
            let [root, flexible] = design
                .shapes
                .get(base.0)
                .map(|n| n.inputs.as_slice())
                .unwrap_or_default()
            else {
                return Err(fail("printed leaf split is unavailable".into(), "E0831"));
            };
            // Carry the original rigid placement steps onto the embedded root
            // while substituting only this particular placed feature.
            let mut steps = Vec::new();
            let mut at = leaf.placed;
            for _ in 0..=design.shapes.len() {
                if at == base {
                    break;
                }
                let step = design.shapes.get(at.0).ok_or_else(|| {
                    fail("printed leaf placement step is missing".into(), "E0831")
                })?;
                steps.push((step.kind.clone(), step.span));
                at = *step.inputs.first().ok_or_else(|| {
                    fail("printed leaf placement input is missing".into(), "E0831")
                })?;
            }
            let mut shape = *root;
            for (step, span) in steps.into_iter().rev() {
                shape = scratch.add_shape(step, span, vec![shape]);
            }
            let node = scratch
                .shapes
                .get_mut(leaf.placed.0)
                .ok_or_else(|| fail("printed leaf builder is missing".into(), "E0831"))?;
            node.kind = ShapeKind::Translate {
                dx: Quantity::mm(0.0),
                dy: Quantity::mm(0.0),
                dz: Quantity::mm(0.0),
            };
            node.inputs = vec![shape];
            ns.push((pose, leaf, *root, *flexible, node.span));
        }
        for node in &mut scratch.shapes {
            if node.kind == ShapeKind::Cut {
                node.kind = ShapeKind::CutOpt;
            }
        }
        let local = lower_shape_to(&scratch, backend, lf.host)
            .map_err(|d| {
                fail(
                    d.first().map_or_else(
                        || "could not build the rigid leaf host".into(),
                        |d| d.message.clone(),
                    ),
                    "W0831",
                )
            })?
            .0;
        let rigid = place(backend, local, &host_frame).map_err(measure)?;
        let mut reconstructed = rigid;
        let mut working = rigid;
        for (pose, leaf, root, flexible, span) in ns {
            let lower = |backend: &mut _, shape| {
                lower_shape_to(design, backend, shape)
                    .map(|r| r.0)
                    .map_err(|d| {
                        pose.diagnostic(
                            design,
                            d.first()
                                .map_or("leaf section lowering failed", |d| &d.message),
                            "W0831",
                        )
                    })
            };
            let flexible = lower(backend, flexible)?;
            let relaxed = place(backend, flexible, &pose.frame).map_err(measure)?;
            let root = lower(backend, root)?;
            let fixed = place(backend, root, &pose.frame).map_err(measure)?;
            let v = backend.volume(relaxed).map_err(measure)?;
            let eps = (v * 1e-7).max(1e-6);
            if v - backend.common_volume(host, relaxed).map_err(measure)? > eps {
                return Err(pose.diagnostic(
                    design,
                    "finished host removes material from the flexible gauge",
                    "E0736",
                ));
            }
            if backend
                .common_volume(reconstructed, relaxed)
                .map_err(measure)?
                > eps
            {
                return Err(pose.diagnostic(
                    design,
                    "other host material enters the flexible gauge",
                    "E0736",
                ));
            }
            prove_integral_root(
                backend,
                rigid,
                fixed,
                &pose.frame,
                [leaf.leaf.overlap, leaf.leaf.width, leaf.leaf.thickness],
                span,
            )?;
            let root_area = leaf.leaf.width * leaf.leaf.thickness;
            let joined = backend.fuse(reconstructed, relaxed).map_err(measure)?;
            let section = (backend.surface_area(reconstructed).map_err(measure)?
                + backend.surface_area(relaxed).map_err(measure)?
                - backend.surface_area(joined).map_err(measure)?)
                / 2.0;
            let surface_eps = (root_area * 1e-6).max(1e-6);
            if !section.is_finite() || (section - root_area).abs() > surface_eps {
                return Err(pose.diagnostic(design, format!(
                    "leaf root plane has {section:.6} mm² of shared face and requires the complete {root_area:.6} mm² section"
                ), "E0741"));
            }
            reconstructed = joined;
            let moving = pose.lower_world(design, backend)?;
            working = backend.fuse(working, moving).map_err(measure)?;
        }
        let a = backend.volume(host).map_err(measure)?;
        let b = backend.volume(reconstructed).map_err(measure)?;
        let common = backend
            .common_volume(host, reconstructed)
            .map_err(measure)?;
        if a.max(b) - common > (a.max(b) * 1e-7).max(1e-6) {
            return Err(fail(
                "the integral leaf split does not reconstruct the finished relaxed host".into(),
                "E0736",
            ));
        }
        if !backend.valid_single_solid(working).map_err(measure)? {
            return Err(fail(
                "working leaf and rigid host do not form one solid".into(),
                "E0845",
            ));
        }
        views.push(LeafView {
            member,
            host: lf.host,
            host_span,
            rigid,
            working,
        });
    }
    Ok(views)
}

pub(crate) fn apply_working_members(
    design: &Design,
    graph: &AssemblyGraph,
    solved: &SolveResult,
    placements: &mut Placements,
    working: bool,
    backend: &mut impl GeometryBackend,
) -> Result<(), Diagnostic> {
    if design.printed_leaves.is_empty() {
        return Ok(());
    }
    let members: Vec<_> = graph
        .parts
        .iter()
        .map(|p| crate::geom::placement_of(placements, p.shape))
        .collect();
    let poses = super::resolve_finished_poses(design, graph, solved, &members, backend);
    if let Some(d) = poses.diagnostics.into_iter().next() {
        return Err(d);
    }
    let views = leaf_views(
        design,
        &solved.placements,
        &poses.general,
        &members,
        backend,
    )?;
    let relaxed = (working && !views.is_empty()).then(|| placements.clone());
    for view in views {
        for (_, handle) in placements.iter_mut().filter(|(id, _)| *id == view.host) {
            *handle = if working { view.working } else { view.rigid };
        }
    }
    if let Some(relaxed) = relaxed {
        crate::geom::recompose_placed_unions(design, backend, &relaxed, placements);
    }
    Ok(())
}

/// Clearance of a direct affine interval. All relative frames have the same
/// rotation. Each box covers a section strip over the full deflection range,
/// including its axial shift and the fitted-sweep allowance. The pad is tested
/// separately under its verified planar footprint.
pub(crate) fn leaf_clear(
    backend: &mut impl GeometryBackend,
    leaf: Leaf,
    heights: [f64; 2],
    frames: [Transform; 2],
    obstacle: Handle,
    pad: bool,
) -> crate::geom::GeometryResult<bool> {
    let relative = frames[0].inverse().compose(&frames[1]);
    if !relative.rotation_is_identity() {
        return Ok(false);
    }
    let travel = relative.trans;
    let [h0, h1] = heights;
    let delta = heights.map(|h| leaf.nose - h);
    let maximum = delta[0].max(delta[1]);
    let obstacle = place(backend, obstacle, &frames[0].inverse())?;
    let bounds = backend.measure_bbox(obstacle)?;
    let eps = (0.001 * leaf.length).max(0.005);
    let mut occupied = |mut min: [f64; 3], mut max: [f64; 3]| {
        for (i, t) in travel.into_iter().enumerate().take(2) {
            min[i] += t.min(0.0);
            max[i] += t.max(0.0);
        }
        if (0..3).any(|i| max[i] <= bounds.min[i] || min[i] >= bounds.max[i]) {
            return Ok(false);
        }
        let [x, y, z] = std::array::from_fn(|i| max[i] - min[i]);
        let h = backend.box3(x, y, z)?;
        let h = place(
            backend,
            h,
            &Transform {
                trans: min,
                ..Transform::IDENTITY
            },
        )?;
        Ok::<_, GeometryError>(backend.common_volume(obstacle, h)? > 1e-6)
    };
    // Displacement is affine in height. Preserve that correlation with
    // obstacle travel when taking the z extrema at the interval ends.
    let section_dx = leaf.thickness * 0.75 * maximum / leaf.length + eps;
    let half_width = leaf.width / 2.0 + eps;
    for i in 0..16 {
        let x = f64::from(i) * leaf.length / 16.0;
        let end = f64::from(i + 1) * leaf.length / 16.0;
        let z = |x: f64| {
            [
                leaf.displacement(x, delta[0]),
                leaf.displacement(x, delta[1]) + travel[2],
            ]
        };
        let [z0, z1] = z(end);
        let low = z0.min(z1) - leaf.thickness / 2.0 - eps;
        let [z0, z1] = z(x);
        let high = z0.max(z1) + leaf.thickness / 2.0 + eps;
        if occupied(
            [(x - section_dx).max(0.0), -half_width, low],
            [end + section_dx, half_width, high],
        )? {
            return Ok(false);
        }
    }
    let top = h0.max(h1 + travel[2]);
    let bottom = h0.min(h1 + travel[2]) - 2.0 * leaf.nose;
    if occupied(
        [leaf.length - leaf.nose, -leaf.nose, bottom],
        [leaf.length + leaf.nose, leaf.nose, top],
    )? {
        return Ok(false);
    }
    if !pad {
        return Ok(true);
    }
    if (h0 - h1 - travel[2]).abs() > 1e-8 {
        return Ok(false);
    }
    let tol = SEAT_LINEAR_TOLERANCE;
    let [dx, dy] = [2.0 * tol + travel[0].abs(), 2.0 * tol + travel[1].abs()];
    let backing = backend.box3(dx, dy, tol)?;
    let backing = place(
        backend,
        backing,
        &Transform::translation(
            leaf.length - tol + travel[0].min(0.0),
            -tol + travel[1].min(0.0),
            h0,
        ),
    )?;
    Ok(backend.common_volume(obstacle, backing)? >= dx * dy * tol * (1.0 - 1e-6))
}
