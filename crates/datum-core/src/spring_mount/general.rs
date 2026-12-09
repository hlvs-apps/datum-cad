//! Bounded installation candidates for the general spring kinds.
use super::{shift, MountAction, Scene, Solid, SpringStep};
use crate::assembly::Transform;
use crate::diag::Diagnostic;
use crate::geom::{BBox, GeometryBackend, GeometryError, GeometryResult, Handle};
use crate::ir::Design;
use crate::mechanism::place;
use crate::spring::{
    seal::MountingPath,
    strip::{LengthUse, StripSpring},
    SEAT_LINEAR_TOLERANCE,
};
use crate::spring_pose::printed::{CoilPose, LeafPose};
use crate::spring_pose::{
    general::{self, dot, norm, scale, sub, Body, Pin},
    Envelope, GeneralPose,
};

const VOL_EPS: f64 = 1e-6;
type Keeper = [Option<usize>; 2];

pub(super) struct GeneralInstalled {
    pub pose: GeneralPose,
    body: Solid,
    mount: Mount,
}

enum Mount {
    Strip(StripSpring),
    Leaf(LeafPose, Solid),
    PrintedCoil(CoilPose),
    Ring(MountingPath),
    Hooks {
        pins: Box<[Pin; 2]>,
        keepers: [Keeper; 2],
    },
    Torsion,
}

impl GeneralInstalled {
    pub(super) fn new(
        design: &Design,
        pose: GeneralPose,
        body: Handle,
        members: &[Option<Handle>],
        backend: &mut impl GeometryBackend,
    ) -> Result<Self, Diagnostic> {
        let fail = |why: String| pose.diagnostic(design, why, "W0832");
        let body = Solid::new(backend, body).map_err(|e| fail(e.message))?;
        let mount = match pose.body {
            Body::Leaf(p) => {
                let mut scratch = Design::default();
                let span = design
                    .spring_sites
                    .get(pose.site.0)
                    .map(|s| s.span)
                    .unwrap_or(crate::span::Span::new(0, 0));
                let shape = p
                    .leaf
                    .working_span(&mut scratch, &p.leaf.relaxed_bend(), span);
                let (relaxed, _) =
                    crate::geom::lower_shape_to(&scratch, backend, shape).map_err(|d| {
                        fail(d.first().map_or_else(
                            || "relaxed leaf could not be built".into(),
                            |d| d.message.clone(),
                        ))
                    })?;
                let relaxed = place(backend, relaxed, &pose.frame).map_err(|e| fail(e.message))?;
                Mount::Leaf(
                    p,
                    Solid::new(backend, relaxed).map_err(|e| fail(e.message))?,
                )
            }
            Body::PrintedCoil(p) => Mount::PrintedCoil(p),
            Body::Flexure { .. } => {
                return Err(fail(
                    "living hinges must arrive as one pre-joined print".into(),
                ));
            }
            Body::Strip(_, spec) => Mount::Strip(spec),
            Body::Ring {
                ring,
                measured: Some(measured),
                ..
            } => Mount::Ring(
                measured
                    .mounting_path(ring)
                    .map_err(|e| pose.diagnostic(design, e.to_string(), e.code()))?,
            ),
            Body::Ring { .. } => return Err(fail("finished gland is unavailable".into())),
            Body::Extension(p) => {
                let pins = general::extension_pins(design, &pose, p, members, backend)?;
                let [a, b] = p.hooks();
                let keepers = [
                    general::pin_keepers(members, &pins[0], a, backend)
                        .map_err(|e| fail(e.message))?,
                    general::pin_keepers(members, &pins[1], b, backend)
                        .map_err(|e| fail(e.message))?,
                ];
                Mount::Hooks {
                    pins: Box::new(pins),
                    keepers,
                }
            }
            Body::Torsion { .. } => Mount::Torsion,
        };
        Ok(Self { pose, body, mount })
    }

    pub(super) fn installed(&self, present: &[bool]) -> bool {
        let ends = [self.pose.members.a, self.pose.members.b];
        if !ends.into_iter().all(|m| Scene::present(present, m)) {
            return false;
        }
        match self.mount {
            Mount::Hooks { keepers, .. } => keepers
                .into_iter()
                .flatten()
                .flatten()
                .all(|m| Scene::present(present, m)),
            _ => true,
        }
    }

    pub(super) fn is_torsion_hub(&self, present: &[bool], moving: usize) -> bool {
        matches!(self.mount, Mount::Torsion)
            && self.pose.members.b == moving
            && self.installed(present)
    }

    fn diag(&self, scene: &Scene<'_>, why: impl Into<String>, witnessed: bool) -> Diagnostic {
        self.pose
            .diagnostic(scene.design, why, if witnessed { "E0840" } else { "W0832" })
    }

    fn step(
        &self,
        action: MountAction,
        closer: usize,
        approach: [f64; 3],
        stroke: f64,
        peak_force: f64,
    ) -> SpringStep {
        SpringStep {
            action,
            site: self.pose.site.0,
            seat: self.pose.members.a,
            closer,
            seat_origin: self.pose.frame.trans,
            approach,
            stroke,
            peak_force,
            hub_entry_angle: None,
            guide_entries: Vec::new(),
            release_at_stop: None,
        }
    }

    fn leaf_path(
        &self,
        scene: &Scene<'_>,
        transition: Transition<'_>,
        leaf: LeafPose,
        backend: &mut impl GeometryBackend,
    ) -> Result<SpringStep, Diagnostic> {
        let Transition {
            present,
            moving,
            axis,
            travel,
            ..
        } = transition;
        let p = &self.pose;
        let up = p.frame.z_axis();
        let delta = leaf.leaf.travel(p.length);
        let fail = |why, witnessed| self.diag(scene, why, witnessed);
        if moving != p.members.b || norm(sub(up, axis)) * travel > 1e-6 {
            return Err(fail(
                "leaf mounting needs the pad to close along the leaf normal".into(),
                false,
            ));
        }
        if travel < delta {
            return Err(fail(
                "there is insufficient stroke to unload the printed leaf".into(),
                true,
            ));
        }
        let release = if scene.secured(present, p.members.a, p.members.b) {
            None
        } else {
            // A ranged rail with a proven seated stop can transfer the hold
            // to its keeper. This reuses the same stop proof as compression coils.
            Some(
                scene
                    .rail_release(
                        backend,
                        p.members,
                        p.frame,
                        [p.length, leaf.leaf.free_height() - SEAT_LINEAR_TOLERANCE],
                        present,
                        up,
                    )
                    .ok_or_else(|| {
                        fail(
                            "the printed leaf pad has no verified closure or release stop".into(),
                            false,
                        )
                    })?,
            )
        };
        let measure = |e: GeometryError| fail(e.message, false);
        let fixed = [p.frame; 2];
        let sliding = [p.frame, shift(p.frame, scale(up, -delta))];
        let heights = [p.length, leaf.leaf.free_height()];
        let clear = |backend: &mut _, body, frames, pad| {
            crate::spring_pose::printed::leaf_clear(backend, leaf.leaf, heights, frames, body, pad)
                .map_err(measure)
        };
        for (i, member) in scene.members.iter().enumerate() {
            if !Scene::present(present, i) {
                continue;
            }
            let pad = i == moving;
            if !clear(
                backend,
                member.handle,
                if pad { sliding } else { fixed },
                pad,
            )? {
                return Err(fail(
                    format!("leaf mounting envelope reaches member #{i}"),
                    false,
                ));
            }
            if pad
                && !crate::spring_pose::printed::leaf_clear(
                    backend,
                    leaf.leaf,
                    [leaf.leaf.free_height(); 2],
                    [sliding[1], shift(p.frame, scale(up, -travel))],
                    member.handle,
                    false,
                )
                .map_err(measure)?
            {
                return Err(fail(
                    "pad approach reaches the relaxed leaf outside its crown".into(),
                    false,
                ));
            }
        }
        if let Some(travel) = release.filter(|&travel| travel > 0.0) {
            for (i, member) in scene
                .members
                .iter()
                .enumerate()
                .filter(|(i, _)| !present[*i])
            {
                if !crate::spring_pose::printed::leaf_clear(
                    backend,
                    leaf.leaf,
                    [p.length, p.length + travel],
                    fixed,
                    member.handle,
                    false,
                )
                .map_err(measure)?
                {
                    return Err(fail(
                        format!("release of the leaf reaches later member #{i}"),
                        false,
                    ));
                }
            }
        }
        for h in scene
            .hardware
            .iter()
            .filter(|h| h.members.into_iter().all(|m| Scene::present(present, m)))
        {
            let solid = h
                .solid
                .ok_or_else(|| fail("the mounting hardware is unmeasured".into(), false))?;
            if !clear(backend, solid.handle, fixed, false)? {
                return Err(fail(
                    format!("leaf mounting envelope reaches hardware `{}`", h.name),
                    false,
                ));
            }
        }
        for other in scene
            .general
            .iter()
            .filter(|s| s.pose.site != p.site && s.installed(present))
        {
            // If one pad closes several leaves, they flex concurrently. The
            // other leaf's final shape alone cannot bound that interaction.
            let obstacle = match other.mount {
                Mount::Leaf(other_leaf, _) if other.pose.members.b == moving => {
                    let leaf = other_leaf.leaf;
                    let travel = leaf.travel(other.pose.length);
                    let margin = leaf.thickness.max(0.005);
                    let r = (0.5 * leaf.width).max(leaf.nose) + margin;
                    let min = [-leaf.nose - margin, -r, -travel - leaf.nose - margin];
                    let max = [
                        leaf.length + leaf.stem + leaf.nose + margin,
                        r,
                        leaf.free_height() + margin,
                    ];
                    let [x, y, z] = sub(max, min);
                    let envelope = backend.box3(x, y, z).map_err(measure)?;
                    place(
                        backend,
                        envelope,
                        &other
                            .pose
                            .frame
                            .compose(&Transform::translation(min[0], min[1], min[2])),
                    )
                    .map_err(measure)?
                }
                _ => other.body.handle,
            };
            if !clear(backend, obstacle, fixed, false)? {
                return Err(fail(
                    format!(
                        "leaf mounting envelope reaches spring #{}",
                        other.pose.site.0
                    ),
                    false,
                ));
            }
        }
        let mut step = self.step(
            MountAction::FlexLeaf,
            moving,
            scale(axis, -1.0),
            delta,
            leaf.leaf.force(leaf.material, p.length),
        );
        step.release_at_stop = release;
        Ok(step)
    }

    fn axial_path(
        &self,
        scene: &Scene<'_>,
        transition: Transition<'_>,
        backend: &mut impl GeometryBackend,
    ) -> Result<SpringStep, Diagnostic> {
        let Transition {
            present,
            moving,
            axis,
            travel,
            ..
        } = transition;
        let p = &self.pose;
        let fail = |why, witnessed| self.diag(scene, why, witnessed);
        if moving != p.members.b {
            return Err(fail(
                "the floor or first strip seat must precede the closing member".to_owned(),
                true,
            ));
        }
        let up = p.frame.z_axis();
        if norm(sub(up, axis)) * travel > 1e-6 {
            return Err(fail(
                "the measured closing stroke needs a straight axial approach".to_owned(),
                false,
            ));
        }
        if !scene.secured(present, p.members.a, p.members.b) {
            return Err(fail(
                "the closing member has no secured load path before release".to_owned(),
                false,
            ));
        }
        let mut entry_profile = None;
        let (action, stroke, peak, mut tube) = match self.mount {
            Mount::PrintedCoil(c) => {
                if c.guide.member != p.members.a
                    && !scene.secured(
                        &Scene::without(present, moving),
                        c.guide.member,
                        p.members.a,
                    )
                {
                    return Err(fail(
                        "printed coil guide must be fixed to the first seat during installation"
                            .into(),
                        false,
                    ));
                }
                (
                    MountAction::CompressPrintedCoil,
                    c.coil.free - p.length,
                    c.coil.force(p.length),
                    c.envelope(c.coil.free),
                )
            }
            Mount::Strip(s) => {
                let free = s.free_length();
                let installation = [p.length, free];
                let failure = |e: crate::spring::strip::StripError| {
                    p.diagnostic(scene.design, e.to_string(), e.code())
                };
                let proof = s
                    .prove(installation, LengthUse::Installation)
                    .map_err(failure)?;
                proof.check().map_err(failure)?;
                let envelope = s.envelope(installation).map_err(failure)?;
                let action = match s {
                    StripSpring::Disc(_) => MountAction::CompressDisc,
                    StripSpring::Wave(_) => MountAction::CompressWave,
                };
                (action, free - p.length, proof.force[1], envelope.tube)
            }
            Mount::Ring(path) => {
                let final_section = path
                    .section_at(p.length)
                    .map_err(|e| p.diagnostic(scene.design, e.to_string(), e.code()))?;
                let round = path.round_section();
                entry_profile = Some(Envelope {
                    inner_radius: round.inner_d() / 2.0,
                    outer_radius: round.inner_d() / 2.0 + round.width(),
                    length: round.height(),
                });
                let tube = Envelope {
                    inner_radius: final_section.inner_d() / 2.0,
                    outer_radius: final_section.inner_d() / 2.0 + final_section.width(),
                    length: round.height(),
                };
                (MountAction::SqueezeRing, path.lid_stroke(), 0.0, tube)
            }
            _ => return Err(fail("unsupported axial mounting recipe".to_owned(), false)),
        };
        if !stroke.is_finite() || travel < stroke {
            return Err(fail(
                format!("closure needs {stroke:.6} mm, available stroke is {travel:.6} mm"),
                true,
            ));
        }
        let measured = (|| {
            // The finished first and second supports are planes of contact.
            // During closure the stock remains between those planes. Check the
            // swept band against everything outside the documented terminals.
            tube.length = p.length + stroke;
            let sweep = tube.build(backend, &p.frame)?;
            let entry = entry_profile.unwrap_or(tube);
            let above = entry_travel(
                backend,
                p.frame,
                entry,
                &scene.members,
                &Scene::without(present, moving),
            )?;
            let entry = Envelope {
                length: entry.length + above,
                ..entry
            }
            .build(backend, &p.frame)?;
            let relative = tube.build(backend, &shift(p.frame, scale(up, -stroke)))?;
            for (i, member) in scene.members.iter().enumerate() {
                if !Scene::present(present, i) {
                    continue;
                }
                let hits = if i == moving {
                    overlap(backend, relative, member.handle)?
                } else {
                    overlap(backend, sweep, member.handle)?
                        || overlap(backend, entry, member.handle)?
                };
                if hits {
                    return Ok(Some(format!("installation envelope meets member #{i}")));
                }
            }
            scene.hardware_clear(backend, present, &[sweep, entry, relative])?;
            for other in scene
                .general
                .iter()
                .filter(|s| s.pose.site != p.site && s.installed(present))
            {
                if overlap(backend, sweep, other.body.handle)?
                    || overlap(backend, entry, other.body.handle)?
                {
                    return Ok(Some(format!(
                        "installation envelope meets spring #{}",
                        other.pose.site.0
                    )));
                }
            }
            for other in scene
                .springs
                .iter()
                .filter(|s| Scene::installed(s, present))
            {
                if overlap(backend, sweep, other.body.handle)?
                    || overlap(backend, entry, other.body.handle)?
                {
                    return Ok(Some(format!(
                        "installation envelope meets spring #{}",
                        other.pose.site.0
                    )));
                }
            }
            Ok(None)
        })()
        .map_err(|e: GeometryError| fail(e.message, false))?;
        if let Some(why) = measured {
            return Err(fail(why, false));
        }
        Ok(self.step(action, moving, scale(up, -1.0), stroke, peak))
    }

    fn hook_path(
        &self,
        scene: &Scene<'_>,
        pins: &[Pin; 2],
        keepers: [Keeper; 2],
        transition: Transition<'_>,
        backend: &mut impl GeometryBackend,
    ) -> Result<SpringStep, Diagnostic> {
        let Transition {
            present,
            moving,
            axis,
            travel,
            ..
        } = transition;
        let fail = |why, witnessed| self.diag(scene, why, witnessed);
        let Body::Extension(p) = self.pose.body else {
            return Err(fail(
                "extension hook geometry is unavailable".to_owned(),
                false,
            ));
        };
        let path = p
            .hook_on()
            .map_err(|e| self.pose.diagnostic(scene.design, e.to_string(), e.code()))?;
        let Some(end) = [0, 1]
            .into_iter()
            .find(|&side| keepers.iter().all(|k| k[side] == Some(moving)))
        else {
            return Err(fail(
                "hook-on needs one removable keeper at the same end of both pins".to_owned(),
                false,
            ));
        };
        if moving == self.pose.members.a || moving == self.pose.members.b {
            return Err(fail(
                "both finished pins must be present before hook-on".to_owned(),
                false,
            ));
        }
        if !scene.secured(present, self.pose.members.a, self.pose.members.b) {
            return Err(fail(
                "both pins must be secured before releasing extension preload".to_owned(),
                false,
            ));
        }
        let side = if end == 0 { -1.0 } else { 1.0 };
        let direction = self.pose.frame.apply_dir(scale(path.pin_axes[0], side));
        if dot(axis, direction) < 1.0 - 1e-7 {
            return Err(fail(
                "the common hook keeper needs an axial approach".to_owned(),
                false,
            ));
        }
        if travel <= 0.0 {
            return Err(fail("hook keeper travel is unmeasured".to_owned(), false));
        }
        let absent = &Scene::without(present, moving);
        let measured = (|| {
            let free = entry_travel(
                backend,
                pins[0].frame,
                Envelope {
                    inner_radius: 0.0,
                    outer_radius: 1.0,
                    length: 0.0,
                },
                &scene.members,
                absent,
            )?;
            let reach = free
                + norm(sub(self.body.bounds.max, self.body.bounds.min))
                + pins[0].span[0].abs().max(pins[0].span[1].abs())
                + path.stroke;
            let swept = swept_box(backend, self.body.bounds, scale(direction, reach))?;
            for (i, member) in scene.members.iter().enumerate() {
                if !Scene::present(absent, i) {
                    continue;
                }
                let hit = match [self.pose.members.a, self.pose.members.b]
                    .iter()
                    .position(|m| *m == i)
                {
                    Some(pin_index) => {
                        let pin = &pins[pin_index];
                        let [lo, hi] = pin.span;
                        let corridor = Envelope {
                            inner_radius: 0.0,
                            outer_radius: pin.radius,
                            length: hi - lo,
                        };
                        let pin_solid = corridor.build(
                            backend,
                            &pin.frame.compose(&Transform::translation(0.0, 0.0, lo)),
                        )?;
                        let rest = backend.cut(member.handle, pin_solid)?;
                        let crossing = Envelope {
                            length: hi - lo + 2.0 * reach,
                            ..corridor
                        };
                        let extended = crossing.build(
                            backend,
                            &pin.frame
                                .compose(&Transform::translation(0.0, 0.0, lo - reach)),
                        )?;
                        overlap(backend, self.body.handle, extended)?
                            || overlap(backend, swept, rest)?
                    }
                    None => overlap(backend, swept, member.handle)?,
                };
                if hit {
                    return Ok(Some(format!("hook-on path meets member #{i}")));
                }
            }
            scene.hardware_clear(backend, absent, &[swept])?;
            for other in scene
                .general
                .iter()
                .filter(|s| s.pose.site != self.pose.site && s.installed(absent))
            {
                if overlap(backend, swept, other.body.handle)? {
                    return Ok(Some(format!(
                        "hook-on path crosses spring #{}",
                        other.pose.site.0
                    )));
                }
            }
            for other in scene.springs.iter().filter(|s| Scene::installed(s, absent)) {
                if overlap(backend, swept, other.body.handle)? {
                    return Ok(Some(format!(
                        "hook-on path crosses spring #{}",
                        other.pose.site.0
                    )));
                }
            }
            // The keeper moves away from both coils along the common entry
            // direction in withdrawal. Its conservative swept box must clear.
            let keeper = scene
                .members
                .get(moving)
                .ok_or_else(|| GeometryError::new("keeper solid is missing"))?;
            let keeper_sweep = swept_box(backend, keeper.bounds, scale(axis, travel))?;
            if overlap(backend, keeper_sweep, self.body.handle)? {
                return Ok(Some("the keeper approach crosses the spring".to_owned()));
            }
            Ok(None)
        })()
        .map_err(|e: GeometryError| fail(e.message, false))?;
        if let Some(why) = measured {
            return Err(fail(why, false));
        }
        Ok(self.step(
            MountAction::HookOn,
            moving,
            scale(direction, -1.0),
            path.stroke,
            path.peak_force,
        ))
    }
    /// Slide on the relaxed coil, hold A, wind with the hub removed, then
    /// close the hub axially while holding B. Slot covers can be added later
    /// if their actual insertion clears the mounted spring.
    fn leg_path(
        &self,
        scene: &Scene<'_>,
        transition: Transition<'_>,
        backend: &mut impl GeometryBackend,
    ) -> Result<SpringStep, Diagnostic> {
        use crate::spring::wire_ends::TorsionSpan;
        let Transition {
            present,
            moving,
            axis,
            travel,
            ..
        } = transition;
        let p = &self.pose;
        let fail = |why: String| self.diag(scene, why, false);
        let Body::Torsion { ref pose, legs, .. } = p.body else {
            return Err(fail("torsional mounting geometry is missing".into()));
        };
        let path = pose
            .leg_wind()
            .map_err(|e| p.diagnostic(scene.design, e.to_string(), e.code()))?;
        let coil_axis = TorsionSpan::axis(**pose, p.frame);
        let axial = dot(coil_axis.z_axis(), axis);
        if moving != p.members.b || axial.abs() < 1.0 - 1e-8 || travel <= 0.0 {
            return Err(fail(
                "leg capture needs a straight axial hub approach in this winding protocol".into(),
            ));
        }
        let installed = &Scene::without(present, moving);
        let reach = entry_travel(
            backend,
            coil_axis,
            Envelope {
                inner_radius: 0.0,
                outer_radius: 1.0,
                length: 0.0,
            },
            &scene.members,
            installed,
        )
        .map_err(|e| fail(e.message))?
            + norm(sub(self.body.bounds.max, self.body.bounds.min));
        let relaxed = TorsionSpan::new(pose.spec(), [0.0; 2]).map_err(|e| fail(e.to_string()))?;
        let wound =
            TorsionSpan::new(pose.spec(), [path.wind[1]; 2]).map_err(|e| fail(e.to_string()))?;
        let clear = |backend: &mut _, span: &TorsionSpan, slide, obstacle, slot| {
            general::torsion_clear(backend, span, coil_axis, 0.0, [0.0, slide], obstacle, slot)
        };
        let mark = backend.arena_mark();
        let try_path = (|| {
            let hubs = scene
                .members
                .get(moving)
                .ok_or_else(|| GeometryError::new("finished torsion hub is unavailable"))?;
            let carried_hardware = scene
                .hardware
                .iter()
                .filter(|h| h.members.into_iter().all(|m| Scene::present(installed, m)))
                .map(|h| {
                    h.solid.map(|s| s.handle).ok_or_else(|| {
                        GeometryError::new(format!("hardware `{}` is unmeasured", h.name))
                    })
                });
            let members = scene
                .members
                .iter()
                .enumerate()
                .filter(|(i, _)| Scene::present(installed, *i))
                .map(|(_, m)| Ok(m.handle));
            let other_coils = scene
                .springs
                .iter()
                .filter(|s| Scene::installed(s, installed))
                .map(|s| Ok(s.body.handle));
            let other_springs = scene
                .general
                .iter()
                .filter(|s| s.pose.site != p.site && s.installed(installed))
                .map(|s| Ok(s.body.handle));
            let obstacles = members
                .chain(carried_hardware)
                .chain(other_coils)
                .chain(other_springs)
                .collect::<GeometryResult<Vec<_>>>()?;
            for &obstacle in &obstacles {
                if !clear(
                    backend,
                    &relaxed,
                    axial * reach,
                    obstacle,
                    Some((0, legs[0])),
                )? {
                    return Err(GeometryError::new(
                        "relaxed axle entry crosses a finished obstacle",
                    ));
                }
            }
            let prewind = (|| {
                for i in 0..16 {
                    let winds = [i, i + 1].map(|j| path.wind[1] * f64::from(j) / 16.0);
                    let span = TorsionSpan::new(pose.spec(), winds)
                        .map_err(|e| GeometryError::new(e.to_string()))?;
                    for &obstacle in &obstacles {
                        if !clear(backend, &span, 0.0, obstacle, Some((0, legs[0])))? {
                            return Ok(false);
                        }
                    }
                }
                clear(
                    backend,
                    &wound,
                    -axial * travel,
                    hubs.handle,
                    Some((1, legs[1])),
                )
            })();
            if transition.rigid_clear && prewind == Ok(true) {
                return Ok((None, path.peak_torque));
            }
            self.hub_first(
                scene,
                backend,
                coil_axis,
                transition,
                &obstacles,
                hubs.handle,
                **pose,
            )?
            .map(|(entry, torque)| (Some(entry), torque))
            .ok_or_else(|| {
                GeometryError::new(
                    "could not prove either prewind and axial closure or hub-first winding",
                )
            })
        })();
        backend.arena_truncate(mark).map_err(|e| fail(e.message))?;
        let (entry, torque) = try_path.map_err(|e| fail(e.message))?;
        let mut step = self.step(
            MountAction::WindLegs,
            moving,
            scale(axis, -1.0),
            path.wind[1],
            torque,
        );
        step.hub_entry_angle = entry;
        Ok(step)
    }
    /// Slide in at a parked angle, take up the initial wind while the hub
    /// stays parked, then turn the captured spring and hub together.
    #[allow(clippy::too_many_arguments)]
    fn hub_first(
        &self,
        scene: &Scene<'_>,
        backend: &mut impl GeometryBackend,
        axis: Transform,
        transition: Transition<'_>,
        obstacles: &[Handle],
        hub: Handle,
        pose: crate::spring::wire_ends::TorsionPose,
    ) -> GeometryResult<Option<(f64, f64)>> {
        use crate::spring::{wire_ends::TorsionSpan, SpringBindings};
        let Some(site) = scene.design.spring_sites.get(self.pose.site.0) else {
            return Ok(None);
        };
        let Ok(joint) = SpringBindings::new(scene.design, scene.graph).pivot(site) else {
            return Ok(None);
        };
        let Some((lo, hi)) = scene.design.mech_joints.get(joint).and_then(|j| j.range) else {
            return Ok(None);
        };
        let Some(q) = scene
            .solved
            .coords
            .get(joint)
            .and_then(|c| c.first())
            .copied()
        else {
            return Ok(None);
        };
        let relative = self.pose.frames[0].inverse().compose(&axis);
        if relative.trans[0].hypot(relative.trans[1]) > 1e-8
            || norm(sub(relative.z_axis(), [0.0, 0.0, 1.0])) > 1e-8
        {
            return Ok(None);
        }
        let spin = axis.z_axis();
        let displacement = dot(spin, transition.axis) * transition.travel;
        // A rigid hub cover present during the turn would need its own rigid
        // motion and insertion proof. The search can install it afterward.
        let Body::Torsion {
            ref slot_members,
            legs,
            ..
        } = self.pose.body
        else {
            return Ok(None);
        };
        let [_, hub_side] = slot_members.as_ref();
        if hub_side
            .iter()
            .any(|&i| i != self.pose.members.b && Scene::present(transition.present, i))
            || scene.hardware.iter().any(|h| {
                h.members.contains(&self.pose.members.b)
                    && h.members
                        .into_iter()
                        .all(|i| Scene::present(transition.present, i))
            })
        {
            return Ok(None);
        }
        let relaxed = TorsionSpan::new(pose.spec(), [0.0; 2])
            .map_err(|e| GeometryError::new(e.to_string()))?;
        for entry in [lo, hi, 0.5 * (lo + hi), q] {
            let turn = entry - q;
            if turn == 0.0 && !transition.rigid_clear {
                continue;
            }
            let peak = pose.wind().max(pose.wind() + turn);
            let Ok(entry_pose) = pose.spec().at(pose.wind() + turn) else {
                continue;
            };
            if entry_pose.wind() <= 0.0 || entry_pose.leg_wind().is_err() {
                continue;
            }
            let mark = backend.arena_mark();
            let candidate = (|| {
                if !general::torsion_clear(
                    backend,
                    &relaxed,
                    axis,
                    0.0,
                    [-turn, -displacement],
                    hub,
                    Some((1, legs[1])),
                )? {
                    return Ok(false);
                }
                let parked =
                    crate::insertion::rotate_about_axis(backend, hub, spin, axis.trans, turn)?;
                if turn != 0.0 {
                    let [dx, dy, dz] = scale(transition.axis, transition.travel);
                    let prism = backend.prism_solid(parked, dx, dy, dz)?;
                    for &obstacle in obstacles {
                        if overlap(backend, prism, obstacle)? {
                            return Ok(false);
                        }
                    }
                    if !hub_turn_clear(backend, hub, obstacles, axis, turn)? {
                        return Ok(false);
                    }
                }
                for i in 0..32 {
                    let wind = |j| entry_pose.wind() * f64::from(j) / 32.0;
                    let span = TorsionSpan::new(pose.spec(), [wind(i), wind(i + 1)])
                        .map_err(|e| GeometryError::new(e.to_string()))?;
                    if !general::torsion_clear(
                        backend,
                        &span,
                        axis,
                        0.0,
                        [-turn, 0.0],
                        hub,
                        Some((1, legs[1])),
                    )? {
                        return Ok(false);
                    }
                    for &obstacle in obstacles {
                        if !general::torsion_clear(
                            backend,
                            &span,
                            axis,
                            0.0,
                            [0.0; 2],
                            obstacle,
                            Some((0, legs[0])),
                        )? {
                            return Ok(false);
                        }
                    }
                }
                let [from, to] = [entry_pose.wind().min(pose.wind()), peak];
                for i in 0..32 {
                    let wind = |j| from + (to - from) * f64::from(j) / 32.0;
                    let span = TorsionSpan::new(pose.spec(), [wind(i), wind(i + 1)])
                        .map_err(|e| GeometryError::new(e.to_string()))?;
                    let offset = pose.wind() - span.mid.wind();
                    if !general::torsion_clear(
                        backend,
                        &span,
                        axis,
                        1.0,
                        [offset, 0.0],
                        hub,
                        Some((1, legs[1])),
                    )? {
                        return Ok(false);
                    }
                    for &obstacle in obstacles {
                        if !general::torsion_clear(
                            backend,
                            &span,
                            axis,
                            0.0,
                            [0.0; 2],
                            obstacle,
                            Some((0, legs[0])),
                        )? {
                            return Ok(false);
                        }
                    }
                }
                Ok::<_, GeometryError>(true)
            })();
            backend.arena_truncate(mark)?;
            if candidate.unwrap_or(false) {
                return Ok(Some((turn, pose.spec().angular_rate() * peak)));
            }
        }
        Ok(None)
    }
}

#[derive(Clone, Copy)]
pub(super) struct Transition<'a> {
    pub(super) present: &'a [bool],
    pub(super) moving: usize,
    pub(super) axis: [f64; 3],
    pub(super) travel: f64,
    pub(super) rigid_clear: bool,
}

impl Scene<'_> {
    /// The second leg of a non-closing withdrawal starts at its first
    /// bend. Every active spring stays in its seated pose during this leg.
    pub(crate) fn check_departure(
        &self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        moving: usize,
        (first, length): ([f64; 3], f64),
        second: [f64; 3],
        travel: f64,
    ) -> Result<(), Diagnostic> {
        use crate::discharge::Status;

        let start = scale(first, length);
        let member = self.members[moving];
        let corner_box = BBox {
            min: std::array::from_fn(|k| member.bounds.min[k] + start[k]),
            max: std::array::from_fn(|k| member.bounds.max[k] + start[k]),
        };
        let swept = swept_bounds(corner_box, scale(second, travel));
        let clear_box = |bounds| {
            crate::assembly_collision::box_separation(&swept, &bounds).is_some_and(|gap| gap > 0.0)
        };
        let mut corner = None;
        let mut test = |backend: &mut _, obstacle: Solid| {
            let moving = match corner {
                Some(h) => h,
                None => {
                    let h = place(backend, member.handle, &shift(Transform::IDENTITY, start))?;
                    corner = Some(h);
                    h
                }
            };
            Ok::<_, GeometryError>(crate::insertion::continuous_translation_status(
                backend,
                moving,
                obstacle.handle,
                (corner_box, obstacle.bounds),
                second,
                travel,
            ))
        };
        for s in self.springs.iter().filter(|s| Self::installed(s, present)) {
            let frame = &s.pose.mount_frames[0];
            let bounds = s.envelope.bounds(frame);
            if clear_box(bounds) {
                continue;
            }
            let clearance = s
                .envelope
                .build(backend, frame)
                .and_then(|handle| test(backend, Solid { handle, bounds }));
            if !matches!(clearance, Ok(Status::Pass)) {
                return Err(self.diagnostic(
                    &s.pose,
                    "member withdrawal",
                    format!("the second leg of member #{moving} could not clear the compression spring's bow allowance"),
                    false,
                ));
            }
        }
        for s in &self.general {
            let obstacle = if s.installed(present) {
                Some(s.body)
            } else {
                match s.mount {
                    Mount::Leaf(_, leaf) if present[s.pose.members.a] => Some(leaf),
                    _ => None,
                }
            };
            let Some(obstacle) = obstacle.filter(|s| !clear_box(s.bounds)) else {
                continue;
            };
            match test(backend, obstacle) {
                Ok(Status::Pass) => {}
                Ok(Status::Fail) => return Err(s.diag(
                    self, format!("the second leg of member #{moving} collides with the spring"), true,
                )),
                Ok(Status::Indeterminate) | Err(_) => return Err(s.diag(
                    self, format!("spring clearance along the second leg of member #{moving} could not be certified"), false,
                )),
            }
        }
        Ok(())
    }

    pub(super) fn general_transition(
        &self,
        backend: &mut impl GeometryBackend,
        transition: Transition<'_>,
        steps: &mut Vec<SpringStep>,
    ) -> Result<(), Diagnostic> {
        let Transition {
            present,
            moving,
            axis,
            travel,
            ..
        } = transition;
        let after = &Scene::without(present, moving);
        for s in &self.general {
            let Mount::Leaf(_, leaf) = s.mount else {
                continue;
            };
            let m = s.pose.members;
            if !Self::present(present, m.a) || Self::present(present, m.b) {
                continue;
            }
            let fail = |e: GeometryError| s.diag(self, e.message, false);
            let delta = scale(axis, travel);
            if moving == m.a {
                let sweep = swept_box(backend, leaf.bounds, delta).map_err(fail)?;
                for (i, fixed) in self.members.iter().enumerate() {
                    if i != moving
                        && Self::present(present, i)
                        && overlap(backend, sweep, fixed.handle).map_err(fail)?
                    {
                        return Err(s.diag(
                            self,
                            "host insertion crosses another member with its relaxed leaf",
                            false,
                        ));
                    }
                }
                self.hardware_clear(backend, present, &[sweep])
                    .map_err(fail)?;
            } else if let Some(member) = self.members.get(moving) {
                if crate::assembly_collision::box_separation(
                    &swept_bounds(member.bounds, delta),
                    &leaf.bounds,
                )
                .is_some_and(|gap| gap > 0.0)
                {
                    continue;
                }
                let sweep = swept_box(backend, member.bounds, delta).map_err(fail)?;
                if overlap(backend, sweep, leaf.handle).map_err(fail)? {
                    return Err(s.diag(
                        self,
                        "member insertion reaches the relaxed leaf before the pad is installed",
                        false,
                    ));
                }
            }
        }
        for (index, s) in self
            .general
            .iter()
            .enumerate()
            .filter(|(_, s)| s.installed(present))
        {
            self.general_hardware_entry(backend, present, moving, s)
                .map_err(|e| s.diag(self, e.message, false))?;
            let step = if s.installed(after) {
                let Some(member) = self.members.get(moving) else {
                    continue;
                };
                let delta = scale(axis, travel);
                if crate::assembly_collision::box_separation(
                    &swept_bounds(member.bounds, delta),
                    &s.body.bounds,
                )
                .is_some_and(|gap| gap > 0.0)
                {
                    continue;
                }
                let key = (index, moving, delta.map(f64::to_bits));
                let known = self.approach.borrow().get(&key).cloned();
                let result = match known {
                    Some(r) => r.map_err(GeometryError::new),
                    None => {
                        let r = self.approach_meets(backend, s, member, delta);
                        self.approach
                            .borrow_mut()
                            .insert(key, r.as_ref().copied().map_err(|e| e.message.clone()));
                        r
                    }
                };
                match result {
                    Ok(false) => continue,
                    Ok(true) => {
                        return Err(s.diag(
                            self,
                            format!("later approach of member #{moving} meets the spring envelope"),
                            false,
                        ));
                    }
                    Err(e) => return Err(s.diag(self, e.message, false)),
                }
            } else {
                match s.mount {
                    Mount::Leaf(leaf, _) => s.leaf_path(self, transition, leaf, backend)?,
                    Mount::PrintedCoil(_) | Mount::Strip(_) | Mount::Ring(_) => {
                        s.axial_path(self, transition, backend)?
                    }
                    Mount::Hooks { ref pins, keepers } => {
                        s.hook_path(self, pins, keepers, transition, backend)?
                    }
                    Mount::Torsion => s.leg_path(self, transition, backend)?,
                }
            };
            steps.push(step);
        }
        Ok(())
    }

    /// Whether `member`'s withdrawal (its box swept by `delta`) meets the installed general
    /// spring `s`. Where the box meets it, the member's certified straight sweep decides (a rod
    /// withdrawn through the coil around it: its box's corners reach into the coil, the rod
    /// does not); a sweep that cannot be certified clear leaves the box's verdict. For a torsion
    /// spring the box swept in each leg's slot frame must meet it first.
    fn approach_meets(
        &self,
        backend: &mut impl GeometryBackend,
        s: &GeneralInstalled,
        member: &super::Solid,
        delta: [f64; 3],
    ) -> GeometryResult<bool> {
        let hit = swept_box(backend, member.bounds, delta)
            .and_then(|h| overlap(backend, h, s.body.handle))?;
        if !hit {
            return Ok(false);
        }
        let Body::Torsion { legs, .. } = &s.pose.body else {
            // The member's sampled straight sweep against the spring body — how every rigid
            // withdrawal pair is certified ([`crate::insertion::sweep_pair`]); unmeasured keeps
            // the box's verdict.
            let travel = norm(delta);
            if !(travel.is_finite() && travel > 0.0) {
                return Ok(true);
            }
            let axis = delta.map(|d| d / travel);
            let status = crate::insertion::sweep_pair(
                backend,
                member.handle,
                Some(&member.bounds),
                axis,
                travel,
                crate::insertion::sample_count(travel),
                s.body.handle,
                Some(&s.body.bounds),
                false,
                VOL_EPS,
            );
            return Ok(status != crate::discharge::Status::Pass);
        };
        for &slot in legs {
            let inverse = slot.inverse();
            let local = place(backend, member.handle, &inverse)?;
            let bounds = backend.measure_bbox_tight(local)?;
            let sweep = swept_box(backend, bounds, inverse.apply_dir(delta))?;
            let spring = place(backend, s.body.handle, &inverse)?;
            if !overlap(backend, sweep, spring)? {
                return Ok(false);
            }
        }
        let [dx, dy, dz] = delta;
        let sweep = backend.prism_solid(member.handle, dx, dy, dz)?;
        overlap(backend, sweep, s.body.handle)
    }

    fn general_hardware_entry(
        &self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        moving: usize,
        spring: &GeneralInstalled,
    ) -> GeometryResult<()> {
        for h in self.hardware.iter().filter(|h| {
            h.members.contains(&moving) && h.members.into_iter().all(|m| Self::present(present, m))
        }) {
            let (Some(solid), Some(frame)) = (h.solid, h.axis) else {
                return Err(GeometryError::new(format!(
                    "approach of hardware `{}` is unmeasured",
                    h.name
                )));
            };
            let inverse = frame.inverse();
            let mut radius = 0.0_f64;
            let mut low = f64::INFINITY;
            for [x, y, z] in super::corners(solid.bounds).map(|p| inverse.apply(p)) {
                radius = radius.max(x.hypot(y));
                low = low.min(z);
            }
            let high = super::corners(spring.body.bounds)
                .into_iter()
                .map(|p| inverse.apply(p)[2])
                .fold(low, f64::max);
            if high > low {
                let swept = Envelope {
                    inner_radius: 0.0,
                    outer_radius: radius,
                    length: high - low,
                };
                let hdl = swept.build(
                    backend,
                    &frame.compose(&Transform::translation(0.0, 0.0, low)),
                )?;
                if overlap(backend, hdl, spring.body.handle)? {
                    return Err(GeometryError::new(format!(
                        "approach of hardware `{}` meets the spring envelope",
                        h.name
                    )));
                }
            }
        }
        Ok(())
    }

    fn hardware_clear(
        &self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        swept: &[Handle],
    ) -> GeometryResult<()> {
        for h in &self.hardware {
            if h.members.iter().all(|&m| Self::present(present, m)) {
                let solid = h.solid.ok_or_else(|| {
                    GeometryError::new(format!("hardware `{}` is unmeasured", h.name))
                })?;
                for &probe in swept {
                    if overlap(backend, probe, solid.handle)? {
                        return Err(GeometryError::new(format!(
                            "installation envelope meets hardware `{}`",
                            h.name
                        )));
                    }
                }
            }
        }
        Ok(())
    }
}

/// A point of the rigid hub travels at most R times the angle to the midpoint.
/// A larger measured distance proves the entire angular segment unobstructed.
fn hub_turn_clear(
    backend: &mut impl GeometryBackend,
    hub: Handle,
    obstacles: &[Handle],
    axis: Transform,
    turn: f64,
) -> GeometryResult<bool> {
    let radius = crate::joint::reach_from(axis.trans, &backend.measure_bbox_tight(hub)?);
    let mut pending = vec![(0.0, turn, 0)];
    for _ in 0..256 {
        let Some((a, b, depth)) = pending.pop() else {
            return Ok(true);
        };
        let mid = 0.5 * (a + b);
        let mark = backend.arena_mark();
        let clear = (|| {
            let at =
                crate::insertion::rotate_about_axis(backend, hub, axis.z_axis(), axis.trans, mid)?;
            for &obstacle in obstacles {
                if overlap(backend, at, obstacle)?
                    || backend.distance(at, obstacle)? <= radius * (a - b).abs() / 2.0 + 1e-6
                {
                    return Ok(false);
                }
            }
            Ok::<_, GeometryError>(true)
        })();
        backend.arena_truncate(mark)?;
        if !clear? {
            if depth >= 8 {
                return Ok(false);
            }
            pending.extend([(mid, b, depth + 1), (a, mid, depth + 1)]);
        }
    }
    Ok(pending.is_empty())
}

fn overlap(backend: &mut impl GeometryBackend, a: Handle, b: Handle) -> GeometryResult<bool> {
    let v = backend.common_volume(a, b)?;
    if v.is_finite() && v >= 0.0 {
        Ok(v > VOL_EPS)
    } else {
        Err(GeometryError::new("mounting overlap could not be measured"))
    }
}

fn swept_bounds(mut bounds: BBox, delta: [f64; 3]) -> BBox {
    for ((lo, hi), d) in bounds.min.iter_mut().zip(&mut bounds.max).zip(delta) {
        *lo += d.min(0.0);
        *hi += d.max(0.0);
    }
    bounds
}

fn swept_box(
    backend: &mut impl GeometryBackend,
    bounds: BBox,
    delta: [f64; 3],
) -> GeometryResult<Handle> {
    let b = swept_bounds(bounds, delta);
    let [x, y, z] = sub(b.max, b.min);
    let box_solid = backend.box3(x, y, z)?;
    let [x, y, z] = b.min;
    place(backend, box_solid, &Transform::translation(x, y, z))
}

fn entry_travel(
    backend: &mut impl GeometryBackend,
    frame: Transform,
    entry: Envelope,
    members: &[Solid],
    present: &[bool],
) -> GeometryResult<f64> {
    let mut above = entry.length;
    for (_, member) in members
        .iter()
        .enumerate()
        .filter(|(i, _)| Scene::present(present, *i))
    {
        let local = place(backend, member.handle, &frame.inverse())?;
        let bounds = backend.measure_bbox(local)?;
        above = above.max(bounds.max[2].abs()).max(bounds.min[2].abs());
    }
    if above.is_finite() {
        Ok(above + SEAT_LINEAR_TOLERANCE)
    } else {
        Err(GeometryError::new("available entry path is unmeasured"))
    }
}
