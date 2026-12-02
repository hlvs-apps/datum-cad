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
                let shape = p.leaf.working_span(&mut scratch, 0.0, span);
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

    pub(super) fn installed(&self, present: u64) -> bool {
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
            guide_entries: Vec::new(),
            release_at_stop: None,
        }
    }

    fn leaf_path(
        &self,
        scene: &Scene<'_>,
        transition: Transition,
        leaf: LeafPose,
        backend: &mut impl GeometryBackend,
    ) -> Result<SpringStep, Diagnostic> {
        let Transition {
            present,
            moving,
            axis,
            travel,
        } = transition;
        let p = &self.pose;
        let up = p.frame.z_axis();
        let delta = leaf.leaf.nose - p.length;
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
                        [p.length, leaf.leaf.nose - SEAT_LINEAR_TOLERANCE],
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
        let heights = [p.length, leaf.leaf.nose];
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
                    [leaf.leaf.nose; 2],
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
            if !clear(backend, other.body.handle, fixed, false)? {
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
            leaf.leaf.rate(leaf.material) * delta,
        );
        step.release_at_stop = release;
        Ok(step)
    }

    fn axial_path(
        &self,
        scene: &Scene<'_>,
        transition: Transition,
        backend: &mut impl GeometryBackend,
    ) -> Result<SpringStep, Diagnostic> {
        let Transition {
            present,
            moving,
            axis,
            travel,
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
                    && !scene.secured(present & !(1 << moving), c.guide.member, p.members.a)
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
                present & !(1 << moving),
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
        transition: Transition,
        backend: &mut impl GeometryBackend,
    ) -> Result<SpringStep, Diagnostic> {
        let Transition {
            present,
            moving,
            axis,
            travel,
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
        let absent = present & !(1 << moving);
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
    /// Hold the coil at the checked closing wind outside the assembly, slide
    /// onto the axle, then engage the closing leg as its rigid owner comes in.
    /// The kernel sweeps the obstacles in the coil frame so the narrow slots
    /// and mandrel void remain available in the proof.
    fn leg_path(
        &self,
        scene: &Scene<'_>,
        transition: Transition,
        backend: &mut impl GeometryBackend,
    ) -> Result<SpringStep, Diagnostic> {
        let Transition {
            present,
            moving,
            axis,
            travel,
        } = transition;
        let p = &self.pose;
        let fail = |why: String| self.diag(scene, why, false);
        let Body::Torsion { ref pose, .. } = p.body else {
            return Err(fail("torsional mounting geometry is missing".into()));
        };
        let path = pose
            .leg_wind()
            .map_err(|e| p.diagnostic(scene.design, e.to_string(), e.code()))?;
        let up = p.frame.apply_dir(path.axle_axis);
        if moving != p.members.b || dot(up, axis).abs() < 1.0 - 1e-8 || travel <= 0.0 {
            return Err(fail(
                "leg capture needs a straight axial hub approach in this winding protocol".into(),
            ));
        }
        let installed = present & !(1 << moving);
        let reach = entry_travel(
            backend,
            p.frame,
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
        let swept = swept_box(backend, self.body.bounds, scale(axis, reach))
            .map_err(|e| fail(e.message))?;
        let clearance = (|| {
            for (i, member) in scene.members.iter().enumerate() {
                if !Scene::present(present, i) {
                    continue;
                }
                let delta = if i == moving {
                    scale(axis, travel)
                } else {
                    scale(axis, -reach)
                };
                // Build the exact sweep only when the swept bounding boxes
                // could intersect. This also keeps large unconnected walls
                // out of the expensive swept-solid kernel operation.
                let envelope = swept_box(backend, member.bounds, delta)?;
                if overlap(backend, self.body.handle, envelope)? {
                    let [x, y, z] = delta;
                    let obstruction = backend.prism_solid(member.handle, x, y, z)?;
                    if overlap(backend, self.body.handle, obstruction)? {
                        return Ok(Some(format!(
                            "axle entry or leg engagement crosses member #{i}"
                        )));
                    }
                }
            }
            scene.hardware_clear(backend, installed, &[swept])?;
            for other in scene
                .general
                .iter()
                .filter(|s| s.pose.site != p.site && s.installed(present))
            {
                if overlap(backend, swept, other.body.handle)? {
                    return Ok(Some(format!(
                        "axle entry crosses spring #{}",
                        other.pose.site.0
                    )));
                }
            }
            for other in scene
                .springs
                .iter()
                .filter(|s| Scene::installed(s, present))
            {
                if overlap(backend, swept, other.body.handle)? {
                    return Ok(Some(format!(
                        "axle entry crosses spring #{}",
                        other.pose.site.0
                    )));
                }
            }
            Ok(None)
        })()
        .map_err(|e: GeometryError| fail(e.message))?;
        if let Some(why) = clearance {
            // A different strategy may allow the spring to wind in place
            // while fitting the legs. This search has not ruled it out.
            return Err(fail(why));
        }
        Ok(self.step(
            MountAction::WindLegs,
            moving,
            scale(axis, -1.0),
            path.wind[1],
            path.peak_torque,
        ))
    }
}

#[derive(Clone, Copy)]
struct Transition {
    present: u64,
    moving: usize,
    axis: [f64; 3],
    travel: f64,
}

impl Scene<'_> {
    pub(super) fn general_transition(
        &self,
        backend: &mut impl GeometryBackend,
        present: u64,
        moving: usize,
        axis: [f64; 3],
        travel: f64,
        steps: &mut Vec<SpringStep>,
    ) -> Result<(), Diagnostic> {
        let after = present & !(1 << moving);
        let transition = Transition {
            present,
            moving,
            axis,
            travel,
        };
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
        for s in self.general.iter().filter(|s| s.installed(present)) {
            self.general_hardware_entry(backend, present, moving, s)
                .map_err(|e| s.diag(self, e.message, false))?;
            let step = if s.installed(after) {
                let Some(member) = self.members.get(moving) else {
                    continue;
                };
                let result = swept_box(backend, member.bounds, scale(axis, travel))
                    .and_then(|h| overlap(backend, h, s.body.handle));
                match result {
                    Ok(false) => continue,
                    Ok(true) => {
                        return Err(s.diag(
                            self,
                            format!("later approach of member #{moving} meets the spring envelope"),
                            false,
                        ))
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

    fn general_hardware_entry(
        &self,
        backend: &mut impl GeometryBackend,
        present: u64,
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
        present: u64,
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

fn overlap(backend: &mut impl GeometryBackend, a: Handle, b: Handle) -> GeometryResult<bool> {
    let v = backend.common_volume(a, b)?;
    if v.is_finite() && v >= 0.0 {
        Ok(v > VOL_EPS)
    } else {
        Err(GeometryError::new("mounting overlap could not be measured"))
    }
}

fn swept_box(
    backend: &mut impl GeometryBackend,
    mut b: BBox,
    delta: [f64; 3],
) -> GeometryResult<Handle> {
    for ((lo, hi), d) in b.min.iter_mut().zip(&mut b.max).zip(delta) {
        *lo += d.min(0.0);
        *hi += d.max(0.0);
    }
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
    present: u64,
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
