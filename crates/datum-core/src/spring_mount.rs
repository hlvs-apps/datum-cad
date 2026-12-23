//! Installation of independent compression coils on straight withdrawal paths.
//!
//! In reverse assembly a spring exists whenever both its seats are present.
//! Withdrawing a seat unloads the coil, lets the other seat hold it, and then
//! removes the relaxed coil. The search reverses these actions for mounting.

use crate::assembly::{world_interface_frame, AssemblyGraph, SolveResult, Transform};
use crate::assembly_collision::{member_box, SPRING_OVERLAP_EPS};
use crate::diag::{Diagnostic, Label};
use crate::geom::{BBox, GeometryBackend, GeometryError, GeometryResult, Handle};
use crate::insertion::hardware::{Hardware, Piece};
use crate::ir::{ConnectorKind, Design};
use crate::spring::{AxialGap, BUCKLING_MARGIN, SEAT_LINEAR_TOLERANCE};
use crate::spring_pose::{self, Deformation, ElementPose, Envelope, PoseSet};

const AXIAL_EPS: f64 = 1e-9;
const WITNESS_STEPS: usize = 8;

/// The relaxed approach and compression proved before placing `closer`.
#[derive(Clone, Debug, PartialEq)]
pub struct SpringStep {
    pub action: MountAction,
    pub site: usize,
    pub seat: usize,
    pub closer: usize,
    pub seat_origin: [f64; 3],
    pub approach: [f64; 3],
    pub stroke: f64,
    pub peak_force: f64,
    /// Signed offset of the hub's entry angle from its assembled angle.
    pub hub_entry_angle: Option<f64>,
    /// Connector and distance from the assembled pose where the guide engages.
    pub guide_entries: Vec<(usize, f64)>,
    /// Opening travel before a finished rail stop takes the load after the last step.
    pub release_at_stop: Option<f64>,
    /// A HELD closing member ([`hold`]): the member that ends its hold, which lasts from
    /// `closer`'s insertion until that member is in. A property of `closer`, not of this
    /// spring: the LAST member that any spring it closes waits for, the same on every step of
    /// that closer ([`hold::mark_holds`]). `None` with `release_at_stop` set: `closer` closes
    /// this spring alone, and its hold lasts to the end of the order.
    pub held_until: Option<usize>,
}

/// The verified installation operation for a spring site.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum MountAction {
    #[default]
    CompressCoil,
    CompressDisc,
    CompressWave,
    CompressPrintedCoil,
    FlexLeaf,
    SqueezeRing,
    HookOn,
    WindLegs,
}

mod carry;
mod general;
mod hold;
pub(crate) use carry::{CarryPlan, CarryRefusal, CARRY_CENTERING_MM};
#[cfg(test)]
pub(crate) use general::tests::Boxes;
use general::GeneralInstalled;
pub(crate) use hold::mark_holds;

#[derive(Clone, Copy)]
struct Solid {
    handle: Handle,
    bounds: BBox,
}

impl Solid {
    fn new(backend: &mut impl GeometryBackend, handle: Handle) -> GeometryResult<Self> {
        let bounds = member_box(backend, handle)
            .ok_or_else(|| GeometryError::new("could not measure a finite obstacle box"))?;
        Ok(Self { handle, bounds })
    }
}

/// A coil path in an obstacle's stationary frame. The deformation and frame
/// translation are both affine in t. The coil keeps its solved clocking.
#[derive(Clone, Copy)]
struct Path {
    frame: Transform,
    shift: [f64; 3],
    lengths: [f64; 2],
}

impl Path {
    fn new(frame: Transform, length: f64) -> Self {
        Self {
            frame,
            shift: [0.0; 3],
            lengths: [length; 2],
        }
    }

    fn translated(self, shift: [f64; 3]) -> Self {
        Self { shift, ..self }
    }

    fn at(self, t: f64) -> (Transform, f64) {
        (
            shift(self.frame, self.shift.map(|v| v * t)),
            if t == 1.0 {
                self.lengths[1]
            } else {
                self.lengths[0] + (self.lengths[1] - self.lengths[0]) * t
            },
        )
    }

    fn enclosing(self, mut band: Envelope) -> (Envelope, Transform) {
        let [x, y, z] = self.frame.inverse().apply_dir(self.shift);
        let side = x.hypot(y);
        let lo = z.min(0.0);
        let hi = self.lengths[0].max(self.lengths[1] + z);
        band.length = hi - lo;
        band.inner_radius = (band.inner_radius - side).max(0.0);
        band.outer_radius += side;
        (
            band,
            self.frame.compose(&Transform::translation(0.0, 0.0, lo)),
        )
    }
}

#[derive(Clone, Copy)]
struct Bow {
    band: Envelope,
    end: f64,
    fraction: f64,
}

struct Installed {
    pose: ElementPose,
    body: Solid,
    envelope: Envelope,
}

/// Finished geometry shared by all branches of the mounting search.
pub(crate) struct Scene<'a> {
    design: &'a Design,
    graph: &'a AssemblyGraph,
    traced_screws: std::collections::BTreeSet<usize>,
    solved: &'a SolveResult,
    handles: Vec<Option<Handle>>,
    members: Vec<Solid>,
    /// The bolts and panel nuts. A state `present` has an entry for each after the members'
    /// ones; a state of members alone means the hardware between them is in.
    hardware: Vec<Hardware>,
    springs: Vec<Installed>,
    general: Vec<GeneralInstalled>,
    /// Whether a member's withdrawal (its box swept by a displacement) meets an installed
    /// general spring, by `(spring, member, displacement)` bit patterns: a pure function of
    /// the two solids, asked again at every state the member is tried in.
    approach: std::cell::RefCell<ApproachMemo>,
    /// Per general spring: whether its closing member may be HELD — its release deferred to a
    /// later member ([`Scene::enable_holds`]); empty until enabled.
    holdable: Vec<bool>,
    /// Per general spring: the slide / rail partners whose finished stops take its closing
    /// member's preload ([`Scene::enable_holds`]); `None` when no such stop does.
    stops: Vec<Option<Vec<usize>>>,
}

/// `(general spring, member, displacement bits)` → whether that withdrawal meets the spring.
type ApproachMemo = std::collections::BTreeMap<(usize, usize, [u64; 3]), Result<bool, String>>;

fn shift(mut frame: Transform, delta: [f64; 3]) -> Transform {
    frame.trans = std::array::from_fn(|i| frame.trans[i] + delta[i]);
    frame
}

fn band_clear(
    backend: &mut impl GeometryBackend,
    band: Envelope,
    frame: &Transform,
    obstacle: Solid,
) -> bool {
    let bounds = band.bounds(frame);
    // Exact axial half-spaces meet at the ground planes. For other orientations
    // use the annular solid, so a clear rod or hollow bore can still pass.
    crate::assembly_collision::box_separation(&bounds, &obstacle.bounds).is_some_and(|g| g > 0.0)
        || band.build(backend, frame).is_ok_and(|tube| {
            backend
                .common_volume(tube, obstacle.handle)
                .is_ok_and(|v| (0.0..=SPRING_OVERLAP_EPS).contains(&v))
        })
}

fn coil_at(
    backend: &mut impl GeometryBackend,
    pose: &ElementPose,
    frame: &Transform,
    length: f64,
) -> GeometryResult<Handle> {
    let mut scratch = Design::default();
    let shape = spring_pose::coil_geometry(&mut scratch, pose, length)
        .map_err(|d| GeometryError::new(&d.message))?;
    let (h, _) = crate::geom::lower_shape_to(&scratch, backend, shape).map_err(|ds| {
        GeometryError::new(ds.first().map_or("coil lowering failed", |d| &d.message))
    })?;
    let h = crate::mechanism::place(backend, h, frame)?;
    if backend.valid_single_solid(h)? {
        Ok(h)
    } else {
        Err(GeometryError::new(
            "installation coil is not one valid solid",
        ))
    }
}

fn terminal(frame: Transform, length: f64, end: usize) -> Transform {
    frame.compose(&Transform::translation(
        0.0,
        0.0,
        if end == 0 { 0.0 } else { length },
    ))
}

fn bearing(
    backend: &mut impl GeometryBackend,
    coil: Handle,
    seat: Handle,
    frame: Transform,
    end: usize,
) -> GeometryResult<Option<(f64, Handle)>> {
    let normal = frame.z_axis().map(|x| if end == 0 { -x } else { x });
    spring_pose::seated_bearing(backend, coil, seat, frame.trans, normal, normal)
}

fn full_bearing_band(
    backend: &mut impl GeometryBackend,
    seat: Solid,
    frame: Transform,
    mut band: Envelope,
    end: usize,
) -> GeometryResult<bool> {
    let tol = SEAT_LINEAR_TOLERANCE;
    band.length = 2.0 * tol;
    let pad = band.build(backend, &terminal(frame, -band.length, end))?;
    let Some((_, mask)) = bearing(backend, pad, seat.handle, frame, end)? else {
        return Ok(false);
    };
    let slab = frame.compose(&Transform::translation(0.0, 0.0, -tol));
    let slab = band.build(backend, &slab)?;
    let required = std::f64::consts::PI
        * (band.outer_radius.powi(2) - band.inner_radius.powi(2))
        * band.length;
    let covered = backend.common_volume(slab, mask)?;
    Ok(covered.is_finite() && covered >= required - SPRING_OVERLAP_EPS)
}

impl<'a> Scene<'a> {
    pub(crate) fn new(
        design: &'a Design,
        graph: &'a AssemblyGraph,
        solved: &'a SolveResult,
        poses: PoseSet,
        handles: &[Handle],
        (traced_screws, hardware): (std::collections::BTreeSet<usize>, Vec<Hardware>),
        backend: &mut impl GeometryBackend,
    ) -> Result<Self, Diagnostic> {
        let mut scene = Self {
            design,
            graph,
            traced_screws,
            solved,
            handles: handles.iter().copied().map(Some).collect(),
            members: Vec::new(),
            hardware,
            springs: Vec::new(),
            general: Vec::new(),
            approach: Default::default(),
            holdable: Vec::new(),
            stops: Vec::new(),
        };
        let fail = |why: String| {
            poses
                .elements
                .first()
                .map(|p| scene.diagnostic(p, "mounting obstacles", &why, false))
                .or_else(|| {
                    poses
                        .general
                        .first()
                        .map(|p| p.diagnostic(design, &why, "W0832"))
                })
                .unwrap_or_else(|| {
                    Diagnostic::warning(why, crate::span::Span::new(0, 0)).with_code("W0832")
                })
        };
        let finished =
            spring_pose::resolve_finished_poses(design, graph, solved, &scene.handles, backend);
        if let Some(d) = finished.diagnostics.into_iter().next() {
            return Err(d);
        }
        let mut rigid = handles.to_vec();
        for view in spring_pose::printed::leaf_views(
            design,
            &solved.placements,
            &finished.general,
            &scene.handles,
            backend,
        )? {
            if let Some(h) = rigid.get_mut(view.member) {
                *h = view.rigid;
            }
        }
        scene.members = rigid
            .iter()
            .map(|&h| Solid::new(backend, h))
            .collect::<Result<_, _>>()
            .map_err(|e| fail(e.message))?;
        for pose in finished.elements {
            let measured = spring_pose::measure_pose(design, &pose, &scene.handles, backend);
            if let Some(d) = measured
                .diagnostics
                .into_iter()
                .find(|d| d.severity == crate::diag::Severity::Error)
            {
                return Err(d);
            }
            if measured.bearings.iter().any(Option::is_none)
                || (pose.guide.is_some() && measured.guide.is_none())
            {
                return Err(scene.diagnostic(
                    &pose,
                    "installed pose",
                    "finished guide or bearing could not be measured",
                    false,
                ));
            }
            let body = measured.body.ok_or_else(|| {
                scene.diagnostic(
                    &pose,
                    "installed pose",
                    "coil could not be validated",
                    false,
                )
            })?;
            let body = Solid::new(backend, body)
                .map_err(|e| scene.diagnostic(&pose, "installed pose", e.message, false))?;
            scene.springs.push(Installed {
                pose,
                body,
                envelope: measured.envelope,
            });
        }
        // Every pose's solid and bearing first (the printed coils measured in concurrent
        // batches), then each pose installed in its order: the same first failure.
        let bodies = spring_pose::general::lower_and_bear(
            design,
            &finished.general,
            &scene.handles,
            backend,
        );
        for (pose, body) in finished.general.into_iter().zip(bodies) {
            let body = body?;
            scene.general.push(GeneralInstalled::new(
                design,
                pose,
                body,
                &scene.handles,
                backend,
            )?);
        }
        Ok(scene)
    }

    fn diagnostic(
        &self,
        p: &ElementPose,
        phase: &str,
        why: impl std::fmt::Display,
        fail: bool,
    ) -> Diagnostic {
        p.diagnostic(
            self.design,
            format!("{phase}: {why}"),
            if fail { "E0840" } else { "W0832" },
        )
    }

    fn member_label(&self, d: Diagnostic, member: usize) -> Diagnostic {
        let Some(shape) = self
            .graph
            .parts
            .get(member)
            .and_then(|m| self.design.shapes.get(m.shape.0))
        else {
            return d;
        };
        d.with_label(Label::new(shape.span, format!("mounting member #{member}")))
    }

    pub(crate) fn rigid_members(&self) -> impl Iterator<Item = (Handle, BBox)> + '_ {
        self.members.iter().map(|s| (s.handle, s.bounds))
    }

    pub(crate) fn unresolved(&self, why: &str) -> Option<Diagnostic> {
        self.springs
            .first()
            .map(|s| self.diagnostic(&s.pose, "mounting search", why, false))
            .or_else(|| {
                self.general
                    .first()
                    .map(|s| s.pose.diagnostic(self.design, why, "W0832"))
            })
    }

    pub(crate) fn fixed_seats(&self, fixed: &[bool]) -> Option<Diagnostic> {
        self.springs
            .iter()
            .find(|s| Self::installed(s, fixed))
            .map(|s| {
                self.diagnostic(
                    &s.pose,
                    "mounting search",
                    "both seats are fixed during the search",
                    false,
                )
            })
            .or_else(|| {
                self.general.iter().find(|s| s.installed(fixed)).map(|s| {
                    s.pose.diagnostic(
                        self.design,
                        "all spring retainers are fixed during the mounting search",
                        "W0832",
                    )
                })
            })
    }

    fn present(present: &[bool], m: usize) -> bool {
        present.get(m).copied().unwrap_or(false)
    }

    fn installed(s: &Installed, present: &[bool]) -> bool {
        [s.pose.members.a, s.pose.members.b]
            .into_iter()
            .all(|m| Self::present(present, m))
    }

    // Only completed bonds and installed fasteners can secure the hold in
    // this protocol. The path must exist in the assembly at this step.
    fn secured(&self, present: &[bool], from: usize, to: usize) -> bool {
        let mut reached = vec![false; present.len()];
        reached[from] = true;
        loop {
            let mut changed = false;
            for e in &self.graph.edges {
                if present[e.a]
                    && present[e.b]
                    && reached[e.a] != reached[e.b]
                    && self.fastened(e.connector, present)
                    && self.design.connectors.get(e.connector).is_some_and(|c| {
                        matches!(
                            c.kind,
                            ConnectorKind::Glued
                                | ConnectorKind::Bolted { .. }
                                | ConnectorKind::BoltedWithWasher { .. }
                                | ConnectorKind::PanelMount
                        ) || (c.kind.screw().is_some() && self.traced_screws.contains(&e.connector))
                    })
                {
                    reached[e.a] = true;
                    reached[e.b] = true;
                    changed = true;
                }
            }
            if reached[to] {
                return true;
            }
            if !changed {
                return false;
            }
        }
    }

    fn has_hardware(&self, index: usize, present: &[bool]) -> bool {
        self.hardware
            .get(index)
            .is_some_and(|h| h.installed(index, self.graph.parts.len(), present))
    }

    /// Whether the hardware of `connector`, when it has some, is in.
    fn fastened(&self, connector: usize, present: &[bool]) -> bool {
        self.hardware
            .iter()
            .position(|h| h.connector == connector)
            .is_none_or(|index| self.has_hardware(index, present))
    }

    /// The hardware that is in.
    fn fitted<'s>(
        &'s self,
        present: &'s [bool],
    ) -> impl Iterator<Item = &'s Hardware> + Clone + 's {
        self.hardware
            .iter()
            .enumerate()
            .filter(|&(i, _)| self.has_hardware(i, present))
            .map(|(_, h)| h)
    }

    /// Its solids.
    fn fitted_pieces<'s>(
        &'s self,
        present: &'s [bool],
    ) -> impl Iterator<Item = &'s Piece> + Clone + 's {
        self.fitted(present).flat_map(|h| &h.pieces)
    }

    fn without(present: &[bool], member: usize) -> Vec<bool> {
        let mut remaining = present.to_vec();
        remaining[member] = false;
        remaining
    }

    pub(crate) fn is_spring_seat(&self, member: usize) -> bool {
        self.springs
            .iter()
            .map(|s| s.pose.members)
            .chain(self.general.iter().map(|s| s.pose.members))
            .any(|ends| [ends.a, ends.b].contains(&member))
    }

    /// Whether every spring is as installed in `after` as in `present`, and no leaf relaxes.
    /// A withdrawal that certifies no spring step must leave them so: the keeper of an
    /// extension spring's hook is no seat, yet the spring goes on with it.
    pub(crate) fn springs_unchanged(&self, present: &[bool], after: &[bool]) -> bool {
        self.springs
            .iter()
            .all(|s| Self::installed(s, present) == Self::installed(s, after))
            && self.general.iter().all(|s| {
                s.installed(present) == s.installed(after)
                    && s.relaxed_leaf(present) == s.relaxed_leaf(after)
            })
    }

    pub(crate) fn torsion_hub(&self, present: &[bool], moving: usize) -> bool {
        matches!(self.general.as_slice(), [spring]
            if self.springs.is_empty() && spring.is_torsion_hub(present, moving))
    }

    /// The hardware (bolts, washers, panel nuts) fastening the members of `inside` only to
    /// each other: installed while those members are put together on their own, it moves
    /// with them as one unit. Each item's measured solid and box, or `None` when one of them
    /// is unmeasured. Hardware to a member outside `inside` goes in with that member.
    pub(crate) fn carried_hardware(&self, inside: &[bool]) -> Option<Vec<(Handle, BBox)>> {
        self.fitted_pieces(inside).map(|p| p.solid).collect()
    }

    /// Whether a solid that is no member (carried hardware, [`Self::carried_hardware`])
    /// clears every spring installed in `present` while it is withdrawn `travel` mm along
    /// `axis`: a coil's envelope swept against it as for a member's approach. A general
    /// spring has no such certificate here, so it is never cleared.
    pub(crate) fn solid_withdrawal_clear(
        &self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        (handle, bounds): (Handle, BBox),
        axis: [f64; 3],
        travel: f64,
    ) -> Result<(), Diagnostic> {
        if let Some(general) = self.general.iter().find(|s| s.installed(present)) {
            return Err(general.pose.diagnostic(
                self.design,
                "the withdrawal of carried hardware past an installed general spring is not certified",
                "W0832",
            ));
        }
        for spring in self.springs.iter().filter(|s| Self::installed(s, present)) {
            let p = &spring.pose;
            let path =
                Path::new(p.mount_frames[0], p.length()).translated(axis.map(|x| -x * travel));
            self.clearance(
                backend,
                p,
                path,
                spring.envelope,
                Solid { handle, bounds },
                "carried hardware approach",
                None,
            )?;
        }
        Ok(())
    }

    /// Check the spring actions induced by withdrawing a single member.
    pub(crate) fn transition(
        &self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        moving: usize,
        axis: [f64; 3],
        travel: f64,
        rigid_clear: bool,
    ) -> Result<Vec<SpringStep>, Diagnostic> {
        let after = &Self::without(present, moving);
        let mut closing = None;
        for spring in self.springs.iter().filter(|s| Self::installed(s, present)) {
            let p = &spring.pose;
            if Self::installed(spring, after) {
                let Some(obstacle) = self.members.get(moving) else {
                    continue;
                };
                let path =
                    Path::new(p.mount_frames[0], p.length()).translated(axis.map(|x| -x * travel));
                self.clearance(
                    backend,
                    p,
                    path,
                    spring.envelope,
                    *obstacle,
                    "later member approach",
                    None,
                )
                .map_err(|d| self.member_label(d, moving))?;
                self.install_hardware(backend, p, spring.envelope, moving, present)?;
                continue;
            }
            if closing.is_some() {
                return Err(self.diagnostic(
                    p,
                    "closing stroke",
                    "multiple coils contact the same closing member",
                    false,
                ));
            }
            closing = Some(self.close(backend, spring, [present, after], moving, axis, travel)?);
        }
        if closing.is_some() {
            if let Some(other) = self.general.iter().find(|s| s.installed(present)) {
                return Err(other.pose.diagnostic(self.design,
                    "simultaneous clearance of a compression stroke and an installed general spring is unbounded",
                    "W0832"));
            }
        }
        let mut steps = Vec::from_iter(closing);
        let transition = general::Transition {
            present,
            moving,
            axis,
            travel,
            rigid_clear,
        };
        self.general_transition(backend, transition, &mut steps)?;
        Ok(steps)
    }

    /// Whether hardware `index` can go in along its axis in the state `present` (it included)
    /// past every spring there is.
    pub(crate) fn hardware_way_in(
        &self,
        backend: &mut impl GeometryBackend,
        present: &[bool],
        index: usize,
    ) -> Result<(), Diagnostic> {
        let Some(h) = self.hardware.get(index) else {
            return Ok(());
        };
        for s in self.springs.iter().filter(|s| Self::installed(s, present)) {
            self.hardware_entry(backend, &s.pose, s.envelope, h)?;
        }
        self.general_hardware_way_in(backend, present, h)
    }

    /// The springs that stand in the state `present`, by number: the installed ones, and the
    /// leaves still relaxed.
    pub(crate) fn standing_springs(&self, present: &[bool]) -> Vec<usize> {
        let coils = self.springs.iter().map(|s| Self::installed(s, present));
        let general = self.general.iter().flat_map(|s| {
            let installed = s.installed(present);
            [installed, !installed && s.relaxed_leaf(present)]
        });
        let standing = coils.chain(general).enumerate();
        standing
            .filter_map(|(i, there)| there.then_some(i))
            .collect()
    }

    fn install_hardware(
        &self,
        backend: &mut impl GeometryBackend,
        p: &ElementPose,
        band: Envelope,
        moving: usize,
        present: &[bool],
    ) -> Result<(), Diagnostic> {
        for h in self.fitted(present).filter(|h| h.members.contains(&moving)) {
            self.hardware_entry(backend, p, band, h)?;
        }
        Ok(())
    }

    /// The way in of hardware `h` past the installed coil `p`.
    fn hardware_entry(
        &self,
        backend: &mut impl GeometryBackend,
        p: &ElementPose,
        band: Envelope,
        h: &Hardware,
    ) -> Result<(), Diagnostic> {
        for piece in &h.pieces {
            // Bound the complete axial approach, including any clocking as the
            // fastener is tightened, by a cylinder in the mate frame.
            let (Some((_, bounds)), Some(frame)) = (piece.solid, h.axis) else {
                return Err(self.diagnostic(
                    p,
                    "hardware installation",
                    format!("path of `{}` is unmeasured", piece.name),
                    false,
                ));
            };
            let mut radius: f64 = 0.0;
            let mut lo = f64::INFINITY;
            for q in corners(bounds).map(|q| frame.inverse().apply(q)) {
                radius = radius.max(q[0].hypot(q[1]));
                lo = lo.min(q[2]);
            }
            let coil = band.bounds(&p.mount_frames[0]);
            let hi = corners(coil)
                .into_iter()
                .map(|q| frame.inverse().apply(q)[2])
                .fold(lo, f64::max);
            if hi <= lo {
                continue;
            }
            let swept = Envelope {
                inner_radius: 0.0,
                outer_radius: radius,
                length: hi - lo,
            };
            let coil_body = band
                .build(backend, &p.mount_frames[0])
                .map_err(|e| self.diagnostic(p, "hardware installation", e.message, false))?;
            if !band_clear(
                backend,
                swept,
                &frame.compose(&Transform::translation(0.0, 0.0, lo)),
                Solid {
                    handle: coil_body,
                    bounds: coil,
                },
            ) {
                return Err(self.diagnostic(
                    p,
                    "hardware installation",
                    format!(
                        "clearance from the spring to the approach of `{}` could not be bounded",
                        piece.name
                    ),
                    false,
                ));
            }
        }
        Ok(())
    }

    fn close(
        &self,
        backend: &mut impl GeometryBackend,
        s: &Installed,
        [present, after]: [&[bool]; 2],
        closer: usize,
        axis: [f64; 3],
        travel: f64,
    ) -> Result<SpringStep, Diagnostic> {
        let p = &s.pose;
        let (end, seat, sign) = if closer == p.members.b {
            (0, p.members.a, 1.0)
        } else {
            (1, p.members.b, -1.0)
        };
        let fail = |phase, why, witnessed| {
            self.member_label(self.diagnostic(p, phase, why, witnessed), closer)
        };
        let out = p.mount_frames[0].z_axis().map(|x| x * sign);
        let gap = AxialGap::between(p.mount_frames[0], p.mount_frames[1]);
        let error = |direction: [f64; 3]| {
            axis.into_iter()
                .zip(direction)
                .map(|(a, b)| (a - b).powi(2))
                .sum::<f64>()
                .sqrt()
                * travel
        };
        if !travel.is_finite() || travel <= 0.0 {
            return Err(fail(
                "closing stroke",
                "the available withdrawal could not be bounded",
                false,
            ));
        }
        if error(out.map(|x| -x)) <= AXIAL_EPS {
            return Err(fail(
                "closing stroke",
                "the available axial approach comes through the loaded side of the seat",
                true,
            ));
        }
        if error(out) > AXIAL_EPS || gap.tilt > AXIAL_EPS || gap.lateral > AXIAL_EPS {
            return Err(fail(
                "closing stroke",
                "the seat path is not a traceable coaxial translation",
                false,
            ));
        }
        let length = p.length();
        let free = p.coil.free_length();
        let stroke = free - length;
        if travel < stroke {
            return Err(fail(
                "closing stroke",
                "available withdrawal cannot unload the coil to its free length",
                true,
            ));
        }
        let guide_entries = self
            .guide_entries(backend, closer, after, out)
            .ok_or_else(|| {
                fail(
                    "guide entry",
                    "finished guide engagement could not be measured",
                    false,
                )
            })?;
        // Compression and stress increase monotonically as length falls.
        if p.proof.bind_margin < 0.0 || p.proof.corrected_stress > p.proof.stress_limit {
            return Err(fail(
                "closing stroke",
                "the minimum length exceeds the bind or strength limit",
                true,
            ));
        }
        let (Some(base), Some(cap)) = (self.members.get(seat), self.members.get(closer)) else {
            return Err(fail(
                "closing stroke",
                "finished seat solids are unavailable",
                false,
            ));
        };
        if let Some(g) = p.guide {
            if !Self::present(after, g.member)
                || (g.member != seat && !self.secured(after, g.member, seat))
            {
                return Err(fail(
                    "guide entry",
                    "the guide is not fixed to the first seat during installation",
                    false,
                ));
            }
        }
        let frame = p.mount_frames[0];
        let motion = Path {
            frame,
            shift: frame
                .z_axis()
                .map(|x| if end == 0 { 0.0 } else { -x * stroke }),
            lengths: [length, free],
        };
        let (relaxed, _) = motion.at(1.0);
        let relaxed_coil = coil_at(backend, p, &relaxed, free)
            .map_err(|e| self.diagnostic(p, "relaxed seating", e.message, false))?;
        match bearing(
            backend,
            relaxed_coil,
            base.handle,
            terminal(relaxed, free, end),
            end,
        ) {
            Ok(Some(_)) => {}
            Ok(None) => {
                return Err(fail(
                    "relaxed seating",
                    "the first seat has no bearing under the relaxed coil",
                    true,
                ));
            }
            Err(e) => return Err(self.diagnostic(p, "relaxed seating", e.message, false)),
        }

        let installed_hardware = self.fitted_pieces(after);
        let installed_springs = self.springs.iter().filter(|s| Self::installed(s, after));
        let entry_length = self
            .members
            .iter()
            .enumerate()
            .filter(|(i, _)| Self::present(after, *i))
            .map(|(_, s)| s.bounds)
            .chain(
                installed_hardware
                    .clone()
                    .filter_map(|h| h.solid.map(|s| s.1)),
            )
            .chain(
                installed_springs
                    .clone()
                    .map(|s| s.envelope.bounds(&s.pose.mount_frames[0])),
            )
            .flat_map(corners)
            .map(|q| relaxed.inverse().apply(q)[2] * sign)
            .fold(0.0, f64::max)
            + free
            + crate::insertion::RETRACTION_MARGIN_MM;
        let entry = Path::new(relaxed, free).translated(out.map(|x| x * entry_length));
        let nominal = p.envelope;
        let mut bow = None;
        if p.proof.needs_verified_guide {
            // At shorter lengths the active span retreats monotonically from
            // the closing seat. Prove coverage at the onset of buckling credit.
            let needs_guide_from =
                free - p.coil.critical_deflection().unwrap_or_default() / BUCKLING_MARGIN;
            let fraction = ((needs_guide_from - length) / stroke).clamp(0.0, 1.0);
            let mut at_limit = p.clone();
            let (frame, length) = motion.at(fraction);
            let Some(g) = p.guide else {
                return Err(fail(
                    "closing stroke",
                    "the stroke needs an unverified buckling guide",
                    false,
                ));
            };
            let Deformation::Axial { mut gap, .. } = p.deformation;
            gap.length = length;
            at_limit.mount_frames[0] = frame;
            at_limit.deformation = Deformation::Axial {
                gap,
                compression: free - length,
            };
            let fit = spring_pose::measure_guide(self.design, &at_limit, g, &self.handles, backend)
                .map_err(|d| {
                    self.diagnostic(
                        p,
                        "closing stroke guide coverage",
                        d.message,
                        d.severity == crate::diag::Severity::Error,
                    )
                })?;
            let (active, _) = fit.active_envelope(&at_limit, g);
            bow = Some(Bow {
                band: active,
                end: (length - active.length) / 2.0,
                fraction,
            });
        }
        for (i, &obstacle) in self
            .members
            .iter()
            .enumerate()
            .filter(|(i, _)| Self::present(after, *i))
        {
            let contact = (i == seat).then_some(end);
            self.clearance(
                backend,
                p,
                entry,
                nominal,
                obstacle,
                "relaxed spring entry",
                contact,
            )
            .and_then(|_| {
                self.clearance(
                    backend,
                    p,
                    motion,
                    nominal,
                    obstacle,
                    "compression stroke",
                    contact,
                )?;
                self.bow_clearance(backend, p, motion, bow, obstacle)
            })
            .map_err(|d| self.member_label(d, i))?;
        }
        let against_cap =
            motion.translated(std::array::from_fn(|i| motion.shift[i] - out[i] * stroke));
        let (touch, _) = against_cap.at(1.0);
        let cap_entry = Path::new(touch, free).translated(out.map(|x| -x * (travel - stroke)));
        self.clearance(
            backend,
            p,
            cap_entry,
            nominal,
            *cap,
            "closing member approach",
            Some(1 - end),
        )?;
        self.clearance(
            backend,
            p,
            against_cap,
            nominal,
            *cap,
            "compression against closing member",
            Some(1 - end),
        )?;
        self.bow_clearance(backend, p, against_cap, bow, *cap)?;
        for (obstacle, ground_end) in [(*base, end), (*cap, 1 - end)] {
            let terminal = p.contacts.get(ground_end).map(|c| c.frame).unwrap_or(frame);
            if !full_bearing_band(backend, obstacle, terminal, nominal, ground_end).unwrap_or(false)
            {
                return Err(fail(
                    "closing stroke",
                    "bearing throughout the stroke could not be bounded",
                    false,
                ));
            }
        }
        for h in installed_hardware {
            let Some(solid) = h.solid.map(|(handle, bounds)| Solid { handle, bounds }) else {
                return Err(self.diagnostic(
                    p,
                    "spring approach",
                    format!("installed `{}` is unmeasured", h.name),
                    false,
                ));
            };
            self.clearance(
                backend,
                p,
                entry,
                nominal,
                solid,
                &format!("relaxed entry past `{}`", h.name),
                None,
            )?;
            self.clearance(
                backend,
                p,
                motion,
                nominal,
                solid,
                &format!("compression past `{}`", h.name),
                None,
            )?;
            self.bow_clearance(backend, p, motion, bow, solid)?;
        }
        for other in installed_springs {
            let name = format!("spring #{}", other.pose.site.0);
            for path in [entry, motion] {
                let band = nominal;
                self.clearance(
                    backend,
                    p,
                    path,
                    band,
                    other.body,
                    &format!("installation past {name}"),
                    None,
                )?;
                let (swept, frame) = path.enclosing(band);
                let obstacle = Solid {
                    handle: other
                        .envelope
                        .build(backend, &other.pose.mount_frames[0])
                        .map_err(|e| self.diagnostic(p, "spring approach", e.message, false))?,
                    bounds: other.envelope.bounds(&other.pose.mount_frames[0]),
                };
                if !band_clear(backend, swept, &frame, obstacle) {
                    return Err(self.diagnostic(
                        p,
                        "spring approach",
                        format!(
                            "clearance from the allowed envelope of {name} could not be bounded"
                        ),
                        false,
                    ));
                }
                self.bow_clearance(
                    backend,
                    p,
                    path,
                    bow.filter(|_| path.lengths[0] != path.lengths[1]),
                    obstacle,
                )?;
            }
        }
        self.install_hardware(backend, p, s.envelope, closer, present)?;
        let release_at_stop = if self.secured(present, seat, closer) {
            None
        } else {
            Some(self.release_on_rail(backend, p, present, out).ok_or_else(|| {
                fail(
                    "release of preload",
                    "no completed bond, fastened path or verified rail end stop holds the closing member",
                    false,
                )
            })?)
        };
        Ok(SpringStep {
            action: MountAction::CompressCoil,
            site: p.site.0,
            seat,
            closer,
            seat_origin: terminal(relaxed, free, end).trans,
            approach: out.map(|x| -x),
            stroke,
            peak_force: p.coil.force(length),
            guide_entries,
            hub_entry_angle: None,
            release_at_stop,
            held_until: None,
        })
    }

    fn guide_entries(
        &self,
        backend: &mut impl GeometryBackend,
        closer: usize,
        present: &[bool],
        withdrawal: [f64; 3],
    ) -> Option<Vec<(usize, f64)>> {
        let bounds: Vec<_> = self.members.iter().map(|s| Some(s.bounds)).collect();
        let mut entries = Vec::new();
        for edge in &self.graph.edges {
            let (other, side) = if edge.b == closer {
                (edge.a, 1.0)
            } else if edge.a == closer {
                (edge.b, -1.0)
            } else {
                continue;
            };
            let conn = self.design.connectors.get(edge.connector)?;
            if !Self::present(present, other)
                || !matches!(
                    conn.kind,
                    ConnectorKind::Slide { .. } | ConnectorKind::Rail { .. }
                )
            {
                continue;
            }
            let frame =
                world_interface_frame(self.design, self.graph, self.solved, conn.a, edge.a)?;
            let dot: f64 = frame
                .z_axis()
                .into_iter()
                .zip(withdrawal)
                .map(|(a, b)| a * b * side)
                .sum();
            if (dot.abs() - 1.0).abs() > AXIAL_EPS {
                return None;
            }
            let (against, along) = crate::retention::finished_guide_engagement(
                self.design,
                self.graph,
                self.solved,
                backend,
                (&self.handles, &bounds),
                edge.connector,
            )?;
            entries.push((edge.connector, if dot > 0.0 { along } else { against }));
        }
        entries.sort_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
        Some(entries)
    }

    /// For one axially driven carriage, keep the hold through the remaining
    /// fixed parts' installation. The reverse closing stroke already clears the
    /// parts present during closure. Later parts must lie beyond the carriage's
    /// end plane, with a finished stop in that plane to accept the preload.
    fn release_on_rail(
        &self,
        backend: &mut impl GeometryBackend,
        pose: &ElementPose,
        present: &[bool],
        axis: [f64; 3],
    ) -> Option<f64> {
        if self.springs.len() != 1 {
            return None;
        }
        self.rail_release(
            backend,
            pose.members,
            pose.mount_frames[0],
            [pose.length(), pose.coil.max_operating_length()],
            present,
            axis,
        )
    }

    fn rail_release(
        &self,
        backend: &mut impl GeometryBackend,
        members: crate::spring::SpringMembers,
        frame: Transform,
        [length, max_length]: [f64; 2],
        present: &[bool],
        axis: [f64; 3],
    ) -> Option<f64> {
        let (seat, carriage) = (members.a, members.b);
        let supports = Self::without(present, carriage);
        if !Self::present(present, carriage)
            || !Self::present(present, seat)
            || !self.secured(&supports, 0, seat)
        {
            return None;
        }
        let same_axis = |a: [f64; 3], b: [f64; 3]| {
            a.into_iter()
                .zip(b)
                .all(|(a, b)| (a - b).abs() <= AXIAL_EPS)
        };
        if !same_axis(axis, frame.z_axis()) {
            return None;
        }
        let component = axis.iter().position(|v| (v.abs() - 1.0).abs() <= 1e-12)?;
        let direction = *axis.get(component)?;
        let bounds: Vec<_> = self.members.iter().map(|m| Some(m.bounds)).collect();
        let values = crate::mechanism::joint_values(self.design, self.graph, self.solved);
        let limits = |backend: &mut _, edge: &crate::assembly::AssemblyEdge, joint: usize| {
            let conn = self.design.connectors.get(edge.connector)?;
            let frame =
                world_interface_frame(self.design, self.graph, self.solved, conn.a, edge.a)?;
            let coordinate_axis = frame
                .z_axis()
                .map(|x| if edge.b == carriage { x } else { -x });
            let toward_upper = same_axis(axis, coordinate_axis);
            if !toward_upper && !same_axis(axis, coordinate_axis.map(|x| -x)) {
                return None;
            }
            let (start, end) = self.design.mech_joints.get(joint)?.range?;
            let at = *values.get(joint)?.as_ref()?.first()?;
            let (against, along) = crate::retention::finished_guide_engagement(
                self.design,
                self.graph,
                self.solved,
                backend,
                (&self.handles, &bounds),
                edge.connector,
            )?;
            Some(if toward_upper {
                (end - at, along)
            } else {
                (at - start, against)
            })
        };
        let mut travel = f64::INFINITY;
        let mut engagement = f64::INFINITY;
        let mut present_other_mate = false;
        for guide in self
            .graph
            .edges
            .iter()
            .filter(|e| e.a == carriage || e.b == carriage)
        {
            let other = if guide.b == carriage {
                guide.a
            } else {
                guide.b
            };
            // A mate whose member has not been installed cannot guide or
            // constrain this motion. Its finished solid is checked below.
            if !Self::present(present, other) {
                continue;
            }
            let conn = self.design.connectors.get(guide.connector)?;
            let joint = match conn.kind {
                ConnectorKind::Slide { joint } | ConnectorKind::Rail { joint } => joint,
                _ => {
                    present_other_mate = true;
                    continue;
                }
            };
            if !self.secured(&supports, seat, other) {
                return None;
            }
            let (limit, overlap) = limits(backend, guide, joint)?;
            travel = travel.min(limit);
            engagement = engagement.min(overlap);
        }
        if !travel.is_finite()
            || travel < -AXIAL_EPS
            || length + travel > max_length
            || travel + AXIAL_EPS >= engagement
            || (travel > AXIAL_EPS && present_other_mate)
        {
            return None;
        }
        let travel = if travel.abs() <= AXIAL_EPS {
            0.0
        } else {
            travel
        };

        let mut final_supports = vec![true; self.members.len()];
        final_supports[carriage] = false;
        if travel > 0.0 {
            for e in self
                .graph
                .edges
                .iter()
                .filter(|e| e.a == carriage || e.b == carriage)
            {
                let other = if e.b == carriage { e.a } else { e.b };
                if present[other] {
                    continue;
                }
                // A mate fitted later must still permit release after it has
                // been installed. Its member also has to stay fixed.
                if !self.secured(&final_supports, seat, other) {
                    return None;
                }
                let conn = self.design.connectors.get(e.connector)?;
                let normal =
                    world_interface_frame(self.design, self.graph, self.solved, conn.a, e.a)?
                        .z_axis();
                if matches!(conn.kind, ConnectorKind::Rest { .. })
                    && axis
                        .into_iter()
                        .zip(normal)
                        .map(|(a, b)| a * b)
                        .sum::<f64>()
                        .abs()
                        <= AXIAL_EPS
                {
                    continue;
                }
                let joint = match conn.kind {
                    ConnectorKind::Slide { joint } | ConnectorKind::Rail { joint } => joint,
                    _ => return None,
                };
                let (limit, overlap) = limits(backend, e, joint)?;
                if limit < travel - AXIAL_EPS || overlap <= travel + AXIAL_EPS {
                    return None;
                }
            }
        }

        let body = self.members.get(carriage)?.handle;
        let bbox = backend.measure_bbox_tight(body).ok()?;
        let (pad_start, face) = axial_bounds(&bbox, component, direction)?;
        let plane = face + travel;
        let terminal = frame.apply([0.0, 0.0, length + travel]);
        if direction * terminal.get(component)? > plane + AXIAL_EPS {
            return None;
        }
        let delta = axis.map(|v| v * travel);
        let end_body =
            crate::mechanism::place(backend, body, &shift(Transform::IDENTITY, delta)).ok()?;
        let mut point = terminal;
        *point.get_mut(component)? = direction * plane;
        let mut stopped = false;
        // The pad's certified withdrawal already covers release past every
        // part present during preload. Only parts installed after the pad
        // need a new test over that subpath.
        let mut swept = None;
        for (i, fixed) in self.members.iter().enumerate() {
            if i == carriage || (travel > 0.0 && present[i]) {
                continue;
            }
            let bounds = fixed.bounds;
            if (0..3).filter(|&k| k != component).any(|k| {
                bounds.min[k] >= bbox.max[k] + AXIAL_EPS || bounds.max[k] <= bbox.min[k] - AXIAL_EPS
            }) {
                continue;
            }
            let fixed_box = backend.measure_bbox_tight(fixed.handle).ok()?;
            let (start, end) = axial_bounds(&fixed_box, component, direction)?;
            if end <= pad_start || start > plane + AXIAL_EPS {
                continue;
            }
            if !present[i] && start < plane - AXIAL_EPS {
                // A later member can overlap the swept box without blocking
                // the carriage (for example, a shank passes through a bore).
                // Require a measurement on the actual swept solid in that case.
                let path = match swept {
                    Some(h) => h,
                    None if travel == 0.0 => body,
                    None => {
                        let h = backend
                            .prism_solid(body, delta[0], delta[1], delta[2])
                            .ok()?;
                        swept = Some(h);
                        h
                    }
                };
                let overlap = backend.common_volume(path, fixed.handle).ok()?;
                if !overlap.is_finite() || !(0.0..=SPRING_OVERLAP_EPS).contains(&overlap) {
                    return None;
                }
            }
            if end >= plane - AXIAL_EPS
                && self.secured(&final_supports, seat, i)
                && spring_pose::seated_bearing(backend, end_body, fixed.handle, point, axis, axis)
                    .is_ok_and(|area| area.is_some())
            {
                stopped = true;
            }
        }
        stopped.then_some(travel)
    }

    fn bow_clearance(
        &self,
        backend: &mut impl GeometryBackend,
        p: &ElementPose,
        path: Path,
        bow: Option<Bow>,
        obstacle: Solid,
    ) -> Result<(), Diagnostic> {
        let Some(Bow {
            band,
            end,
            fraction,
        }) = bow
        else {
            return Ok(());
        };
        let active = Path {
            frame: path.frame.compose(&Transform::translation(0.0, 0.0, end)),
            shift: path.shift.map(|x| x * fraction),
            lengths: [path.lengths[0] - 2.0 * end, path.at(fraction).1 - 2.0 * end],
        };
        let (swept, frame) = active.enclosing(band);
        if band_clear(backend, swept, &frame, obstacle) {
            Ok(())
        } else {
            Err(self.diagnostic(
                p,
                "closing stroke",
                "continuous guided bow clearance could not be bounded",
                false,
            ))
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn clearance(
        &self,
        backend: &mut impl GeometryBackend,
        p: &ElementPose,
        path: Path,
        band: Envelope,
        obstacle: Solid,
        phase: &str,
        contact: Option<usize>,
    ) -> Result<(), Diagnostic> {
        let (end_frame, end_length) = path.at(1.0);
        let start_box = Envelope {
            length: path.lengths[0],
            ..band
        }
        .bounds(&path.frame);
        let end_box = Envelope {
            length: end_length,
            ..band
        }
        .bounds(&end_frame);
        let bounds = BBox {
            min: std::array::from_fn(|i| start_box.min[i].min(end_box.min[i])),
            max: std::array::from_fn(|i| start_box.max[i].max(end_box.max[i])),
        };
        let (swept, frame) = path.enclosing(band);
        if crate::assembly_collision::box_separation(&bounds, &obstacle.bounds)
            .is_some_and(|g| g > 0.0)
            || band_clear(backend, swept, &frame, obstacle)
        {
            return Ok(());
        }
        // An enclosing tube may contain empty spaces between turns. Only a
        // sampled exact coil can witness obstruction. Clear samples leave W0832.
        let bounds = band.bounds(&path.frame);
        let delta = path.shift;
        let mut start: f64 = 0.0;
        let mut end: f64 = 1.0;
        if path.lengths[0] == path.lengths[1] {
            for (i, d) in delta
                .into_iter()
                .enumerate()
                .filter(|(_, d)| d.abs() > AXIAL_EPS)
            {
                let a = (obstacle.bounds.min[i] - bounds.max[i]) / d;
                let b = (obstacle.bounds.max[i] - bounds.min[i]) / d;
                start = start.max(a.min(b));
                end = end.min(a.max(b));
            }
        }
        if end < start {
            return Ok(());
        }
        let fixed = (path.lengths[0] == path.lengths[1])
            .then(|| coil_at(backend, p, &path.frame, path.lengths[0]))
            .transpose()
            .map_err(|e| self.diagnostic(p, phase, e.message, false))?;
        for j in 0..=WITNESS_STEPS {
            let t = start + (end - start) * j as f64 / WITNESS_STEPS as f64;
            let (frame, length) = path.at(t);
            let mut sample = band;
            sample.length = length;
            if crate::assembly_collision::box_separation(&sample.bounds(&frame), &obstacle.bounds)
                .is_some_and(|g| g > 0.0)
            {
                continue;
            }
            let mark = backend.arena_mark();
            let overlap = (|| {
                let exact = if let Some(h) = fixed {
                    let [x, y, z] = delta.map(|v| v * t);
                    backend.translate(h, x, y, z)?
                } else {
                    coil_at(backend, p, &frame, length)?
                };
                let v = backend.common_volume(exact, obstacle.handle)?;
                if v > SPRING_OVERLAP_EPS {
                    if let Some(end) = contact {
                        let f = terminal(frame, length, end);
                        if let Some((_, mask)) = bearing(backend, exact, obstacle.handle, f, end)? {
                            let outside = backend.cut(obstacle.handle, mask)?;
                            return backend.common_volume(exact, outside);
                        }
                    }
                }
                Ok(v)
            })();
            backend
                .arena_truncate(mark)
                .map_err(|e| self.diagnostic(p, phase, e.message, false))?;
            if let Ok(v) = overlap {
                if v.is_finite() && v > SPRING_OVERLAP_EPS {
                    return Err(self.diagnostic(p, phase, format!("coil overlaps the obstacle by {v:.6} mm³ at length {length:.6} mm and {:.6} mm along the checked path", path.shift[0].hypot(path.shift[1]).hypot(path.shift[2]) * t), true));
                }
            }
        }
        Err(self.diagnostic(
            p,
            phase,
            "clearance could not be bounded between measured poses",
            false,
        ))
    }
}

fn axial_bounds(b: &BBox, component: usize, direction: f64) -> Option<(f64, f64)> {
    let a = *b.min.get(component)? * direction;
    let z = *b.max.get(component)? * direction;
    (a.is_finite() && z.is_finite()).then_some((a.min(z), a.max(z)))
}

fn corners(b: BBox) -> [[f64; 3]; 8] {
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            if i & (1 << j) == 0 {
                b.min[j]
            } else {
                b.max[j]
            }
        })
    })
}

/// Initial geometry failures are localized even before the spring scene exists.
pub(crate) fn unavailable(
    design: &Design,
    solved: &SolveResult,
    graph: &AssemblyGraph,
    why: &str,
) -> Vec<Diagnostic> {
    let poses = spring_pose::resolve_poses(design, graph, solved);
    poses
        .elements
        .first()
        .map(|p| p.diagnostic(design, why, "W0832"))
        .or_else(|| {
            poses
                .general
                .first()
                .map(|p| p.diagnostic(design, why, "W0832"))
        })
        .into_iter()
        .chain(poses.diagnostics)
        .collect()
}
