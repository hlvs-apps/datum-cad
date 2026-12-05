//! # `ride` — the RIDE connector in the assembly walk (W6b)
//!
//! `ride(track, path, links, phase [, tensioner])` puts a CLOSED chain of links on a closed
//! track path. This module turns a [`RideSpec`] into a solved chain and the poses the
//! assembly walk ([`crate::assembly::solve`]) places the links at; the path and pose math
//! is [`crate::route`]'s (plan A5: the walk owns every placement, `route` only computes).
//!
//! ## How a ride is resolved (kernel-free)
//!
//!  - **Members.** The track solid lives in one assembly member (the TRACK member); each
//!    link is its own member. The path's points are in the TRACK SOLID's modelling frame,
//!    carried into its member like a locator ([`crate::assembly::path_transform`]).
//!  - **Joints.** Consecutive links (`links[k-1]`, `links[k]`, and the closing pair
//!    `links[n-1]`, `links[0]`) must be joined by exactly one retained joint
//!    (`ball_joint` / `hinge_joint` + `joint(...)`, W5). Joint `k` is the one between
//!    link `k-1` and link `k`.
//!  - **Link frames — derived, never stated.** Link `k`'s LINK FRAME, in its member's
//!    coordinates: origin = its REAR joint centre (joint `k`), `+X` toward its FRONT joint
//!    centre (joint `k+1`), `+Z` = the member's own modelling `+Z` made perpendicular to
//!    `+X` (model each link upright: its `+Z` faces the track's `up`), `+Y = Z × X`. The
//!    distance between the two centres is the link's PITCH; every link of a ride must have
//!    the same one.
//!  - **The chain.** [`Route::from_point_path`] on the path, [`Ride::new`] with the
//!    tensioner ([`Tensioner::rigid`] on the listed points, or [`Tensioner::fixed`]), and
//!    [`Ride::pose`] at the build phase: joint `k` lands on the path, link `k` runs from
//!    joint `k` to joint `k+1`, the loop is CLOSED by the tensioner travel `t` (plan OV5).
//!  - **Placement.** Link `k`'s member goes where its link frame coincides with the
//!    route's link pose: `track_frame ∘ pose_k ∘ link_frame_k⁻¹` relative to the track
//!    member. The idler part (if the tensioner names one) moves by `t · direction` in the
//!    track's frame, with every member placed through it.
//!
//! The joints between consecutive links are then REDUNDANT for placement (both ends are
//! placed by the ride): their joint centres coincide by construction and their relative
//! rotation is the joint's articulation, checked against the joint's operating range at
//! the build phase ([`ride_diagnostics`], `E0756`) and over a whole circulation by
//! `datum simulate --motion` ([`crate::ride_motion`]). They are exempt from `E0365` (which
//! still guards every genuinely redundant connector elsewhere).

use crate::assembly::{AssemblyGraph, Transform};
use crate::diag::Diagnostic;
use crate::ir::{ConnectorKind, Design, RideSpec, ShapeId};
use crate::route::{
    self, ChainPose, ChainSpec, JointRangeLimit, LinkPattern, LinkPose, Ride, Route, RouteError,
    Tensioner,
};
use crate::span::Span;

/// Two links' pitches agree within this (mm).
pub const PITCH_TOL: f64 = 1e-6;

/// A link's joint-to-joint axis must stay at least this far (sine, ≈ 3°) from its own
/// `+Z`, or the link has no defined up.
pub const UP_MIN_SIN: f64 = 0.052;

/// One joint of a ride's chain: joint `j` joins link `j-1` (PREV) and link `j` (NEXT).
#[derive(Clone, Debug, PartialEq)]
pub struct RideJoint {
    /// The joint connector (index into [`Design::connectors`]).
    pub connector: usize,
    /// The joint spec (index into [`Design::joints`]).
    pub joint: usize,
    /// Whether the joint's MOVER (ball / pin) is on the next link.
    pub mover_next: bool,
    /// The joint frame on the prev link, in that link's MEMBER coordinates.
    pub prev_member_frame: Transform,
    /// The joint frame on the next link, in that link's MEMBER coordinates.
    pub next_member_frame: Transform,
}

/// A ride resolved against an assembly graph (see the module docs).
#[derive(Clone, Debug)]
pub struct RideSetup {
    /// The ride (index into [`Design::rides`]).
    pub ride: usize,
    /// The track member.
    pub track_member: usize,
    /// The link members, in chain order.
    pub links: Vec<usize>,
    /// The idler member the tensioner moves, if any.
    pub idler_member: Option<usize>,
    /// The track solid's frame in the track member's coordinates (path → member).
    pub track_frame: Transform,
    /// The route (in the track solid's frame).
    pub route: Route,
    /// The tensioner (in the track solid's frame).
    pub tensioner: Tensioner,
    /// The chain (links, pitch, closed).
    pub chain: ChainSpec,
    /// Per link: its LINK frame in its member's coordinates.
    pub link_frames: Vec<Transform>,
    /// Per joint `j` (between link `j-1` and link `j`; joint 0 closes the loop).
    pub joints: Vec<RideJoint>,
    /// The tensioner's unit slide direction in the track solid's frame (`[0; 3]` without
    /// a tensioner).
    pub slide: [f64; 3],
    /// The wheels the chain turns, in `ride(...)` order.
    pub wheels: Vec<WheelSetup>,
}

/// A ride's WHEEL, resolved (see [`crate::ir::RideWheel`]).
///
/// **The wheel's motion.** It turns by one TOOTH ANGLE `δ = 2·asin(p / 2R)` (the angle one
/// pitch `p` subtends on its pitch circle of radius `R`) per pitch of chain passing its
/// REFERENCE STATION `σ` — the MIDDLE of its WRAP (the stretch of the path on its pitch
/// circle, found geometrically, so it does not depend on where the path's points start):
/// with the chain's
/// MATERIAL coordinate `μ(σ)` there (`k·p` at joint `k`, linear in arc length along each
/// link), `θ(φ) = sign · δ · (μ(σ, φ_build) − μ(σ, φ)) / p`. For joint centres seated on the
/// pitch circle (the path's wrap IS the pitch circle) this is exactly how a meshing sprocket
/// turns — chordal action included — and it is a function of the chain's configuration, so
/// after one link-pattern period the wheel has turned by exactly `m·δ`. `sign` is `+1` when
/// the chain passes the wheel counter-clockwise about its `+axis`.
#[derive(Clone, Debug, PartialEq)]
pub struct WheelSetup {
    /// Index into the ride's `wheels`.
    pub wheel: usize,
    /// The member that turns.
    pub member: usize,
    /// The axis point (track-solid frame, mm).
    pub center: [f64; 3],
    /// The unit axis (track-solid frame).
    pub axis: [f64; 3],
    /// The pitch radius (mm).
    pub radius: f64,
    /// `+1` / `-1`: the turning sense about `+axis`.
    pub sign: f64,
    /// The tooth angle `2·asin(p / 2R)` (rad).
    pub tooth: f64,
    /// The reference station: the middle of the wrap (base-route arc length, in `[0, L)`).
    pub station: f64,
    /// The WRAP: `(start, length)` — the base-route arc length where the path (in the
    /// direction of travel) comes onto the pitch circle and how long it stays on it (within
    /// `0.005·R`, at least 0.05 mm, of the nearest approach). A threaded chain's head
    /// engages the wheel at the wrap's start ([`crate::ride_motion::check_threading`]).
    pub wrap: (f64, f64),
}

/// The chain's MATERIAL coordinate at base-route arc length `sigma` with the chain at
/// `pose`: `k·p` at joint `k`, linear in arc length along each link, in `[0, n·p)`.
pub fn material_at(pose: &ChainPose, pitch: f64, route_len: f64, sigma: f64) -> f64 {
    let n = pose.joints.len();
    if n == 0 || route_len.is_nan() || route_len <= 0.0 {
        return 0.0;
    }
    let s0 = pose.joints[0].arc;
    let sg = s0 + (sigma - s0).rem_euclid(route_len);
    let arc = |j: usize| {
        if j == n {
            s0 + route_len
        } else {
            pose.joints[j].arc
        }
    };
    for k in 0..n {
        let (a, b) = (arc(k), arc(k + 1));
        if sg >= a && sg < b {
            return k as f64 * pitch + pitch * (sg - a) / (b - a).max(1e-12);
        }
    }
    (n as f64 - 1.0) * pitch
}

/// Resolve the wheels of ride `spec` (E0751 for an unusable one).
#[allow(clippy::too_many_arguments)]
fn setup_wheels(
    design: &Design,
    graph: &AssemblyGraph,
    names: &[String],
    spec: &RideSpec,
    route: &Route,
    track_member: usize,
    links: &[usize],
    pitch: f64,
) -> Result<Vec<WheelSetup>, Diagnostic> {
    let mut out = Vec::new();
    for (wi, w) in spec.wheels.iter().enumerate() {
        let m = shape_member(design, graph, w.part).ok_or_else(|| {
            err(
                "E0751",
                "the wheel is not part of the emitted assembly",
                w.span,
            )
        })?;
        if m == track_member || links.contains(&m) || m == 0 {
            return Err(err(
                "E0751",
                format!(
                    "a wheel ({}) must be its own part — not the track, a link or the ground \
                     part (the wheel is what turns)",
                    name_of(names, m)
                ),
                w.span,
            ));
        }
        if out.iter().any(|x: &WheelSetup| x.member == m) {
            return Err(err(
                "E0751",
                "two wheels of this ride are the same part",
                w.span,
            ));
        }
        let an = (w.axis[0].powi(2) + w.axis[1].powi(2) + w.axis[2].powi(2)).sqrt();
        let axis = [w.axis[0] / an, w.axis[1] / an, w.axis[2] / an];
        let r = w.pitch_radius;
        if pitch >= 2.0 * r {
            return Err(err(
                "E0751",
                format!(
                    "the wheel's pitch radius {} mm is too small for the chain's {} mm pitch (a \
                     pitch spans at most a diameter)",
                    mm(r),
                    mm(pitch)
                ),
                w.span,
            ));
        }
        // The WRAP: the stretch of path samples on the pitch circle (within a small
        // tolerance of the nearest approach), the run containing the nearest sample; the
        // reference station is its middle — geometric, independent of the path's start.
        let len = route.length();
        let stations = ((len / 0.25).ceil() as usize).clamp(512, 40_000);
        let mut scores = Vec::with_capacity(stations);
        let mut best: Option<(usize, f64, f64, f64)> = None; // (sample, score, radial, axial)
        for i in 0..stations {
            let sv = len * i as f64 / stations as f64;
            let p = route.point_at(sv);
            let d = [p[0] - w.center[0], p[1] - w.center[1], p[2] - w.center[2]];
            let ax = d[0] * axis[0] + d[1] * axis[1] + d[2] * axis[2];
            let rad = [
                d[0] - ax * axis[0],
                d[1] - ax * axis[1],
                d[2] - ax * axis[2],
            ];
            let rho = (rad[0] * rad[0] + rad[1] * rad[1] + rad[2] * rad[2]).sqrt();
            let score = (rho - r).abs() + ax.abs();
            if best.is_none_or(|b| score < b.1) {
                best = Some((i, score, rho - r, ax));
            }
            scores.push(score);
        }
        let Some((ib, sbest, rerr, axial)) = best else {
            continue;
        };
        let tol = sbest + (0.005 * r).max(0.05);
        let on = |i: usize| scores[i % stations] <= tol;
        let mut back = 0usize;
        while back + 1 < stations && on(ib + stations - back - 1) {
            back += 1;
        }
        let mut ahead = 0usize;
        while back + ahead + 1 < stations && on(ib + ahead + 1) {
            ahead += 1;
        }
        let step = len / stations as f64;
        let wrap_start = (ib as f64 - back as f64) * step;
        let wrap_start = wrap_start.rem_euclid(len);
        let wrap_len = (back + ahead) as f64 * step;
        let station = (wrap_start + 0.5 * wrap_len).rem_euclid(len);
        if rerr.abs() > (0.1 * r).max(1.0) || axial.abs() > (0.5 * r).max(2.0) {
            return Err(err(
                "E0751",
                format!(
                    "the wheel's pitch circle (radius {} mm about its axis) does not meet the \
                     ride's path: the nearest path point is {} mm off the circle and {} mm off \
                     its plane — the pitch radius must be the radius the path wraps the wheel \
                     at",
                    mm(r),
                    mm(rerr),
                    mm(axial)
                ),
                w.span,
            ));
        }
        let p = route.point_at(station);
        let tng = route.tangent_at(station);
        let d = [p[0] - w.center[0], p[1] - w.center[1], p[2] - w.center[2]];
        let c = [
            d[1] * tng[2] - d[2] * tng[1],
            d[2] * tng[0] - d[0] * tng[2],
            d[0] * tng[1] - d[1] * tng[0],
        ];
        let turn = c[0] * axis[0] + c[1] * axis[1] + c[2] * axis[2];
        out.push(WheelSetup {
            wheel: wi,
            member: m,
            center: w.center,
            axis,
            radius: r,
            sign: if turn < 0.0 { -1.0 } else { 1.0 },
            tooth: 2.0 * (pitch / (2.0 * r)).asin(),
            station,
            wrap: (wrap_start, wrap_len),
        });
    }
    Ok(out)
}

/// The chain placed at one phase.
#[derive(Clone, Debug)]
pub struct RidePlacement {
    /// The closed, posed chain (track-solid coordinates).
    pub pose: ChainPose,
    /// Per link: its member's placement in the TRACK MEMBER's coordinates.
    pub links: Vec<Transform>,
    /// The idler's offset in the track member's coordinates (`t · direction`).
    pub idler_offset: [f64; 3],
}

impl RideSetup {
    /// The chain as a [`Ride`] with the given link pattern.
    pub fn ride(&self, pattern: LinkPattern) -> Result<Ride<'_>, RouteError> {
        Ride::new(&self.route, &self.tensioner, self.chain, pattern)
    }

    /// The placement of the posed chain `pose`.
    pub fn place(&self, pose: &ChainPose) -> RidePlacement {
        let links = pose
            .links
            .iter()
            .zip(&self.link_frames)
            .map(|(l, local)| {
                self.track_frame
                    .compose(&link_pose_frame(l))
                    .compose(&local.inverse())
            })
            .collect();
        let d = self.track_frame.apply_dir(self.slide);
        let t = pose.tension;
        RidePlacement {
            pose: pose.clone(),
            links,
            idler_offset: [t * d[0], t * d[1], t * d[2]],
        }
    }

    /// The chain closed, posed and placed at `phase`.
    pub fn place_at(&self, phase: f64) -> Result<RidePlacement, RouteError> {
        let ride = self.ride(LinkPattern::uniform("link"))?;
        Ok(self.place(&ride.pose(phase)?))
    }

    /// The joint range of joint `j` for the motion check (kinds `prev` / `next`).
    pub fn joint_range(
        &self,
        design: &Design,
        j: usize,
        prev: usize,
        next: usize,
    ) -> Option<JointRangeLimit> {
        let rj = self.joints.get(j)?;
        let spec = design.joints.get(rj.joint)?;
        let n = self.links.len();
        let lp = self.link_frames.get((j + n - 1) % n)?;
        let ln = self.link_frames.get(j)?;
        Some(JointRangeLimit {
            prev,
            next,
            prev_frame: lp.inverse().compose(&rj.prev_member_frame).rot,
            next_frame: ln.inverse().compose(&rj.next_member_frame).rot,
            mover_next: rj.mover_next,
            range: spec.range,
            off_axis: hinge_play(spec),
        })
    }
}

/// A hinge pin's off-axis PLAY (rad): the cocking angle its bore clearance allows over the
/// barrel length at worst-case tolerances (bore at −tol, pin at +tol), `0` when the
/// clearance is used up. A ball joint has none (it is free in every direction).
pub fn hinge_play(spec: &crate::joint::JointSpec) -> f64 {
    match spec.kind {
        crate::joint::JointKind::Ball | crate::joint::JointKind::Tongue => 0.0,
        crate::joint::JointKind::Hinge => {
            let tol = crate::joint::size_tolerance(&spec.sizing);
            let gap = spec.dims.cavity_d - spec.dims.d - 2.0 * tol;
            if gap <= 0.0 || spec.dims.length <= 0.0 {
                0.0
            } else {
                (gap / spec.dims.length).atan()
            }
        }
    }
}

/// A route link pose as a transform (columns `x y z`, origin).
pub fn link_pose_frame(l: &LinkPose) -> Transform {
    Transform {
        rot: [
            [l.x[0], l.y[0], l.z[0]],
            [l.x[1], l.y[1], l.z[1]],
            [l.x[2], l.y[2], l.z[2]],
        ],
        trans: l.origin,
    }
}

fn err(code: &str, msg: impl Into<String>, span: Span) -> Diagnostic {
    Diagnostic::error(msg, span).with_code(code)
}

fn mm(v: f64) -> String {
    crate::joint::num(v)
}

/// The member of `graph` whose construction history contains `shape`.
fn shape_member(design: &Design, graph: &AssemblyGraph, shape: ShapeId) -> Option<usize> {
    let members: Vec<ShapeId> = graph.parts.iter().map(|p| p.shape).collect();
    crate::assembly::member_owner_map(design, &members)
        .get(shape.0)
        .copied()
        .flatten()
}

/// The display name of a member.
fn name_of(names: &[String], m: usize) -> String {
    names
        .get(m)
        .cloned()
        .unwrap_or_else(|| format!("part #{m}"))
}

/// Resolve every ride of `design` against `graph` (see the module docs), in ride order.
/// `Err` carries the localized diagnostic that stops the ride (`E0751`–`E0754`).
pub fn setups(design: &Design, graph: &AssemblyGraph) -> Vec<Result<RideSetup, Diagnostic>> {
    if design.rides.is_empty() {
        return Vec::new();
    }
    let names = crate::assembly::member_display_names(design, graph);
    let mut out = Vec::with_capacity(design.rides.len());
    let mut used: Vec<(usize, usize)> = Vec::new(); // (member, ride)
    for (r, spec) in design.rides.iter().enumerate() {
        let s = setup_one(design, graph, &names, r, spec, &used);
        if let Ok(s) = &s {
            used.extend(s.links.iter().map(|&m| (m, r)));
        }
        out.push(s);
    }
    out
}

fn setup_one(
    design: &Design,
    graph: &AssemblyGraph,
    names: &[String],
    r: usize,
    spec: &RideSpec,
    used: &[(usize, usize)],
) -> Result<RideSetup, Diagnostic> {
    let n = spec.links.len();
    // The members: from the ride's own edges (track side = `a`, link side = `b`).
    let mut links = vec![usize::MAX; n];
    let mut track_member: Option<usize> = None;
    for e in &graph.edges {
        let Some(c) = design.connectors.get(e.connector) else {
            continue;
        };
        if let ConnectorKind::Ride { ride, link } = c.kind {
            if ride == r && link < n {
                links[link] = e.b;
                match track_member {
                    None => track_member = Some(e.a),
                    Some(t) if t != e.a => {
                        return Err(err(
                            "E0751",
                            "internal: a ride's track resolves to two members",
                            spec.span,
                        ))
                    }
                    Some(_) => {}
                }
            }
        }
    }
    if let Some(k) = links.iter().position(|&m| m == usize::MAX) {
        return Err(err(
            "E0751",
            format!(
                "link {k} of this ride is not its own member of the emitted assembly (or it \
                 is part of the track's member): emit `assembly(track, ..links, …)` with every \
                 link as a member"
            ),
            spec.span,
        ));
    }
    let Some(track_member) = track_member else {
        return Err(err(
            "E0751",
            "the ride's track is not in the emitted assembly",
            spec.span,
        ));
    };
    for (k, &m) in links.iter().enumerate() {
        if links[..k].contains(&m) {
            return Err(err(
                "E0751",
                format!(
                    "links {} and {k} of this ride are the same assembly member ({})",
                    links[..k].iter().position(|&x| x == m).unwrap_or(0),
                    name_of(names, m)
                ),
                spec.span,
            ));
        }
        if let Some(&(_, other)) = used.iter().find(|(um, _)| *um == m) {
            return Err(err(
                "E0751",
                format!(
                    "{} is a link of ride #{other} already; a link rides one track",
                    name_of(names, m)
                ),
                spec.span,
            ));
        }
    }
    let track_shape = graph
        .parts
        .get(track_member)
        .map(|p| p.shape)
        .ok_or_else(|| err("E0751", "internal: no track member", spec.span))?;
    let track_frame =
        crate::assembly::path_transform(design, track_shape, spec.track).map_err(|why| {
            err(
                "E0751",
                format!(
                    "the ride's path frame (the track solid) cannot be carried into its \
                     assembly member: {why}. Pass the track part itself, or a feature it is \
                     built from with `move`/`rotate`/`cut`/`fuse`"
                ),
                spec.span,
            )
        })?;
    // The idler.
    let idler_member = match spec.tensioner.as_ref().and_then(|t| t.idler) {
        None => None,
        Some(sh) => {
            let tspan = spec.tensioner.as_ref().map(|t| t.span).unwrap_or(spec.span);
            let m = shape_member(design, graph, sh).ok_or_else(|| {
                err(
                    "E0751",
                    "the tensioner's idler is not part of the emitted assembly",
                    tspan,
                )
            })?;
            if m == track_member || links.contains(&m) || m == 0 {
                return Err(err(
                    "E0751",
                    format!(
                        "the tensioner's idler ({}) must be its own member — not the track, a \
                         link, or the ground part (the idler is what slides)",
                        name_of(names, m)
                    ),
                    tspan,
                ));
            }
            Some(m)
        }
    };
    // The route.
    let (points, closed, up) = match design.paths.get(spec.path.0) {
        Some(crate::ir::Path::Points { points, closed, up }) => (points, *closed, up),
        _ => {
            return Err(err(
                "E0754",
                "internal: the ride's path is not a point path",
                spec.span,
            ))
        }
    };
    let pspec = crate::modeling::point_path_spec(points, closed, up);
    let route = Route::from_point_path(&pspec).map_err(|e| {
        err(
            "E0754",
            format!("the ride's track path is unusable: {e}"),
            spec.span,
        )
    })?;
    // The joints between consecutive links.
    let mut joints = Vec::with_capacity(n);
    for j in 0..n {
        let (pm, nm) = (links[(j + n - 1) % n], links[j]);
        let found: Vec<&crate::assembly::AssemblyEdge> = graph
            .edges
            .iter()
            .filter(|e| {
                design
                    .connectors
                    .get(e.connector)
                    .is_some_and(|c| c.kind.joint().is_some())
                    && ((e.a == pm && e.b == nm) || (e.a == nm && e.b == pm))
            })
            .collect();
        let pair = || {
            format!(
                "links {} and {j} ({} / {})",
                (j + n - 1) % n,
                name_of(names, pm),
                name_of(names, nm)
            )
        };
        let e = match found.as_slice() {
            [e] => *e,
            [] => {
                return Err(err(
                    "E0752",
                    format!(
                        "{} are consecutive in this ride but not joined: join every \
                         consecutive pair (and the last link to the first) with one retained \
                         joint (`joint(socket, ball)`)",
                        pair()
                    ),
                    spec.span,
                ))
            }
            _ => {
                return Err(err(
                    "E0752",
                    format!(
                        "{} are joined by {} retained joints; a ride's consecutive links share \
                         exactly one",
                        pair(),
                        found.len()
                    ),
                    spec.span,
                ))
            }
        };
        let conn = &design.connectors[e.connector];
        let jk = conn.kind.joint().unwrap_or(0);
        // `e.a` owns the connector's first (receiver) interface.
        let frame_in = |iface: usize, m: usize| -> Result<Transform, Diagnostic> {
            let shape = graph.parts.get(m).map(|p| p.shape).unwrap_or(ShapeId(0));
            crate::assembly::interface_member_frame(design, iface, shape)
                .ok()
                .flatten()
                .ok_or_else(|| {
                    err(
                        "E0752",
                        format!("the joint frame of {} cannot be derived", pair()),
                        conn.span,
                    )
                })
        };
        let (recv_frame, mov_frame) = (frame_in(conn.a, e.a)?, frame_in(conn.b, e.b)?);
        let mover_next = e.b == nm;
        let (prev_member_frame, next_member_frame) = if mover_next {
            (recv_frame, mov_frame)
        } else {
            (mov_frame, recv_frame)
        };
        joints.push(RideJoint {
            connector: e.connector,
            joint: jk,
            mover_next,
            prev_member_frame,
            next_member_frame,
        });
    }
    // A joint between two links of this ride that are NOT consecutive.
    for e in &graph.edges {
        let Some(c) = design.connectors.get(e.connector) else {
            continue;
        };
        if c.kind.joint().is_none() {
            continue;
        }
        let (Some(ia), Some(ib)) = (
            links.iter().position(|&m| m == e.a),
            links.iter().position(|&m| m == e.b),
        ) else {
            continue;
        };
        if !joints.iter().any(|rj| rj.connector == e.connector) {
            return Err(err(
                "E0752",
                format!(
                    "links {ia} and {ib} of this ride ({} / {}) are joined but not consecutive \
                     in the ride's link list: list the links in chain order",
                    name_of(names, e.a),
                    name_of(names, e.b)
                ),
                c.span,
            ));
        }
    }
    // The link frames.
    let mut link_frames = Vec::with_capacity(n);
    let mut pitch0 = 0.0;
    for k in 0..n {
        let rear = joints[k].next_member_frame.trans;
        let front = joints[(k + 1) % n].prev_member_frame.trans;
        let d = [front[0] - rear[0], front[1] - rear[1], front[2] - rear[2]];
        let pitch = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        let lname = name_of(names, links[k]);
        if pitch.is_nan() || pitch <= 1e-6 {
            return Err(err(
                "E0753",
                format!(
                    "link {k} ({lname}): its two joint centres coincide — a ride link joins its \
                     neighbours at two different points (one pitch apart)"
                ),
                spec.span,
            ));
        }
        if k == 0 {
            pitch0 = pitch;
        } else if (pitch - pitch0).abs() > PITCH_TOL {
            return Err(err(
                "E0753",
                format!(
                    "link {k} ({lname}) has its joint centres {} mm apart but link 0 has {} mm: \
                     every link of a ride has the same pitch",
                    mm(pitch),
                    mm(pitch0)
                ),
                spec.span,
            ));
        }
        let x = [d[0] / pitch, d[1] / pitch, d[2] / pitch];
        let zraw = [-x[2] * x[0], -x[2] * x[1], 1.0 - x[2] * x[2]];
        let zn = (zraw[0] * zraw[0] + zraw[1] * zraw[1] + zraw[2] * zraw[2]).sqrt();
        if zn < UP_MIN_SIN {
            return Err(err(
                "E0753",
                format!(
                    "link {k} ({lname}): its joint-to-joint axis runs along its own +Z, so it \
                     has no up: model each link upright (joint centres side by side, +Z toward \
                     the track's up)"
                ),
                spec.span,
            ));
        }
        let z = [zraw[0] / zn, zraw[1] / zn, zraw[2] / zn];
        let y = [
            z[1] * x[2] - z[2] * x[1],
            z[2] * x[0] - z[0] * x[2],
            z[0] * x[1] - z[1] * x[0],
        ];
        link_frames.push(Transform {
            rot: [[x[0], y[0], z[0]], [x[1], y[1], z[1]], [x[2], y[2], z[2]]],
            trans: rear,
        });
    }
    // The tensioner.
    let npts = route.points().len();
    let (tensioner, slide) = match &spec.tensioner {
        None => (Tensioner::fixed(npts), [0.0; 3]),
        Some(t) => {
            let nrm =
                (t.direction[0].powi(2) + t.direction[1].powi(2) + t.direction[2].powi(2)).sqrt();
            let unit = [
                t.direction[0] / nrm,
                t.direction[1] / nrm,
                t.direction[2] / nrm,
            ];
            (
                Tensioner::rigid(npts, &t.points, t.direction, t.travel),
                unit,
            )
        }
    };
    let wheels = setup_wheels(
        design,
        graph,
        names,
        spec,
        &route,
        track_member,
        &links,
        pitch0,
    )?;
    Ok(RideSetup {
        ride: r,
        track_member,
        links,
        idler_member,
        track_frame,
        route,
        tensioner,
        chain: ChainSpec {
            links: n,
            pitch: pitch0,
            closed: true,
        },
        link_frames,
        joints,
        slide,
        wheels,
    })
}

/// Per assembly member: the ride it is a link of (by the ride connectors of `graph`).
pub fn ride_links(design: &Design, graph: &AssemblyGraph) -> Vec<Option<usize>> {
    let mut out = vec![None; graph.parts.len()];
    for e in &graph.edges {
        if let Some((r, _)) = design
            .connectors
            .get(e.connector)
            .and_then(|c| c.kind.ride())
        {
            if let Some(slot) = out.get_mut(e.b) {
                *slot = Some(r);
            }
        }
    }
    out
}

/// Every ride's build-phase placement (`None` where the ride cannot be resolved or
/// closed — [`ride_diagnostics`] reports why), in ride order. Index-aligned with the
/// setups.
pub fn solve_rides(
    design: &Design,
    graph: &AssemblyGraph,
) -> Vec<Option<(RideSetup, RidePlacement)>> {
    setups(design, graph)
        .into_iter()
        .enumerate()
        .map(|(r, s)| {
            let s = s.ok()?;
            let p = s.place_at(design.rides.get(r)?.phase).ok()?;
            Some((s, p))
        })
        .collect()
}

/// The joint connectors a ride resolves (between consecutive links of a ride that could
/// be set up): redundant for placement and exempt from `E0365`; their articulation is the
/// ride's own check (`E0756`, `datum simulate --motion`).
pub fn ride_resolved_joints(design: &Design, graph: &AssemblyGraph) -> Vec<usize> {
    let mut out: Vec<usize> = setups(design, graph)
        .into_iter()
        .flatten()
        .flat_map(|s| s.joints.into_iter().map(|j| j.connector))
        .collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// The joint-range measures of joint `j` at a posed chain (`None` without a range):
/// `(measure, value, (lo, hi))` for each limited measure, in [`route::JointMeasure`] order.
pub fn joint_measures_at(
    design: &Design,
    setup: &RideSetup,
    pose: &ChainPose,
    j: usize,
) -> Vec<(route::JointMeasure, f64, (f64, f64))> {
    let Some(lim) = setup.joint_range(design, j, 0, 0) else {
        return Vec::new();
    };
    let n = pose.links.len();
    let r = route::joint_rotation(&lim, &pose.links[(j + n - 1) % n], &pose.links[j]);
    let m = route::range_measures(&lim, &r);
    route::JointMeasure::of(&lim)
        .iter()
        .enumerate()
        .filter_map(|(i, (meas, limit))| limit.map(|l| (*meas, m[i], l)))
        .collect()
}

/// The closing snap of a ride's chain (see [`crate::ride_assembly`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ClosingCheck {
    /// The SLACK (mm): how much longer the chain is than the loop at the slack end.
    pub slack: f64,
    /// The tensioner travel of the slack end (mm).
    pub slack_t: f64,
    /// The closing joint's insertion stroke (mm): lip top + ball / pin radius.
    pub stroke: f64,
    /// A tensioner travel that would give the stroke (linear estimate), when one exists.
    pub travel_needed: Option<f64>,
}

/// The closing check of `s` at its build phase (the tensioner closes the loop at
/// `t_build` there): the chain's slack at the end of the travel where the loop is shortest,
/// against the closing joint's (joint 0's) insertion stroke. `None` without a snap /
/// keyed closing joint spec (nothing to check).
pub fn closing_check(
    design: &Design,
    s: &RideSetup,
    spec: &RideSpec,
    t_build: f64,
) -> Option<ClosingCheck> {
    let joint = design.joints.get(s.joints.first()?.joint)?;
    let stroke = joint.dims.lip_top + joint.dims.d / 2.0;
    let residual = |t: f64| -> Option<f64> {
        let tr = s.route.tensioned(&s.tensioner, t).ok()?;
        let phase = tr.arc_at_param(s.route.param_at_arc(spec.phase));
        tr.place_chain(&s.chain, phase)
            .ok()?
            .closure
            .map(|c| c.residual)
    };
    let ends: Vec<f64> = match &spec.tensioner {
        Some(t) => vec![t.travel.0, t.travel.1],
        None => vec![t_build],
    };
    let mut best: Option<(f64, f64)> = None;
    for t in ends {
        if let Some(r) = residual(t) {
            if best.is_none_or(|b| r > b.0) {
                best = Some((r, t));
            }
        }
    }
    let (slack, slack_t) = best.unwrap_or((0.0, t_build));
    let travel_needed = if slack > 0.0 && (slack_t - t_build).abs() > 1e-9 {
        Some(t_build + (slack_t - t_build) * stroke / slack)
    } else {
        None
    };
    Some(ClosingCheck {
        slack,
        slack_t,
        stroke,
        travel_needed,
    })
}

/// A short rendering of a measure's limit: `≤ 25°` / `-30°..90°`.
pub fn limit_text(limit: (f64, f64)) -> String {
    if limit.0 == f64::NEG_INFINITY {
        format!("≤ {}°", crate::joint::deg(limit.1))
    } else {
        format!(
            "{}°..{}°",
            crate::joint::deg(limit.0),
            crate::joint::deg(limit.1)
        )
    }
}

/// The ride connected in this graph. A standalone part can share the design's ride
/// table and still have no ride connector resolved in its own deliverable.
pub fn ride_in_graph<'a>(design: &'a Design, graph: &AssemblyGraph) -> Option<&'a RideSpec> {
    graph.edges.iter().find_map(|edge| {
        let (ride, _) = design.connectors.get(edge.connector)?.kind.ride()?;
        design.rides.get(ride)
    })
}

/// Check each emitted graph carrying ride edges. Without a ride-bearing emit, an
/// existing ride is missing from the deliverables and must still report E0751.
pub(crate) fn emitted_diagnostics(design: &Design, graphs: &[AssemblyGraph]) -> Vec<Diagnostic> {
    let mut riding = graphs
        .iter()
        .filter(|graph| ride_in_graph(design, graph).is_some())
        .peekable();
    if design.rides.len() != 1 || riding.peek().is_none() {
        // This also reports E0761 once when the design declares multiple rides.
        return ride_diagnostics(design, &AssemblyGraph::default());
    }
    riding
        .flat_map(|graph| ride_diagnostics(design, graph))
        .collect()
}

/// The ride diagnostics of the check phase (kernel-free): a ride that cannot be resolved
/// (`E0751`–`E0754`), a loop that does not close inside the tensioner travel at the build
/// phase (`E0755`, with the best residual — plan OV5), and a joint outside its operating
/// range at the build phase (`E0756`). The full circulation is `datum simulate --motion`.
pub fn ride_diagnostics(design: &Design, graph: &AssemblyGraph) -> Vec<Diagnostic> {
    let mut out = Vec::new();
    if design.rides.is_empty() {
        return out;
    }
    let names = crate::assembly::member_display_names(design, graph);
    // One ride per assembly for now: a second chain's links would count as fixed
    // structure in the first one's motion check (and vice versa) — never silently.
    if design.rides.len() > 1 {
        for spec in &design.rides[1..] {
            out.push(err(
                "E0761",
                format!(
                    "this design has {} rides; the motion check moves one chain at a time, so a \
                     second chain's links would be treated as fixed structure — one `ride(...)` \
                     per design is supported (several chains on one structure are not yet)",
                    design.rides.len()
                ),
                spec.span,
            ));
        }
        return out;
    }
    for (r, s) in setups(design, graph).into_iter().enumerate() {
        let spec = &design.rides[r];
        let s = match s {
            Ok(s) => s,
            Err(d) => {
                out.push(d);
                continue;
            }
        };
        out.extend(cross_carrier_connectors(design, graph, &names, &s));
        let tspan = spec.tensioner.as_ref().map(|t| t.span).unwrap_or(spec.span);
        let placed = match s.place_at(spec.phase) {
            Ok(p) => p,
            Err(e) => {
                out.push(route_error_diag(&e, spec, tspan, "at the build phase"));
                continue;
            }
        };
        // The closing snap: the slack at the tensioner's slack end vs the closing joint's
        // insertion stroke (the chain is assembled open and closed by ONE snap there).
        if let Some(c) = closing_check(design, &s, spec, placed.pose.tension) {
            if c.slack.is_nan() || c.slack < c.stroke {
                out.push(err(
                    "E0762",
                    format!(
                        "the chain cannot be closed: it is assembled open, laid into the track \
                         and shut by ONE snap (joint 0, {} / {}) with the tensioner at its slack \
                         end, but there (t = {} mm) the chain is only {} mm longer than the \
                         loop — less than that joint's insertion stroke of {} mm (lip top + ball \
                         radius), so its ball cannot be lifted out to snap it shut — extend the \
                         tensioner's travel toward the slack end{}",
                        name_of(&names, s.links[s.links.len() - 1]),
                        name_of(&names, s.links[0]),
                        mm(c.slack_t),
                        mm(c.slack.max(0.0)),
                        mm(c.stroke),
                        match c.travel_needed {
                            Some(t) => format!(" (to about t = {} mm)", mm(t)),
                            None => String::new(),
                        }
                    ),
                    tspan,
                ));
            }
        }
        let n = s.links.len();
        for j in 0..n {
            for (meas, v, (lo, hi)) in joint_measures_at(design, &s, &placed.pose, j) {
                if v > hi + 1e-9 || v < lo - 1e-9 {
                    let conn_span = design
                        .connectors
                        .get(s.joints[j].connector)
                        .map(|c| c.span)
                        .unwrap_or(spec.span);
                    out.push(err(
                        "E0756",
                        format!(
                            "at the build phase ({} mm) the joint between links {} and {j} ({} / \
                             {}) is at {} {}°, outside its operating range ({} {}): the track \
                             bends the chain more than the joint allows — widen the joint's \
                             range, use a shorter pitch, or ease the track's bends",
                            mm(spec.phase),
                            (j + n - 1) % n,
                            name_of(&names, s.links[(j + n - 1) % n]),
                            name_of(&names, s.links[j]),
                            meas.name(),
                            crate::joint::deg(v),
                            meas.name(),
                            limit_text((lo, hi))
                        ),
                        conn_span,
                    ));
                }
            }
        }
    }
    out
}

/// `E0760`: a connector between two members that MOVE DIFFERENTLY along the ride (two
/// links, a link and the track, a part carried by one link and joined to another) — a
/// rigid connector there would stop the chain, so its build-phase agreement proves nothing.
/// Exempt: the ride's own connectors, the joints between consecutive links (articulated by
/// design, checked against their ranges), each wheel's ONE BEARING and the idler's ONE
/// SLIDE SEAT (their designed turning / sliding contact — checked for interference along
/// the motion by `simulate --motion`; [`crate::ride_motion::RideGroups`]). A wheel or the
/// idler held to what carries it by two connectors (locked: it would jam the chain) or by
/// none is `E0760` too.
fn cross_carrier_connectors(
    design: &Design,
    graph: &AssemblyGraph,
    names: &[String],
    s: &RideSetup,
) -> Vec<Diagnostic> {
    use crate::ride_motion::Carrier;
    let groups = crate::ride_motion::ride_groups(design, graph, s);
    let carriers = &groups.carriers;
    let joints: Vec<usize> = s.joints.iter().map(|j| j.connector).collect();
    let mut locked_edges: Vec<usize> = Vec::new();
    let mut out = Vec::new();
    for (who, edges) in &groups.locked {
        let (name, span, role, what) = match *who {
            Carrier::Wheel(w) => {
                let m = s.wheels[w].member;
                let span = design
                    .rides
                    .get(s.ride)
                    .and_then(|r| r.wheels.get(s.wheels[w].wheel))
                    .map(|x| x.span);
                (name_of(names, m), span, "wheel", "turns on exactly ONE connector to the structure (or to the tensioner's idler) — its BEARING")
            }
            Carrier::Idler => {
                let span = design
                    .rides
                    .get(s.ride)
                    .and_then(|r| r.tensioner.as_ref())
                    .map(|t| t.span);
                (
                    name_of(names, s.idler_member.unwrap_or(0)),
                    span,
                    "tensioner's idler",
                    "slides on exactly ONE connector to the structure — its SLIDE SEAT",
                )
            }
            _ => continue,
        };
        locked_edges.extend(edges.iter().copied());
        let list: Vec<String> = edges
            .iter()
            .filter_map(|&e| graph.edges.get(e))
            .filter_map(|e| design.connectors.get(e.connector).map(|c| (e, c)))
            .map(|(e, c)| {
                format!(
                    "{} between {} and {}",
                    c.kind.name(),
                    name_of(names, e.a),
                    name_of(names, e.b)
                )
            })
            .collect();
        let at = edges
            .get(1)
            .and_then(|&e| graph.edges.get(e))
            .and_then(|e| design.connectors.get(e.connector))
            .map(|c| c.span)
            .or(span)
            .unwrap_or(design.rides[s.ride].span);
        let msg = if edges.is_empty() {
            format!(
                "the {role} {name} has no connector to what carries it: a {role} {what}, and \
                 the parts attached to it turn with it"
            )
        } else {
            format!(
                "the {role} {name} is held by {} connectors ({}): a {role} {what}; the others \
                 LOCK it, and a locked {role} would jam the chain — keep one, and attach \
                 everything else to the {role} itself or to the structure",
                edges.len(),
                list.join("; ")
            )
        };
        out.push(err("E0760", msg, at));
    }
    let what = |c: Carrier| match c {
        Carrier::Static => "fixed with the track".to_string(),
        Carrier::Link(k) => format!("moving with link {k}"),
        Carrier::Idler => "sliding with the tensioner's idler".to_string(),
        Carrier::Wheel(w) => format!("turning with wheel #{w}"),
    };
    for (ei, e) in graph.edges.iter().enumerate() {
        let Some(c) = design.connectors.get(e.connector) else {
            continue;
        };
        if c.kind.ride().is_some() || joints.contains(&e.connector) {
            continue;
        }
        let (ca, cb) = (
            carriers.get(e.a).copied().unwrap_or(Carrier::Static),
            carriers.get(e.b).copied().unwrap_or(Carrier::Static),
        );
        if ca == cb || groups.is_seat(ei) || locked_edges.contains(&ei) {
            continue;
        }
        out.push(err(
            "E0760",
            format!(
                "{} ({}) and {} ({}) are joined by a {} connector, but they move differently as \
                 the chain runs: the connector only agrees at the build phase and would stop the \
                 chain everywhere else — join neighbouring links only by their joints, and fix a \
                 part (a paddle) to ONE link or to the track",
                name_of(names, e.a),
                what(ca),
                name_of(names, e.b),
                what(cb),
                c.kind.name()
            ),
            c.span,
        ));
    }
    out
}

/// The localized diagnostic of a route error during a ride solve (`E0755` for a loop that
/// does not close, `E0754` otherwise); `when` says where (`at the build phase`).
pub fn route_error_diag(e: &RouteError, spec: &RideSpec, tspan: Span, when: &str) -> Diagnostic {
    match e {
        RouteError::NoClosure {
            best_residual,
            residual_at_min,
            residual_at_max,
            best_t,
            ..
        } => {
            let travel = spec
                .tensioner
                .as_ref()
                .map(|t| t.travel)
                .unwrap_or((0.0, 0.0));
            let fix = if *residual_at_min > 0.0 && *residual_at_max > 0.0 {
                "the chain is too LONG for the track even at the tensioner's extreme: remove a \
                 link, lengthen the track, or extend the tensioner travel"
            } else if *residual_at_min < 0.0 && *residual_at_max < 0.0 {
                "the chain is too SHORT for the track even at the tensioner's extreme: add a \
                 link, shorten the track, or extend the tensioner travel"
            } else {
                "the closure jumps inside the travel (a joint switching branches): change the \
                 pitch or the track"
            };
            err(
                "E0755",
                format!(
                    "the chain loop cannot close inside the tensioner travel {when} ({} mm..{} \
                     mm): best residual {} mm at t = {} mm (> 0 = chain too long, < 0 = too \
                     short; {} mm at the travel's start, {} mm at its end) — {fix}",
                    mm(travel.0),
                    mm(travel.1),
                    format_residual(*best_residual),
                    mm(*best_t),
                    format_residual(*residual_at_min),
                    format_residual(*residual_at_max),
                ),
                tspan,
            )
        }
        RouteError::ClosureNotConverged { .. } => err(
            "E0755",
            format!("the chain loop cannot close {when}: {e}"),
            tspan,
        ),
        other => err(
            "E0754",
            format!("the ride cannot be solved {when}: {other}"),
            spec.span,
        ),
    }
}

fn format_residual(v: f64) -> String {
    if v.abs() >= 0.001 || v == 0.0 {
        mm(v)
    } else {
        format!("{v:.3e}")
    }
}

/// One line per ride for `datum assembly`: how the loop closed at the build phase (the
/// tensioner travel, its slack to either end of the range, the closure residual) and each
/// joint DOF's worst build-phase angle against its range. A ride that cannot be solved is
/// reported by [`ride_diagnostics`] instead (`None` line).
pub fn build_phase_summary(design: &Design, graph: &AssemblyGraph) -> Vec<String> {
    let mut out = Vec::new();
    for (r, s) in setups(design, graph).into_iter().enumerate() {
        let Ok(s) = s else { continue };
        let spec = &design.rides[r];
        let Ok(placed) = s.place_at(spec.phase) else {
            continue;
        };
        let t = placed.pose.tension;
        let tens = match &spec.tensioner {
            Some(ts) => format!(
                "the tensioner at t = {} mm (travel {}..{} mm: slack {} mm below, {} mm above)",
                mm(t),
                mm(ts.travel.0),
                mm(ts.travel.1),
                mm(t - ts.travel.0),
                mm(ts.travel.1 - t)
            ),
            None => "no tensioner".to_string(),
        };
        // The worst angle per DOF over the joints, with its range.
        let mut worst: Vec<(route::JointMeasure, f64, (f64, f64))> = Vec::new();
        for j in 0..s.links.len() {
            for (m, v, lim) in joint_measures_at(design, &s, &placed.pose, j) {
                match worst.iter_mut().find(|(wm, _, _)| *wm == m) {
                    Some(w) if v.abs() > w.1.abs() => *w = (m, v, lim),
                    Some(_) => {}
                    None => worst.push((m, v, lim)),
                }
            }
        }
        worst.sort_by_key(|w| w.0);
        let angles: Vec<String> = worst
            .iter()
            .map(|(m, v, lim)| {
                format!(
                    "{} {}° ({})",
                    m.name(),
                    crate::joint::deg(*v),
                    limit_text(*lim)
                )
            })
            .collect();
        let closing = closing_check(design, &s, spec, t)
            .map(|c| {
                format!(
                    "; assembled open and closed by one snap at the slack end (t = {} mm: slack {} \
                     mm {} the closing stroke {} mm)",
                    mm(c.slack_t),
                    mm(c.slack),
                    if c.slack >= c.stroke { "≥" } else { "<" },
                    mm(c.stroke)
                )
            })
            .unwrap_or_default();
        out.push(format!(
            "RIDE #{r}: {} links, pitch {} mm, closed at the build phase {} mm with {}, residual \
             {} mm; worst joint {}{closing} — the full circulation is `datum simulate --motion`",
            s.links.len(),
            mm(s.chain.pitch),
            mm(spec.phase),
            tens,
            format_residual(placed.pose.residual),
            if angles.is_empty() {
                "angles: none checked".to_string()
            } else {
                angles.join(", ")
            }
        ));
    }
    out
}
