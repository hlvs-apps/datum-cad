//! REPLAY: build a [`ParamModel`] through a [`GeometryBackend`] at one parameter point —
//! the CI check that a model reproduces datum's own geometry, with no CAD program in the
//! loop ([`compare_with_datum`]).
//!
//! [`replay`] evaluates the model at the point ([`ParamModel::evaluate`]: every number,
//! every guard) and builds every component's bodies feature by feature, in timeline order,
//! in the component's own frame; then it places every occurrence. Each construct maps onto
//! the backend calls datum's own lowering makes for the same shape (the check:
//! `docs/targets/MODEL.md` §8):
//!
//! - a sketch's closed curves → [`GeometryBackend::profile`] (polygons, rectangles, line
//!   outlines — validated and wound counter-clockwise by datum's own
//!   [`datum_core::geom::polygon_points`]) or [`GeometryBackend::profile_outline`] (exact
//!   arcs; a circle is two exact half arcs), built in the plane's `(u, v)` frame and moved
//!   onto the plane; a profile's further loops are holes (each built alike and cut);
//! - extrude → [`GeometryBackend::extrude`]; revolve → [`GeometryBackend::revolve_profile`]
//!   (its re-seated result turned back onto the model axis); sweep along ONE arc →
//!   [`GeometryBackend::sweep`] (datum's canonical `arc_path` frame, moved onto the path's
//!   start), along one line → an extrude, along a chain of tangent lines and arcs →
//!   [`GeometryBackend::sweep_segment_path`]; loft → [`GeometryBackend::loft`];
//! - primitives → `box3` / `cylinder` / `cone` / `sphere`; combine → `fuse_many` / `cut` /
//!   `intersect`; move → `translate` / `rotate`; mirror → `mirror`; fillet / chamfer →
//!   `fillet` / `chamfer` (all edges) or `fillet_edges` / `chamfer_edges` (keys); shell →
//!   `shell`; hole → a cylinder (plus counterbore / countersink / drill point) cut from the
//!   body; frozen → [`GeometryBackend::build_brep`];
//! - a body pattern → copies (`translate` / `rotate`) kept in the slot as a group; a
//!   feature pattern → each feature's tool body copied and applied again (join / cut /
//!   intersect / a new body);
//! - an occurrence → its component's shape [`GeometryBackend::locate`]d at the pose the model
//!   computes ([`EvaluatedModel::poses`]: its joint, else its placements); a component
//!   built alone places its children by their placements.
//!
//! Nothing is skipped: a construct the backend cannot build the way the model means it is
//! a [`ReplayError::Feature`] naming the feature (`component/feature`).
//!
//! The backend selects keyed edges and faces by their centre of mass (the OCCT shim's
//! nearest-midpoint / nearest-centroid lookup), so an [`EdgeKey`]'s point must be its
//! edge's midpoint and a [`FaceKey`]'s point its face's centroid — what datum's own tag
//! resolution produces.

mod compare;
mod frame;
#[cfg(test)]
mod tests;

pub use compare::{
    check_against_datum, compare_with_datum, deviations, measure, Comparison, DatumMapping,
    DatumSource, Deviation, Measures, REPLAY_TOLERANCE,
};
pub use frame::Pose;

use std::collections::{BTreeMap, BTreeSet};
use std::fmt;

use datum_core::geom::{
    arc_through, GeometryBackend, GeometryError, Handle, OutlinePoint, PathSpec, PathSpecKind,
    ProfileAxis, SegmentSweepSpec, SweepPiece, MAX_PATTERN_COPIES, PATH_ARC_SEGMENTS_PER_QUARTER,
};
use datum_core::param::ExprEval;
use datum_core::path_frame::PathFrame;

use crate::model::*;
use crate::target::Scope;
use frame::{axis_vec, cross, dot, norm, place, rotation, scale, sub, unit, Frame, Loop, Vec3};

/// One live body slot of a replayed component.
#[derive(Clone, Debug, PartialEq)]
pub struct ReplayedBody {
    pub slot: BodyId,
    /// The slot's name ([`Component::bodies`]).
    pub name: String,
    /// Its bodies: one, or the original and every copy after a body pattern.
    pub handles: Vec<Handle>,
}

/// One component built in its own frame.
#[derive(Clone, Debug, PartialEq)]
pub struct ReplayedComponent {
    pub id: ComponentId,
    pub name: String,
    /// The slots alive at the end of the timeline (made, not consumed), in slot order.
    pub bodies: Vec<ReplayedBody>,
    /// The component's shape: its one body, or the compound of all of them; `None` when it
    /// has none (a sub-assembly without own features, a purchased part that is only
    /// marked).
    pub shape: Option<Handle>,
}

/// One occurrence placed in the root's frame (or, for [`Scope::Component`], the frame of
/// the component built alone).
#[derive(Clone, Debug, PartialEq)]
pub struct ReplayedOccurrence {
    /// Its index path ([`walk_occurrences`]).
    pub path: OccPath,
    /// The `/`-joined member name (`br/a`).
    pub name: String,
    pub component: ComponentId,
    /// The composed pose (parents' placements, then its own).
    pub pose: Pose,
    /// The component's shape at that pose; `None` when the component has none.
    pub placed: Option<Handle>,
}

/// What [`replay`] built.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Replayed {
    /// Every component in scope, in model order.
    pub components: Vec<ReplayedComponent>,
    /// Every occurrence in scope, depth-first ([`walk_occurrences`] order).
    pub occurrences: Vec<ReplayedOccurrence>,
}

impl Replayed {
    /// The replayed component `id`, if it was in scope.
    pub fn component(&self, id: ComponentId) -> Option<&ReplayedComponent> {
        self.components.iter().find(|c| c.id == id)
    }

    /// The occurrence at `path`, if it was in scope.
    pub fn occurrence(&self, path: &OccPath) -> Option<&ReplayedOccurrence> {
        self.occurrences.iter().find(|o| o.path == *path)
    }

    /// The occurrence with the `/`-joined member name `name`.
    pub fn occurrence_named(&self, name: &str) -> Option<&ReplayedOccurrence> {
        self.occurrences.iter().find(|o| o.name == name)
    }
}

/// Why a replay built nothing.
#[derive(Clone, Debug, PartialEq)]
pub enum ReplayError {
    /// The model breaks a rule ([`ParamModel::validate`]).
    Invalid(Vec<ModelError>),
    /// The point does not evaluate: an entry naming no free parameter, or an expression
    /// that fails there.
    Point(Vec<EvalIssue>),
    /// A guard does not hold at the point: the model does not describe the design there.
    Guard {
        index: usize,
        note: String,
        status: GuardStatus,
    },
    /// The scope names no component.
    Scope(String),
    /// A feature could not be built (`site` = `component/feature`).
    Feature {
        site: String,
        construct: Construct,
        message: String,
    },
    /// A component's bodies or an occurrence could not be put together / placed.
    Place { site: String, message: String },
}

impl fmt::Display for ReplayError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            ReplayError::Invalid(errs) => {
                let l: Vec<String> = errs.iter().map(|e| e.to_string()).collect();
                write!(f, "invalid model: {}", l.join("; "))
            }
            ReplayError::Point(issues) => {
                let l: Vec<String> = issues
                    .iter()
                    .map(|i| format!("{}: {}", i.site, i.error))
                    .collect();
                write!(f, "the point does not evaluate: {}", l.join("; "))
            }
            ReplayError::Guard {
                index,
                note,
                status,
            } => {
                let why = match status {
                    GuardStatus::Holds => "holds".to_string(),
                    GuardStatus::Violated => "is violated".to_string(),
                    GuardStatus::Error(e) => format!("does not evaluate ({e})"),
                };
                write!(f, "guard {index} `{note}` {why} at the point")
            }
            ReplayError::Scope(m) => f.write_str(m),
            ReplayError::Feature {
                site,
                construct,
                message,
            } => write!(f, "{site} ({}): {message}", construct.name()),
            ReplayError::Place { site, message } => write!(f, "{site}: {message}"),
        }
    }
}

impl std::error::Error for ReplayError {}

/// A backend failure as a replay message (its code kept).
pub(crate) fn kernel<T>(r: Result<T, GeometryError>) -> Result<T, String> {
    r.map_err(|e| match e.code {
        Some(c) => format!("kernel ({c}): {}", e.message),
        None => format!("kernel: {}", e.message),
    })
}

/// Build `model` at `point` (free parameters by name; a missing one takes its default)
/// through `backend`: every component in `scope` in its own frame, feature by feature,
/// then every occurrence in scope at its composed pose. See the module docs for the
/// construct → backend-call map. Deterministic: the same model, point and backend state
/// give the same calls.
///
/// Errors: an invalid model, a point that does not evaluate, a violated guard, a scope
/// naming no component, and every construct that cannot be built — the first one, named
/// by its `component/feature` site.
pub fn replay<B: GeometryBackend + ?Sized>(
    model: &ParamModel,
    point: &BTreeMap<String, Quantity>,
    scope: &Scope,
    backend: &mut B,
) -> Result<Replayed, ReplayError> {
    model.validate().map_err(ReplayError::Invalid)?;
    let evaluated = model.evaluate(point);
    if !evaluated.issues.is_empty() {
        return Err(ReplayError::Point(evaluated.issues));
    }
    for (index, (g, status)) in model.guards.iter().zip(&evaluated.guards).enumerate() {
        if *status != GuardStatus::Holds {
            let note = if g.note.is_empty() {
                g.cond.display(&model.arena)
            } else {
                g.note.clone()
            };
            return Err(ReplayError::Guard {
                index,
                note,
                status: status.clone(),
            });
        }
    }
    let bound: BTreeMap<String, Quantity> = model
        .params
        .iter()
        .filter(|p| matches!(p.role, ParamRole::Free { .. }))
        .map(|p| {
            (
                p.name.clone(),
                point.get(&p.name).copied().unwrap_or(p.default),
            )
        })
        .collect();
    let (in_scope, top): (Vec<usize>, &[Occurrence]) = match scope {
        Scope::Assembly => ((0..model.components.len()).collect(), &model.occurrences),
        Scope::Component(id) => {
            let comp = model.component(*id).ok_or_else(|| {
                ReplayError::Scope(format!("the scope names no component #{}", id.0))
            })?;
            (reachable(model, id.0), &comp.occurrences)
        }
    };
    let mut cx = Cx {
        ev: ExprEval::new(&model.arena, &bound),
        backend,
    };
    let mut out = Replayed::default();
    for ci in in_scope {
        out.components
            .push(cx.component(&model.components[ci], ComponentId(ci))?);
    }
    let mut poses: BTreeMap<Vec<usize>, Pose> = BTreeMap::new();
    for (path, name, occ) in walk_occurrences_from(model, top, MAX_OCCURRENCES) {
        let site = format!("occurrence {name}");
        let place_err = |message: String| ReplayError::Place {
            site: site.clone(),
            message,
        };
        // The whole assembly: every pose as the model computes it (its joints, else its
        // placement chain); a component built alone: its children's placements.
        let pose = match (scope, evaluated.pose(&path)) {
            (Scope::Assembly, Some(p)) => Pose {
                rot: p.pose.rot,
                trans: p.pose.trans,
            },
            (Scope::Assembly, None) => {
                return Err(place_err("the model computes no pose for it".to_string()))
            }
            _ => {
                let local = cx.placement(&occ.placement).map_err(place_err)?;
                let parent = match path.0.split_last() {
                    Some((_, up)) if !up.is_empty() => {
                        poses.get(up).copied().unwrap_or(Pose::IDENTITY)
                    }
                    _ => Pose::IDENTITY,
                };
                parent.compose(&local)
            }
        };
        poses.insert(path.0.clone(), pose);
        let shape = out.component(occ.component).and_then(|c| c.shape);
        let placed = match shape {
            Some(h) => Some(cx.locate(h, &pose).map_err(place_err)?),
            None => None,
        };
        out.occurrences.push(ReplayedOccurrence {
            path,
            name,
            component: occ.component,
            pose,
            placed,
        });
    }
    Ok(out)
}

/// Component `root` and every component its child occurrences reach, in model order.
fn reachable(model: &ParamModel, root: usize) -> Vec<usize> {
    let mut seen = BTreeSet::from([root]);
    let mut stack = vec![root];
    while let Some(c) = stack.pop() {
        for o in &model.components[c].occurrences {
            if o.component.0 < model.components.len() && seen.insert(o.component.0) {
                stack.push(o.component.0);
            }
        }
    }
    seen.into_iter().collect()
}

/// A body slot's state along the timeline.
#[derive(Clone, Debug, PartialEq)]
enum SlotState {
    Empty,
    Live(Vec<Handle>),
    Consumed,
}

/// The body a body-making feature made BEFORE it was merged into its slot, and how it was
/// merged — what a feature pattern repeats.
#[derive(Clone, Copy, Debug)]
struct Tool {
    op: BodyOp,
    handle: Handle,
}

/// One component's replay state.
struct Comp<'c> {
    comp: &'c Component,
    slots: Vec<SlotState>,
    tools: BTreeMap<usize, Tool>,
}

impl Comp<'_> {
    fn name(&self, b: BodyId) -> String {
        match self.comp.bodies.get(b.0) {
            Some(n) => format!("body slot #{} `{n}`", b.0),
            None => format!("body slot #{}", b.0),
        }
    }

    /// The bodies of slot `b` (one, or a pattern's group).
    fn bodies(&self, b: BodyId) -> Result<&[Handle], String> {
        match self.slots.get(b.0) {
            Some(SlotState::Live(hs)) => Ok(hs),
            Some(SlotState::Empty) => Err(format!("{} is used before it is made", self.name(b))),
            Some(SlotState::Consumed) => Err(format!(
                "{} was consumed by an earlier feature",
                self.name(b)
            )),
            None => Err(format!("no body slot #{}", b.0)),
        }
    }

    /// The ONE body of slot `b`; a pattern's group is an error (the operation needs one).
    fn single(&self, b: BodyId) -> Result<Handle, String> {
        match self.bodies(b)? {
            [h] => Ok(*h),
            hs => Err(format!(
                "{} holds {} bodies (a pattern's group) — the replay applies this to one body",
                self.name(b),
                hs.len()
            )),
        }
    }

    fn set(&mut self, b: BodyId, hs: Vec<Handle>) -> Result<(), String> {
        let name = self.name(b);
        let slot = self
            .slots
            .get_mut(b.0)
            .ok_or_else(|| format!("no {name}"))?;
        *slot = SlotState::Live(hs);
        Ok(())
    }
}

/// Which way a pattern copies.
#[derive(Clone, Copy)]
enum Layout {
    Linear { axis: usize, spacing: f64 },
    Circular { axis: usize, angle: f64 },
}

/// The shape of a sweep path.
#[derive(Clone, Debug, PartialEq)]
enum PathShape {
    /// One arc or line, in datum's canonical `arc_path` frame (start at the origin, tangent
    /// `+Z`, an arc bending toward `+X`).
    Arc {
        radius: f64,
        angle: f64,
    },
    Line {
        length: f64,
    },
    /// Several, in the component's frame.
    Chain(SegmentSweepSpec),
}

/// One segment of a sweep path at the point: where it ends in the path's plane, its unit
/// tangents at both ends and what the backend sweeps along.
struct PathPiece {
    end: (f64, f64),
    tangents: [Vec3; 2],
    sweep: SweepPiece,
}

/// The replay's evaluation + backend.
struct Cx<'a, B: ?Sized> {
    ev: ExprEval<'a>,
    backend: &'a mut B,
}

fn base_frame(b: BasePlane) -> Frame {
    let (u, v) = match b {
        BasePlane::XY => ([1.0, 0.0, 0.0], [0.0, 1.0, 0.0]),
        BasePlane::XZ => ([1.0, 0.0, 0.0], [0.0, 0.0, 1.0]),
        BasePlane::YZ => ([0.0, 1.0, 0.0], [0.0, 0.0, 1.0]),
    };
    Frame::new([0.0; 3], u, v)
}

fn axis_index(a: Axis) -> usize {
    match a {
        Axis::X => 0,
        Axis::Y => 1,
        Axis::Z => 2,
    }
}

fn sketch_of(comp: &Component, fid: FeatureId) -> Result<&Sketch, String> {
    match comp.features.get(fid.0).map(|f| &f.kind) {
        Some(FeatureKind::Sketch(s)) => Ok(s),
        _ => Err(format!("feature #{} is not a sketch", fid.0)),
    }
}

/// The sampled spine datum's `arc_path` hands the backend (the same fixed resolution;
/// the OCCT backend builds the exact arc from `kind`).
fn arc_spec(radius: f64, angle: f64) -> Result<PathSpec, String> {
    if !(radius.is_finite() && radius > 0.0) {
        return Err(format!(
            "the path arc's radius must be positive (got {radius})"
        ));
    }
    if !(angle > 0.0 && angle <= std::f64::consts::TAU + 1e-9) {
        return Err(format!(
            "the path arc's angle must be in (0, 2π] (got {angle} rad)"
        ));
    }
    let quarters = angle / std::f64::consts::FRAC_PI_2;
    let segs = ((quarters * PATH_ARC_SEGMENTS_PER_QUARTER as f64).ceil() as u32).max(2);
    let points = (0..=segs)
        .map(|i| {
            let t = angle * (i as f64) / (segs as f64);
            (radius * (1.0 - t.cos()), 0.0, radius * t.sin())
        })
        .collect();
    Ok(PathSpec {
        kind: PathSpecKind::Arc { radius, angle },
        points,
    })
}

impl<B: GeometryBackend + ?Sized> Cx<'_, B> {
    fn num(&mut self, id: ExprId) -> Result<f64, String> {
        let q = self
            .ev
            .value(id)
            .map_err(|e| format!("expression #{}: {e}", id.index()))?;
        if q.value.is_finite() {
            Ok(q.value)
        } else {
            Err(format!("expression #{} is not finite here", id.index()))
        }
    }

    fn p2(&mut self, p: P2) -> Result<(f64, f64), String> {
        Ok((self.num(p.u)?, self.num(p.v)?))
    }

    fn v3(&mut self, v: V3) -> Result<Vec3, String> {
        Ok([self.num(v[0])?, self.num(v[1])?, self.num(v[2])?])
    }

    fn placement(&mut self, p: &Placement) -> Result<Pose, String> {
        let rot = match p.rotation {
            Rotation::Identity => Pose::IDENTITY.rot,
            Rotation::AxisAngle { axis, angle } => {
                let a = unit(self.v3(axis)?).ok_or("a zero rotation axis")?;
                rotation(a, self.num(angle)?)
            }
            Rotation::Basis { x, y, z } => {
                Pose::from_columns(self.v3(x)?, self.v3(y)?, self.v3(z)?, [0.0; 3]).rot
            }
        };
        Ok(Pose {
            rot,
            trans: self.v3(p.translation)?,
        })
    }

    /// `h` at `pose`, for queries (the backend's cheap rigid relocation).
    fn locate(&mut self, h: Handle, pose: &Pose) -> Result<Handle, String> {
        let (axis, angle, trans) = pose
            .axis_angle()
            .ok_or("the placement's rotation is not orthonormal and right-handed")?;
        kernel(self.backend.locate(h, axis, angle, trans))
    }

    /// A sketch plane's frame at the point (a path-start plane: the path's start frame).
    fn frame(&mut self, comp: &Component, plane: &SketchPlane) -> Result<Frame, String> {
        match *plane {
            SketchPlane::Base(b) => Ok(base_frame(b)),
            SketchPlane::Offset { base, distance } => {
                let f = base_frame(base);
                let d = self.num(distance)?;
                Ok(Frame::new(scale(f.n, d), f.u, f.v))
            }
            SketchPlane::Angled { base, axis, angle } => {
                let f = base_frame(base);
                let k = axis_vec(axis_index(axis));
                if dot(k, f.n) != 0.0 {
                    return Err("an angled plane's axis must lie in its base plane".to_string());
                }
                let r = Pose {
                    rot: rotation(k, self.num(angle)?),
                    trans: [0.0; 3],
                };
                Ok(Frame::new([0.0; 3], r.apply_dir(f.u), r.apply_dir(f.v)))
            }
            SketchPlane::PathStart { path } => Ok(self.path(comp, path)?.0),
        }
    }

    /// Path sketch `fid`: its start frame (origin = the start, `n` = the start tangent,
    /// `u` toward an arc's centre) and its shape in that frame.
    fn path(&mut self, comp: &Component, fid: FeatureId) -> Result<(Frame, PathShape), String> {
        let sk = sketch_of(comp, fid)?;
        if let SketchPlane::PathStart { .. } = sk.plane {
            return Err(format!("path sketch #{} lies on a path-start plane", fid.0));
        }
        let pf = self.frame(comp, &sk.plane)?;
        let (start, segments) = match sk.curves.as_slice() {
            [Curve::Chain { start, segments }] => (*start, segments),
            [Curve::Spline { .. }] => {
                return Err(
                    "a sweep along a spline: the model holds no `up` direction for \
                            the backend's point-path sweep (sweep_point_path)"
                        .to_string(),
                )
            }
            _ => return Err(format!("sketch #{} is not a path (one open curve)", fid.0)),
        };
        let s = self.p2(start)?;
        let ps = pf.point(s);
        let mut at = s;
        let mut pieces: Vec<PathPiece> = Vec::with_capacity(segments.len());
        for (i, seg) in segments.iter().enumerate() {
            let piece = self.path_piece(&pf, at, seg)?;
            if let Some(before) = pieces.last() {
                if norm(sub(before.tangents[1], piece.tangents[0])) > 1e-9 {
                    return Err(format!(
                        "the path has a corner where segment {i} starts: the backend sweeps \
                         along tangent joins only"
                    ));
                }
            }
            at = piece.end;
            pieces.push(piece);
        }
        let first = pieces.first().ok_or("a path without segments")?;
        let t = first.tangents[0];
        // The seat at a joint: `z` the tangent, `y` against the plane's normal all along.
        let across = |t: Vec3| unit(cross(t, pf.n)).ok_or("internal: a path leaves its plane");
        match pieces.as_slice() {
            [PathPiece {
                sweep: SweepPiece::Arc { centre, angle, .. },
                ..
            }] => {
                let to_centre = sub(*centre, ps);
                let x = unit(to_centre).ok_or("a degenerate path arc")?;
                let shape = PathShape::Arc {
                    radius: norm(to_centre),
                    angle: *angle,
                };
                Ok((Frame::new(ps, x, cross(t, x)), shape))
            }
            [_] => {
                let x = across(t)?;
                let length = norm(sub(pf.point(at), ps));
                Ok((Frame::new(ps, x, cross(t, x)), PathShape::Line { length }))
            }
            many => {
                let seat = |p: (f64, f64), z: Vec3| -> Result<PathFrame, String> {
                    let x = across(z)?;
                    Ok(PathFrame {
                        origin: pf.point(p),
                        x,
                        y: cross(z, x),
                        z,
                    })
                };
                let mut joints = vec![seat(s, t)?];
                for piece in many {
                    joints.push(seat(piece.end, piece.tangents[1])?);
                }
                let start = Frame::new(ps, joints[0].x, joints[0].y);
                let pieces = pieces.into_iter().map(|p| p.sweep).collect();
                let spec = SegmentSweepSpec { joints, pieces };
                Ok((start, PathShape::Chain(spec)))
            }
        }
    }

    /// Segment `seg` of a path in the plane `pf`, from its point `s`.
    fn path_piece(
        &mut self,
        pf: &Frame,
        s: (f64, f64),
        seg: &Segment,
    ) -> Result<PathPiece, String> {
        let dir = |d: (f64, f64)| unit(frame::add(scale(pf.u, d.0), scale(pf.v, d.1)));
        match *seg {
            Segment::Line { to } => {
                let e = self.p2(to)?;
                let t = dir((e.0 - s.0, e.1 - s.1)).ok_or("the path line has zero length")?;
                Ok(PathPiece {
                    end: e,
                    tangents: [t, t],
                    sweep: SweepPiece::Line,
                })
            }
            Segment::Arc { mid, to, .. } => {
                let (m, e) = (self.p2(mid)?, self.p2(to)?);
                let (c, _, _, sweep) = arc_through(s, m, e)
                    .ok_or("a degenerate path arc (its three points are collinear)")?;
                // A tangent: the radius turned a quarter in the arc's sense.
                let sign = if sweep >= 0.0 { 1.0 } else { -1.0 };
                let tangent = |p: (f64, f64)| {
                    dir(((c.1 - p.1) * sign, (p.0 - c.0) * sign)).ok_or("a degenerate path arc")
                };
                Ok(PathPiece {
                    end: e,
                    tangents: [tangent(s)?, tangent(e)?],
                    sweep: SweepPiece::Arc {
                        centre: pf.point(c),
                        axis: scale(pf.n, sign),
                        angle: sweep.abs(),
                    },
                })
            }
        }
    }

    /// The closed loops of a profile sketch, in its plane's `(u, v)` coordinates.
    fn loops(&mut self, s: &Sketch) -> Result<Vec<Loop>, String> {
        let mut out = Vec::with_capacity(s.curves.len());
        for (i, c) in s.curves.iter().enumerate() {
            let lp = match c {
                Curve::Ellipse {
                    center,
                    width,
                    height,
                } => Loop::Ellipse {
                    c: self.p2(*center)?,
                    rx: self.num(*width)? / 2.0,
                    ry: self.num(*height)? / 2.0,
                    angle: 0.0,
                },
                Curve::Circle { center, diameter } => Loop::Circle {
                    c: self.p2(*center)?,
                    r: self.num(*diameter)? / 2.0,
                },
                Curve::Rect {
                    corner,
                    width,
                    height,
                } => {
                    let (u, v) = self.p2(*corner)?;
                    let (w, h) = (self.num(*width)?, self.num(*height)?);
                    Loop::Poly(vec![(u, v), (u + w, v), (u + w, v + h), (u, v + h)])
                }
                Curve::Polygon { vertices } => {
                    let mut pts = Vec::with_capacity(vertices.len());
                    for v in vertices {
                        pts.push(self.p2(*v)?);
                    }
                    Loop::Poly(pts)
                }
                Curve::Outline { start, segments } => {
                    let s0 = self.p2(*start)?;
                    let mut cur = s0;
                    let mut pts = Vec::with_capacity(segments.len());
                    for seg in segments {
                        match *seg {
                            Segment::Line { to } => {
                                pts.push(OutlinePoint {
                                    at: cur,
                                    arc_through: None,
                                });
                                cur = self.p2(to)?;
                            }
                            Segment::Arc { mid, to, .. } => {
                                pts.push(OutlinePoint {
                                    at: cur,
                                    arc_through: Some(self.p2(mid)?),
                                });
                                cur = self.p2(to)?;
                            }
                        }
                    }
                    let gap = (cur.0 - s0.0).hypot(cur.1 - s0.1);
                    if gap > 1e-9 * (1.0 + s0.0.hypot(s0.1)) {
                        return Err(format!(
                            "curve {i}: the outline does not close at this point (gap {gap} mm)"
                        ));
                    }
                    if pts.iter().all(|p| p.arc_through.is_none()) {
                        Loop::Poly(pts.iter().map(|p| p.at).collect())
                    } else {
                        Loop::Outline(pts)
                    }
                }
                Curve::Chain { .. } | Curve::Spline { .. } | Curve::Helix { .. } => {
                    return Err(format!("curve {i} of the profile is open"));
                }
            };
            out.push(lp);
        }
        if out.is_empty() {
            return Err("the profile sketch holds no curve".to_string());
        }
        Ok(out)
    }

    /// The solid of a profile REGION: `make` applied to the outer loop's face, minus
    /// `make` of every hole loop's face.
    fn region(
        &mut self,
        loops: &[Loop],
        mut make: impl FnMut(&mut B, Handle) -> Result<Handle, String>,
    ) -> Result<Handle, String> {
        let (outer, holes) = loops.split_first().ok_or("an empty profile")?;
        let face = outer.face(&mut *self.backend)?;
        let mut solid = make(&mut *self.backend, face)?;
        for h in holes {
            let face = h.face(&mut *self.backend)?;
            let tool = make(&mut *self.backend, face)?;
            solid = kernel(self.backend.cut(solid, tool))?;
        }
        Ok(solid)
    }

    /// Merge `solid` into its slot by `op`.
    fn merge(&mut self, st: &mut Comp, op: BodyOp, solid: Handle) -> Result<(), String> {
        match op {
            BodyOp::New(b) => st.set(b, vec![solid]),
            BodyOp::Join(b) => {
                let t = st.single(b)?;
                let r = kernel(self.backend.fuse(t, solid))?;
                st.set(b, vec![r])
            }
            BodyOp::Cut(b) => {
                let t = st.single(b)?;
                let r = kernel(self.backend.cut(t, solid))?;
                st.set(b, vec![r])
            }
            BodyOp::Intersect(b) => {
                let t = st.single(b)?;
                let r = kernel(self.backend.intersect(t, solid))?;
                st.set(b, vec![r])
            }
        }
    }

    /// Merge a body-making feature's solid and remember it as the feature's tool.
    fn made(&mut self, st: &mut Comp, fi: usize, op: BodyOp, solid: Handle) -> Result<(), String> {
        self.merge(st, op, solid)?;
        st.tools.insert(fi, Tool { op, handle: solid });
        Ok(())
    }

    fn component(
        &mut self,
        comp: &Component,
        id: ComponentId,
    ) -> Result<ReplayedComponent, ReplayError> {
        let mut st = Comp {
            comp,
            slots: vec![SlotState::Empty; comp.bodies.len()],
            tools: BTreeMap::new(),
        };
        for (fi, f) in comp.features.iter().enumerate() {
            self.feature(&mut st, fi, &f.kind)
                .map_err(|message| ReplayError::Feature {
                    site: format!("{}/{}", comp.name, f.name),
                    construct: f.kind.construct(),
                    message,
                })?;
        }
        let mut bodies = Vec::new();
        let mut all = Vec::new();
        for (i, s) in st.slots.iter().enumerate() {
            if let SlotState::Live(hs) = s {
                all.extend(hs.iter().copied());
                bodies.push(ReplayedBody {
                    slot: BodyId(i),
                    name: comp.bodies[i].clone(),
                    handles: hs.clone(),
                });
            }
        }
        let shape =
            match all.as_slice() {
                [] => None,
                [h] => Some(*h),
                hs => Some(kernel(self.backend.compound(hs)).map_err(|message| {
                    ReplayError::Place {
                        site: format!("component {}", comp.name),
                        message,
                    }
                })?),
            };
        Ok(ReplayedComponent {
            id,
            name: comp.name.clone(),
            bodies,
            shape,
        })
    }

    fn feature(&mut self, st: &mut Comp, fi: usize, kind: &FeatureKind) -> Result<(), String> {
        let comp = st.comp;
        match kind {
            FeatureKind::Sketch(_) => Ok(()),
            // The target's thread on the plain cylinder / bore: the replay — datum's own build
            // of the plain view — has no thread to cut (the check compares the plain body).
            FeatureKind::Thread(_) => Ok(()),
            FeatureKind::Extrude {
                profile,
                distance,
                direction,
                op,
            } => {
                let sk = sketch_of(comp, *profile)?;
                let fr = self.frame(comp, &sk.plane)?;
                let loops = self.loops(sk)?;
                let d = self.num(*distance)?;
                let negative = *direction == ExtentDirection::Negative;
                let solid = self.region(&loops, |b, face| {
                    let face = if negative {
                        kernel(b.translate(face, 0.0, 0.0, -d))?
                    } else {
                        face
                    };
                    kernel(b.extrude(face, d))
                })?;
                let solid = place(&mut *self.backend, solid, &fr.pose())?;
                self.made(st, fi, *op, solid)
            }
            FeatureKind::Revolve {
                profile,
                axis,
                angle,
                op,
            } => {
                let solid = self.revolve(comp, *profile, *axis, *angle)?;
                self.made(st, fi, *op, solid)
            }
            FeatureKind::Sweep { profile, path, op } => {
                let solid = self.sweep(comp, *profile, *path)?;
                self.made(st, fi, *op, solid)
            }
            FeatureKind::Loft { sections, op } => {
                let mut faces = Vec::with_capacity(sections.len());
                for (k, s) in sections.iter().enumerate() {
                    let sk = sketch_of(comp, *s)?;
                    let fr = self.frame(comp, &sk.plane)?;
                    let loops = self.loops(sk)?;
                    let [lp] = loops.as_slice() else {
                        return Err(format!(
                            "loft section {k} holds {} loops — the backend lofts one loop per \
                             section",
                            loops.len()
                        ));
                    };
                    let face = lp.face(&mut *self.backend)?;
                    faces.push(place(&mut *self.backend, face, &fr.pose())?);
                }
                let solid = kernel(self.backend.loft(&faces))?;
                self.made(st, fi, *op, solid)
            }
            FeatureKind::Primitive { shape, body } => {
                let h = match *shape {
                    Primitive::Box { x, y, z } => {
                        let (x, y, z) = (self.num(x)?, self.num(y)?, self.num(z)?);
                        kernel(self.backend.box3(x, y, z))?
                    }
                    Primitive::Cylinder { diameter, height } => {
                        let (d, h) = (self.num(diameter)?, self.num(height)?);
                        kernel(self.backend.cylinder(d, h))?
                    }
                    Primitive::Cone {
                        base_diameter,
                        top_diameter,
                        height,
                    } => {
                        let (b, t, h) = (
                            self.num(base_diameter)?,
                            self.num(top_diameter)?,
                            self.num(height)?,
                        );
                        kernel(self.backend.cone(b, t, h))?
                    }
                    Primitive::Sphere { diameter } => {
                        let d = self.num(diameter)?;
                        kernel(self.backend.sphere(d))?
                    }
                };
                self.made(st, fi, BodyOp::New(*body), h)
            }
            FeatureKind::Fillet {
                body,
                edges,
                radius,
            } => {
                let h = st.single(*body)?;
                let r = self.num(*radius)?;
                let out = match edges {
                    EdgeSelection::All => kernel(self.backend.fillet(h, r))?,
                    EdgeSelection::Keys(keys) => {
                        let keys = self.edge_keys(keys)?;
                        kernel(self.backend.fillet_edges(h, &keys, r))?
                    }
                };
                st.set(*body, vec![out])
            }
            FeatureKind::Chamfer {
                body,
                edges,
                distance,
            } => {
                let h = st.single(*body)?;
                let d = self.num(*distance)?;
                let out = match edges {
                    EdgeSelection::All => kernel(self.backend.chamfer(h, d))?,
                    EdgeSelection::Keys(keys) => {
                        let keys = self.edge_keys(keys)?;
                        kernel(self.backend.chamfer_edges(h, &keys, d))?
                    }
                };
                st.set(*body, vec![out])
            }
            FeatureKind::Stitch { sheets, body } => {
                let faces = sheets
                    .iter()
                    .map(|&s| st.single(s))
                    .collect::<Result<Vec<_>, _>>()?;
                let solid = kernel(self.backend.stitch(&faces))?;
                st.set(*body, vec![solid])?;
                for sheet in sheets {
                    st.slots[sheet.0] = SlotState::Consumed;
                }
                Ok(())
            }
            FeatureKind::Thicken {
                sheet,
                thickness,
                body,
            } => {
                let face = st.single(*sheet)?;
                let distance = self.num(*thickness)?;
                let solid = kernel(self.backend.thicken(face, distance))?;
                st.set(*body, vec![solid])?;
                st.slots[sheet.0] = SlotState::Consumed;
                Ok(())
            }
            FeatureKind::Shell {
                body,
                open,
                thickness,
            } => {
                let h = st.single(*body)?;
                let mut keys = Vec::with_capacity(open.len());
                for k in open {
                    let p = self.v3(k.point)?;
                    let n = unit(self.v3(k.normal)?).ok_or("a face key with a zero normal")?;
                    keys.push(datum_core::geom::FaceKey {
                        point: (p[0], p[1], p[2]),
                        normal: (n[0], n[1], n[2]),
                    });
                }
                let t = self.num(*thickness)?;
                let out = kernel(self.backend.shell(h, &keys, t))?;
                st.set(*body, vec![out])
            }
            FeatureKind::Combine {
                target,
                tools,
                op,
                keep_tools,
            } => {
                let t = st.single(*target)?;
                let mut hs = Vec::new();
                for b in tools {
                    hs.extend_from_slice(st.bodies(*b)?);
                }
                if hs.is_empty() {
                    return Err("a combine with no tool body".to_string());
                }
                let out = match op {
                    CombineOp::Join => {
                        let mut all = vec![t];
                        all.extend(hs);
                        kernel(self.backend.fuse_many(&all))?
                    }
                    CombineOp::Cut => {
                        let mut acc = t;
                        for h in hs {
                            acc = kernel(self.backend.cut(acc, h))?;
                        }
                        acc
                    }
                    CombineOp::Intersect => {
                        let mut acc = t;
                        for h in hs {
                            acc = kernel(self.backend.intersect(acc, h))?;
                        }
                        acc
                    }
                };
                st.set(*target, vec![out])?;
                if !keep_tools {
                    for b in tools {
                        if let Some(s) = st.slots.get_mut(b.0) {
                            *s = SlotState::Consumed;
                        }
                    }
                }
                Ok(())
            }
            FeatureKind::Move { bodies, motion } => {
                let mut seen = BTreeSet::new();
                let motion = match *motion {
                    Motion::Translate { offset } => (self.v3(offset)?, None),
                    Motion::Rotate { axis, angle } => {
                        let a = unit(self.v3(axis)?).ok_or("a zero rotation axis")?;
                        ([0.0; 3], Some((a, self.num(angle)?)))
                    }
                };
                for b in bodies {
                    if !seen.insert(b.0) {
                        continue;
                    }
                    let hs = st.bodies(*b)?.to_vec();
                    let mut moved = Vec::with_capacity(hs.len());
                    for h in hs {
                        moved.push(match motion {
                            (o, None) => kernel(self.backend.translate(h, o[0], o[1], o[2]))?,
                            (_, Some((a, angle))) => {
                                kernel(self.backend.rotate(h, a[0], a[1], a[2], angle))?
                            }
                        });
                    }
                    st.set(*b, moved)?;
                }
                Ok(())
            }
            FeatureKind::Mirror { body, normal } => {
                let n = self.v3(*normal)?;
                if unit(n).is_none() {
                    return Err("a mirror with a zero normal".to_string());
                }
                let hs = st.bodies(*body)?.to_vec();
                let mut out = Vec::with_capacity(hs.len());
                for h in hs {
                    out.push(kernel(self.backend.mirror(h, n[0], n[1], n[2]))?);
                }
                st.set(*body, out)
            }
            FeatureKind::Pattern { of, layout } => self.pattern(st, of, layout),
            FeatureKind::Hole(h) => self.hole(st, fi, h),
            FeatureKind::SurfacePatch {
                body, net, trims, ..
            } => {
                let cols = net.first().map_or(0, Vec::len);
                let poles = net
                    .iter()
                    .flatten()
                    .map(|p| self.v3(*p))
                    .collect::<Result<Vec<_>, _>>()?;
                let mut face = kernel(self.backend.surface_patch(cols, &poles))?;
                for b in trims {
                    let bounds = [
                        self.num(b[0])?,
                        self.num(b[1])?,
                        self.num(b[2])?,
                        self.num(b[3])?,
                    ];
                    face = kernel(self.backend.trim_surface(face, bounds))?;
                }
                self.made(st, fi, BodyOp::New(*body), face)
            }
            FeatureKind::Frozen(fz) => {
                let desc = fz.geometry.brep.as_deref().ok_or_else(|| {
                    format!("frozen geometry `{}` carries no B-rep", fz.geometry.id)
                })?;
                let h = kernel(self.backend.build_brep(desc))?;
                self.made(st, fi, BodyOp::New(fz.body), h)
            }
        }
    }

    fn edge_keys(&mut self, keys: &[EdgeKey]) -> Result<Vec<datum_core::geom::EdgeKey>, String> {
        let mut out = Vec::with_capacity(keys.len());
        for k in keys {
            let p = self.v3(k.point)?;
            // The backend matches the kernel edge whose midpoint is nearest the key's point
            // (its `length` is a disambiguator the OCCT shim does not read).
            out.push(datum_core::geom::EdgeKey {
                point: (p[0], p[1], p[2]),
                length: 0.0,
            });
        }
        Ok(out)
    }

    fn revolve(
        &mut self,
        comp: &Component,
        profile: FeatureId,
        axis: Axis,
        angle: ExprId,
    ) -> Result<Handle, String> {
        let sk = sketch_of(comp, profile)?;
        if let SketchPlane::PathStart { .. } = sk.plane {
            return Err("a revolve profile on a path-start plane".to_string());
        }
        let fr = self.frame(comp, &sk.plane)?;
        let loops = self.loops(sk)?;
        let a = axis_vec(axis_index(axis));
        if dot(a, fr.n).abs() > 1e-12 {
            return Err("the revolve axis does not lie in the profile's plane".to_string());
        }
        if dot(fr.o, fr.n).abs() > 1e-9 * (1.0 + norm(fr.o)) {
            return Err(
                "the profile's plane does not pass through the origin, where the revolve axis \
                 runs"
                    .to_string(),
            );
        }
        // The axis in the plane's 2D frame, and the side of it the profile lies on.
        let l0 = fr.local([0.0; 3]);
        let p0 = (l0[0], l0[1]);
        let d2 = (dot(a, fr.u), dot(a, fr.v));
        let side = loops[0].reach(p0, (d2.1, -d2.0));
        if side == 0.0 {
            return Err("the profile lies on its revolve axis".to_string());
        }
        let ang = self.num(angle)?;
        let pa = ProfileAxis { point: p0, dir: d2 };
        let solid = self.region(&loops, |b, face| kernel(b.revolve_profile(face, pa, ang)))?;
        // The backend re-seats the result: the axis on +Z, the direction (dy, −dx) on +X —
        // and a profile on the −X side is turned half a revolution first. Turn it back onto
        // the model: X_r = dy·u − dx·v, Y_r = −n, Z_r = the axis.
        let mut xr = sub(scale(fr.u, d2.1), scale(fr.v, d2.0));
        let mut yr = scale(fr.n, -1.0);
        if side < 0.0 {
            xr = scale(xr, -1.0);
            yr = scale(yr, -1.0);
        }
        place(
            &mut *self.backend,
            solid,
            &Pose::from_columns(xr, yr, a, [0.0; 3]),
        )
    }

    fn sweep(
        &mut self,
        comp: &Component,
        profile: FeatureId,
        path: FeatureId,
    ) -> Result<Handle, String> {
        if let [Curve::Helix {
            radius,
            pitch,
            turns,
        }] = sketch_of(comp, path)?.curves.as_slice()
        {
            // datum's `sweep(profile, helix_path(…))`: the profile is the helix's axial
            // section on XZ (u radial, v axial) — the backend's helix sweep takes it as its
            // z = 0 profile (x, y) and builds the very solid in model space.
            let (r, p, t) = (self.num(*radius)?, self.num(*pitch)?, self.num(*turns)?);
            let sk = sketch_of(comp, profile)?;
            if sk.plane != SketchPlane::Base(BasePlane::XZ) {
                return Err("a sweep along a helix takes its profile on the XZ plane".to_string());
            }
            let loops = self.loops(sk)?;
            let spec = datum_core::geom::helix_path_spec(r, p, t).map_err(|d| d.message)?;
            return self.region(&loops, |b, face| kernel(b.sweep(face, &spec)));
        }
        let (fc, shape) = self.path(comp, path)?;
        let sk = sketch_of(comp, profile)?;
        let pf = self.frame(comp, &sk.plane)?;
        let loops = self.loops(sk)?;
        // The profile must lie in the plane normal to the path at its start.
        if dot(pf.n, fc.n).abs() < 1.0 - 1e-9 {
            return Err("the profile's plane is not normal to the path at its start".to_string());
        }
        for lp in &loops {
            for p in lp.points() {
                let w = pf.point(p);
                if fc.local(w)[2].abs() > 1e-7 * (1.0 + norm(w)) {
                    return Err(
                        "the profile does not lie in the plane normal to the path at its start"
                            .to_string(),
                    );
                }
            }
        }
        let mapped: Vec<Loop> = loops
            .iter()
            .map(|lp| {
                lp.map(|p| {
                    let c = fc.local(pf.point(p));
                    (c[0], c[1])
                })
            })
            .collect();
        let solid = match shape {
            PathShape::Arc { radius, angle } => {
                let spec = arc_spec(radius, angle)?;
                self.region(&mapped, |b, face| kernel(b.sweep(face, &spec)))?
            }
            PathShape::Line { length } => {
                self.region(&mapped, |b, face| kernel(b.extrude(face, length)))?
            }
            // (Its joints are in the component's frame already.)
            PathShape::Chain(spec) => {
                return self.region(&mapped, |b, face| kernel(b.sweep_segment_path(face, &spec)));
            }
        };
        place(&mut *self.backend, solid, &fc.pose())
    }

    /// The copy `k` of `h` (`k ≥ 1`) of an `n`-copy pattern.
    fn copy(&mut self, h: Handle, layout: Layout, k: u64, n: u64) -> Result<Handle, String> {
        match layout {
            Layout::Linear { axis, spacing } => {
                let o = scale(axis_vec(axis), (k as f64) * spacing);
                kernel(self.backend.translate(h, o[0], o[1], o[2]))
            }
            Layout::Circular { axis, angle } => {
                let theta = (k as f64) * angle / (n as f64);
                if axis == 2 {
                    kernel(self.backend.rotate_z(h, theta))
                } else {
                    let a = axis_vec(axis);
                    kernel(self.backend.rotate(h, a[0], a[1], a[2], theta))
                }
            }
        }
    }

    fn pattern(
        &mut self,
        st: &mut Comp,
        of: &PatternOf,
        layout: &PatternLayout,
    ) -> Result<(), String> {
        let (count, layout) = match *layout {
            PatternLayout::Linear {
                direction,
                count,
                spacing,
            } => (
                count,
                Layout::Linear {
                    axis: axis_index(direction),
                    spacing: self.num(spacing)?,
                },
            ),
            PatternLayout::Circular { axis, count, angle } => (
                count,
                Layout::Circular {
                    axis: axis_index(axis),
                    angle: self.num(angle)?,
                },
            ),
        };
        let c = self.num(count)?;
        if c < 1.0 || (c - c.round()).abs() > 1e-9 || c > MAX_PATTERN_COPIES as f64 {
            return Err(format!(
                "a pattern count must be a whole number in 1..={MAX_PATTERN_COPIES} (got {c})"
            ));
        }
        let n = c.round() as u64;
        match of {
            PatternOf::Bodies(b) => {
                let originals = st.bodies(*b)?.to_vec();
                let mut all = originals.clone();
                for k in 1..n {
                    for &h in &originals {
                        all.push(self.copy(h, layout, k, n)?);
                    }
                }
                st.set(*b, all)
            }
            PatternOf::Features(fs) => {
                let mut tools = Vec::with_capacity(fs.len());
                for fid in fs {
                    let t = st.tools.get(&fid.0).copied().ok_or_else(|| {
                        format!("feature #{} made no body the pattern can repeat", fid.0)
                    })?;
                    tools.push(t);
                }
                for k in 1..n {
                    for t in &tools {
                        let h = self.copy(t.handle, layout, k, n)?;
                        match t.op {
                            BodyOp::New(b) => {
                                let mut hs = st.bodies(b)?.to_vec();
                                hs.push(h);
                                st.set(b, hs)?;
                            }
                            op => self.merge(st, op, h)?,
                        }
                    }
                }
                Ok(())
            }
        }
    }

    fn hole(&mut self, st: &mut Comp, fi: usize, h: &Hole) -> Result<(), String> {
        if let SketchPlane::PathStart { .. } = h.plane {
            return Err("a hole cannot start on a path-start plane".to_string());
        }
        let fr = self.frame(st.comp, &h.plane)?;
        let at = self.p2(h.at)?;
        let p = fr.point(at);
        let d = self.num(h.diameter)?;
        let body = st.single(h.body)?;
        let depth = match h.extent {
            HoleExtent::Blind(x) => self.num(x)?,
            HoleExtent::Through => {
                // Through everything along −n: past the body's farthest corner.
                let bb = kernel(self.backend.measure_bbox(body))?;
                let mut deepest = f64::NEG_INFINITY;
                for k in 0..8 {
                    let c = [
                        if k & 1 == 0 { bb.min[0] } else { bb.max[0] },
                        if k & 2 == 0 { bb.min[1] } else { bb.max[1] },
                        if k & 4 == 0 { bb.min[2] } else { bb.max[2] },
                    ];
                    deepest = deepest.max(-dot(sub(c, p), fr.n));
                }
                if deepest.is_nan() || deepest <= 0.0 {
                    return Err(
                        "the through hole starts past the body (no material along the hole)"
                            .to_string(),
                    );
                }
                deepest + 1.0_f64.max(norm(sub(bb.max, bb.min)))
            }
        };
        // The cutter in the hole's frame: the plane at z = 0, the hole along −z.
        let mut parts = Vec::with_capacity(3);
        let bore = kernel(self.backend.cylinder(d, depth))?;
        parts.push(kernel(self.backend.translate(bore, 0.0, 0.0, -depth))?);
        if let (HoleExtent::Blind(_), Some(tip)) = (h.extent, h.tip_angle) {
            let a = self.num(tip)?;
            if !(a > 0.0 && a < std::f64::consts::PI) {
                return Err(format!(
                    "a drill-point angle must be in (0°, 180°) (got {a} rad)"
                ));
            }
            let th = d / 2.0 / (a / 2.0).tan();
            let cone = kernel(self.backend.cone(0.0, d, th))?;
            parts.push(kernel(self.backend.translate(cone, 0.0, 0.0, -depth - th))?);
        }
        match h.kind {
            HoleKind::Simple => {}
            HoleKind::Counterbore { diameter, depth } => {
                let (cd, ch) = (self.num(diameter)?, self.num(depth)?);
                let cb = kernel(self.backend.cylinder(cd, ch))?;
                parts.push(kernel(self.backend.translate(cb, 0.0, 0.0, -ch))?);
            }
            HoleKind::Countersink { diameter, angle } => {
                let (cd, ca) = (self.num(diameter)?, self.num(angle)?);
                if !(ca > 0.0 && ca < std::f64::consts::PI) {
                    return Err(format!(
                        "a countersink angle must be in (0°, 180°) (got {ca} rad)"
                    ));
                }
                let hc = (cd - d) / 2.0 / (ca / 2.0).tan();
                let cs = kernel(self.backend.cone(d, cd, hc))?;
                parts.push(kernel(self.backend.translate(cs, 0.0, 0.0, -hc))?);
            }
        }
        let cutter = match parts.as_slice() {
            [one] => *one,
            many => kernel(self.backend.fuse_many(many))?,
        };
        let cutter = place(
            &mut *self.backend,
            cutter,
            &Pose::from_columns(fr.u, fr.v, fr.n, p),
        )?;
        self.made(st, fi, BodyOp::Cut(h.body), cutter)
    }
}
