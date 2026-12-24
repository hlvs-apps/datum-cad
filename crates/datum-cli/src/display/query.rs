//! Exact answers about a built scene: distances, sizes, sections, what lies at a point.
//!
//! Every number comes from the kernel's shapes, never from the triangles on screen.

use std::collections::BTreeMap;
use std::path::Path;

use datum_core::discharge::{body_volume, PHYSICAL_RELATIVE_EPSILON};
use datum_core::geom::display::{self, ClosestPoints, SubShape};
use datum_core::geom::{GeometryBackend, GeometryError, GeometryResult, Handle, PointClass};
use datum_core::inspect::CurveKind;
use datum_view_proto::{
    Answer, BBox, Curve, Face, Found, Measurement, NodeRole, PickContext, PickScope, PickedNode,
    PointOn, PointRule, Query, QueryError, Scene, SectionCurve, SectionOutline, SectionPlane,
    Surface, Target,
};

use super::build::{Body, Built};
use super::math::{cross, dot, norm, sub};
use super::protocol::{Missing, SavedBody, BODIES_FILE, MISSING_FILE, SCENE_FILE};
use crate::inspect::MAX_COORDINATE_MM;

/// Two directions closer than this (rad) are parallel. Placements are products of rotation
/// matrices, so exact parallels arrive a few 1e-16 apart, imported ones some 1e-9.
const PARALLEL: f64 = 1e-7;

/// Faces whose distance to a point differs by less than this (mm) are equally near.
const TIE: f64 = 1e-6;

/// How far a face may reach past its reported box (mm).
const BOX_SLACK: f64 = 1e-3;

/// A scene with the shapes it was meshed from.
pub(crate) struct Exact {
    pub scene: Scene,
    bodies: Vec<Body>,
    pub missing: Vec<Missing>,
    pub backend: datum_occt::OcctBackend,
    /// The solids of each body with their runs of scene faces, once something asked.
    solids: Vec<Option<Vec<Solid>>>,
    /// What the solids of one body hold together, once it was measured.
    volumes: BTreeMap<Vec<Handle>, Volume>,
}

#[derive(Clone, Debug)]
pub(crate) struct Solid {
    pub handle: Handle,
    /// It is one solid: not several that share a face, and no mesh, which may bound several.
    one: bool,
    pub faces: std::ops::Range<u32>,
    /// [`Body::piece_of`].
    pub piece_of: u32,
}

/// What is known of a volume.
#[derive(Clone, Copy, Debug)]
enum Volume {
    /// At least and at most (mm³).
    Between(f64, f64),
    /// It has none: an open solid bounds nothing, and a mesh may not say what is inside.
    None,
    /// Its solids may share something, and measuring how much would take long.
    Open,
}

/// Something to measure from: a kernel shape and the box it lies in.
struct Piece {
    shape: SubShape,
    bbox: Option<BBox>,
}

/// What a target is besides its extent, for angles and for distances between axes.
enum Direction {
    Plane {
        point: [f64; 3],
        normal: [f64; 3],
    },
    /// A straight edge, or the axis of something round.
    Line {
        point: [f64; 3],
        dir: [f64; 3],
    },
    None,
}

impl From<Built> for Exact {
    fn from(b: Built) -> Self {
        Exact::new(b.scene, b.bodies, b.missing, b.backend)
    }
}

impl Exact {
    fn new(
        scene: Scene,
        bodies: Vec<Body>,
        missing: Vec<Missing>,
        backend: datum_occt::OcctBackend,
    ) -> Self {
        Exact {
            solids: vec![None; bodies.len()],
            scene,
            bodies,
            missing,
            backend,
            volumes: BTreeMap::new(),
        }
    }

    /// Reads what `datum __display-build` wrote into `dir`.
    pub(crate) fn load(dir: &Path) -> Result<Self, String> {
        let read = |name: &str| {
            std::fs::read(dir.join(name))
                .map_err(|e| format!("cannot read `{}`: {e}", dir.join(name).display()))
        };
        let scene = datum_view_proto::decode_scene(&read(SCENE_FILE)?)
            .map_err(|e| format!("cannot read `{}`: {e}", dir.join(SCENE_FILE).display()))?;
        let saved: Vec<SavedBody> = serde_json::from_slice(&read(BODIES_FILE)?)
            .map_err(|e| format!("cannot read `{}`: {e}", dir.join(BODIES_FILE).display()))?;
        let missing: Vec<Missing> = serde_json::from_slice(&read(MISSING_FILE)?)
            .map_err(|e| format!("cannot read `{}`: {e}", dir.join(MISSING_FILE).display()))?;
        let mut backend = datum_occt::OcctBackend::new();
        let mut bodies = Vec::with_capacity(saved.len());
        for b in saved {
            let path = dir.join(&b.file);
            let handle = backend
                .load_shape(&path)
                .map_err(|e| format!("cannot read `{}`: {}", path.display(), e.message))?;
            // A face is asked for by its number.
            let faces = backend.face_count(handle).map_err(|e| e.message)?;
            if faces != (b.faces[1] - b.faces[0]) as usize {
                let path = path.display();
                return Err(format!("`{path}` has not the faces the build drew"));
            }
            bodies.push(Body {
                node: b.node,
                piece_of: b.piece_of,
                handle,
                faces: b.faces[0]..b.faces[1],
                edges: b.edges[0]..b.edges[1],
            });
        }
        Ok(Exact::new(scene, bodies, missing, backend))
    }

    pub(crate) fn answer(&mut self, query: &Query) -> Result<Answer, QueryError> {
        match query {
            Query::Measure { a, b } => self.measure(*a, *b).map(Answer::Measure),
            Query::Volume { node } => self.node_size(*node, true).map(Answer::Measure),
            Query::Lookup { point } => self.lookup(*point).map(|mut found| {
                // The first is the nearest; ties come after it.
                Answer::Lookup(found.swap_remove(0))
            }),
            Query::Section { plane } => self.section(*plane).map(Answer::Section),
            Query::Point(p) => self.point(p).map(|at| Answer::Point { at }),
            Query::Mounting => {
                let why = "the exact shapes do not say how they are mounted".to_string();
                return Err(QueryError::Kernel { why });
            }
        }
        .map_err(|e| QueryError::Kernel { why: e.message })
    }

    // -- what lies at a point ------------------------------------------------

    /// The faces nearest to `point`: the nearest, then every other one just as near (a point
    /// on an edge lies on two). Of equally near faces the smaller comes first, because it is
    /// the more specific answer. Never empty.
    pub(crate) fn lookup(&mut self, point: [f64; 3]) -> GeometryResult<Vec<Found>> {
        near_enough(&point)?;
        let mut order: Vec<(f64, u32)> = (self.scene.faces.iter().zip(0u32..))
            .map(|(f, i)| (gap(&f.bbox, &at(point)) - BOX_SLACK, i))
            .collect();
        order.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let mut near: Vec<(ClosestPoints, u32)> = Vec::new();
        let mut best = f64::INFINITY;
        for (least, face) in order {
            if least > best + TIE {
                break;
            }
            let shape = self.face(face)?;
            let c = self.backend.closest_points(shape, SubShape::Point(point))?;
            best = best.min(c.distance);
            near.push((c, face));
        }
        near.retain(|(c, _)| c.distance <= best + TIE);
        near.sort_by(|a, b| {
            let area = |i: u32| self.scene.faces[i as usize].area;
            area(a.1).total_cmp(&area(b.1)).then(a.1.cmp(&b.1))
        });
        if near.is_empty() {
            return Err(GeometryError::new("the design has no faces"));
        }
        Ok(near
            .into_iter()
            .map(|(c, face)| Found {
                face,
                distance: c.distance,
                pick: self.pick(face, c.a),
            })
            .collect())
    }

    /// The part whose material `point` lies in, if any.
    pub(crate) fn inside(&mut self, point: [f64; 3]) -> GeometryResult<Option<u32>> {
        for i in 0..self.bodies.len() {
            for solid in self.solids_of(i)? {
                let around = self.faces_box(solid.faces.clone());
                if around.is_none_or(|b| gap(&b, &at(point)) > BOX_SLACK) {
                    continue;
                }
                let class = self.backend.classify_points(solid.handle, &[point], TIE)?;
                if class.first() == Some(&PointClass::Inside) {
                    return Ok(Some(self.part_at(i, &solid)));
                }
            }
        }
        Ok(None)
    }

    fn pick(&self, face: u32, point: [f64; 3]) -> PickContext {
        let f = &self.scene.faces[face as usize];
        let path = picked_path(&self.scene, f.node);
        PickContext {
            generation: self.scene.generation,
            scope: match path.last().map(|n| n.role) {
                Some(NodeRole::Feature) => PickScope::Feature,
                _ => PickScope::Part,
            },
            path,
            face: Some(f.clone()),
            point: Some(point),
            node: f.node,
            face_index: Some(face),
            view: None,
        }
    }

    // -- one exact point -----------------------------------------------------

    /// The point of an edge or a face that one of the mesh stands for.
    fn point(&mut self, p: &PointOn) -> GeometryResult<[f64; 3]> {
        near_enough(&p.near)?;
        let on = match p.on {
            Target::Face { face } => self.face(face)?,
            Target::Edge { edge } => self.edge(edge)?,
            Target::Node { .. } | Target::Point { .. } => {
                return Err(GeometryError::new("a point lies on an edge or a face"))
            }
        };
        let rule = match p.rule {
            PointRule::Nearest => {
                let near = SubShape::Point(p.near);
                return self.backend.closest_points(on, near).map(|c| c.a);
            }
            PointRule::Middle => display::PointRule::Middle,
            PointRule::OnPlane { plane } => {
                let (normal, offset) = unit_plane(plane)?;
                display::PointRule::OnPlane { normal, offset }
            }
            PointRule::Foot { from } => {
                near_enough(&from)?;
                display::PointRule::Foot { from }
            }
            PointRule::FootOnPlane { from, plane } => {
                near_enough(&from)?;
                let (normal, offset) = unit_plane(plane)?;
                display::PointRule::FootOnPlane {
                    from,
                    normal,
                    offset,
                }
            }
            PointRule::Crossing { edge } => display::PointRule::Crossing(self.edge(edge)?),
        };
        self.backend.point_on(on, rule, p.near)
    }

    // -- measuring -----------------------------------------------------------

    pub(crate) fn measure(&mut self, a: Target, b: Option<Target>) -> GeometryResult<Measurement> {
        match b {
            None => self.size(a),
            Some(b) => self.between(a, b),
        }
    }

    /// A single target's own size.
    fn size(&mut self, target: Target) -> GeometryResult<Measurement> {
        match target {
            Target::Point { at } => near_enough(&at).map(|()| Measurement::default()),
            Target::Face { face } => {
                let f = self.scene_face(face)?.clone();
                Ok(Measurement {
                    diameter: match f.surface {
                        Surface::Cylinder { radius, .. } | Surface::Sphere { radius, .. } => {
                            Some(2.0 * radius)
                        }
                        _ => None,
                    },
                    length: self.cylinder_length(face, &f),
                    area: Some(f.area),
                    bbox: Some(f.bbox),
                    ..Measurement::default()
                })
            }
            Target::Edge { edge } => {
                let e = self.scene_edge(edge)?;
                Ok(Measurement {
                    length: Some(e.length),
                    diameter: match e.curve {
                        Curve::Circle { radius, .. } => Some(2.0 * radius),
                        _ => None,
                    },
                    ..Measurement::default()
                })
            }
            Target::Node { node } => self.node_size(node, false),
        }
    }

    /// The size of everything below a node; its volume also where that takes `long`.
    fn node_size(&mut self, node: u32, long: bool) -> GeometryResult<Measurement> {
        self.check_whole(node)?;
        if let Some(face) = self.only_face(node)? {
            // A bore is one face: its diameter is what the user clicked it for.
            return self.size(Target::Face { face });
        }
        let below = |f: &&Face| self.scene.is_below(f.node, node);
        // The faces are measured already, one by one and exactly.
        let area: f64 = self.scene.faces.iter().filter(below).map(|f| f.area).sum();
        let bbox = self.scene.nodes[node as usize].bbox;
        let mut size = Measurement {
            area: bbox.is_some().then_some(area),
            bbox,
            ..Measurement::default()
        };
        let volume = match self.solids_below(node)? {
            Some(solids) => self.volume(&solids, long)?,
            None => Volume::None,
        };
        match volume {
            // Bounds that are nearer to each other than a volume is told are one number.
            Volume::Between(low, high) if high - low <= PHYSICAL_RELATIVE_EPSILON * high => {
                size.volume = Some(0.5 * (low + high));
            }
            Volume::Between(low, high) => size.volume_between = Some([low, high]),
            Volume::Open => size.volume_open = true,
            Volume::None => {}
        }
        Ok(size)
    }

    /// The volume of `solids` together. What the solids of one body share counts once; it is
    /// measured only with `long`.
    fn volume(&mut self, solids: &[Solid], long: bool) -> GeometryResult<Volume> {
        // Two faces at every edge: closed. The others are looked at shell by shell, as `datum
        // inspect` does. That takes long, so the small ones go first: one open solid answers for all.
        let closed = |s: &Solid| {
            (self.scene.edges.iter())
                .filter(|e| e.count > 0 && e.faces.iter().any(|f| s.faces.contains(f)))
                .all(|e| e.faces.len() == 2)
        };
        let mut doubtful: Vec<&Solid> = solids.iter().filter(|s| !closed(s)).collect();
        doubtful.sort_by_key(|s| s.faces.len());
        for s in doubtful {
            if !self.backend.survey(s.handle)?.open.is_empty() {
                return Ok(Volume::None);
            }
        }
        let mut bodies: BTreeMap<u32, Vec<&Solid>> = BTreeMap::new();
        for s in solids {
            bodies.entry(s.piece_of).or_default().push(s);
        }
        let mut total = (0.0, 0.0);
        let mut open = false;
        for solids in bodies.values() {
            match self.body_volume(solids, long)? {
                Volume::Between(low, high) => total = (total.0 + low, total.1 + high),
                Volume::Open => open = true,
                Volume::None => return Ok(Volume::None),
            }
        }
        Ok(match open {
            true => Volume::Open,
            false => Volume::Between(total.0, total.1),
        })
    }

    /// Of the `solids` of one body.
    fn body_volume(&mut self, solids: &[&Solid], long: bool) -> GeometryResult<Volume> {
        let handles: Vec<Handle> = solids.iter().map(|s| s.handle).collect();
        if let Some(known) = self.volumes.get(&handles) {
            return Ok(*known);
        }
        if !long && self.may_share(solids) {
            return Ok(Volume::Open);
        }
        let mark = self.backend.arena_mark();
        let held = match handles[..] {
            [one] => self.held(one),
            _ => self
                .backend
                .compound(&handles)
                .and_then(|all| self.held(all)),
        };
        let _ = self.backend.arena_truncate(mark);
        let held = held?;
        self.volumes.insert(handles, held);
        Ok(held)
    }

    fn held(&mut self, body: Handle) -> GeometryResult<Volume> {
        match body_volume(&mut self.backend, body) {
            Ok((low, high)) => Ok(Volume::Between(low, high)),
            // It has a volume, but not one that says what is inside.
            Err(_) if self.backend.volume(body).is_ok() => Ok(Volume::None),
            Err(e) => Err(e),
        }
    }

    /// Whether some of the `solids` may share something, by the boxes they lie in.
    fn may_share(&self, solids: &[&Solid]) -> bool {
        let boxes: Vec<Option<BBox>> = (solids.iter())
            .map(|s| self.faces_box(s.faces.clone()))
            .collect();
        let meet = |a: &Option<BBox>, b: &Option<BBox>| match (a, b) {
            (Some(a), Some(b)) => gap(a, b) <= 2.0 * BOX_SLACK,
            _ => true,
        };
        solids.iter().any(|s| !s.one)
            || (boxes.iter().enumerate()).any(|(i, a)| boxes[..i].iter().any(|b| meet(a, b)))
    }

    /// How far a cylinder face runs along its axis. Only where every border is a circle about
    /// that axis (or the seam): a bore that ends on a slope has no single length.
    fn cylinder_length(&self, face: u32, f: &Face) -> Option<f64> {
        let Surface::Cylinder { origin, axis, .. } = f.surface else {
            return None;
        };
        let mut ends: Vec<f64> = Vec::new();
        for e in self.scene.edges.iter().filter(|e| e.faces.contains(&face)) {
            match &e.curve {
                Curve::Circle {
                    center, axis: a, ..
                } if cross(*a, axis).iter().all(|c| c.abs() < PARALLEL) => {
                    let to = sub(*center, origin);
                    if norm(cross(to, axis)) > BOX_SLACK {
                        return None;
                    }
                    ends.push(dot(to, axis));
                }
                Curve::Line { direction } if norm(cross(*direction, axis)) < PARALLEL => {}
                _ => return None,
            }
        }
        let low = ends.iter().copied().reduce(f64::min)?;
        let high = ends.iter().copied().reduce(f64::max)?;
        (high > low).then_some(high - low)
    }

    fn between(&mut self, a: Target, b: Target) -> GeometryResult<Measurement> {
        let (from, to) = (self.pieces(a)?, self.pieces(b)?);
        let closest = self.closest(&from, &to)?;
        let mut out = Measurement {
            distance: Some(closest.distance),
            points: Some([closest.a, closest.b]),
            delta: Some(sub(closest.b, closest.a)),
            ..Measurement::default()
        };
        use Direction::{Line, Plane};
        let angle = |u: [f64; 3], v: [f64; 3]| norm(cross(u, v)).atan2(dot(u, v).abs());
        let angle = match (self.direction(a)?, self.direction(b)?) {
            (
                Plane { point, normal },
                Plane {
                    point: p2,
                    normal: n2,
                },
            ) => {
                let a = angle(normal, n2);
                if a < PARALLEL {
                    out.plane_distance = Some(dot(sub(p2, point), normal).abs());
                }
                a
            }
            (Line { point, dir }, Line { point: p2, dir: d2 }) => {
                let a = angle(dir, d2);
                if a < PARALLEL {
                    out.axis_distance = Some(norm(cross(sub(p2, point), dir)));
                }
                a
            }
            (Line { point, dir }, Plane { point: o, normal })
            | (Plane { point: o, normal }, Line { point, dir }) => {
                let a = std::f64::consts::FRAC_PI_2 - angle(dir, normal);
                if a.abs() < PARALLEL {
                    out.axis_distance = Some(dot(sub(point, o), normal).abs());
                }
                a.abs()
            }
            _ => return Ok(out),
        };
        // An angle below the limit is the rounding of a right placement, not a tilt.
        out.angle_deg = Some(if angle < PARALLEL {
            0.0
        } else {
            angle.to_degrees()
        });
        Ok(out)
    }

    fn pieces(&mut self, target: Target) -> GeometryResult<Vec<Piece>> {
        Ok(match target {
            Target::Point { at: p } => {
                near_enough(&p)?;
                vec![Piece {
                    shape: SubShape::Point(p),
                    bbox: Some(at(p)),
                }]
            }
            Target::Face { face } => vec![Piece {
                shape: self.face(face)?,
                bbox: Some(self.scene_face(face)?.bbox),
            }],
            Target::Edge { edge } => vec![Piece {
                shape: self.edge(edge)?,
                bbox: None,
            }],
            Target::Node { node } => {
                self.check_whole(node)?;
                let mut out = Vec::new();
                for i in 0..self.bodies.len() {
                    let body = self.bodies[i].clone();
                    if self.scene.is_below(body.node, node) {
                        out.push(Piece {
                            shape: SubShape::Whole(body.handle),
                            bbox: self.faces_box(body.faces),
                        });
                        continue;
                    }
                    for face in body.faces.clone() {
                        let f = &self.scene.faces[face as usize];
                        if self.scene.is_below(f.node, node) {
                            out.push(Piece {
                                shape: SubShape::Face(body.handle, face - body.faces.start),
                                bbox: Some(f.bbox),
                            });
                        }
                    }
                }
                if out.is_empty() {
                    return Err(GeometryError::new(format!(
                        "nothing of `{}` is left on the surface to measure to",
                        self.scene.nodes[node as usize].name
                    )));
                }
                out
            }
        })
    }

    /// The nearest pair, nearest boxes first so most pairs need no kernel call.
    fn closest(&mut self, from: &[Piece], to: &[Piece]) -> GeometryResult<ClosestPoints> {
        let boxes = |pieces: &[Piece]| pieces.iter().map(|p| p.bbox).collect::<Vec<_>>();
        let (from_boxes, to_boxes) = (boxes(from), boxes(to));
        let mut best: Option<ClosestPoints> = None;
        let mut last = None;
        loop {
            let within = best.map(|b| b.distance);
            let pairs = nearest_pairs(&from_boxes, &to_boxes, last, within, PAIRS);
            for &(least, i, k) in &pairs {
                if best.is_some_and(|b| least >= b.distance) {
                    break;
                }
                let c = self.backend.closest_points(from[i].shape, to[k].shape)?;
                if best.is_none_or(|b| c.distance < b.distance) {
                    best = Some(c);
                }
            }
            if pairs.len() < PAIRS {
                break;
            }
            last = pairs.last().copied();
        }
        best.ok_or_else(|| GeometryError::new("there is nothing to measure"))
    }

    fn direction(&mut self, target: Target) -> GeometryResult<Direction> {
        Ok(match target {
            Target::Point { .. } => Direction::None,
            Target::Node { node } => match self.only_face(node)? {
                Some(face) => return self.direction(Target::Face { face }),
                None => Direction::None,
            },
            Target::Face { face } => match &self.scene_face(face)?.surface {
                Surface::Plane { origin, normal } => Direction::Plane {
                    point: *origin,
                    normal: *normal,
                },
                Surface::Cylinder { origin, axis, .. }
                | Surface::Cone { origin, axis, .. }
                | Surface::Torus {
                    center: origin,
                    axis,
                    ..
                } => Direction::Line {
                    point: *origin,
                    dir: *axis,
                },
                _ => Direction::None,
            },
            Target::Edge { edge } => match self.scene_edge(edge)?.curve.clone() {
                Curve::Circle { center, axis, .. } => Direction::Line {
                    point: center,
                    dir: axis,
                },
                Curve::Line { direction } => {
                    // The scene's polylines are single precision; any exact point will do.
                    let e = self.edge(edge)?;
                    let c = self.backend.closest_points(e, SubShape::Point([0.0; 3]))?;
                    Direction::Line {
                        point: c.a,
                        dir: direction,
                    }
                }
                Curve::Other { .. } => Direction::None,
            },
        })
    }

    // -- sections ------------------------------------------------------------

    /// Whether the plane passes through the design at all.
    pub(crate) fn is_cut_by(&self, plane: SectionPlane) -> bool {
        (self.scene.nodes.iter())
            .filter(|n| n.parent.is_none())
            .filter_map(|n| n.bbox)
            .any(|b| meets(&b, plane.normal, plane.offset))
    }

    pub(crate) fn section(&mut self, plane: SectionPlane) -> GeometryResult<SectionOutline> {
        let (normal, offset) = unit_plane(plane)?;
        // The kernel cuts along an axis; any other plane is turned to face +Z first.
        let axis = (0..3).find(|&i| (0..3).all(|k| k == i || normal[k].abs() < PARALLEL));
        let turn = match axis {
            Some(_) => None,
            None => {
                let about = cross(normal, [0.0, 0.0, 1.0]);
                let angle = norm(about).atan2(normal[2]);
                Some((about.map(|v| v / norm(about)), angle))
            }
        };
        let mut curves = Vec::new();
        for i in 0..self.bodies.len() {
            for solid in self.solids_of(i)? {
                if let Some(b) = self.faces_box(solid.faces.clone()) {
                    if !meets(&b, normal, offset) {
                        continue;
                    }
                }
                let part = self.part_at(i, &solid);
                let cut = match (axis, turn) {
                    (Some(k), _) => {
                        self.backend
                            .section_curves(solid.handle, k, offset * normal[k].signum())?
                    }
                    (None, Some((about, angle))) => {
                        let h = self.backend.locate(solid.handle, about, angle, [0.0; 3])?;
                        self.backend.section_curves(h, 2, offset)?
                    }
                    (None, None) => Vec::new(),
                };
                let back = |p: [f64; 3]| match turn {
                    Some((about, angle)) => rotated(p, about, -angle),
                    None => p,
                };
                for c in cut {
                    let points: Vec<[f64; 3]> = c.points.iter().map(|p| back(*p)).collect();
                    let (Some(&first), Some(&last)) = (points.first(), points.last()) else {
                        continue;
                    };
                    let along = sub(last, first);
                    let curve = match (c.kind, c.circle) {
                        (CurveKind::Line, _) if norm(along) > 0.0 => Curve::Line {
                            direction: along.map(|v| v / norm(along)),
                        },
                        (CurveKind::Circle, Some((center, radius))) => Curve::Circle {
                            center: back(center),
                            axis: normal,
                            radius,
                            full: norm(along) < BOX_SLACK.min(radius * 1e-3),
                        },
                        _ => Curve::Other {
                            name: "curve".into(),
                        },
                    };
                    curves.push(SectionCurve {
                        part,
                        curve,
                        points,
                    });
                }
            }
        }
        Ok(SectionOutline { curves })
    }

    // -- the scene's lists and the kernel's shapes -----------------------------

    /// Whether body `i` may be a mesh, whose faces are flat triangles. (A solid of such faces is
    /// taken for one too.)
    fn may_be_mesh(&self, i: usize) -> bool {
        let Body { faces, edges, .. } = &self.bodies[i];
        // Every edge lies on two faces, and no face has less than three.
        2 * edges.len() <= 3 * faces.len()
            && (self.scene.faces[faces.start as usize..faces.end as usize].iter())
                .all(|f| matches!(f.surface, Surface::Plane { .. }))
    }

    /// The solids of body `i`, each with its run of scene faces. A body without solids (a
    /// mesh, an open surface) is one piece.
    pub(crate) fn solids_of(&mut self, i: usize) -> GeometryResult<Vec<Solid>> {
        if let Some(known) = &self.solids[i] {
            return Ok(known.clone());
        }
        let body = self.bodies[i].clone();
        let whole = |one: bool| {
            vec![Solid {
                handle: body.handle,
                one,
                faces: body.faces.clone(),
                piece_of: body.piece_of,
            }]
        };
        let handles = self.backend.solids_of(body.handle)?;
        let mut solids = Vec::with_capacity(handles.len());
        if handles.len() > 1 {
            let mut first = body.faces.start;
            for handle in handles {
                let n = self.backend.face_count(handle)? as u32;
                solids.push(Solid {
                    handle,
                    one: true,
                    faces: first..first + n,
                    piece_of: body.piece_of,
                });
                first += n;
            }
            // Solids that share a face have fewer faces together than one by one.
            if first != body.faces.end {
                solids = whole(false);
            }
        } else {
            // (A mesh beside one solid is not listed.)
            let mut faces = 0;
            for solid in handles {
                faces += self.backend.face_count(solid)?;
            }
            solids = whole(faces == body.faces.len() && !self.may_be_mesh(i));
        }
        self.solids[i] = Some(solids.clone());
        Ok(solids)
    }

    pub(crate) fn body_count(&self) -> usize {
        self.bodies.len()
    }

    /// The part a solid of body `i` belongs to.
    fn part_at(&self, i: usize, solid: &Solid) -> u32 {
        self.scene
            .faces
            .get(solid.faces.start as usize)
            .and_then(|f| self.scene.part_of(f.node))
            .unwrap_or(self.bodies[i].node)
    }

    /// The solids `node` is made of. `None` when a face of it belongs to a solid it shares
    /// with others: it is a step, not a body.
    fn solids_below(&mut self, node: u32) -> GeometryResult<Option<Vec<Solid>>> {
        let mut out = Vec::new();
        for i in 0..self.bodies.len() {
            let (below, above) = (
                self.scene.is_below(self.bodies[i].node, node),
                self.scene.is_below(node, self.bodies[i].node),
            );
            if !below && !above {
                continue;
            }
            for solid in self.solids_of(i)? {
                let mine = solid
                    .faces
                    .clone()
                    .filter(|f| below || self.is_face_below(*f, node))
                    .count();
                if mine == solid.faces.len() {
                    out.push(solid);
                } else if mine > 0 {
                    return Ok(None);
                }
            }
        }
        Ok((!out.is_empty()).then_some(out))
    }

    fn is_face_below(&self, face: u32, node: u32) -> bool {
        self.scene
            .is_below(self.scene.faces[face as usize].node, node)
    }

    /// The one face of a node that has exactly one.
    fn only_face(&self, node: u32) -> GeometryResult<Option<u32>> {
        self.check_node(node)?;
        let mut below = (self.scene.faces.iter().zip(0u32..))
            .filter(|(f, _)| self.scene.is_below(f.node, node))
            .map(|(_, i)| i);
        let first = below.next();
        Ok(first.filter(|_| below.next().is_none()))
    }

    fn faces_box(&self, faces: std::ops::Range<u32>) -> Option<BBox> {
        self.scene.faces[faces.start as usize..faces.end as usize]
            .iter()
            .map(|f| f.bbox)
            .reduce(BBox::joined)
    }

    fn check_node(&self, node: u32) -> GeometryResult<()> {
        if (node as usize) < self.scene.nodes.len() {
            return Ok(());
        }
        Err(GeometryError::new(format!("the scene has no node {node}")))
    }

    /// Refuses a node the scene does not have whole: its numbers would be those of the rest.
    fn check_whole(&self, node: u32) -> GeometryResult<()> {
        self.check_node(node)?;
        let name = |i: u32| &self.scene.nodes[i as usize].name;
        let lacks = |what: String| {
            format!(
                "`{}` cannot be measured as a whole: the numbers would be without {what}",
                name(node)
            )
        };
        let why = self.missing.iter().find_map(|m| match *m {
            Missing::Part(part) if self.scene.is_below(node, part) => Some(format!(
                "`{}` was built but could not be meshed, so nothing of it can be measured",
                name(part)
            )),
            Missing::Part(part) if self.scene.is_below(part, node) => {
                Some(lacks(format!("its part {}", m.said(&self.scene))))
            }
            Missing::Hardware(group) if self.scene.is_below(group, node) => {
                Some(lacks(m.said(&self.scene)))
            }
            _ => None,
        });
        why.map_or(Ok(()), |why| Err(GeometryError::new(why)))
    }

    fn scene_face(&self, face: u32) -> GeometryResult<&Face> {
        self.scene
            .faces
            .get(face as usize)
            .ok_or_else(|| GeometryError::new(format!("the scene has no face {face}")))
    }

    fn scene_edge(&self, edge: u32) -> GeometryResult<&datum_view_proto::Edge> {
        self.scene
            .edges
            .get(edge as usize)
            .ok_or_else(|| GeometryError::new(format!("the scene has no edge {edge}")))
    }

    fn face(&self, face: u32) -> GeometryResult<SubShape> {
        self.bodies
            .iter()
            .find(|b| b.faces.contains(&face))
            .map(|b| SubShape::Face(b.handle, face - b.faces.start))
            .ok_or_else(|| GeometryError::new(format!("the scene has no face {face}")))
    }

    fn edge(&self, edge: u32) -> GeometryResult<SubShape> {
        self.bodies
            .iter()
            .find(|b| b.edges.contains(&edge))
            .map(|b| SubShape::Edge(b.handle, edge - b.edges.start))
            .ok_or_else(|| GeometryError::new(format!("the scene has no edge {edge}")))
    }
}

/// The breadcrumb of `node`, root first, as it is sent with a pick.
pub(crate) fn picked_path(scene: &Scene, node: u32) -> Vec<PickedNode> {
    scene
        .path(node)
        .into_iter()
        .map(|i| {
            let n = &scene.nodes[i as usize];
            PickedNode {
                role: n.role,
                name: n.name.clone(),
                kind: n.kind.clone(),
                source: n.source.clone(),
                chain: n.chain.clone(),
                copy: n.copy,
                bbox: n.bbox,
            }
        })
        .collect()
}

/// Refuses a point no kernel search should start from: far out it does not end.
fn near_enough(p: &[f64; 3]) -> GeometryResult<()> {
    if p.iter().all(|v| v.abs() <= MAX_COORDINATE_MM) {
        Ok(())
    } else {
        Err(GeometryError::new(format!(
            "the point is more than {MAX_COORDINATE_MM:e} mm (10 km) from the origin"
        )))
    }
}

/// The plane with a normal of length 1.
fn unit_plane(plane: SectionPlane) -> GeometryResult<([f64; 3], f64)> {
    let length = norm(plane.normal);
    if !length.is_finite() || length < 1e-12 || !plane.offset.is_finite() {
        return Err(GeometryError::new("the section plane has no direction"));
    }
    Ok((plane.normal.map(|v| v / length), plane.offset / length))
}

fn at(p: [f64; 3]) -> BBox {
    BBox { min: p, max: p }
}

/// The least two pieces can be apart by their boxes, and their places in the two lists.
type Pair = (f64, usize, usize);

/// How many pairs of pieces are looked at together. Two groups of 10 000 pieces make 10^8
/// pairs (2.4 GB), and the first few usually decide.
const PAIRS: usize = 1 << 16;

/// The first `most` pairs in the order nearest boxes first, then as listed. Only those after
/// `last` in that order, and only those that may be nearer than `within`.
fn nearest_pairs(
    from: &[Option<BBox>],
    to: &[Option<BBox>],
    last: Option<Pair>,
    within: Option<f64>,
    most: usize,
) -> Vec<Pair> {
    let order = |a: &Pair, b: &Pair| a.0.total_cmp(&b.0).then((a.1, a.2).cmp(&(b.1, b.2)));
    let mut kept: Vec<Pair> = Vec::new();
    // No pair after this one is among the first `most`.
    let mut end: Option<Pair> = None;
    for (i, a) in from.iter().enumerate() {
        for (k, b) in to.iter().enumerate() {
            let least = match (a, b) {
                (Some(x), Some(y)) => gap(x, y) - BOX_SLACK,
                _ => 0.0,
            };
            let pair = (least, i, k);
            if within.is_some_and(|w| least >= w)
                || last.is_some_and(|l| order(&pair, &l).is_le())
                || end.is_some_and(|e| order(&pair, &e).is_gt())
            {
                continue;
            }
            kept.push(pair);
            if kept.len() == 2 * most {
                kept.select_nth_unstable_by(most - 1, order);
                kept.truncate(most);
                end = kept.last().copied();
            }
        }
    }
    kept.sort_unstable_by(order);
    kept.truncate(most);
    kept
}

/// The distance between two boxes, 0 when they touch.
fn gap(a: &BBox, b: &BBox) -> f64 {
    (0..3)
        .map(|i| (a.min[i] - b.max[i]).max(b.min[i] - a.max[i]).max(0.0))
        .map(|d| d * d)
        .sum::<f64>()
        .sqrt()
}

/// Whether the plane passes through the box (with some slack).
fn meets(b: &BBox, normal: [f64; 3], offset: f64) -> bool {
    let (mut low, mut high) = (0.0, 0.0);
    for i in 0..3 {
        let (x, y) = (normal[i] * b.min[i], normal[i] * b.max[i]);
        low += f64::min(x, y);
        high += f64::max(x, y);
    }
    low - BOX_SLACK <= offset && offset <= high + BOX_SLACK
}

/// `p` turned by `angle` (rad) about the unit `axis` through the origin.
fn rotated(p: [f64; 3], axis: [f64; 3], angle: f64) -> [f64; 3] {
    let (s, c) = angle.sin_cos();
    let side = cross(axis, p);
    let along = dot(axis, p) * (1.0 - c);
    std::array::from_fn(|i| p[i] * c + side[i] * s + axis[i] * along)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Boxes of one size in a row of rows, so many pairs are equally near.
    fn boxes(n: usize, z: f64) -> Vec<Option<BBox>> {
        (0..n)
            .map(|i| {
                let min = [3.0 * (i % 7) as f64, 3.0 * (i / 7) as f64, z];
                // An edge has no box.
                (i != 11).then(|| BBox {
                    min,
                    max: min.map(|v| v + 2.0),
                })
            })
            .collect()
    }

    // The memory for two big groups: what is kept at once, not the number of pairs.
    #[test]
    fn pairs_come_in_the_same_order_however_few_are_kept() {
        let (from, to) = (boxes(40, 0.0), boxes(30, 5.0));
        let in_batches = |most: usize, within: Option<f64>| {
            let mut all: Vec<Pair> = Vec::new();
            loop {
                let next = nearest_pairs(&from, &to, all.last().copied(), within, most);
                assert!(next.len() <= most && next.capacity() <= 4 * most.max(4));
                all.extend(&next);
                if next.len() < most {
                    return all;
                }
            }
        };
        let mut sorted: Vec<Pair> = Vec::new();
        for (i, a) in from.iter().enumerate() {
            for (k, b) in to.iter().enumerate() {
                let boxes = a.as_ref().zip(b.as_ref());
                sorted.push((boxes.map_or(0.0, |(x, y)| gap(x, y) - BOX_SLACK), i, k));
            }
        }
        sorted.sort_by(|a, b| a.0.total_cmp(&b.0).then((a.1, a.2).cmp(&(b.1, b.2))));
        for most in [1, 7, 100, 1200, 5000] {
            assert_eq!(in_batches(most, None), sorted, "{most} at once");
        }
        let near = sorted.iter().filter(|p| p.0 < 4.0).copied();
        assert_eq!(in_batches(7, Some(4.0)), near.collect::<Vec<_>>());
    }
}
