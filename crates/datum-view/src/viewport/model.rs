//! What the view derives from a scene once, when it arrives: search structures and the
//! relations between nodes, faces and edges.

use std::collections::BTreeSet;
use std::ops::Range;
use std::sync::Arc;

use datum_view_proto::{Arrangement, NodeRole, Pose, Scene, SectionPlane};

use super::bvh::{self, Bvh};
use super::camera::Ray;
use super::exact;
use super::math::*;

/// One piece of an edge's polyline.
#[derive(Clone, Copy, Debug)]
pub struct Piece {
    pub a: [f32; 3],
    pub b: [f32; 3],
    pub edge: u32,
    /// `a` / `b` is an end of the whole edge, so a corner of the part.
    pub corner: [bool; 2],
    /// Of the whole edge, mm: thousands of pieces are looked at for one move of the pointer, and
    /// the edges lie far apart in memory.
    pub length: f32,
}

/// The pieces of the edges up to a length, so that from far away thousands of edges too small to
/// be seen are passed over at once.
pub struct PieceBvh {
    /// Of the edges in it, mm.
    pub longest: f64,
    bvh: Bvh,
    /// Into [`Model::pieces`].
    pieces: Vec<u32>,
}

impl PieceBvh {
    /// As [`Bvh::around`], with numbers of pieces.
    pub fn around(&self, ray: &Ray, radius: impl Fn(&Aabb) -> f64, visit: impl FnMut(u32)) {
        self.around_in(None, ray, radius, visit);
    }

    /// The same on the edges of one of [`Model::bodies`] only.
    pub fn around_in(
        &self,
        body: Option<u32>,
        ray: &Ray,
        radius: impl Fn(&Aabb) -> f64,
        mut visit: impl FnMut(u32),
    ) {
        (self.bvh).around_in(body, ray, radius, |i| visit(self.pieces[i as usize]));
    }
}

/// In [`Model::edge_slot`].
pub const NO_BODY: u32 = u32::MAX;

/// Where one [`PieceBvh`] ends and the next begins, mm.
const LENGTHS: [f64; 4] = [1.0, 4.0, 16.0, f64::INFINITY];

pub struct Model {
    pub scene: Arc<Scene>,
    /// Sorted by face; triangles with vertices that are not finite are left out.
    pub triangles: Vec<[u32; 3]>,
    pub triangle_face: Vec<u32>,
    /// The triangles of face `f` are `face_start[f] .. face_start[f + 1]`.
    face_start: Vec<u32>,
    pub face_box: Vec<Aabb>,
    /// The solid a face belongs to, for the cut view: its part, or its topmost node when
    /// it is below no part.
    pub face_body: Vec<u32>,
    /// The same for a node.
    pub node_body: Vec<u32>,
    /// The bodies that faces belong to, ascending, and which of them each face and edge is of.
    pub bodies: Vec<u32>,
    pub face_slot: Vec<u32>,
    /// [`NO_BODY`] for an edge without a face.
    pub edge_slot: Vec<u32>,
    /// By node; empty for a node that is no body.
    pub body_box: Vec<Aabb>,
    pub pieces: Vec<Piece>,
    pub bounds: Aabb,
    /// Its groups are the [`Model::bodies`], and so are those of the pieces.
    pub triangle_bvh: Bvh,
    pub piece_bvhs: Vec<PieceBvh>,
    /// The edges that are circles or arcs, and their middles.
    pub centers: Vec<u32>,
    pub center_bvh: Bvh,
    /// The edges around face `f` are `face_edges[edge_start[f] .. edge_start[f + 1]]`.
    edge_start: Vec<u32>,
    face_edges: Vec<u32>,
}

impl Model {
    pub fn new(scene: Arc<Scene>) -> Model {
        let m = &scene.mesh;
        let nf = scene.faces.len();

        // The codec checks every index; positions may still be NaN, and a scene made in
        // the same process was never decoded.
        let sane = |t: &[u32; 3]| {
            t.iter().all(|v| {
                m.positions
                    .get(*v as usize)
                    .is_some_and(|p| p.iter().all(|x| x.is_finite()))
            })
        };
        let usable: Vec<(u32, [u32; 3])> = m
            .triangles
            .iter()
            .zip(&m.triangle_face)
            .filter(|(t, f)| (**f as usize) < nf && sane(t))
            .map(|(t, f)| (*f, *t))
            .collect();
        let mut face_start = vec![0u32; nf + 1];
        for (f, _) in &usable {
            face_start[*f as usize + 1] += 1;
        }
        for f in 0..nf {
            face_start[f + 1] += face_start[f];
        }
        let mut next = face_start.clone();
        let mut triangles = vec![[0u32; 3]; usable.len()];
        let mut triangle_face = vec![0u32; usable.len()];
        let mut face_box = vec![Aabb::EMPTY; nf];
        for (f, t) in usable {
            let slot = next[f as usize] as usize;
            next[f as usize] += 1;
            triangles[slot] = t;
            triangle_face[slot] = f;
            for v in t {
                face_box[f as usize].grow(m.positions[v as usize]);
            }
        }

        let node_body = bodies(&scene);
        let face_body: Vec<u32> = scene
            .faces
            .iter()
            .map(|f| node_body.get(f.node as usize).copied().unwrap_or(f.node))
            .collect();
        let bodies: Vec<u32> = (face_body.iter().copied().collect::<BTreeSet<u32>>())
            .into_iter()
            .collect();
        let slot = |body: &u32| bodies.binary_search(body).map_or(NO_BODY, |i| i as u32);
        let face_slot: Vec<u32> = face_body.iter().map(slot).collect();
        let edge_slot: Vec<u32> = (scene.edges.iter())
            .map(|e| e.faces.first().and_then(|f| face_slot.get(*f as usize)))
            .map(|slot| slot.copied().unwrap_or(NO_BODY))
            .collect();
        let mut body_box = vec![Aabb::EMPTY; scene.nodes.len()];
        for (f, b) in face_body.iter().enumerate() {
            if let Some(b) = body_box.get_mut(*b as usize) {
                b.merge(&face_box[f]);
            }
        }

        let mut pieces = Vec::new();
        for (e, edge) in scene.edges.iter().enumerate() {
            let range = edge.points as usize..edge.points as usize + edge.count as usize;
            let Some(points) = m.edge_points.get(range) else {
                continue;
            };
            let closed = points.first() == points.last();
            let last = points.len().saturating_sub(2);
            for (i, w) in points.windows(2).enumerate() {
                if w.iter().flatten().all(|x| x.is_finite()) {
                    pieces.push(Piece {
                        a: w[0],
                        b: w[1],
                        edge: e as u32,
                        corner: [!closed && i == 0, !closed && i == last],
                        length: edge.length as f32,
                    });
                }
            }
        }

        let mut bounds = Aabb::EMPTY;
        face_box.iter().for_each(|b| bounds.merge(b));
        for p in &pieces {
            bounds.grow(p.a);
            bounds.grow(p.b);
        }

        let boxes: Vec<Aabb> = triangles
            .iter()
            .map(|t| {
                let mut b = Aabb::EMPTY;
                t.iter().for_each(|v| b.grow(m.positions[*v as usize]));
                b
            })
            .collect();
        let slot = |t: u32| face_slot[triangle_face[t as usize] as usize];
        let triangle_bvh = Bvh::grouped(&boxes, bodies.len(), slot);
        let mut shorter = 0.0;
        let rest = bodies.len() as u32;
        let piece_bvhs = LENGTHS
            .map(|longest| {
                let here = |p: &Piece| (shorter..longest).contains(&f64::from(p.length));
                let mine: Vec<u32> = (0u32..)
                    .zip(&pieces)
                    .filter(|(_, p)| here(p))
                    .map(|(i, _)| i)
                    .collect();
                shorter = longest;
                let of = |i: &u32| {
                    let mut b = Aabb::EMPTY;
                    b.grow(pieces[*i as usize].a);
                    b.grow(pieces[*i as usize].b);
                    b
                };
                PieceBvh {
                    longest,
                    bvh: Bvh::grouped(
                        &mine.iter().map(of).collect::<Vec<_>>(),
                        // One more for the edges of no body.
                        bodies.len() + 1,
                        |i| edge_slot[pieces[mine[i as usize] as usize].edge as usize].min(rest),
                    ),
                    pieces: mine,
                }
            })
            .into();

        let mut centers = Vec::new();
        let mut boxes = Vec::new();
        for (e, edge) in (0u32..).zip(&scene.edges) {
            if let Some(c) = exact::circle_of(&scene, e).filter(|_| edge.count > 0) {
                let mut b = Aabb::EMPTY;
                b.grow(narrow(c.center));
                centers.push(e);
                boxes.push(b);
            }
        }
        let center_bvh = Bvh::build(&boxes);
        let (edge_start, face_edges) = edges_by_face(&scene);

        Model {
            triangles,
            triangle_face,
            face_start,
            face_box,
            face_body,
            node_body,
            bodies,
            face_slot,
            edge_slot,
            body_box,
            pieces,
            bounds,
            triangle_bvh,
            piece_bvhs,
            centers,
            center_bvh,
            edge_start,
            face_edges,
            scene,
        }
    }

    pub fn face_triangles(&self, face: u32) -> Range<u32> {
        let f = face as usize;
        match (self.face_start.get(f), self.face_start.get(f + 1)) {
            (Some(a), Some(b)) => *a..*b,
            _ => 0..0,
        }
    }

    pub fn corners(&self, triangle: u32) -> [Vec3; 3] {
        self.triangles[triangle as usize].map(|v| wide(self.scene.mesh.positions[v as usize]))
    }

    pub fn edges_of(&self, face: u32) -> &[u32] {
        let f = face as usize;
        match (self.edge_start.get(f), self.edge_start.get(f + 1)) {
            (Some(a), Some(b)) => &self.face_edges[*a as usize..*b as usize],
            _ => &[],
        }
    }

    /// The point of the polyline of an edge nearest to `p`; `None` for a seam.
    pub fn nearest_drawn(&self, edge: u32, p: Vec3) -> Option<Vec3> {
        let e = self.scene.edges.get(edge as usize)?;
        let points = self.scene.mesh.edge_points.get(e.points as usize..)?;
        let pieces = points.get(..e.count as usize)?.windows(2);
        pieces
            .map(|w| between_segments([p, p], [wide(w[0]), wide(w[1])])[1])
            .min_by(|a, b| length(sub(*a, p)).total_cmp(&length(sub(*b, p))))
    }

    /// The normal of the surface at a point of a triangle: between those at its corners, which
    /// are exact.
    pub fn normal_at(&self, triangle: u32, p: Vec3) -> Vec3 {
        let [a, b, c] = self.corners(triangle);
        let normal = cross(sub(b, a), sub(c, a));
        let all = dot(normal, normal);
        let share = |x: Vec3, y: Vec3| dot(cross(sub(x, p), sub(y, p)), normal) / all;
        let mut n = [0.0; 3];
        for (v, w) in self.triangles[triangle as usize].into_iter().zip([
            share(b, c),
            share(c, a),
            share(a, b),
        ]) {
            if let Some(at) = self.scene.mesh.normals.get(v as usize) {
                n = along(n, wide(*at), w);
            }
        }
        unit(n).or_else(|| unit(normal)).unwrap_or([0.0, 0.0, 1.0])
    }

    /// Scene size for tolerances and zoom limits; never 0.
    pub fn size(&self) -> f64 {
        size_of(&self.bounds)
    }

    /// Per node whether it is one of `nodes` or lies below one.
    pub fn at_or_below(&self, nodes: impl Fn(u32) -> bool) -> Vec<bool> {
        let mut out: Vec<bool> = Vec::with_capacity(self.scene.nodes.len());
        for (i, n) in self.scene.nodes.iter().enumerate() {
            let above = n
                .parent
                .is_some_and(|p| (p as usize) < i && out[p as usize]);
            out.push(above || nodes(i as u32));
        }
        out
    }
}

/// How large what is in the box is; never 0.
pub fn size_of(bounds: &Aabb) -> f64 {
    let d = bounds.diagonal();
    if d > 0.0 {
        d
    } else {
        1.0
    }
}

fn edges_by_face(scene: &Scene) -> (Vec<u32>, Vec<u32>) {
    let nf = scene.faces.len();
    let mut start = vec![0u32; nf + 1];
    let around = || {
        (0u32..).zip(&scene.edges).flat_map(|(e, edge)| {
            let known = edge.faces.iter().filter(move |f| (**f as usize) < nf);
            known.map(move |f| (*f as usize, e))
        })
    };
    for (f, _) in around() {
        start[f + 1] += 1;
    }
    for f in 0..nf {
        start[f + 1] += start[f];
    }
    let mut next = start.clone();
    let mut edges = vec![0u32; start[nf] as usize];
    for (f, e) in around() {
        edges[next[f] as usize] = e;
        next[f] += 1;
    }
    (start, edges)
}

/// Per node the body it belongs to: the nearest part at or above it, else its root.
fn bodies(scene: &Scene) -> Vec<u32> {
    let mut out: Vec<u32> = Vec::with_capacity(scene.nodes.len());
    for (i, n) in scene.nodes.iter().enumerate() {
        let above = n.parent.map(|p| p as usize).filter(|p| *p < i);
        out.push(match above {
            Some(p) if n.role != NodeRole::Part => out[p],
            _ => i as u32,
        });
    }
    out
}

/// The cut plane with a unit normal. Material on the positive side is gone.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Cut {
    pub normal: Vec3,
    pub offset: f64,
    /// What counts as ON the plane: the mesh is rounded to `f32`, and a plane laid exactly
    /// on a face must not flicker between its two sides.
    pub eps: f64,
}

impl Cut {
    /// `None` for a plane without a direction.
    pub fn new(plane: &SectionPlane, size: f64) -> Option<Cut> {
        let l = length(plane.normal);
        let normal = unit(plane.normal)?;
        plane.offset.is_finite().then(|| Cut {
            normal,
            offset: plane.offset / l,
            eps: (size * 2e-6).max(1e-6),
        })
    }

    /// Over the plane: positive is cut away.
    pub fn height(&self, p: Vec3) -> f64 {
        dot(self.normal, p) - self.offset
    }

    /// Whether a surface point is cut away. A face IN the plane stays when its material is
    /// below and goes when its material was above.
    pub fn removes(&self, p: Vec3, outward: Vec3) -> bool {
        let h = self.height(p);
        h > self.eps || (h > -self.eps && dot(outward, self.normal) < -0.999)
    }

    /// Whether everything in the box is cut away, at most touching the plane.
    fn removes_box(&self, b: &Aabb) -> bool {
        b.range_along(self.normal).0 - self.offset >= -self.eps
    }
}

/// Where the bodies stand while they are not all in their places.
pub struct Apart {
    /// As [`Model::bodies`].
    pub bodies: Vec<Stood>,
    /// Around all of them.
    pub bounds: Aabb,
}

#[derive(Clone, Copy, Debug)]
pub struct Stood {
    /// Where it stands, and the way back from there. `None`: in its place.
    pub pose: Option<(Pose, Pose)>,
    /// Around its faces, where it stands.
    pub bounds: Aabb,
}

impl Apart {
    /// `None` when everything is in its place.
    pub fn new(model: &Model, arrangement: &Arrangement) -> Option<Apart> {
        if !arrangement.displaces() {
            return None;
        }
        let poses = arrangement.by_node(&model.scene);
        let stood = |body: &u32| {
            let pose = poses.get(*body as usize).copied().flatten();
            let at_home = model.body_box.get(*body as usize);
            let at_home = at_home.copied().unwrap_or(Aabb::EMPTY);
            Stood {
                pose: pose.map(|p| (p, p.inverse())),
                bounds: pose.map_or(at_home, |p| at_home.moved(&p)),
            }
        };
        let bodies: Vec<Stood> = model.bodies.iter().map(stood).collect();
        let mut bounds = Aabb::EMPTY;
        bodies.iter().for_each(|b| bounds.merge(&b.bounds));
        Some(Apart { bodies, bounds })
    }

    /// The body that a node belongs to.
    pub fn body_of(&self, model: &Model, node: u32) -> Option<&Stood> {
        let body = model.node_body.get(node as usize)?;
        self.bodies.get(model.bodies.binary_search(body).ok()?)
    }

    /// The ray as seen from a body in its place. On both the same `t` is the same point.
    pub fn ray_to(&self, body: u32, ray: &Ray) -> Ray {
        let pose = self.bodies[body as usize].pose;
        pose.map_or(*ray, |(_, back)| ray.moved(&back))
    }

    /// The bodies that come within `radius(box)` of the ray: from where on, and which.
    pub fn along<'a>(
        &'a self,
        ray: &'a Ray,
        radius: impl Fn(&Aabb) -> f64 + 'a,
    ) -> impl Iterator<Item = (f64, u32)> + 'a {
        let all = (0u32..).zip(&self.bodies);
        all.filter_map(move |(i, b)| {
            if b.bounds.is_empty() {
                return None;
            }
            // As much more as the box may have lost to rounding.
            let far = b.bounds.min.into_iter().chain(b.bounds.max);
            let hair = 1e-6 * (1.0 + far.fold(0.0, |far, x| x.abs().max(far)));
            let from = bvh::enter(&b.bounds, ray, radius(&b.bounds) + f64::from(hair));
            Some((from?, i))
        })
    }
}

/// What can be seen at all: neither hidden nor cut away.
pub struct Shown {
    pub nodes: Vec<bool>,
    pub faces: Vec<bool>,
    pub edges: Vec<bool>,
    pub cut: Option<Cut>,
    /// `None`: every body is in its place. Else nothing is cut.
    pub apart: Option<Apart>,
}

impl Shown {
    pub fn new(model: &Model, hidden: &BTreeSet<u32>, section: Option<&SectionPlane>) -> Shown {
        let nodes: Vec<bool> = model
            .at_or_below(|n| hidden.contains(&n))
            .into_iter()
            .map(|h| !h)
            .collect();
        let faces: Vec<bool> = model
            .scene
            .faces
            .iter()
            .map(|f| nodes.get(f.node as usize).copied().unwrap_or(true))
            .collect();
        let cut = section.and_then(|s| Cut::new(s, model.size()));
        let gone: Vec<bool> = match &cut {
            Some(c) => model.face_box.iter().map(|b| c.removes_box(b)).collect(),
            None => vec![false; faces.len()],
        };
        // An edge is there as long as one of its faces is. Without this, the outline of a
        // part that stood exactly on the cut plane would stay behind.
        let edges = model
            .scene
            .edges
            .iter()
            .map(|e| {
                e.faces.is_empty()
                    || e.faces.iter().any(|f| {
                        faces.get(*f as usize).copied().unwrap_or(false)
                            && !gone.get(*f as usize).copied().unwrap_or(false)
                    })
            })
            .collect();
        Shown {
            nodes,
            faces,
            edges,
            cut,
            apart: None,
        }
    }

    /// Where something of a body is in the design that is seen at `p`.
    pub fn home(&self, slot: Option<&u32>, p: Vec3) -> Vec3 {
        let stood = (self.apart.as_ref())
            .zip(slot)
            .and_then(|(a, slot)| a.bodies.get(*slot as usize)?.pose);
        stood.map_or(p, |(_, back)| back.point(p))
    }
}
