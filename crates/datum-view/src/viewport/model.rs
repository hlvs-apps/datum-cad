//! What the view derives from a scene once, when it arrives: the relations between nodes, faces
//! and edges, and search trees. The trees are by far the most work of all, so each body has its
//! own ([`Trees`]): a body that is in the next scene again keeps them, and those of a new one are
//! made when the pointer first comes near or while nothing else is to do, not before the picture.

use std::collections::BTreeSet;
use std::ops::Range;
use std::sync::{Arc, OnceLock};

use datum_view_proto::{Body, ChunkId, NodeRole, Placement, Scene, SectionPlane};

use super::bvh::{enter, Bvh};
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

/// Room around the box of a body, mm: the trees have some too, so nothing on a flat box is lost.
const SLACK: f64 = 1e-3;

/// Where one tree of pieces ends and the next begins, by the length of the whole edge, mm: from
/// far away thousands of edges too small to be seen are passed over at once.
const LENGTHS: [f64; 4] = [1.0, 4.0, 16.0, f64::INFINITY];

/// The search trees of one body. What is in them is counted from the body's own first triangle,
/// piece and center, so they hold for as long as the body and its place stay the same.
#[derive(Default)]
pub(super) struct Trees {
    triangles: OnceLock<Bvh>,
    /// One for each of [`LENGTHS`], each with the pieces in it.
    pieces: OnceLock<[(Bvh, Vec<u32>); 4]>,
    centers: OnceLock<Bvh>,
}

/// A body: its runs of the model's lists.
pub(super) struct Run {
    /// What it is and where, if the scene says so.
    known: Option<(ChunkId, Placement)>,
    bounds: Aabb,
    triangles: Range<u32>,
    pieces: Range<u32>,
    centers: Range<u32>,
    pub(super) trees: Arc<Trees>,
}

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
    /// By node; empty for a node that is no body.
    pub body_box: Vec<Aabb>,
    pub pieces: Vec<Piece>,
    pub bounds: Aabb,
    /// The edges that are circles or arcs.
    pub centers: Vec<u32>,
    pub(super) runs: Vec<Run>,
    /// The edges around face `f` are `face_edges[edge_start[f] .. edge_start[f + 1]]`.
    edge_start: Vec<u32>,
    face_edges: Vec<u32>,
}

impl Model {
    #[cfg(test)]
    pub fn new(scene: Arc<Scene>) -> Model {
        Model::after(scene, None)
    }

    /// The model of `scene`. A body that is in `before` too keeps its search trees.
    pub fn after(scene: Arc<Scene>, before: Option<&Model>) -> Model {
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

        let (node_body, face_body, body_box) = body_boxes(&scene, &face_box);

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

        let circle = |e: &u32| {
            let drawn = scene.edges[*e as usize].count > 0;
            drawn && exact::circle_of(&scene, *e).is_some()
        };
        let centers: Vec<u32> = (0..scene.edges.len() as u32).filter(circle).collect();
        let (edge_start, face_edges) = edges_by_face(&scene);

        let mut model = Model {
            triangles,
            triangle_face,
            face_start,
            face_box,
            face_body,
            node_body,
            body_box,
            pieces,
            bounds,
            centers,
            runs: Vec::new(),
            edge_start,
            face_edges,
            scene,
        };
        model.runs = model.cut_into_bodies(before);
        model
    }

    /// Be the model of `scene`, if that has the very same bodies: then only what is about nodes is
    /// new, and nothing of what is drawn. Whether it has.
    pub fn renamed(&mut self, scene: &Arc<Scene>) -> bool {
        let same = |(r, b): (&Run, &Body)| r.known == Some((b.chunk, b.placement));
        let bodies = &scene.bodies;
        // A body without a name is never known.
        if self.runs.len() != bodies.len() || !self.runs.iter().zip(bodies).all(same) {
            return false;
        }
        (self.node_body, self.face_body, self.body_box) = body_boxes(scene, &self.face_box);
        self.scene = scene.clone();
        true
    }

    fn cut_into_bodies(&self, before: Option<&Model>) -> Vec<Run> {
        let edge = |i: u32| self.pieces.partition_point(|p| p.edge < i) as u32;
        let center = |i: u32| self.centers.partition_point(|e| *e < i) as u32;
        let run = |faces: Range<u32>, edges: Range<u32>, known| {
            let start = |f: u32| self.face_start.get(f as usize).copied().unwrap_or(0);
            let mut run = Run {
                known,
                bounds: Aabb::EMPTY,
                triangles: start(faces.start)..start(faces.end),
                pieces: edge(edges.start)..edge(edges.end),
                centers: center(edges.start)..center(edges.end),
                trees: Arc::default(),
            };
            for b in &self.face_box[faces.start as usize..faces.end as usize] {
                run.bounds.merge(b);
            }
            for p in &self.pieces[run.pieces.start as usize..run.pieces.end as usize] {
                run.bounds.grow(p.a);
                run.bounds.grow(p.b);
            }
            for e in &self.centers[run.centers.start as usize..run.centers.end as usize] {
                if let Some(c) = exact::circle_of(&self.scene, *e) {
                    run.bounds.grow(narrow(c.center));
                }
            }
            let same = |r: &&Run| run.known.is_some() && r.known == run.known;
            if let Some(old) = before.and_then(|b| b.runs.iter().find(same)) {
                run.trees = old.trees.clone();
            }
            run
        };
        let all = (self.scene.faces.len() as u32, self.scene.edges.len() as u32);
        let inside = |b: &Body| b.faces.end <= all.0 && b.edges.end <= all.1;
        match &self.scene.bodies[..] {
            bodies if !bodies.is_empty() && bodies.iter().all(inside) => {
                let named = |b: &Body| b.chunk != ChunkId::default();
                let known = |b| named(b).then_some((b.chunk, b.placement));
                let runs = bodies
                    .iter()
                    .map(|b| run(b.faces.clone(), b.edges.clone(), known(b)));
                runs.collect()
            }
            _ => vec![run(0..all.0, 0..all.1, None)],
        }
    }

    fn triangle_tree<'a>(&self, run: &'a Run) -> &'a Bvh {
        run.trees.triangles.get_or_init(|| {
            let mine = &self.triangles[run.triangles.start as usize..run.triangles.end as usize];
            let boxes = mine.iter().map(|t| {
                let mut b = Aabb::EMPTY;
                t.iter()
                    .for_each(|v| b.grow(self.scene.mesh.positions[*v as usize]));
                b
            });
            Bvh::build(&boxes.collect::<Vec<_>>())
        })
    }

    fn piece_trees<'a>(&self, run: &'a Run) -> &'a [(Bvh, Vec<u32>); 4] {
        run.trees.pieces.get_or_init(|| {
            let mine = &self.pieces[run.pieces.start as usize..run.pieces.end as usize];
            let mut shorter = 0.0;
            LENGTHS.map(|longest| {
                let here = |p: &Piece| (shorter..longest).contains(&f64::from(p.length));
                let some = (0u32..).zip(mine).filter(|(_, p)| here(p));
                let some: Vec<u32> = some.map(|(i, _)| i).collect();
                shorter = longest;
                let of = |i: &u32| {
                    let mut b = Aabb::EMPTY;
                    b.grow(mine[*i as usize].a);
                    b.grow(mine[*i as usize].b);
                    b
                };
                (Bvh::build(&some.iter().map(of).collect::<Vec<_>>()), some)
            })
        })
    }

    fn center_tree<'a>(&self, run: &'a Run) -> &'a Bvh {
        run.trees.centers.get_or_init(|| {
            let mine = &self.centers[run.centers.start as usize..run.centers.end as usize];
            let boxes = mine.iter().map(|e| {
                let mut b = Aabb::EMPTY;
                if let Some(c) = exact::circle_of(&self.scene, *e) {
                    b.grow(narrow(c.center));
                }
                b
            });
            Bvh::build(&boxes.collect::<Vec<_>>())
        })
    }

    /// Make trees that are still missing, of about `most` triangles at once. Whether more are
    /// missing.
    pub fn prepare(&self, most: usize) -> bool {
        let mut done = 0;
        for run in &self.runs {
            let ready = run.trees.triangles.get().is_some() && run.trees.pieces.get().is_some();
            if ready {
                continue;
            }
            if done >= most {
                return true;
            }
            self.triangle_tree(run);
            self.piece_trees(run);
            done += (run.triangles.len() + run.pieces.len()).max(1);
        }
        false
    }

    /// Visit the triangles whose box the ray meets before `reach`, roughly nearest first.
    /// `hit` may shorten `reach` to skip what lies behind.
    pub fn cast(&self, ray: &Ray, reach: &mut f64, mut hit: impl FnMut(u32, &mut f64)) {
        let mut met: Vec<(f64, &Run)> = (self.runs.iter())
            .filter(|run| !run.triangles.is_empty())
            .filter_map(|run| Some((enter(&run.bounds, ray, SLACK)?, run)))
            .collect();
        met.sort_by(|a, b| a.0.total_cmp(&b.0));
        for (t, run) in met {
            if t > *reach {
                return;
            }
            let first = run.triangles.start;
            (self.triangle_tree(run)).cast(ray, reach, |i, reach| hit(first + i, reach));
        }
    }

    /// Visit the triangles that reach from below `offset` to above it along `normal`.
    pub fn crossing(&self, normal: Vec3, offset: f64, mut visit: impl FnMut(u32)) {
        for run in &self.runs {
            let (lo, hi) = run.bounds.range_along(normal);
            if run.triangles.is_empty() || lo > offset + SLACK || hi < offset - SLACK {
                continue;
            }
            let first = run.triangles.start;
            (self.triangle_tree(run)).crossing(normal, offset, |i| visit(first + i));
        }
    }

    /// Visit the pieces that may come within `radius` of the ray, which is told a box and how long
    /// the edges in it are at most, those of the shortest edges first. A box with a negative
    /// radius is passed over with everything in it.
    pub fn pieces_around(
        &self,
        ray: &Ray,
        radius: impl Fn(&Aabb, f64) -> f64,
        mut visit: impl FnMut(u32),
    ) {
        for (k, longest) in LENGTHS.into_iter().enumerate() {
            for run in self.runs.iter().filter(|run| !run.pieces.is_empty()) {
                let pad = radius(&run.bounds, longest);
                if pad < 0.0 || enter(&run.bounds, ray, pad + SLACK).is_none() {
                    continue;
                }
                let (tree, pieces) = &self.piece_trees(run)[k];
                let first = run.pieces.start;
                tree.around(
                    ray,
                    |b| radius(b, longest),
                    |i| visit(first + pieces[i as usize]),
                );
            }
        }
    }

    /// Visit the [`Self::centers`] that may come within `radius(box)` of the ray.
    pub fn centers_around(
        &self,
        ray: &Ray,
        radius: impl Fn(&Aabb) -> f64,
        mut visit: impl FnMut(u32),
    ) {
        for run in self.runs.iter().filter(|run| !run.centers.is_empty()) {
            let pad = radius(&run.bounds);
            if pad < 0.0 || enter(&run.bounds, ray, pad + SLACK).is_none() {
                continue;
            }
            let first = run.centers.start;
            (self.center_tree(run)).around(ray, &radius, |i| visit(first + i));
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
        let d = self.bounds.diagonal();
        if d > 0.0 {
            d
        } else {
            1.0
        }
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

/// [`Model::node_body`], [`Model::face_body`] and [`Model::body_box`].
fn body_boxes(scene: &Scene, face_box: &[Aabb]) -> (Vec<u32>, Vec<u32>, Vec<Aabb>) {
    let node_body = bodies(scene);
    let body = |node: u32| node_body.get(node as usize).copied().unwrap_or(node);
    let face_body: Vec<u32> = scene.faces.iter().map(|f| body(f.node)).collect();
    let mut body_box = vec![Aabb::EMPTY; scene.nodes.len()];
    for (b, face) in face_body.iter().zip(face_box) {
        if let Some(b) = body_box.get_mut(*b as usize) {
            b.merge(face);
        }
    }
    (node_body, face_body, body_box)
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

/// What can be seen at all: neither hidden nor cut away.
pub struct Shown {
    pub nodes: Vec<bool>,
    pub faces: Vec<bool>,
    pub edges: Vec<bool>,
    pub cut: Option<Cut>,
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
        }
    }
}
