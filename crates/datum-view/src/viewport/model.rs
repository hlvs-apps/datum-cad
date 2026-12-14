//! What the view derives from a scene once, when it arrives: search structures and the
//! relations between nodes, faces and edges.

use std::collections::BTreeSet;
use std::ops::Range;
use std::sync::Arc;

use datum_view_proto::{NodeRole, Scene, SectionPlane};

use super::bvh::Bvh;
use super::math::*;

/// One piece of an edge's polyline.
#[derive(Clone, Copy, Debug)]
pub struct Piece {
    pub a: [f32; 3],
    pub b: [f32; 3],
    pub edge: u32,
    /// `a` / `b` is an end of the whole edge, so a corner of the part.
    pub corner: [bool; 2],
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
    pub triangle_bvh: Bvh,
    pub piece_bvh: Bvh,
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
        let triangle_bvh = Bvh::build(&boxes);
        let boxes: Vec<Aabb> = pieces
            .iter()
            .map(|p| {
                let mut b = Aabb::EMPTY;
                b.grow(p.a);
                b.grow(p.b);
                b
            })
            .collect();
        let piece_bvh = Bvh::build(&boxes);

        Model {
            triangles,
            triangle_face,
            face_start,
            face_box,
            face_body,
            node_body,
            body_box,
            pieces,
            bounds,
            triangle_bvh,
            piece_bvh,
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
