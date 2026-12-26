// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Delabella (ModelingAlgorithms/TKMesh/BRepMesh/delabella.cpp; Marcin Sokalski, MIT License, whose text is in NOTICE),
//! and BRepMesh_DelabellaBaseMeshAlgo::buildBaseTriangulation: a Delaunay triangulation as the hull of the points on a
//! paraboloid.
//!
//! OCCT asks for the triangles only: the lists of hull faces and hull vertices are left out.

use crate::ds::{DataStructureOfDelaun, MeshEdge, MeshTriangle};
use crate::error::{Error, Result};
use crate::extended::F80;
use crate::vertex_tool::{DegreeOfFreedom, MeshVertex};
use occt_bnd::BndB2d;
use occt_gp::{Pnt2d, XY};

const NONE: usize = usize::MAX;
const BROKEN: Error = Error::Failure("Delabella: the points make no hull");

#[derive(Clone, Copy)]
struct Norm {
    x: F80,
    y: F80,
    z: F80,
}

#[derive(Clone, Copy)]
struct Vect {
    x: f64,
    y: f64,
    z: F80,
}

impl Vect {
    fn cross(&self, v: &Vect) -> Norm {
        let (x, y, vx, vy) = (F80::from(self.x), F80::from(self.y), F80::from(v.x), F80::from(v.y));
        Norm { x: y * v.z - self.z * vy, y: self.z * vx - x * v.z, z: x * vy - y * vx }
    }
}

#[derive(Clone, Copy)]
struct Vert {
    /// The number of the point.
    i: usize,
    x: f64,
    y: f64,
    z: F80,
    /// The next vertex of a contour or a silhouette.
    next: usize,
    /// The face to sew there.
    sew: usize,
}

impl Vert {
    fn minus(&self, v: &Vert) -> Vect {
        Vect { x: self.x - v.x, y: self.y - v.y, z: self.z - v.z }
    }
    fn overlaps(&self, v: &Vert) -> bool {
        self.x == v.x && self.y == v.y
    }
}

#[derive(Clone, Copy)]
struct Face {
    v: [usize; 3],
    /// The face at the edge opposite to each vertex.
    f: [usize; 3],
    /// The next one in the list that the face is in: free faces, or faces to delete.
    next: usize,
    n: Norm,
}

/// CDelaBella
struct Hull {
    verts: Vec<Vert>,
    faces: Vec<Face>,
    /// The first free face.
    cache: usize,
}

impl Hull {
    /// Face::cross
    fn cross(&self, v: &[usize; 3]) -> Norm {
        let [a, b, c] = v.map(|i| &self.verts[i]);
        b.minus(a).cross(&c.minus(a))
    }
    /// Face::dot: more than 0 where the point sees the face.
    fn dot(&self, v0: usize, n: &Norm, p: usize) -> F80 {
        let d = self.verts[p].minus(&self.verts[v0]);
        n.x * F80::from(d.x) + n.y * F80::from(d.y) + n.z * d.z
    }
    fn sees(&self, p: usize, face: usize) -> bool {
        let f = &self.faces[face];
        self.dot(f.v[0], &f.n, p).is_positive()
    }
    /// Face::Alloc, with its vertices and normal.
    fn alloc(&mut self, v: [usize; 3]) -> Result<usize> {
        let at = self.cache;
        let n = self.cross(&v);
        let f = self.faces.get_mut(at).ok_or(BROKEN)?;
        self.cache = f.next;
        *f = Face { v, f: [NONE; 3], next: NONE, n };
        Ok(at)
    }
    /// Links two faces, each at the given one of its edges.
    fn join(&mut self, (a, at_a): (usize, usize), (b, at_b): (usize, usize)) {
        self.faces[a].f[at_a] = b;
        self.faces[b].f[at_b] = a;
    }
    /// The first faces: a cone from the contour, that starts at `last`, to the point `q`. With `is_above` for the side of
    /// the contour on which `q` is.
    fn cone(&mut self, last: usize, q: usize, is_above: bool) -> Result<usize> {
        // On the other side everything is mirrored: vertices 0 and 1, and the faces across from them.
        let side = |p: usize, n: usize| if is_above { [p, n, q] } else { [n, p, q] };
        let base = |p: usize, n: usize| if is_above { [n, p, last] } else { [p, n, last] };
        let (e0, e1) = if is_above { (0, 1) } else { (1, 0) };
        let mut p = last;
        let mut n = self.verts[p].next;
        let first_side = self.alloc(side(p, n))?;
        p = n;
        n = self.verts[n].next;
        let (mut prev_side, mut prev_base, mut first_base) = (first_side, NONE, NONE);
        loop {
            occt_parallel::tick();
            let b = self.alloc(base(p, n))?;
            let s = self.alloc(side(p, n))?;
            self.join((s, 2), (b, 2));
            self.join((s, e1), (prev_side, e0));
            if prev_base == NONE {
                first_base = b;
            } else {
                self.join((b, e0), (prev_base, e1));
            }
            (prev_base, prev_side) = (b, s);
            p = n;
            n = self.verts[n].next;
            if n == last {
                break;
            }
        }
        let last_side = self.alloc(side(p, n))?;
        self.join((last_side, e1), (prev_side, e0));
        self.join((last_side, e0), (first_side, e1));
        self.join((first_base, e0), (first_side, 2));
        self.join((last_side, 2), (prev_base, e1));
        Ok(first_side)
    }
    /// Puts the point `q` into the hull that has all points before it: faces that it sees make room for a cone. `hull` is
    /// a face at the point before; gives one at this one.
    fn add(&mut self, q: usize, hull: usize) -> Result<usize> {
        // 1. A face that it sees, round the last vertex.
        let mut f = hull;
        while !self.sees(q, f) {
            occt_parallel::tick();
            let at = self.faces[f].v.iter().position(|&v| v == q - 1).ok_or(BROKEN)?;
            f = self.faces[f].f[(at + 1) % 3];
            if f == NONE {
                return Err(BROKEN);
            }
            if f == hull {
                f = (0..2 * q - 4).rev().find(|&f| self.sees(q, f)).ok_or(BROKEN)?;
                break;
            }
        }
        // 2. Delete what it sees, and build a face on each edge between that and the rest.
        let mut stack = f;
        self.faces[f].next = f;
        while stack != NONE {
            occt_parallel::tick();
            let f = stack;
            stack = self.faces[f].next;
            if stack == f {
                stack = NONE;
            }
            let Face { v: fv, f: ff, .. } = self.faces[f];
            self.faces[f].next = self.cache;
            self.cache = f;
            for (e, &n) in ff.iter().enumerate() {
                // Not one that is dealt with, or on the stack.
                if n == NONE || self.faces[n].next != NONE {
                    continue;
                }
                let is_seen = self.sees(q, n);
                let new = if is_seen {
                    NONE
                } else {
                    let (a, b) = (fv[(e + 1) % 3], fv[(e + 2) % 3]);
                    let s = self.alloc([a, b, q])?;
                    self.faces[s].f[2] = n;
                    self.verts[a].sew = s;
                    self.verts[a].next = b;
                    s
                };
                if let Some(at) = self.faces[n].f.iter_mut().find(|x| **x == f) {
                    *at = new;
                }
                if is_seen {
                    self.faces[n].next = if stack == NONE { n } else { stack };
                    stack = n;
                }
            }
        }
        // 3. Join the new faces to one another, round the edge.
        let hull = 2 * q - 4 + 1;
        let entry = self.faces[hull].v[0];
        let mut pr = entry;
        for _ in 0..self.faces.len() {
            let nx = self.verts[pr].next;
            if nx == NONE || self.verts[pr].sew == NONE || self.verts[nx].sew == NONE {
                return Err(BROKEN);
            }
            self.join((self.verts[pr].sew, 0), (self.verts[nx].sew, 1));
            pr = nx;
            if pr == entry {
                return Ok(hull);
            }
        }
        Err(BROKEN)
    }
}

/// CDelaBella::Triangulate: the triangles of the points, by their numbers. None where all lie in a line.
pub fn triangulate(points: &[XY]) -> Result<Vec<[usize; 3]>> {
    let square = |v: f64| F80::from(v) * F80::from(v);
    let mut verts: Vec<Vert> = points
        .iter()
        .enumerate()
        .map(|(i, p)| Vert { i, x: p.x(), y: p.y(), z: square(p.x()) + square(p.y()), next: NONE, sew: NONE })
        .collect();
    if points.iter().any(|p| !p.x().is_finite() || !p.y().is_finite()) {
        return Err(BROKEN);
    }
    let by = |a: f64, b: f64| a.partial_cmp(&b).unwrap_or(std::cmp::Ordering::Equal);
    verts.sort_by(|a, b| a.z.cmp(&b.z).then(by(a.y, b.y)).then(by(a.x, b.x)).then(a.i.cmp(&b.i)));
    // (Of points in one place the first one stays.)
    verts.dedup_by(|b, a| a.overlaps(b));
    let nb = verts.len();
    if nb < 3 {
        return Ok(Vec::new());
    }
    let hull_faces = 2 * nb - 4;
    let nothing = Norm { x: F80::ZERO, y: F80::ZERO, z: F80::ZERO };
    let faces = (1..=hull_faces)
        .map(|i| Face { v: [0; 3], f: [NONE; 3], next: if i < hull_faces { i } else { NONE }, n: nothing })
        .collect();
    let mut h = Hull { verts, faces, cache: 0 };

    // As long as the points lie in one plane they make a contour.
    let mut f = [0, 1, 2];
    let n = h.cross(&f);
    let (mut head, mut tail, mut last) = (0, 1, 2);
    (h.verts[head].next, h.verts[tail].next, h.verts[last].next) = (tail, last, head);
    let mut i = 3;
    while i < nb && h.dot(f[0], &n, i).is_zero() {
        occt_parallel::tick();
        // On which side of the last vertex does the point go?
        let is_out = |a: usize, b: usize| {
            let m = h.verts[i].minus(&h.verts[a]).cross(&h.verts[b].minus(&h.verts[a]));
            [(n.x, m.x), (n.y, m.y), (n.z, m.z)]
                .into_iter()
                .any(|(n, m)| (n.is_positive() && m.is_positive()) || (n.is_negative() && m.is_negative()))
        };
        match (is_out(last, head), is_out(tail, last)) {
            (true, false) => {
                f = [f[0], last, i];
                (h.verts[last].next, h.verts[i].next) = (i, head);
                tail = last;
            }
            (false, true) => {
                f = [last, f[1], i];
                (h.verts[tail].next, h.verts[i].next) = (i, last);
                head = last;
            }
            _ => return Err(BROKEN),
        }
        last = i;
        i += 1;
    }
    if i == nb {
        if n.z.is_zero() {
            return Ok(Vec::new());
        }
        if nb == 3 {
            let v = if n.z.is_negative() { [head, tail, last] } else { [last, tail, head] };
            return Ok(vec![v.map(|v| h.verts[v].i)]);
        }
        // All on one circle: the last point becomes the top of the cone. (OCCT leaves it in the contour too, and runs out
        // of faces. The box around the nodes keeps it from coming here.)
        h.verts[tail].next = head;
        last = head;
        i -= 1;
    }
    let is_above = h.dot(f[0], &n, i).is_positive();
    let mut hull = h.cone(last, i, is_above)?;
    for q in i + 1..nb {
        hull = h.add(q, hull)?;
    }
    // The lower side of the hull.
    Ok(h.faces.iter().filter(|f| f.n.z.is_negative()).map(|f| f.v.map(|v| h.verts[v].i)).collect())
}

/// BRepMesh_DelabellaBaseMeshAlgo::buildBaseTriangulation: triangles between all nodes of the structure and four more,
/// which are the corners of a box around them.
pub fn build_base_triangulation(structure: &mut DataStructureOfDelaun) -> Result<()> {
    let mut points: Vec<XY> = (1..=structure.nb_nodes()).map(|n| *structure.get_node(n).coord()).collect();
    let mut b = BndB2d::new();
    points.iter().for_each(|p| b.add_pnt(&Pnt2d::from_xy(*p)));
    let size = b.corner_max().subtracted(b.corner_min()).modulus();
    b.enlarge(0.1 * size);
    let (min, max) = (b.corner_min(), b.corner_max());
    for p in [min, XY::new(max.x(), min.y()), max, XY::new(min.x(), max.y())] {
        structure.add_node(MeshVertex::new(p, 0, DegreeOfFreedom::Free), false);
        points.push(p);
    }
    let (diff_x, diff_y) = (max.x() - min.x(), max.y() - min.y());
    for p in &mut points {
        *p = XY::new((p.x() - min.x()) / diff_x - 0.5, (p.y() - min.y()) / diff_y - 0.5);
    }
    for [a, c, b] in triangulate(&points)? {
        let nodes = [a + 1, b + 1, c + 1];
        let links: [i32; 3] = std::array::from_fn(|k| {
            structure.add_link(MeshEdge::new(nodes[k], nodes[(k + 1) % 3], DegreeOfFreedom::Free))
        });
        let edges = links.map(|l| l.unsigned_abs() as usize);
        structure.add_element(MeshTriangle::new(edges, links.map(|l| l > 0), DegreeOfFreedom::Free))?;
    }
    Ok(())
}
