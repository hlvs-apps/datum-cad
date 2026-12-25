// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! IntPatch_Polyhedron, a surface as triangles over a grid of parameters, and IntPatch_InterferencePolyhedron, the
//! lines and tangent zones in which two of them, or one and itself, meet (IntPatch_PolyhedronBVH,
//! IntPatch_BVHTraversal; Intf_Interference, Intf_SectionPoint, Intf_SectionLine, Intf_TangentZone).

use crate::adaptor::hsurface_tool::{nb_samples_u_range, nb_samples_v_range};
use crate::adaptor::Surface;
use occt_brepadaptor::grid_eval::surface_grid;
use crate::Result;
use occt_bnd::BndBox;
use occt_gp::{Pnt, Vec3, XYZ};
use occt_math::epsilon;

/// LONGUEUR_MINI_EDGE_TRIANGLE, a squared length.
const MIN_EDGE: f64 = 1e-14;
/// THE_MIN_EDGE_LENGTH_SQUARED of IntCurveSurface_PolyhedronUtils
const MIN_EDGE_DEFLECTION: f64 = 1e-15;
const DEFLECTION_COEFF: f64 = 1.1;
const NB_MAX_UV: i32 = 30;

/// IntPatch_Polyhedron. Points and triangles are numbered from 1.
#[derive(Clone, Debug)]
pub struct Polyhedron {
    nbdu: i32,
    nbdv: i32,
    pnts: Vec<Pnt>,
    us: Vec<f64>,
    vs: Vec<f64>,
    bnd: BndBox,
    deflection: f64,
    components: Vec<BndBox>,
}

impl Polyhedron {
    /// IntPatch_Polyhedron(Surface): as many samples as IntPatch_HInterTool gives, 30 at most.
    pub fn new(s: &Surface) -> Result<Polyhedron> {
        let nbu = nb_samples_u_range(s, s.first_u_parameter(), s.last_u_parameter())?.min(NB_MAX_UV);
        let nbv = nb_samples_v_range(s, s.first_v_parameter(), s.last_v_parameter())?.min(NB_MAX_UV);
        Self::with_samples(s, nbu, nbv)
    }

    /// IntPatch_Polyhedron(Surface, nbu, nbv)
    pub fn with_samples(s: &Surface, nbu: i32, nbv: i32) -> Result<Polyhedron> {
        let (nbdu, nbdv) = (nbu.max(1), nbv.max(1));
        let (u0, u1) = (s.first_u_parameter(), s.last_u_parameter());
        let (v0, v1) = (s.first_v_parameter(), s.last_v_parameter());
        let (du, dv) = ((u1 - u0) / nbdu as f64, (v1 - v0) / nbdv as f64);
        let up: Vec<f64> = (0..=nbdu).map(|i| u0 + i as f64 * du).collect();
        let vp: Vec<f64> = (0..=nbdv).map(|j| v0 + j as f64 * dv).collect();
        let grid = surface_grid(s, &up, &vp)?;
        let mut me = Polyhedron {
            nbdu,
            nbdv,
            pnts: vec![Pnt::default()],
            us: vec![0.0],
            vs: vec![0.0],
            bnd: BndBox::default(),
            deflection: epsilon(100.0),
            components: Vec::new(),
        };
        for (i, u) in up.iter().enumerate() {
            for (j, v) in vp.iter().enumerate() {
                let p = grid.value(i + 1, j + 1);
                me.bnd.add_pnt(&p);
                me.pnts.push(p);
                me.us.push(*u);
                me.vs.push(*v);
            }
        }
        me.deflection = (me.max_deflection(s)? * DEFLECTION_COEFF).max(0.0001);
        me.bnd.enlarge(me.deflection);
        me.components = (1..=me.nb_triangles()).map(|t| me.triangle_box(t)).collect();
        Ok(me)
    }

    /// IntCurveSurface_PolyhedronUtils::ComputeMaxDeflection: how far the surface is from the middle of a triangle.
    fn max_deflection(&self, s: &Surface) -> Result<f64> {
        let mut tol = 0.0;
        for t in 1..=self.nb_triangles() {
            let [a, b, c] = self.triangle(t).map(|i| i as usize);
            let (p1, p2, p3) = (&self.pnts[a], &self.pnts[b], &self.pnts[c]);
            let centre = s.d0((self.us[a] + self.us[b] + self.us[c]) / 3.0, (self.vs[a] + self.vs[b] + self.vs[c]) / 3.0)?;
            if has_short_edge(p1, p2, p3, MIN_EDGE_DEFLECTION) {
                continue;
            }
            let (x1, x2, x3) = (p2.xyz() - p1.xyz(), p3.xyz() - p2.xyz(), p1.xyz() - p3.xyz());
            let mut n = Vec3(x1.crossed(x2) + x2.crossed(x3) + x3.crossed(x1));
            let len = n.magnitude();
            if len < occt_gp::gp::resolution() {
                continue;
            }
            n.divide(len);
            let d = Vec3::from_points(p1, &centre).dot(&n).abs();
            if d > tol {
                tol = d;
            }
        }
        Ok(tol)
    }

    /// The box of a triangle; void when one of its edges has no length.
    fn triangle_box(&self, t: i32) -> BndBox {
        let mut b = BndBox::default();
        let [p1, p2, p3] = self.triangle(t).map(|i| self.point(i));
        if !has_short_edge(p1, p2, p3, MIN_EDGE) {
            b.add_pnt(p1);
            b.add_pnt(p2);
            b.add_pnt(p3);
        }
        b.enlarge(self.deflection);
        b
    }

    pub fn nb_triangles(&self) -> i32 {
        self.nbdu * self.nbdv * 2
    }
    pub fn nb_points(&self) -> i32 {
        (self.nbdu + 1) * (self.nbdv + 1)
    }
    pub fn bounding(&self) -> &BndBox {
        &self.bnd
    }
    pub fn components_bounding(&self) -> &[BndBox] {
        &self.components
    }
    pub fn deflection_over_estimation(&self) -> f64 {
        self.deflection
    }
    pub fn point(&self, i: i32) -> &Pnt {
        &self.pnts[i as usize]
    }
    /// Parameters(Index)
    pub fn parameters(&self, i: i32) -> (f64, f64) {
        (self.us[i as usize], self.vs[i as usize])
    }

    /// Triangle(Index): its three points.
    pub fn triangle(&self, index: i32) -> [i32; 3] {
        let nv = self.nbdv;
        let line = 1 + (index - 1) / (nv * 2);
        let colon = 1 + (index - 1) % (nv * 2);
        let colpnt = (colon + 1) / 2;
        [
            (line - 1) * (nv + 1) + colpnt,
            line * (nv + 1) + colpnt + (colon - 1) % 2,
            (line - 1 + colon % 2) * (nv + 1) + colpnt + 1,
        ]
    }

    /// TriConnex(Triang, Pivot, Pedge) for a known triangle and a known edge from Pivot to Pedge: the triangle on the
    /// other side of the edge (0: none). OCCT also looks round a point and without a triangle; nothing asks for it.
    fn tri_connex(&self, triang: i32, pivot: i32, pedge: i32) -> i32 {
        let nv1 = self.nbdv + 1;
        let nv2 = self.nbdv * 2;
        let (lig_p, col_p) = ((pivot - 1) / nv1, (pivot - 1) % nv1);
        let (lig_e, col_e) = ((pedge - 1) / nv1, (pedge - 1) % nv1);
        let mut lin_t = 1 + (triang - 1) / nv2;
        let mut col_t = 1 + (triang - 1) % nv2;
        if lig_p == lig_e {
            // horizontal
            lin_t += if lin_t == lig_p { 1 } else { -1 };
        } else if col_p == col_e {
            // vertical
            col_t += if col_t == col_p + col_p { 1 } else { -1 };
        } else {
            // oblique
            col_t += if col_t & 1 == 0 { -1 } else { 1 };
        }
        // Two points in the same place: the triangle itself.
        if self.point(pivot).square_distance(self.point(pedge)) <= MIN_EDGE {
            return triang;
        }
        if lin_t < 1 || lin_t > self.nbdu || col_t < 1 || col_t > self.nbdv {
            return 0;
        }
        (lin_t - 1) * nv2 + col_t
    }
}

fn has_short_edge(p1: &Pnt, p2: &Pnt, p3: &Pnt, min: f64) -> bool {
    p1.square_distance(p2) <= min || p1.square_distance(p3) <= min || p2.square_distance(p3) <= min
}

// ---------------------------------------------------------------------------------- the pairs of triangles

/// IntPatch_PolyhedronBVH with a BVH_LinearBuilder: the triangles with a box, sorted along the Morton curve of their
/// centroids, in a tree of boxes with at most five in a leaf.
struct Tree {
    /// (triangle, its box) in the order of the tree
    items: Vec<(i32, [f64; 3], [f64; 3])>,
    nodes: Vec<TreeNode>,
}

struct TreeNode {
    min: [f64; 3],
    max: [f64; 3],
    /// The children of an inner node, or the items from the first to the last of a leaf.
    kids: std::result::Result<[usize; 2], [usize; 2]>,
}

const TOP_DIGIT: i32 = 29;
const LEAF_SIZE: usize = 5;

impl Tree {
    fn new(poly: &Polyhedron) -> Tree {
        let mut items = Vec::new();
        let mut centres = Vec::new();
        for t in 1..=poly.nb_triangles() {
            let Ok(b) = poly.components[t as usize - 1].get() else { continue };
            items.push((t, [b.0, b.1, b.2], [b.3, b.4, b.5]));
            let [p1, p2, p3] = poly.triangle(t).map(|i| poly.point(i));
            centres.push([
                (p1.x() + p2.x() + p3.x()) / 3.0,
                (p1.y() + p2.y() + p3.y()) / 3.0,
                (p1.z() + p2.z() + p3.z()) / 3.0,
            ]);
        }
        let mut tree = Tree { items, nodes: Vec::new() };
        if tree.items.is_empty() {
            return tree;
        }
        let codes = tree.sort(&centres);
        tree.emit(&codes, TOP_DIGIT, 0, codes.len());
        tree.bound(0);
        tree
    }

    /// BVH_RadixSorter::Perform: puts the items in the order of their codes and returns these.
    fn sort(&mut self, centres: &[[f64; 3]]) -> Vec<u32> {
        let (min, max) = bounds(&self.items);
        let scale = [0, 1, 2].map(|k| 1024.0 / (max[k] - min[k]).max(1e-5));
        let mut links: Vec<(u32, usize)> = centres
            .iter()
            .enumerate()
            .map(|(i, c)| {
                let v = [0, 1, 2].map(|k| (((c[k] - min[k]) * scale[k]).floor() as i32).clamp(0, 1023) as u32);
                let code = (0..10).fold(0, |s, b| {
                    s | (v[0] >> b & 1) << (3 * b) | (v[1] >> b & 1) << (3 * b + 1) | (v[2] >> b & 1) << (3 * b + 2)
                });
                (code, i)
            })
            .collect();
        radix(&mut links, TOP_DIGIT);
        self.items = links.iter().map(|l| self.items[l.1]).collect();
        links.into_iter().map(|l| l.0).collect()
    }

    /// BVH_LinearBuilder::emitHierachy
    fn emit(&mut self, codes: &[u32], digit: i32, start: usize, end: usize) -> usize {
        let at = self.nodes.len();
        let node = |kids| TreeNode { min: [0.0; 3], max: [0.0; 3], kids };
        if end - start <= LEAF_SIZE {
            self.nodes.push(node(Err([start, end - 1])));
            return at;
        }
        let middle = if digit < 0 {
            (start + end) / 2
        } else {
            start + codes[start..end].partition_point(|c| c & (1 << digit) == 0)
        };
        if middle == start || middle == end {
            return self.emit(codes, digit - 1, start, end);
        }
        self.nodes.push(node(Ok([0, 0])));
        let left = self.emit(codes, digit - 1, start, middle);
        let right = self.emit(codes, digit - 1, middle, end);
        self.nodes[at].kids = Ok([left, right]);
        at
    }

    /// BVH::UpdateBounds
    fn bound(&mut self, at: usize) -> ([f64; 3], [f64; 3]) {
        let b = match self.nodes[at].kids {
            Ok([l, r]) => {
                let (l, r) = (self.bound(l), self.bound(r));
                bounds(&[(0, l.0, l.1), (0, r.0, r.1)])
            }
            Err([first, last]) => bounds(&self.items[first..=last]),
        };
        (self.nodes[at].min, self.nodes[at].max) = b;
        b
    }
}

fn bounds(items: &[(i32, [f64; 3], [f64; 3])]) -> ([f64; 3], [f64; 3]) {
    items.iter().fold(([f64::MAX; 3], [-f64::MAX; 3]), |(a, b), (_, c, d)| {
        ([0, 1, 2].map(|k| a[k].min(c[k])), [0, 1, 2].map(|k| b[k].max(d[k])))
    })
}

/// BVH::RadixSorter: by the bits from `digit` down, in the way of std::partition.
fn radix(links: &mut [(u32, usize)], digit: i32) {
    if links.is_empty() || digit < 0 {
        return;
    }
    let low = |l: &(u32, usize)| l.0 & (1 << digit) == 0;
    let (mut first, mut last) = (0, links.len());
    loop {
        while first != last && low(&links[first]) {
            first += 1;
        }
        if first == last {
            break;
        }
        last -= 1;
        while first != last && !low(&links[last]) {
            last -= 1;
        }
        if first == last {
            break;
        }
        links.swap(first, last);
        first += 1;
    }
    let (a, b) = links.split_at_mut(first);
    radix(a, digit - 1);
    radix(b, digit - 1);
}

/// IntPatch_BVHTraversal::Perform: the triangles whose boxes meet, in OCCT's order. Of one polyhedron with itself every
/// pair comes once.
fn pairs(p1: &Polyhedron, p2: &Polyhedron, of_itself: bool) -> Vec<(i32, i32)> {
    let (t1, t2) = (Tree::new(p1), Tree::new(p2));
    let mut found = Vec::new();
    if t1.nodes.is_empty() || t2.nodes.is_empty() {
        return found;
    }
    let apart = |a: usize, b: usize| {
        let (a, b) = (&t1.nodes[a], &t2.nodes[b]);
        (0..3).any(|k| a.min[k] > b.max[k] || a.max[k] < b.min[k])
    };
    let mut todo = vec![(0, 0)];
    while let Some((a, b)) = todo.pop() {
        let kids: Vec<(usize, usize)> = match (t1.nodes[a].kids, t2.nodes[b].kids) {
            (Err([a0, a1]), Err([b0, b1])) => {
                if !apart(a, b) {
                    for (i, j) in (a0..=a1).flat_map(|i| (b0..=b1).map(move |j| (i, j))) {
                        let (i, j) = (t1.items[i].0, t2.items[j].0);
                        if !of_itself || i < j {
                            found.push((i, j));
                        }
                    }
                }
                continue;
            }
            (Ok([l, r]), Ok([m, n])) => vec![(l, m), (l, n), (r, m), (r, n)],
            (Ok([l, r]), Err(_)) => vec![(l, b), (r, b)],
            (Err(_), Ok([m, n])) => vec![(a, m), (a, n)],
        };
        // BVH_PairTraverse::Select with equal metrics: the last one kept is next, then the others in their order.
        let mut kept: Vec<(usize, usize)> = kids.into_iter().filter(|k| !apart(k.0, k.1)).collect();
        let next = kept.pop();
        todo.extend(kept.into_iter().rev().chain(next));
    }
    found
}

// ---------------------------------------------------------------------------------- the interference

/// Intf_PIType
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum PIType {
    External,
    Face,
    Edge,
    Vertex,
}

/// Where a section point lies on one polyhedron: in a face (its triangle), on an edge (its two points and the
/// parameter from the first) or in a vertex.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Place {
    pub kind: PIType,
    pub a: i32,
    pub b: i32,
    pub param: f64,
}

impl Place {
    fn vertex(i: i32) -> Place {
        Place { kind: PIType::Vertex, a: i, b: 0, param: 0.0 }
    }
    fn face(t: i32) -> Place {
        Place { kind: PIType::Face, a: t, b: 0, param: 0.0 }
    }
    fn edge(i: i32, j: i32, param: f64) -> Place {
        Place { kind: PIType::Edge, a: i.min(j), b: i.max(j), param }
    }
}

/// Intf_SectionPoint
#[derive(Clone, Copy, Debug)]
pub struct SectionPoint {
    pub pnt: Pnt,
    pub first: Place,
    pub second: Place,
}

impl SectionPoint {
    /// IsEqual: on the same sub-shapes, whatever the parameters.
    fn is_equal(&self, o: &SectionPoint) -> bool {
        let same = |p: &Place, q: &Place| p.kind == q.kind && p.a == q.a && p.b == q.b;
        same(&self.first, &o.first) && same(&self.second, &o.second)
    }
}

/// Intf_SectionLine::IsEnd: 1 for the first point, the number of points for the last, 0 for none.
fn is_end(line: &[SectionPoint], p: &SectionPoint) -> usize {
    match (line.first(), line.last()) {
        (Some(f), _) if f.is_equal(p) => 1,
        (_, Some(l)) if l.is_equal(p) => line.len(),
        _ => 0,
    }
}

/// IntPatch_InterferencePolyhedron
pub struct Interference {
    self_intf: bool,
    tolerance: f64,
    pub lines: Vec<Vec<SectionPoint>>,
    pub zones: Vec<Vec<SectionPoint>>,
}

const FLOAT_GAP: f64 = 1e-13;
const NEXT: [usize; 5] = [0, 1, 2, 0, 1];

/// Intf::PlaneEquation
fn plane_equation(p: [&XYZ; 3]) -> (XYZ, f64) {
    let (v1, v2, v3) = (*p[1] - *p[0], *p[2] - *p[1], *p[0] - *p[2]);
    let n = v1.crossed(v2) + v2.crossed(v3) + v3.crossed(v1);
    let len = n.modulus();
    if len < occt_gp::gp::resolution() {
        (n, 0.0)
    } else {
        let n = n.divided(len);
        (n, n.dot(*p[0]))
    }
}

/// Intf::Contain
fn contain(t: [&XYZ; 3], p: &XYZ) -> bool {
    let v1 = (*t[1] - *t[0]).crossed(*p - *t[0]);
    let v2 = (*t[2] - *t[1]).crossed(*p - *t[1]);
    let v3 = (*t[0] - *t[2]).crossed(*p - *t[2]);
    v1.dot(v2) >= 0. && v2.dot(v3) >= 0. && v3.dot(v1) >= 0.
}

/// Two triangles, with what CoupleCharacteristics works out about them.
struct Couple {
    /// Their numbers, the numbers of their points, these points and the edges from each to the next.
    tri: [i32; 2],
    oi: [i32; 3],
    ti: [i32; 3],
    op: [XYZ; 3],
    tp: [XYZ; 3],
    voo: [XYZ; 3],
    vtt: [XYZ; 3],
    /// Distances of a point of the first to a point and to an edge of the second, and of an edge of the first to a
    /// point of the second.
    dp_op_t: [[f64; 3]; 3],
    dp_oe_t: [[f64; 3]; 3],
    de_op_t: [[f64; 3]; 3],
}

impl Couple {
    fn new(p1: &Polyhedron, t1: i32, p2: &Polyhedron, t2: i32) -> Couple {
        let (oi, ti) = (p1.triangle(t1), p2.triangle(t2));
        let (op, tp) = (oi.map(|i| p1.point(i).xyz()), ti.map(|i| p2.point(i).xyz()));
        let voo = [0, 1, 2].map(|i| op[NEXT[i + 1]] - op[i]);
        let vtt = [0, 1, 2].map(|i| tp[NEXT[i + 1]] - tp[i]);
        let normal = |v: &[XYZ; 3]| v[0].crossed(v[1]) + v[1].crossed(v[2]) + v[2].crossed(v[0]);
        let (mut vvec, vnor_t) = (normal(&voo), normal(&vtt));
        if vnor_t.modulus() > vvec.modulus() {
            vvec = vnor_t;
        }
        let mut c = Couple {
            tri: [t1, t2],
            oi,
            ti,
            op,
            tp,
            voo,
            vtt,
            dp_op_t: [[0.0; 3]; 3],
            dp_oe_t: [[0.0; 3]; 3],
            de_op_t: [[0.0; 3]; 3],
        };
        for i in 0..3 {
            for j in 0..3 {
                let vto = op[i] - tp[j];
                let d = vto.modulus();
                let to_edge = |e: &XYZ, sign: f64| {
                    let len = e.modulus();
                    if len <= 1e-16 {
                        return d;
                    }
                    let vv = vto.crossed(*e);
                    vv.modulus() / if vvec.dot(vv) > 0.0 { sign * len } else { -(sign * len) }
                };
                c.dp_op_t[i][j] = d;
                c.dp_oe_t[i][j] = to_edge(&vtt[j], 1.0);
                c.de_op_t[i][j] = to_edge(&voo[i], -1.0);
            }
        }
        c
    }
    fn edge_o(&self, i: usize, param: f64) -> Place {
        Place::edge(self.oi[i], self.oi[NEXT[i + 1]], param)
    }
    fn edge_t(&self, i: usize, param: f64) -> Place {
        Place::edge(self.ti[i], self.ti[NEXT[i + 1]], param)
    }
    /// A parameter along edge i, from the end with the smaller number.
    fn turned_o(&self, i: usize, param: f64) -> f64 {
        if self.oi[i] > self.oi[NEXT[i + 1]] { 1. - param } else { param }
    }
    fn turned_t(&self, i: usize, param: f64) -> f64 {
        if self.ti[i] > self.ti[NEXT[i + 1]] { 1. - param } else { param }
    }
}

impl Interference {
    /// IntPatch_InterferencePolyhedron(FirstPol, SeconPol)
    pub fn of_two(p1: &Polyhedron, p2: &Polyhedron) -> Interference {
        let tolerance = p1.deflection + p2.deflection;
        let mut me = Interference { self_intf: false, tolerance, lines: Vec::new(), zones: Vec::new() };
        if !p1.bnd.is_out(&p2.bnd) {
            me.perform(p1, p2);
        }
        me
    }

    /// IntPatch_InterferencePolyhedron(Objet): the polyhedron with itself.
    pub fn of_itself(p: &Polyhedron) -> Interference {
        let mut me = Interference { self_intf: true, tolerance: p.deflection * 2.0, lines: Vec::new(), zones: Vec::new() };
        me.perform(p, p);
        me
    }

    fn perform(&mut self, p1: &Polyhedron, p2: &Polyhedron) {
        if self.tolerance == 0. {
            self.tolerance = epsilon(1000.);
        }
        for (t1, t2) in pairs(p1, p2, self.self_intf) {
            self.intersect(p1, t1, p2, t2);
        }
    }

    /// Intersect: two triangles.
    fn intersect(&mut self, p1: &Polyhedron, tri1: i32, p2: &Polyhedron, tri2: i32) {
        // Triangles of one polyhedron that have a point in common always meet there.
        if self.self_intf && p1.triangle(tri1).iter().any(|i| p2.triangle(tri2).contains(i)) {
            return;
        }
        let c = Couple::new(p1, tri1, p2, tri2);
        let (o_nor, odp) = plane_equation([&c.op[0], &c.op[1], &c.op[2]]);
        let (t_nor, tdp) = plane_equation([&c.tp[0], &c.tp[1], &c.tp[2]]);
        // Distances of the points of each to the plane of the other.
        let df_op_t = c.tp.map(|p| o_nor.dot(p) - odp);
        let dp_of_t = c.op.map(|p| t_nor.dot(p) - tdp);
        let near = |d: &[f64; 3]| d.iter().all(|x| x.abs() <= self.tolerance);
        let both_sides = |d: &[f64; 3]| (d[0] + d[1] + d[2]).abs() != d[0].abs() + d[1].abs() + d[2].abs();
        if near(&df_op_t) && near(&dp_of_t) && both_sides(&df_op_t) && both_sides(&dp_of_t) {
            if let Some(zone) = self.tangent_zone(&c) {
                self.insert_zone(zone);
            }
            return;
        }
        let mut found: Vec<SectionPoint> = Vec::new();
        let (mut nb_o, mut nb_t) = (0, 0);
        // -1: not met yet; an edge is out of question once one of its ends or itself was met.
        let (mut par_o, mut par_t) = ([-1.0f64; 3], [-1.0f64; 3]);
        let (mut ed_o, mut ed_t) = ([true; 3], [true; 3]);
        let mut add = |p: XYZ, first: Place, second: Place, on_o: bool, on_t: bool| {
            found.push(SectionPoint { pnt: Pnt(p), first, second });
            nb_o += i32::from(on_o);
            nb_t += i32::from(on_t);
        };
        // vertex, vertex
        for i in 0..3 {
            for j in 0..3 {
                if c.dp_op_t[i][j] <= FLOAT_GAP {
                    add(c.op[i], Place::vertex(c.oi[i]), Place::vertex(c.ti[j]), true, true);
                    par_o[i] = 0.0;
                    par_t[j] = 0.0;
                    (ed_o[NEXT[i + 2]], ed_o[i], ed_t[NEXT[j + 2]], ed_t[j]) = (false, false, false, false);
                }
            }
        }
        // vertex, edge
        for i in 0..3 {
            if par_o[i] != -1. {
                continue;
            }
            for j in 0..3 {
                let n = NEXT[j + 1];
                let reach = c.dp_op_t[i][j] + c.dp_op_t[i][n];
                if ed_t[j] && c.dp_oe_t[i][j].abs() <= FLOAT_GAP && reach < c.vtt[j].modulus() {
                    par_t[j] = c.turned_t(j, c.dp_op_t[i][j] / reach);
                    add(c.op[i], Place::vertex(c.oi[i]), c.edge_t(j, par_t[j]), true, true);
                    par_o[i] = 0.;
                    (ed_o[NEXT[i + 2]], ed_o[i], ed_t[j]) = (false, false, false);
                }
            }
        }
        // edge, vertex
        for j in 0..3 {
            if par_t[j] != -1. {
                continue;
            }
            for i in 0..3 {
                let n = NEXT[i + 1];
                let reach = c.dp_op_t[i][j] + c.dp_op_t[n][j];
                if ed_o[i] && c.de_op_t[i][j].abs() <= FLOAT_GAP && reach < c.voo[i].modulus() {
                    par_o[i] = c.turned_o(i, c.dp_op_t[i][j] / reach);
                    add(c.tp[j], c.edge_o(i, par_o[i]), Place::vertex(c.ti[j]), true, true);
                    par_t[j] = 0.;
                    (ed_o[i], ed_t[NEXT[j + 2]], ed_t[j]) = (false, false, false);
                }
            }
        }
        // face, vertex
        for j in 0..3 {
            if par_t[j] != 0. && df_op_t[j].abs() <= FLOAT_GAP {
                add(c.tp[j], Place::face(tri1), Place::vertex(c.ti[j]), false, true);
                par_t[j] = 0.;
                (ed_t[NEXT[j + 2]], ed_t[j]) = (false, false);
            }
        }
        // vertex, face
        for i in 0..3 {
            if par_o[i] != 0. && dp_of_t[i].abs() <= FLOAT_GAP {
                add(c.op[i], Place::vertex(c.oi[i]), Place::face(tri2), true, false);
                par_o[i] = 0.;
                (ed_o[NEXT[i + 2]], ed_o[i]) = (false, false);
            }
        }
        // Where an edge goes through the plane of the other triangle, from its first point; none at its ends.
        let through = |d: &[f64; 3], i: usize| -> Option<f64> {
            let n = NEXT[i + 1];
            let lg = d[i] / (d[i] - d[n]);
            (d[i] * d[n] < 0. && lg > 0. && lg < 1.).then_some(lg)
        };
        // edge, edge
        for i in 0..3 {
            let inext = NEXT[i + 1];
            if !ed_o[i] || through(&dp_of_t, i).is_none() {
                continue;
            }
            for j in 0..3 {
                let jnext = NEXT[j + 1];
                if !ed_t[j] || through(&df_op_t, j).is_none() {
                    continue;
                }
                // Each parameter from the end with the smaller number.
                let along = |turned: bool, da: f64, db: f64, a: XYZ, b: XYZ, v: XYZ| -> Option<(f64, XYZ)> {
                    let (d0, d1, from, v) = if turned { (db, da, b, v.reversed()) } else { (da, db, a, v) };
                    let div = d0 - d1;
                    (!(-FLOAT_GAP..=FLOAT_GAP).contains(&div)).then(|| (d0 / div, from + v * (d0 / div)))
                };
                let o = along(c.oi[i] > c.oi[inext], c.dp_oe_t[i][j], c.dp_oe_t[inext][j], c.op[i], c.op[inext], c.voo[i]);
                let t = along(c.ti[j] > c.ti[jnext], c.de_op_t[i][j], c.de_op_t[i][jnext], c.tp[j], c.tp[jnext], c.vtt[j]);
                if let Some((p, _)) = o {
                    par_o[i] = p;
                }
                if let Some((p, _)) = t {
                    par_t[j] = p;
                }
                if let (Some((po, pi_o)), Some((pt, pi_t))) = (o, t) {
                    if (pi_t - pi_o).modulus() <= FLOAT_GAP {
                        add(pi_o, c.edge_o(i, po), c.edge_t(j, pt), true, true);
                        (ed_o[i], ed_t[j]) = (false, false);
                    }
                }
            }
        }
        // edge, face
        for i in 0..3 {
            if let (true, Some(lg)) = (ed_o[i], through(&dp_of_t, i)) {
                par_o[i] = c.turned_o(i, lg);
                add(c.op[i] + c.voo[i] * lg, c.edge_o(i, par_o[i]), Place::face(tri2), true, false);
            }
        }
        // face, edge
        for j in 0..3 {
            if let (true, Some(lg)) = (ed_t[j], through(&df_op_t, j)) {
                par_t[j] = c.turned_t(j, lg);
                add(c.tp[j] + c.vtt[j] * lg, Place::face(tri1), c.edge_t(j, par_t[j]), false, true);
            }
        }
        if nb_o != 2 || nb_t != 2 {
            return;
        }
        // An edge in the plane of the other triangle: its other triangle gives the same line. (OCCT then still takes
        // the first two points found when they are near each other.)
        let edge_in_plane = |par: &[f64; 3]| -> Option<(usize, usize)> {
            match par.map(|p| p == 0.) {
                [true, true, _] => Some((0, 1)),
                [true, _, true] => Some((0, 2)),
                [false, true, true] => Some((1, 2)),
                _ => None,
            }
        };
        if edge_in_plane(&par_o).is_some_and(|(a, b)| p1.tri_connex(tri1, c.oi[a], c.oi[b]) > tri1)
            || edge_in_plane(&par_t).is_some_and(|(a, b)| p2.tri_connex(tri2, c.ti[a], c.ti[b]) > tri2)
        {
            if found[0].pnt.distance(&found[1].pnt) < self.tolerance {
                self.insert_segment(found[0], found[1]);
            }
            return;
        }
        // The points in their order along the line of the two planes.
        let dir = o_nor.crossed(t_nor);
        let mut order: Vec<(f64, usize)> = Vec::with_capacity(found.len());
        for (i, p) in found.iter().enumerate() {
            let d = dir.dot(p.pnt.xyz());
            let at = order.iter().rposition(|o| !(o.0 > d)).map_or(0, |k| k + 1);
            order.insert(at, (d, i));
        }
        let at = |k: usize| &found[order[k].1];
        let (first, second) = (at(0), at(1));
        let on_faces = |f: fn(&SectionPoint) -> &Place| (f(first).kind == PIType::Face, f(second).kind == PIType::Face);
        let one: fn(&SectionPoint) -> &Place = |p| &p.first;
        let two: fn(&SectionPoint) -> &Place = |p| &p.second;
        let ends = |f, g| match (on_faces(f), on_faces(g)) {
            // Both on the edges of one triangle: they do not overlap, but may nearly touch.
            ((true, true), _) => (first.pnt.distance(&second.pnt) < self.tolerance).then_some((*first, *second)),
            // One point only.
            ((true, false), (_, false)) => None,
            _ => (found.len() >= 3).then(|| (*second, *at(2))),
        };
        let segment = if first.first.kind == PIType::Face {
            ends(one, two)
        } else if first.second.kind == PIType::Face {
            ends(two, one)
        } else {
            Some((*first, *second))
        };
        if let Some((a, b)) = segment {
            self.insert_segment(a, b);
        }
    }

    /// TangentZoneValue: the points of each triangle in the other, when there are three and more.
    fn tangent_zone(&self, c: &Couple) -> Option<Vec<SectionPoint>> {
        let tol = self.tolerance;
        let mut zone = Vec::new();
        let mut on_t = [PIType::External; 3];
        for i in 0..3 {
            let mut inside = false;
            for j in 0..3 {
                let reach = c.dp_op_t[i][j] + c.dp_op_t[i][NEXT[j + 1]];
                let place = if c.dp_op_t[i][j] <= tol {
                    on_t[j] = PIType::Vertex;
                    Place::vertex(c.ti[j])
                } else if c.dp_oe_t[i][j].abs() <= tol && reach < c.vtt[j].modulus() {
                    c.edge_t(j, c.turned_t(j, c.dp_op_t[i][j] / reach))
                } else {
                    continue;
                };
                zone.push(SectionPoint { pnt: Pnt(c.op[i]), first: Place::vertex(c.oi[i]), second: place });
                inside = true;
                break;
            }
            if !inside && contain([&c.tp[0], &c.tp[1], &c.tp[2]], &c.op[i]) {
                let (first, second) = (Place::vertex(c.oi[i]), Place::face(c.tri[1]));
                zone.push(SectionPoint { pnt: Pnt(c.op[i]), first, second });
            }
        }
        if zone.len() >= 3 {
            return Some(zone);
        }
        for j in 0..3 {
            if on_t[j] != PIType::External {
                continue;
            }
            let on_edge = (0..3).find_map(|i| {
                let reach = c.dp_op_t[i][j] + c.dp_op_t[NEXT[i + 1]][j];
                (c.de_op_t[i][j].abs() <= tol && reach < c.voo[i].modulus())
                    .then(|| c.edge_o(i, c.turned_o(i, c.dp_op_t[i][j] / reach)))
            });
            let place = on_edge.or_else(|| {
                contain([&c.op[0], &c.op[1], &c.op[2]], &c.tp[j]).then(|| Place::face(c.tri[0]))
            });
            if let Some(first) = place {
                zone.push(SectionPoint { pnt: Pnt(c.tp[j]), first, second: Place::vertex(c.ti[j]) });
                on_t[j] = PIType::Face;
            }
        }
        let mut nb = zone.len();
        if on_t.contains(&PIType::External) {
            // The crossings of the edges count too, but Intf_TangentZone::Insert takes none of them into the zone.
            'edges: for i in 0..3 {
                for j in 0..3 {
                    if c.dp_oe_t[i][j] * c.dp_oe_t[NEXT[i + 1]][j] < 0. && c.de_op_t[i][j] * c.de_op_t[i][NEXT[j + 1]] < 0. {
                        if nb >= 5 {
                            break 'edges;
                        }
                        nb += 1;
                    }
                }
            }
        }
        (nb >= 3).then_some(zone)
    }

    /// Intf_Interference::Insert(TangentZone), and its Append when it fits no other zone.
    fn insert_zone(&mut self, mut new: Vec<SectionPoint>) {
        // Every zone it is joined to is taken out of the list and put in again, so this ends.
        while let Some(joined) = self.join_zone(&new) {
            new = joined;
        }
        self.zones.push(new);
    }

    /// The zone that has an edge or a point in common with the new one, taken from the list, with the points of the new
    /// one put in; none when there is no such zone.
    fn join_zone(&mut self, new: &[SectionPoint]) -> Option<Vec<SectionPoint>> {
        let n = new.len();
        // (zone, place of the new points, first and last point of the new zone that is there already, same direction)
        let mut common: Option<(usize, usize, usize)> = None;
        let mut edge: Option<(usize, usize, usize, usize, bool)> = None;
        'zones: for (z, zone) in self.zones.iter().enumerate() {
            let m = zone.len();
            for k in 0..m {
                let (before, after) = ((k + m - 1) % m, (k + 1) % m);
                for l in 0..n {
                    let l2 = (l + 1) % n;
                    if !zone[k].is_equal(&new[l]) {
                        continue;
                    }
                    if zone[before].is_equal(&new[l2]) {
                        edge = Some((z, k, l, l2, false));
                        break;
                    } else if zone[after].is_equal(&new[l2]) {
                        edge = Some((z, after, l, l2, true));
                        break;
                    }
                    common = Some((z, k, l));
                }
                if edge.is_some() {
                    break 'zones;
                }
            }
        }
        if let Some((z, mut at, l, l2, same)) = edge {
            let mut zone = self.zones.remove(z);
            let mut k = (l2 + 1) % n;
            while k != l {
                zone.insert(at, new[k]);
                if !same {
                    at += 1;
                }
                k = (k + 1) % n;
            }
            return Some(zone);
        }
        let (z, at, l) = common?;
        let mut zone = self.zones.remove(z);
        // Round the new zone once, and its first point again.
        for k in 0..=n {
            zone.insert(at + k, new[(l + k) % n]);
        }
        Some(zone)
    }

    /// Intf_Interference::Insert(pdeb, pfin): a segment goes to the line that ends in one of its points, and joins two
    /// lines when both of its points are ends.
    fn insert_segment(&mut self, from: SectionPoint, to: SectionPoint) {
        let hit = self.lines.iter().enumerate().find_map(|(i, line)| {
            let (nd, nf) = (is_end(line, &from), is_end(line, &to));
            match (nd, nf) {
                (0, 0) => None,
                (0, _) => Some((i, nf == 1, from)),
                _ => Some((i, nd == 1, to)),
            }
        });
        let Some((at, begin, end)) = hit else {
            self.lines.push(vec![from, to]);
            return;
        };
        let other = self.lines.iter().enumerate().filter(|(i, _)| *i != at).find_map(|(i, line)| {
            let n = is_end(line, &end);
            (n > 0).then_some((i, n == 1))
        });
        match other {
            Some((other, in_front)) => {
                let mut line = std::mem::take(&mut self.lines[at]);
                if begin == in_front {
                    line.reverse();
                }
                if in_front {
                    self.lines[other].splice(0..0, line);
                } else {
                    self.lines[other].extend(line);
                }
                self.lines.remove(at);
            }
            None if begin => self.lines[at].insert(0, end),
            None => self.lines[at].push(end),
        }
    }
}
