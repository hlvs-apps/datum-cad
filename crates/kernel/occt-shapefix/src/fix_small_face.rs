// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_FixSmallFace: takes out faces that are no more than a spot or a strip, and cuts faces where a vertex lies
//! on another edge.

use std::sync::Arc;

use occt_approx2::geomlib;
use occt_geom::Line;
use occt_gp::elclib::parameter_lin;
use occt_gp::{Dir, Lin};
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{CheckSmallFace, ShapeAnalysisCurve};
use occt_topo::Compound;

use crate::edge::ShapeFixEdge;
use crate::face::ShapeFixFace;
use crate::root::ShapeFixRoot;
use crate::wire::ShapeFixWire;
use crate::Result;

pub struct ShapeFixFixSmallFace {
    pub root: ShapeFixRoot,
    shape: Shape,
    status: i32,
    analyzer: CheckSmallFace,
}

impl Default for ShapeFixFixSmallFace {
    fn default() -> Self {
        let mut root = ShapeFixRoot::new();
        root.set_precision(CONFUSION);
        ShapeFixFixSmallFace { root, shape: Shape::default(), status: encode_status(Status::Ok), analyzer: CheckSmallFace::new() }
    }
}

fn has_faces(s: &Shape) -> bool {
    s.shape_type() <= ShapeEnum::Face
}
/// The replacement with the orientation of what it stands for: forward, or reversed for everything else.
fn like(new: &Shape, old: &Shape) -> Shape {
    new.oriented(if old.orientation() == Orientation::Forward { Orientation::Forward } else { Orientation::Reversed })
}
fn middle(a: &Pnt, b: &Pnt) -> Pnt {
    Pnt::from_xyz(a.xyz().added(b.xyz()).divided(2.))
}

impl ShapeFixFixSmallFace {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn init(&mut self, s: &Shape) {
        self.shape = s.clone();
        self.context().apply(s);
    }

    fn context(&mut self) -> HReShape {
        match self.root.context() {
            Some(c) => c.clone(),
            None => {
                let c = HReShape::new();
                self.root.set_context(Some(c.clone()));
                c
            }
        }
    }

    pub fn shape(&self) -> Shape {
        self.shape.clone()
    }
    pub fn status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }

    pub fn perform(&mut self) -> Result<()> {
        self.fix_spot_face()?;
        self.fix_strip_face(false)?;
        Ok(())
    }

    /// FixSpotFace: faces that are a spot become a vertex.
    pub fn fix_spot_face(&mut self) -> Result<Shape> {
        if self.shape.is_null() || !has_faces(&self.shape) {
            return Ok(self.shape.clone());
        }
        let ctx = self.context();
        let prec = self.root.precision();
        let mut done = false;
        for x in Explorer::find(&self.shape, ShapeEnum::Face) {
            let f = as_f(&ctx.apply(&x));
            if !f.is_null() && self.analyzer.check_spot_face(&f, prec)? {
                let f = replace_vertices_in_case_of_spot(&ctx, &f)?;
                for e in Explorer::find(&f, ShapeEnum::Edge) {
                    ctx.remove(&e);
                }
                ctx.remove(&f);
                self.root.warn(&f, "FixAdvFace.FixSpotFace.MSG0");
                self.status = encode_status(Status::Done1);
                done = true;
            }
        }
        self.shape = ctx.apply(&self.shape);
        if done && !self.shape.is_null() {
            self.shape = self.fix_shape()?;
        }
        Ok(self.shape.clone())
    }

    /// FixStripFace: faces that are a strip become an edge.
    pub fn fix_strip_face(&mut self, was_done: bool) -> Result<Shape> {
        if self.shape.is_null() || !has_faces(&self.shape) {
            return Ok(self.shape.clone());
        }
        let ctx = self.context();
        let prec = self.root.precision();
        let mut done = was_done;
        for x in Explorer::find(&self.shape, ShapeEnum::Face) {
            let f = as_f(&ctx.apply(&x));
            if f.is_null() {
                continue;
            }
            if let Some((e1, e2)) = self.analyzer.check_strip_face(&f, prec)? {
                if self.replace_in_case_of_strip(&ctx, &f, &e1, &e2, prec)? {
                    ctx.remove(&f);
                    self.root.warn(&f, "FixAdvFace.FixStripFace.MSG0");
                }
                self.status = encode_status(Status::Done2);
                done = true;
            }
        }
        self.shape = ctx.apply(&self.shape);
        if self.shape.is_null() {
            return Ok(Shape::default());
        }
        for sh in Explorer::find(&self.shape, ShapeEnum::Shell) {
            if first_of(&sh, ShapeEnum::Face).is_none() {
                ctx.remove(&sh);
            }
        }
        self.shape = ctx.apply(&self.shape);
        if done && !self.shape.is_null() {
            self.shape = self.fix_shape()?;
        }
        Ok(self.shape.clone())
    }

    /// ReplaceInCaseOfStrip: puts one edge for the two long ones and takes the short ones out.
    fn replace_in_case_of_strip(&self, ctx: &HReShape, f: &Face, e1: &Edge, e2: &Edge, tol: f64) -> Result<bool> {
        let (mut f1, mut f2) = (Face::default(), Face::default());
        for x in Explorer::find(&self.shape, ShapeEnum::Face) {
            let temp = as_f(&ctx.apply(&x));
            if temp.is_null() || temp.is_same(&f) {
                continue;
            }
            for e in Explorer::find(&temp, ShapeEnum::Edge) {
                if e.is_same(e1) {
                    f1 = temp.clone();
                }
                if e.is_same(e2) {
                    f2 = temp.clone();
                }
                if !f1.is_null() {
                    break;
                }
            }
        }
        if f1.is_null() && f2.is_null() {
            return Ok(true);
        }
        let (mut e1tmp, mut e2tmp) = (e1, e2);
        if f1.is_null() {
            (e1tmp, e2tmp) = (e2, e1);
            f1 = f2;
        }
        let Some(shared) = compute_shared_edge(ctx, e1tmp, e2tmp, &f1, tol)? else { return Ok(false) };
        let reversed = shared.oriented(Orientation::Reversed);
        let turned = e1.orientation() == Orientation::Reversed;
        let same_side = f.orientation() == f1.orientation();
        ctx.replace(e1tmp, if turned { &reversed } else { &shared });
        ctx.replace(e2tmp, if turned == same_side { &shared } else { &reversed });
        for e in Explorer::find(&f, ShapeEnum::Edge) {
            if !e.is_same(e1tmp) && !e.is_same(e2tmp) {
                ctx.remove(&e);
            }
        }
        Ok(true)
    }

    /// FixSplitFace: cuts faces at vertices that lie on other edges of the face.
    pub fn fix_split_face(&mut self) -> Result<Shape> {
        if self.shape.is_null() {
            return Ok(Shape::default());
        }
        let ctx = self.context();
        let mut done = false;
        if has_faces(&self.shape) {
            for x in Explorer::find(&self.shape, ShapeEnum::Face) {
                let comp = Builder.make_compound();
                let f = as_f(&ctx.apply(&x));
                if self.split_one_face(&f, &comp)? {
                    done = true;
                    ctx.replace(&f, &comp);
                }
            }
        }
        if done {
            self.status = encode_status(Status::Done3);
        }
        self.shape = ctx.apply(&self.shape);
        Ok(self.shape.clone())
    }

    /// SplitOneFace: cuts a face by a line from the vertex to the edge it lies on; the pieces go to the compound.
    pub fn split_one_face(&mut self, f: &Face, splitted: &Compound) -> Result<bool> {
        self.split_face_at(f, splitted, 0)
    }

    /// SplitOneFace, with the number of cuts that led to the face. OCCT has no limit and dies when its stack is full.
    fn split_face_at(&mut self, f: &Face, splitted: &Compound, depth: usize) -> Result<bool> {
        const MOST_CUTS: usize = 100;
        if depth > MOST_CUTS {
            return Err(crate::Error::NotDone("ShapeFix_FixSmallFace: a face is cut without end"));
        }
        let b = Builder;
        let ctx = self.context();
        let f = as_f(&ctx.apply(f));
        let found = self.analyzer.check_splitting_vertices(&f)?;
        let Some(v) = found.vertices.first().map(as_v) else { return Ok(false) };
        let vp = point_of(&v)?;
        let vt = tol_of(&v)?;
        let mut cut: Option<(Shape, Vertex, Edge, Edge, Pnt)> = None;
        for x in Explorer::find(&f, ShapeEnum::Edge) {
            let e = as_e(&x);
            let (v1, v2) = top_exp::vertices(&e, false);
            let (Some(c), cf, cl) = curve3d(&e) else { continue };
            if v.is_same(&v1) || v.is_same(&v2) {
                continue;
            }
            let (dist, proj, param) = ShapeAnalysisCurve::new().project_range(&c, &vp, vt * 10., cf, cl, true)?;
            if dist == 0. || !(dist <= vt) {
                continue;
            }
            let new_v = b.make_vertex(&proj, CONFUSION);
            let piece = || b.make_edge(Some(c.clone()), CONFUSION);
            let (first, second) = (piece(), piece());
            let (from, to) = if v1.orientation() == Orientation::Forward { (&v1, &v2) } else { (&v2, &v1) };
            b.add(&first, from)?;
            b.add(&first, &new_v.oriented(Orientation::Reversed))?;
            b.add(&second, &new_v.oriented(Orientation::Forward))?;
            b.add(&second, to)?;
            b.range(&first, cf, param, false)?;
            b.range(&second, param, cl, false)?;
            let two = b.make_wire();
            let o = if e.orientation() == Orientation::Forward { Orientation::Forward } else { Orientation::Reversed };
            b.add(&two, &first.oriented(o))?;
            b.add(&two, &second.oriented(o))?;
            ctx.replace(&e, &two);
            cut = Some((x, new_v, first, second, proj));
            break;
        }
        let Some((e, new_v, first, second, proj)) = cut else { return Ok(false) };
        let dir = Dir::from_vec(Vec3::from_points(&vp, &proj))?;
        let lin = Lin::from_pnt_dir(vp, dir);
        let split = b.make_edge(Some(Arc::new(Curve::Line(Line::from_pnt_dir(vp, dir)))), CONFUSION);
        b.add(&split, &v.oriented(Orientation::Forward))?;
        b.add(&split, &new_v.oriented(Orientation::Reversed))?;
        b.range(&split, parameter_lin(&lin, &vp), parameter_lin(&lin, &proj), false)?;
        ShapeFixEdge::new().fix_add_pcurve_face(&split, &f, false, 0.)?;

        let wires: Vec<Shape> = Explorer::find(&f, ShapeEnum::Wire).collect();
        let [wire] = &wires[..] else { return Ok(false) };
        let mut sfw = ShapeFixWire::from_wire_face(&as_w(wire), &f, CONFUSION)?;
        sfw.fix_reorder(false)?;
        let wire = sfw.wire();
        for ce in Explorer::find(&wire, ShapeEnum::Edge).filter(|x| x.is_same(&e)).collect::<Vec<_>>() {
            b.remove(&wire, &ce)?;
            b.add(&wire, &first.oriented(Orientation::Forward))?;
            b.add(&wire, &second.oriented(Orientation::Forward))?;
        }
        sfw.init(&wire, &f, CONFUSION)?;
        sfw.fix_reorder(false)?;
        // The edges go to the two wires by turns, changing at the new edge.
        let (mut w1, mut w2) = (b.make_wire(), b.make_wire());
        for x in Explorer::find(&sfw.wire(), ShapeEnum::Edge) {
            let ce = as_e(&x);
            let end = if ce.orientation() == Orientation::Forward { top_exp::last_vertex(&ce, false) } else { top_exp::first_vertex(&ce, false) };
            b.add(&w1, &ce)?;
            for (at, o) in [(&v, Orientation::Forward), (&new_v, Orientation::Reversed)] {
                if end.is_same(at) {
                    b.add(&w1, &split.oriented(o))?;
                    std::mem::swap(&mut w1, &mut w2);
                }
            }
        }
        let faces: Vec<Face> = [&w1, &w2].iter().map(|_| b.make_face(surface_of(&f), CONFUSION)).collect();
        for (face, w) in faces.iter().zip([&w1, &w2]) {
            b.add(face, w)?;
        }
        for face in &faces {
            if !self.split_face_at(face, splitted, depth + 1)? {
                b.add(splitted, face)?;
            }
        }
        Ok(true)
    }

    /// FixFace: ShapeFix_Face with its defaults.
    pub fn fix_face(&mut self, f: &Face) -> Result<Face> {
        let mut sff = ShapeFixFace::new();
        sff.set_context(Some(self.context()));
        sff.init(f)?;
        sff.perform()?;
        Ok(sff.face().clone())
    }

    /// FixShape: repairs all faces.
    pub fn fix_shape(&mut self) -> Result<Shape> {
        if self.shape.is_null() {
            return Ok(Shape::default());
        }
        let ctx = self.context();
        for x in Explorer::find(&self.shape, ShapeEnum::Face) {
            let f = as_f(&ctx.apply(&x));
            if f.is_null() {
                continue;
            }
            let new_f = self.fix_face(&f)?;
            ctx.replace(&f, &new_f);
        }
        Ok(ctx.apply(&self.shape))
    }
}

/// ReplaceVerticesInCaseOfSpot: one vertex in the middle for all vertices of the face.
fn replace_vertices_in_case_of_spot(ctx: &HReShape, f: &Face) -> Result<Face> {
    let f = as_f(&ctx.apply(f));
    if !TIter::new(&f, false, true).any(|w| w.shape_type() == ShapeEnum::Wire) {
        return Ok(f);
    }
    let vertices: Vec<Vertex> = Explorer::find(&f, ShapeEnum::Vertex).map(|v| as_v(&v)).collect();
    let mut max_tol = 0.;
    let mut position = XYZ::new(0., 0., 0.);
    for v in &vertices {
        let t = tol_of(v)?;
        if max_tol <= t {
            max_tol = t;
        }
        position = position.added(point_of(v)?.xyz());
    }
    if vertices.len() > 1 {
        position = position.divided(vertices.len() as f64);
    }
    let mut max_dev = 0.;
    for v in &vertices {
        let d = position.subtracted(point_of(v)?.xyz()).modulus();
        if d > max_dev {
            max_dev = d;
        }
    }
    max_dev *= 1.00001;
    let shared = Builder.make_vertex_empty();
    Builder.update_vertex(&shared, &Pnt::from_xyz(position), max_dev + max_tol / 2.)?;
    for v in &vertices {
        ctx.replace(v, &like(&shared, v));
    }
    Ok(f)
}

/// ComputeSharedEdgeForStripFace: the edge in the place of the two long ones, on the curve of the first, with vertices
/// halfway between the ends.
fn compute_shared_edge(ctx: &HReShape, e1: &Edge, e2: &Edge, f1: &Face, tol: f64) -> Result<Option<Edge>> {
    let b = Builder;
    let (v1, v2) = top_exp::vertices(e1, false);
    let (v3, v4) = top_exp::vertices(e2, false);
    let near = |a: &Vertex, c: &Vertex| -> Result<bool> {
        let dev = point_of(a)?.distance(&point_of(c)?);
        Ok(dev <= tol_of(a)? || dev <= tol_of(c)? || dev <= tol)
    };
    // Which end of the second edge lies at the first vertex?
    let (at1, at2) = if near(&v1, &v3)? {
        (&v3, &v4)
    } else if near(&v1, &v4)? {
        (&v4, &v3)
    } else {
        return Ok(None);
    };
    let mut first_ver = b.make_vertex_empty();
    let mut second_ver = b.make_vertex_empty();
    if v1.is_same(at1) {
        first_ver = v1.clone();
    } else {
        let (p1, p2) = (point_of(&v1)?, point_of(at1)?);
        b.update_vertex(&first_ver, &middle(&p1, &p2), (p1.distance(&p2) / 2.) * 1.0001)?;
        ctx.replace(&v1, &like(&first_ver, &v1));
        ctx.replace(at1, &like(&first_ver, at1));
    }
    if v1.is_same(&v2) || v3.is_same(&v4) {
        second_ver = first_ver.clone();
    } else if v2.is_same(at2) {
        second_ver = v2.clone();
    } else {
        let (p1, p2) = (point_of(&v2)?, point_of(at2)?);
        b.update_vertex(&second_ver, &middle(&p1, &p2), p1.distance(&p2))?;
    }
    if !v2.is_same(&second_ver) {
        ctx.replace(&v2, &like(&second_ver, &v2));
        ctx.replace(at2, &like(&second_ver, at2));
    }

    let new_edge = b.make_edge_empty();
    let (c, f, l) = curve3d(e1);
    let mut new_pcurve = None;
    if !f1.is_null() {
        if let (Some(c2d), fp, lp) = pcurve(e1, f1) {
            if fp != f && lp != l {
                new_pcurve = geomlib::same_range(CONFUSION, &c2d, fp, lp, f, l)?;
            }
        }
    }
    let (t1, t2) = (tol_of(&first_ver)?, tol_of(&second_ver)?);
    let maxdev = if t1 <= t2 { t2 } else { t1 };
    b.update_vertex_tol(&first_ver, maxdev)?;
    b.update_vertex_tol(&second_ver, maxdev)?;
    b.same_parameter(&new_edge, false)?;
    b.update_edge_curve(&new_edge, c, &Location::default(), maxdev)?;
    b.range(&new_edge, f, l, false)?;
    if new_pcurve.is_some() {
        b.update_edge_pcurve_face(&new_edge, new_pcurve, f1, maxdev)?;
    }
    b.add(&new_edge, &first_ver.oriented(Orientation::Forward))?;
    b.add(&new_edge, &second_ver.oriented(Orientation::Reversed))?;
    Ok(Some(new_edge))
}
