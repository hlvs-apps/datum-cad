// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeConstruct_MakeTriangulation: planar faces that fill a closed polygon which need not be planar.

use std::sync::Arc;

use occt_brepbuilder::{MakeEdge, MakePolygon};
use occt_geom::Plane;
use occt_gp::{Dir, Pln};

use crate::prelude::*;
use crate::shape_analysis::{ShapeAnalysisCurve, ShapeAnalysisEdge, ShapeAnalysisWire};
use crate::{Error, Result};

/// How often what is left of the polygon is cut again. OCCT recurses without a limit.
const MAX_TURNS: usize = 1000;

/// Whether the points lie in one plane and their polygon does not cross itself.
fn is_right_contour(pts: &[Pnt], prec: f64) -> Result<bool> {
    if pts.len() < 4 {
        return Ok(true);
    }
    let mut norm = XYZ::new(0., 0., 0.);
    if !ShapeAnalysisCurve::is_planar_points(pts, &mut norm, prec) {
        return Ok(false);
    }
    let mut polygon = MakePolygon::new();
    for p in pts {
        polygon.add_point(p)?;
    }
    polygon.close()?;
    if !polygon.is_done() {
        return Ok(false);
    }
    let mut center = XYZ::new(0., 0., 0.);
    for p in pts {
        center += p.xyz();
    }
    let center = center.divided(pts.len() as f64);
    let plane = Pln::from_pnt_dir(Pnt::from_xyz(center), Dir::from_xyz(norm)?);
    let b = Builder;
    let face = b.make_face(Some(Arc::new(Surface::Plane(Plane::from_pln(&plane)))), CONFUSION);
    let wire = polygon.wire()?.clone();
    b.add(&face, &wire)?;
    let mut saw = ShapeAnalysisWire::from_wire_face(&wire, &face, prec)?;
    Ok(!saw.check_self_intersection()?)
}

/// The mean direction of the triangles from the centre; not a number when they cancel out, as in OCCT's release build.
fn mean_normal(pts: &[Pnt]) -> Vec3 {
    let len = pts.len();
    if len < 3 {
        return Vec3::new(0., 0., 0.);
    }
    let mut center = XYZ::new(0., 0., 0.);
    for p in pts {
        center += p.xyz();
    }
    let center = center.divided(len as f64);
    let mut norm = XYZ::new(0., 0., 0.);
    for (i, p) in pts.iter().enumerate() {
        let v1 = p.xyz().subtracted(center);
        let v2 = pts[(i + 1) % len].xyz().subtracted(center);
        norm += v1.crossed(v2);
    }
    Vec3::from_xyz(norm.divided(norm.modulus()))
}

pub struct MakeTriangulation {
    precision: f64,
    shape: Shape,
}

impl MakeTriangulation {
    /// The faces that fill the closed polygon through the points.
    pub fn from_points(pnts: &[Pnt], prec: f64) -> Result<Self> {
        let mut m = Self { precision: if prec > 0. { prec } else { CONFUSION }, shape: Shape::default() };
        let mut polygon = MakePolygon::new();
        for p in pnts {
            polygon.add_point(p)?;
        }
        polygon.close()?;
        if polygon.is_done() {
            let wire = polygon.wire()?.clone();
            m.triangulate(wire)?;
        }
        Ok(m)
    }

    /// The faces that fill a wire whose edges are taken as straight.
    pub fn from_wire(wire: &Wire, prec: f64) -> Result<Self> {
        let mut m = Self { precision: if prec > 0. { prec } else { CONFUSION }, shape: Shape::default() };
        if !wire.is_null() {
            m.triangulate(wire.clone())?;
        }
        Ok(m)
    }

    pub fn is_done(&self) -> bool {
        !self.shape.is_null()
    }

    /// A face, or a shell of faces.
    pub fn shape(&self) -> &Shape {
        &self.shape
    }

    fn triangulate(&mut self, wire: Wire) -> Result<()> {
        let mut wire = wire;
        for _ in 0..MAX_TURNS {
            match self.cut(&wire)? {
                Some(rest) => wire = rest,
                None => return Ok(()),
            }
        }
        Err(Error::NotDone("ShapeConstruct_MakeTriangulation::Triangulate"))
    }

    /// One turn of Triangulate: planar pieces are cut off all round the polygon; what is left is the answer.
    fn cut(&mut self, wire: &Wire) -> Result<Option<Wire>> {
        let edges: Vec<Edge> = TIter::of(wire).map(|e| as_e(&e)).collect();
        let nb = edges.len() as i32;
        if nb < 4 {
            self.add_facet(wire)?;
            return Ok(None);
        }
        let sae = ShapeAnalysisEdge::new();
        let pnts = edges.iter().map(|e| point_of(&sae.first_vertex(e))).collect::<Result<Vec<_>>>()?;
        let pnt = |i: i32| pnts[(i - 1) as usize];
        let edge = |i: i32| &edges[(i - 1) as usize];
        let next = |i: i32| if i == nb { 1 } else { i + 1 };
        let prev = |i: i32| if i == 1 { nb } else { i - 1 };
        let mut norm = XYZ::new(0., 0., 0.);
        if ShapeAnalysisCurve::is_planar_points(&pnts, &mut norm, self.precision) {
            self.add_facet(wire)?;
            return Ok(None);
        }

        // Two rows of planar segments are found in turn; each new one begins where the last one ends.
        let mut segments: Vec<(i32, i32)> = Vec::new();
        let mut cindex = 1;
        let mut row = 0;
        let mut llimits = [nb + 1; 2];
        let mut rlimits = [0; 2];
        loop {
            occt_parallel::tick();
            if segments.len() > 4 * edges.len() {
                return Err(Error::NotDone("ShapeConstruct_MakeTriangulation::Triangulate"));
            }
            let llimit = llimits[row];
            let mut rlimit = rlimits[row];
            if rlimit <= llimit {
                rlimit += nb;
            }
            if rlimit - llimit > nb - 2 {
                break;
            }
            // Whether a point lies in what the row has already.
            let taken = |c: i32| {
                let cid = if rlimit > nb && c <= llimit { c + nb } else { c };
                cid > llimit && cid < rlimit
            };
            let (mut lindex, mut rindex) = (prev(cindex), next(cindex));
            let mut seg = vec![pnt(lindex), pnt(cindex), pnt(rindex)];
            loop {
                occt_parallel::tick();
                cindex = prev(lindex);
                if cindex == rindex {
                    self.add_facet(wire)?;
                    return Ok(None);
                }
                if taken(cindex) {
                    break;
                }
                seg.insert(0, pnt(cindex));
                if !is_right_contour(&seg, self.precision)? {
                    seg.remove(0);
                    break;
                }
                lindex = cindex;
            }
            loop {
                occt_parallel::tick();
                cindex = next(rindex);
                if cindex == lindex {
                    self.add_facet(wire)?;
                    return Ok(None);
                }
                if taken(cindex) {
                    break;
                }
                seg.push(pnt(cindex));
                if !is_right_contour(&seg, self.precision)? {
                    seg.pop();
                    break;
                }
                rindex = cindex;
            }
            segments.push((lindex, rindex));
            cindex = rindex;
            rlimits[row] = rindex;
            if llimit > nb {
                llimits[row] = lindex;
            }
            row = 1 - row;
        }
        if !segments.len().is_multiple_of(2) || segments.is_empty() {
            return Ok(None);
        }

        // The row whose faces look more in the direction of the whole polygon is kept.
        let base = mean_normal(&pnts);
        let mut sums = [0., 0.];
        for (i, &(l, r)) in segments.iter().enumerate() {
            let mut arr = Vec::new();
            let mut k = l;
            for _ in 0..(if r > l { r - l + 1 } else { nb - l + r + 1 }) {
                arr.push(pnt(k));
                k = next(k);
            }
            sums[i % 2] += base.dot(&mean_normal(&arr));
        }
        let best = if sums[0] > sums[1] { 0 } else { 1 };
        let kept: Vec<(i32, i32)> = segments.iter().skip(best).step_by(2).copied().collect();
        let special = kept.len() == 2 && kept[0].0 == kept[1].1 && kept[0].1 == kept[1].0;
        let b = Builder;
        let mut rest = Wire::default();
        let mut shared: Option<Edge> = None;
        let mut pindex = kept[kept.len() - 1].1;
        for &(l, r) in &kept {
            let ledge = match &shared {
                Some(e) if special => as_e(&e.reversed()),
                _ => {
                    let v1 = as_v(&sae.first_vertex(edge(l)).oriented(Orientation::Forward));
                    let v2 = as_v(&sae.first_vertex(edge(r)).oriented(Orientation::Reversed));
                    MakeEdge::from_vertices(&v1, &v2)?.edge()?.clone()
                }
            };
            shared = Some(ledge.clone());
            let facet = b.make_wire();
            b.add(&facet, &ledge.reversed())?;
            let mut k = l;
            while k != r {
                occt_parallel::tick();
                b.add(&facet, edge(k))?;
                k = next(k);
            }
            self.add_facet(&facet)?;
            if !special {
                if rest.is_null() {
                    rest = b.make_wire();
                }
                let mut k = pindex;
                while k != l {
                    occt_parallel::tick();
                    b.add(&rest, edge(k))?;
                    k = next(k);
                }
                b.add(&rest, &ledge)?;
                pindex = r;
            }
        }
        Ok(if rest.is_null() { None } else { Some(rest) })
    }

    /// AddFacet: a planar face within the wire is put to the result.
    fn add_facet(&mut self, wire: &Wire) -> Result<()> {
        if wire.is_null() {
            return Ok(());
        }
        let sae = ShapeAnalysisEdge::new();
        let pts = TIter::of(wire).map(|e| point_of(&sae.first_vertex(&as_e(&e)))).collect::<Result<Vec<_>>>()?;
        let nbp = pts.len();
        if nbp < 3 {
            return Ok(());
        }
        let mut max_mod = 0.;
        let mut max_vec = XYZ::new(0., 0., 0.);
        let mut normal = XYZ::new(0., 0., 0.);
        for i in 0..nbp {
            let vb = pts[i].xyz();
            let v1 = pts[(i + 1) % nbp].xyz().subtracted(vb);
            let c = v1.square_modulus();
            if c == 0. {
                continue;
            } else if c > max_mod {
                max_mod = c;
                max_vec = v1;
            }
            let v2 = pts[(i + nbp - 1) % nbp].xyz().subtracted(vb);
            let c = v2.square_modulus();
            if c == 0. {
                continue;
            } else if c > max_mod {
                max_mod = c;
                max_vec = v2;
            }
            normal += v1.crossed(v2);
        }
        if normal.square_modulus() == 0. {
            normal = if max_mod == 0. {
                XYZ::new(0., 0., 1.)
            } else if max_vec.x() != 0. {
                XYZ::new(-max_vec.y() / max_vec.x(), 1., 0.)
            } else if max_vec.y() != 0. {
                XYZ::new(0., -max_vec.z() / max_vec.y(), 1.)
            } else {
                XYZ::new(1., 0., 0.)
            };
        }
        let plane = Pln::from_pnt_dir(pts[0], Dir::from_xyz(normal)?);
        let b = Builder;
        let face = b.make_face(Some(Arc::new(Surface::Plane(Plane::from_pln(&plane)))), CONFUSION);
        b.add(&face, wire)?;
        if self.shape.is_null() {
            self.shape = face.as_shape().clone();
            return Ok(());
        }
        if self.shape.shape_type() == ShapeEnum::Face {
            let shell = b.make_shell();
            b.add(&shell, &self.shape)?;
            self.shape = shell.as_shape().clone();
        }
        b.add(&self.shape, &face)?;
        Ok(())
    }
}
