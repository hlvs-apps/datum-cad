// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeAnalysis_CheckSmallFace: finds faces that are no more than a spot or a strip, and other odd ones.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_geom::{BSplineSurface, BezierSurface, GeomAdaptorCurve, GeomAdaptorSurface, TrimmedCurve};
use occt_topo::Compound;

use crate::prelude::*;
use crate::shape_analysis::ShapeAnalysisCurve;
use crate::Result;

/// The extents of points.
#[derive(Clone, Copy)]
struct MinMax {
    nb: i32,
    lo: [f64; 3],
    hi: [f64; 3],
}

impl MinMax {
    fn new() -> Self {
        MinMax { nb: 0, lo: [0.; 3], hi: [INFINITE; 3] }
    }
    fn add(&mut self, p: &Pnt) {
        let c = [p.x(), p.y(), p.z()];
        if self.nb < 1 {
            (self.lo, self.hi) = (c, c);
        } else {
            for i in 0..3 {
                if self.lo[i] > c[i] {
                    self.lo[i] = c[i];
                }
                if self.hi[i] < c[i] {
                    self.hi[i] = c[i];
                }
            }
        }
        self.nb += 1;
    }
    /// MinMaxSmall: no extent above the tolerance, where an infinite one does not count.
    fn is_small(&self, toler: f64) -> bool {
        (0..3).all(|i| {
            let d = self.hi[i] - self.lo[i];
            d <= toler || precision::is_infinite(d)
        })
    }
}

fn max(a: f64, b: f64) -> f64 {
    if a < b {
        b
    } else {
        a
    }
}
fn min(a: f64, b: f64) -> f64 {
    if b < a {
        b
    } else {
        a
    }
}

/// The poles of a surface that has them.
enum Poles<'a> {
    BSpline(&'a BSplineSurface),
    Bezier(&'a BezierSurface),
}

impl Poles<'_> {
    fn of(s: &Surface) -> Option<Poles<'_>> {
        match s {
            Surface::BSpline(b) => Some(Poles::BSpline(b)),
            Surface::Bezier(b) => Some(Poles::Bezier(b)),
            _ => None,
        }
    }
    fn counts(&self) -> (i32, i32) {
        match self {
            Poles::BSpline(b) => (b.nb_u_poles(), b.nb_v_poles()),
            Poles::Bezier(b) => (b.nb_u_poles(), b.nb_v_poles()),
        }
    }
    fn at(&self, iu: i32, iv: i32) -> Result<Pnt> {
        Ok(match self {
            Poles::BSpline(b) => b.pole(iu, iv)?,
            Poles::Bezier(b) => b.pole(iu, iv)?,
        })
    }
    /// The row `rank` of poles, along V when `uorv` is 1, else along U.
    fn row(&self, uorv: i32, rank: i32) -> Result<Vec<Pnt>> {
        let (nu, nv) = self.counts();
        if uorv == 1 {
            (1..=nv).map(|i| self.at(rank, i)).collect()
        } else {
            (1..=nu).map(|i| self.at(i, rank)).collect()
        }
    }
    /// IsoStat: 0 when the row is a point, 1 when it is small, else 2.
    fn iso_stat(&self, uorv: i32, rank: i32, tolpin: f64, toler: f64) -> Result<i32> {
        let mut m = MinMax::new();
        self.row(uorv, rank)?.iter().for_each(|p| m.add(p));
        Ok(if m.is_small(tolpin) {
            0
        } else if m.is_small(toler) {
            1
        } else {
            2
        })
    }
    /// CheckPoles: do two poles in the row lie on each other?
    fn has_double(&self, uorv: i32, rank: i32) -> Result<bool> {
        Ok(self.row(uorv, rank)?.windows(2).any(|w| w[0].is_equal(&w[1], 1e-15)))
    }
}

fn is_elementary(s: &Surface) -> bool {
    matches!(s, Surface::Plane(_) | Surface::Cylinder(_) | Surface::Cone(_) | Surface::Sphere(_) | Surface::Torus(_))
}

#[derive(Clone, Debug)]
pub struct CheckSmallFace {
    status_spot: i32,
    status_strip: i32,
    status_pin: i32,
    status_twisted: i32,
    status_split_vert: i32,
    status_pin_face: i32,
    /// Negative: the tolerances of the vertices count. The C++ leaves it unset until SetTolerance.
    precision: f64,
}

impl Default for CheckSmallFace {
    fn default() -> Self {
        CheckSmallFace { status_spot: 0, status_strip: 0, status_pin: 0, status_twisted: 0, status_split_vert: 0, status_pin_face: 0, precision: -1. }
    }
}

/// The vertices of a face that lie on edges they do not end: the edges and the parameters for each.
#[derive(Default)]
pub struct SplittingVertices {
    pub edges: IndexedDataMapOfShape<Vec<Shape>>,
    pub params: IndexedDataMapOfShape<Vec<f64>>,
    pub vertices: Vec<Shape>,
}

impl CheckSmallFace {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn set_tolerance(&mut self, tol: f64) {
        self.precision = tol;
    }
    pub fn tolerance(&self) -> f64 {
        self.precision
    }
    pub fn status_spot(&self, s: Status) -> bool {
        decode_status(self.status_spot, s)
    }
    pub fn status_strip(&self, s: Status) -> bool {
        decode_status(self.status_strip, s)
    }
    pub fn status_pin(&self, s: Status) -> bool {
        decode_status(self.status_pin, s)
    }
    pub fn status_twisted(&self, s: Status) -> bool {
        decode_status(self.status_twisted, s)
    }
    pub fn status_split_vert(&self, s: Status) -> bool {
        decode_status(self.status_split_vert, s)
    }
    pub fn status_pin_face(&self, s: Status) -> bool {
        decode_status(self.status_pin_face, s)
    }

    /// IsSpotFace: 0 no, 1 several vertices, 2 one vertex; with the middle of the spot and its size.
    pub fn is_spot_face(&self, f: &Face, tol: f64) -> Result<(i32, Pnt, f64)> {
        let mut spot = Pnt::default();
        let mut toler = tol;
        if !TIter::new(f, false, true).any(|w| w.shape_type() == ShapeEnum::Wire) {
            return Ok((1, spot, 0.));
        }
        let mut m = MinMax::new();
        let mut v0: Option<Shape> = None;
        let mut same = true;
        for v in Explorer::find(f, ShapeEnum::Vertex) {
            match &v0 {
                None => v0 = Some(v.clone()),
                Some(v0) if same && !v0.is_same(&v) => same = false,
                _ => {}
            }
            let v = as_v(&v);
            m.add(&bt::pnt(&v));
            if tol < 0. {
                toler = max(toler, bt::tolerance_vertex(&v));
            }
        }
        if !m.is_small(toler) {
            return Ok((0, spot, 0.));
        }
        for e in Explorer::find(f, ShapeEnum::Edge) {
            let (Some(c), cf, cl) = curve3d(&as_e(&e)) else { continue };
            if c.value(cf)?.square_distance(&c.value((cf + cl) / 2.)?) > toler * toler {
                return Ok((0, spot, 0.));
            }
        }
        let mid = |i: usize| (m.lo[i] + m.hi[i]) / 2.;
        spot.set_coord(mid(0), mid(1), mid(2));
        let ext = |i: usize| m.hi[i] - m.lo[i];
        Ok((if same { 2 } else { 1 }, spot, max(max(ext(0), ext(1)), ext(2)) / 2.))
    }

    pub fn check_spot_face(&mut self, f: &Face, tol: f64) -> Result<bool> {
        let (stat, _, _) = self.is_spot_face(f, tol)?;
        if stat != 0 {
            self.status_spot = encode_status(if stat == 1 { Status::Done1 } else { Status::Done2 });
        }
        Ok(stat != 0)
    }

    /// IsStripSupport: a surface with poles that is narrow in one direction.
    pub fn is_strip_support(&mut self, f: &Face, tol: f64) -> Result<bool> {
        let toler = if tol < 0. { 1.0e-7 } else { tol };
        let (Some(s), _) = bt::surface(f) else { return Ok(false) };
        let Some(poles) = Poles::of(&s) else { return Ok(false) };
        let (nu, nv) = poles.counts();
        for (uorv, n, status) in [(1, nu, Status::Done2), (2, nv, Status::Done1)] {
            let mut small = true;
            for rank in 1..=n {
                let mut m = MinMax::new();
                poles.row(uorv, rank)?.iter().for_each(|p| m.add(p));
                if !m.is_small(toler) {
                    small = false;
                    break;
                }
            }
            if small {
                self.status_strip = encode_status(status);
                return Ok(true);
            }
        }
        Ok(false)
    }

    /// CheckStripEdges: do the two edges lie within the tolerance of each other? With the largest distance found.
    pub fn check_strip_edges(&self, e1: &Edge, e2: &Edge, tol: f64) -> Result<(bool, f64)> {
        let mut toler = tol;
        if tol < 0. {
            toler = max(toler, (bt::tolerance_edge(e1) + bt::tolerance_edge(e2)) / 2.);
        }
        const NBINT: i32 = 10;
        let mut dmax = 0.;
        let ((Some(c1), cf1, cl1), (Some(c2), cf2, cl2)) = (curve3d(e1), curve3d(e2)) else { return Ok((false, dmax)) };
        let trim = |c: &HCurve, a: f64, b: f64| -> Result<(HCurve, f64, f64)> {
            let t = TrimmedCurve::new(c.clone(), max(a, c.first_parameter()), min(b, c.last_parameter()), true, true)?;
            let (a, b) = (t.first_parameter(), t.last_parameter());
            Ok((Arc::new(Curve::Trimmed(t)), a, b))
        };
        let one = trim(&c1, cf1, cl1)?;
        let two = trim(&c2, cf2, cl2)?;
        for ((from, a, b), (to, f, l)) in [(&one, &two), (&two, &one)] {
            let step = (b - a) / f64::from(NBINT);
            let gac = GeomAdaptorCurve::new(to)?;
            let mut u = *a;
            for _ in 0..=NBINT {
                let (dist, _, para) = ShapeAnalysisCurve::new().project_adaptor(&gac, &from.value(u)?, toler, true);
                if para < *f || para > *l {
                    return Ok((false, dmax));
                }
                dmax = max(dmax, dist);
                if dist > toler {
                    return Ok((false, dmax));
                }
                u += step;
            }
        }
        Ok((dmax < toler, dmax))
    }

    /// FindStripEdges: the two edges of a strip, when all others are short.
    pub fn find_strip_edges(&mut self, f: &Face, tol: f64) -> Result<Option<(Edge, Edge)>> {
        let mut found: Vec<Edge> = Vec::new();
        for x in Explorer::find(f, ShapeEnum::Edge) {
            let e = as_e(&x);
            if found.len() == 1 && e.is_same(&found[0]) {
                continue;
            }
            let (v1, v2) = top_exp::vertices(&e, false);
            let (p1, p2) = (bt::pnt(&v1), bt::pnt(&v2));
            let toler = if tol <= 0. { (bt::tolerance_vertex(&v1) + bt::tolerance_vertex(&v2)) / 2. } else { tol };
            let mut null_length = true;
            if let (Some(c), cf, cl) = curve3d(&e) {
                let pp = c.value((cf + cl) / 2.)?;
                if pp.distance(&p1) < toler && pp.distance(&p2) < toler {
                    continue;
                }
                null_length = false;
            }
            if p1.distance(&p2) <= toler && null_length {
                continue;
            }
            if found.len() == 2 {
                return Ok(None);
            }
            found.push(e);
        }
        if let [e1, e2] = &found[..] {
            if self.check_strip_edges(e1, e2, tol)?.0 {
                self.status_strip = encode_status(Status::Done3);
                return Ok(Some((e1.clone(), e2.clone())));
            }
        }
        Ok(None)
    }

    /// CheckSingleStrip: a strip of two vertices and two edges.
    pub fn check_single_strip(&mut self, f: &Face, tol: f64) -> Result<Option<(Edge, Edge)>> {
        let mut toler = tol;
        let mut vertices = IndexedMapOfShape::new();
        for v in Explorer::find(f, ShapeEnum::Vertex) {
            vertices.add(&v);
            if vertices.extent() > 2 {
                return Ok(None);
            }
        }
        let mut found: Vec<Edge> = Vec::new();
        let mut ends: Option<(Vertex, Vertex)> = None;
        for x in Explorer::find(f, ShapeEnum::Edge) {
            let e = as_e(&x);
            if found.len() == 1 && e.is_same(&found[0]) {
                continue;
            }
            let (va, vb) = top_exp::vertices(&e, false);
            if tol < 0. {
                toler = max(max(toler, bt::tolerance_vertex(&va)), bt::tolerance_vertex(&vb));
            }
            if va.is_same(&vb) {
                if bt::degenerated(&e) {
                    continue;
                }
                let (Some(c), cf, cl) = curve3d(&e) else { continue };
                let mut m = MinMax::new();
                for u in [cf, cl, (cf + cl) / 2.] {
                    m.add(&c.value(u)?);
                }
                if !m.is_small(toler) {
                    return Ok(None);
                }
                continue;
            }
            match &ends {
                None => ends = Some((va, vb)),
                Some((v1, v2)) => {
                    if found.len() == 2 || (v1.is_same(&va) && !v2.is_same(&vb)) || (v1.is_same(&vb) && !v2.is_same(&va)) {
                        return Ok(None);
                    }
                }
            }
            found.push(e);
        }
        let [e1, e2] = &found[..] else { return Ok(None) };
        if !self.check_strip_edges(e1, e2, tol)?.0 {
            return Ok(None);
        }
        self.status_strip = encode_status(Status::Done3);
        Ok(Some((e1.clone(), e2.clone())))
    }

    /// CheckStripFace: the two edges of a face that is no more than a strip.
    pub fn check_strip_face(&mut self, f: &Face, tol: f64) -> Result<Option<(Edge, Edge)>> {
        match self.check_single_strip(f, tol)? {
            None => self.find_strip_edges(f, tol),
            r => Ok(r),
        }
    }

    /// CheckSplittingVertices: vertices that lie on an edge of the face which does not end there.
    pub fn check_splitting_vertices(&mut self, f: &Face) -> Result<SplittingVertices> {
        let mut r = SplittingVertices::default();
        let edges: Vec<Shape> = Explorer::find(f, ShapeEnum::Edge).collect();
        for x in Explorer::find(f, ShapeEnum::Vertex) {
            let v = as_v(&x);
            let (p, tol) = (bt::pnt(&v), if self.precision < 0. { bt::tolerance_vertex(&v) } else { self.precision });
            let (mut on, mut params) = (Vec::new(), Vec::new());
            for y in &edges {
                let e = as_e(y);
                let (v1, v2) = top_exp::vertices(&e, false);
                let (Some(c), cf, cl) = curve3d(&e) else { continue };
                if v.is_same(&v1) || v.is_same(&v2) {
                    continue;
                }
                let (dist, _, param) = ShapeAnalysisCurve::new().project_range(&c, &p, tol * 10., cf, cl, true);
                if dist == 0. || !(dist < tol) || param >= cl || param <= cf {
                    continue;
                }
                const EPS: f64 = 1.0e-6;
                if (param - cf).abs() < EPS || (param - cl).abs() < EPS {
                    continue;
                }
                on.push(y.clone());
                params.push(param);
            }
            if !on.is_empty() {
                bind(&mut r.edges, &x, on);
                bind(&mut r.params, &x, params);
                r.vertices.push(x);
            }
        }
        if !r.vertices.is_empty() {
            self.status_split_vert = encode_status(Status::Done);
        }
        Ok(r)
    }

    /// CheckPin: does a border of the surface run into a point? With the row of poles and its direction.
    pub fn check_pin(&mut self, f: &Face) -> Result<Option<(i32, i32)>> {
        let (Some(s), _) = bt::surface(f) else { return Ok(None) };
        let Some(poles) = Poles::of(&s) else { return Ok(None) };
        let toler = if self.precision < 0. { 1.0e-4 } else { self.precision };
        let tolpin = 1.0e-9;
        let (nu, nv) = poles.counts();
        let (mut sens, mut whatrow, mut stat) = (0, 0, 0);
        // The first row is reported as the last one, as the C++ does.
        for (uorv, rank, row) in [(1, 1, nu), (1, nu, nu), (2, 1, 1), (2, nv, nv)] {
            stat = poles.iso_stat(uorv, rank, tolpin, toler)?;
            if stat != 0 {
                (sens, whatrow) = (uorv, row);
            }
        }
        if sens == 0 {
            return Ok(None);
        }
        match stat {
            1 => self.status_pin = encode_status(Status::Done1),
            2 => self.status_pin = encode_status(Status::Done2),
            _ => {}
        }
        if stat == 1 && (poles.has_double(2, nv)? || poles.has_double(2, 1)? || poles.has_double(1, nu)? || poles.has_double(1, 1)?) {
            self.status_pin = encode_status(Status::Done3);
        }
        Ok(Some((whatrow, sens)))
    }

    /// CheckTwisted: does the normal turn over within the surface? With the parameters where.
    pub fn check_twisted(&mut self, f: &Face) -> Result<Option<(f64, f64)>> {
        let (Some(s), _) = bt::surface(f) else { return Ok(None) };
        if is_elementary(&s) {
            return Ok(None);
        }
        let gas = GeomAdaptorSurface::new(&s)?;
        const NBINT: usize = 5;
        let (umin, umax, vmin, _) = s.bounds();
        // The C++ takes the step of U for V too.
        let step = (umax - umin) / NBINT as f64;
        let mut normals = [[Vec3::default(); NBINT]; NBINT];
        let mut u = umin;
        for row in &mut normals {
            let mut v = vmin;
            for n in row {
                let d = gas.d1(u, v)?;
                *n = d.d1u.crossed(&d.d1v);
                v += step;
            }
            u += step;
        }
        for iu in 0..NBINT - 1 {
            for iv in 0..NBINT - 1 {
                let n = &normals[iu][iv];
                if n.dot(&normals[iu][iv + 1]) < 0. || n.dot(&normals[iu + 1][iv]) < 0. {
                    self.status_twisted = encode_status(Status::Done);
                    return Ok(Some((umin + step * (iu + 1) as f64 - step / 2., vmin + step * (iv + 1) as f64 - step / 2.)));
                }
            }
        }
        Ok(None)
    }

    /// CheckPinFace: neighbouring edges that run into each other, each with its next one. `false` also when an edge
    /// without length ended the search.
    pub fn check_pin_face(&mut self, f: &Face, toler: f64) -> Result<(bool, IndexedDataMapOfShape<Shape>)> {
        let mut map_edges = IndexedDataMapOfShape::new();
        let mut first: Option<(Edge, f64)> = None;
        for x in Explorer::find(f, ShapeEnum::Edge) {
            let e = as_e(&x);
            let (v1, v2) = (top_exp::first_vertex(&e, false), top_exp::last_vertex(&e, false));
            let vertex_tol = max(bt::tolerance_vertex(&v1), bt::tolerance_vertex(&v2));
            let d = bt::pnt(&v1).distance(&bt::pnt(&v2));
            let Some((e1, coef1)) = first.clone() else {
                let tol = if toler > 0. { toler } else { vertex_tol };
                if d == 0. {
                    return Ok((false, map_edges));
                }
                if d / tol >= 1. && d / tol > 3. {
                    first = Some((e, d / tol));
                }
                continue;
            };
            let tol = if toler == -1. { vertex_tol } else { toler };
            if d > tol {
                continue;
            }
            if d == 0. {
                return Ok((false, map_edges));
            }
            let coef2 = d / tol;
            if coef2 <= 3. || coef1 > coef2 * 10. {
                continue;
            }
            if !(coef2 > coef1 * 10.) && self.check_pin_edges(&e1, &e, coef1, coef2, toler)? {
                bind(&mut map_edges, &e1, e.as_shape().clone());
                self.status_pin_face = encode_status(Status::Done);
            }
            first = Some((e, coef2));
        }
        Ok((!map_edges.is_empty(), map_edges))
    }

    /// CheckPinEdges: do two edges leave their common vertex in one direction?
    pub fn check_pin_edges(&self, e1: &Edge, e2: &Edge, coef1: f64, coef2: f64, toler: f64) -> Result<bool> {
        let ((Some(c1), cf1, cl1), (Some(c2), cf2, cl2)) = (curve3d(e1), curve3d(e2)) else { return Ok(false) };
        let (d1, d2) = ((cf1 - cl1) / coef1, (cf2 - cl2) / coef2);
        let (p1, p2) = (c1.value(cf1)?, c1.value(cl1)?);
        let (pp1, pp2) = (c2.value(cf2)?, c2.value(cl2)?);
        let shared = top_exp::last_vertex(e1, false);
        let tol = if toler == -1. { bt::tolerance_vertex(&shared) } else { toler };
        let pv = bt::pnt(&shared);
        let end = |a: &Pnt, b: &Pnt, f: f64, l: f64| {
            if pv.distance(a) <= tol {
                f
            } else if pv.distance(b) <= tol {
                l
            } else {
                0.
            }
        };
        let paramc1 = end(&p1, &p2, cf1, cl1);
        let paramc2 = end(&pp1, &pp2, cf2, cl2);
        let (c3, par) = if p1.distance(&p2) < pp1.distance(&pp2) {
            (&c1, if paramc1 == cf1 { paramc1 + (coef1 - 3.) * d1 } else { paramc1 - 3. * d1 })
        } else {
            (&c2, if paramc2 == cf2 { paramc2 + (coef2 - 3.) * d2 } else { paramc2 - 3. * d2 })
        };
        let proj = c3.value(par)?;
        let (dist, _, param) = ShapeAnalysisCurve::new().project_adaptor(&GeomAdaptorCurve::new(c3)?, &proj, tol, true);
        if param < c3.first_parameter() || param > c3.last_parameter() || !(dist <= tol) {
            return Ok(false);
        }
        let (a, b) = (c1.d2(paramc1)?, c2.d2(paramc2)?);
        let (Ok(angle1), Ok(angle2)) = (a.d1.angle(&b.d1), a.d2.angle(&b.d2)) else { return Ok(false) };
        Ok((angle1 <= 0.001 && angle2 <= 0.01) || ((PI - angle2) <= 0.001 && (PI - angle2) <= 0.01))
    }
}

/// The vertices as a compound, as CheckSplittingVertices gives them in C++.
impl SplittingVertices {
    pub fn compound(&self) -> Result<Compound> {
        let c = Builder.make_compound();
        for v in &self.vertices {
            Builder.add(&c, v)?;
        }
        Ok(c)
    }
}
