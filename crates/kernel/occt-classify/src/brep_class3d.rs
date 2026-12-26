// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! 3D point-in-solid classification: BRepClass3d_SolidClassifier, BRepClass3d_SClassifier,
//! BRepClass3d_SolidExplorer, BRepClass3d_BndBoxTree (the point and line selectors), BRepClass3d_Intersector3d,
//! BRepClass3d_SolidPassiveClassifier and BRepClass3d::OuterShell.
//!
//! OCCT state that leaks from one point to the next is kept, so a classifier must be fed the same point sequence
//! as OCCT's to agree:
//! - the explorer's `myParamOnEdge` (stepped 0.512345, 0.4, 0.6, ... when no face gives a good segment) and the
//!   intersectors rebuilt unrestricted by the `aTestInvert` pass stay for the next points;
//! - each intersector's TopolTool builds its BRepTopAdaptor_FClass2d on first use, with the tolerance of that first
//!   call (0 from Perform, 1e-7 from ClassifyUVPoint), and keeps it;
//! - IntCurvesFace_Intersector::IsParallel is only written when the line meets the surface nowhere;
//! - SClassifier's face is not cleared when a point is found ON by the vertex/edge selector.

use occt_bnd::BndBox;
use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d, BRepAdaptorSurface, CurveAdaptor, SurfaceAdaptor};
use occt_extrema::curve_tool::CurveTool;
use occt_extrema::{ExtPC, ExtPElC};
use occt_extrema2::curve::AdCurve;
use occt_extrema2::ext_cc::ExtCC;
use occt_extrema2::ext_ps::ExtPS;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_extrema2::int_cs::{real_to_int, HInter, TransitionOnCurve};
use occt_extrema2::ubtree::{Selector, UBTree, UBTreeFiller};
use occt_geom::{Curve, CurveType, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, Line};
use occt_gp::precision::{self, REAL_LAST};
use occt_gp::{elclib, Ax2, Dir, Lin, Lin2d, Pnt, Pnt2d, Vec3, XYZ};
use occt_math::bullard::BullardGenerator;
use occt_topo::brep::tool as bt;
use occt_topo::top_abs::{Orientation, ShapeEnum, State};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::top_tools::{IndexedDataMapOfShapeListOfShape, IndexedMapOfShape, MapOfShape};
use occt_topo::topods::{self, Builder, Edge, Face, Shape, Shell, Solid, Vertex};

use crate::brep_class::{BRepClassEdge, FClass2d as PassiveClassifier, FaceClassifier};
use crate::curves_face::CurvesFaceIntersector;
use crate::fclass2d::FClass2d;
use crate::util::{dir2d_nc, dir_nc};
use crate::{Error, Result};

/// An edge's curve for Extrema.
fn edge_curve(e: &Edge) -> Result<AdCurve> {
    Ok(AdCurve::new(CurveAdaptor::BRep(Box::new(BRepAdaptorCurve::new(e)?)))?)
}

/// Not in OCCT: whether a spline stays farther than `tol` from a line for certain. Seen along the line, each of its pieces lies
/// within the box of its poles. (A crossing line where two surfaces touch may have a thousand pieces, and OCCT looks for the
/// nearest places in each of them.)
fn misses(c: &AdCurve, l: &Lin, tol: f64) -> Result<bool> {
    if c.get_type() != CurveType::BSplineCurve {
        return Ok(false);
    }
    let spline = c.bspline()?;
    if spline.weights_opt().is_some_and(|weights| weights.iter().any(|w| *w <= 0.0)) {
        return Ok(false);
    }
    let (from, across) = (l.location(), Ax2::from_pnt_dir(*l.location(), *l.direction()));
    let ways = [*across.x_direction(), *across.y_direction()];
    let flat = |p: &Pnt| ways.map(|w| (p.x() - from.x()) * w.x() + (p.y() - from.y()) * w.y() + (p.z() - from.z()) * w.z());
    let mut poles: Vec<[f64; 2]> = spline.poles().iter().map(flat).collect();
    let round = 1e-12 * poles.iter().flatten().fold(1.0, |m: f64, x| m.max(x.abs()));
    let of_one = spline.degree() as usize + 1;
    if GeomCurve::is_periodic(spline) {
        poles.extend_from_within(..(of_one - 1).min(poles.len()));
    }
    let clear = |piece: &[[f64; 2]], i: usize| {
        let (low, high) = piece.iter().fold((f64::MAX, f64::MIN), |(low, high), p| (low.min(p[i]), high.max(p[i])));
        low > tol + round || high < -tol - round
    };
    // (A coordinate that is no number is on no side.)
    Ok(poles.iter().flatten().all(|x| x.is_finite()) && poles.windows(of_one).all(|piece| clear(piece, 0) || clear(piece, 1)))
}

/// GeomAdaptor_Curve of a Geom_Line.
fn line_curve(l: &Lin) -> HCurve {
    HCurve::new(Curve::Line(Line::new(*l.position())))
}

// ------------------------------------------------------------------------------------------ BndBoxTree selectors

/// BRepClass3d_BndBoxTreeSelectorPoint
struct SelectorPoint<'a> {
    map: &'a IndexedMapOfShape,
    p: Pnt,
    stop: bool,
}

impl Selector<BndBox> for SelectorPoint<'_> {
    type Error = Error;
    fn reject(&mut self, b: &BndBox) -> bool {
        b.is_out_pnt(&self.p)
    }
    fn stop(&self) -> bool {
        self.stop
    }
    fn accept(&mut self, obj: i32) -> Result<bool> {
        if obj as usize > self.map.extent() {
            return Ok(false);
        }
        let shp = self.map.find_key(obj as usize);
        match shp.shape_type() {
            ShapeEnum::Edge => {
                let e = Edge::from_shape_unchecked(shp.clone());
                let mut tsq = bt::tolerance_edge(&e);
                tsq *= tsq;
                let c = edge_curve(&e)?;
                let (f, l) = bt::range(&e);
                let ext = ExtPC::with_range(&self.p, &c, f, l, 1.0e-10)?;
                if ext.is_done() {
                    let n = ext.nb_ext()?;
                    for i in 1..=n {
                        if ext.square_distance(i)? < tsq {
                            self.stop = true;
                            return Ok(true);
                        }
                    }
                }
            }
            ShapeEnum::Vertex => {
                let v = Vertex::from_shape_unchecked(shp.clone());
                let vp = bt::pnt(&v);
                let mut tsq = bt::tolerance_vertex(&v);
                tsq *= tsq;
                if vp.square_distance(&self.p) < tsq {
                    self.stop = true;
                    return Ok(true);
                }
            }
            _ => {}
        }
        Ok(false)
    }
}

/// BRepClass3d_BndBoxTreeSelectorLine
struct SelectorLine<'a> {
    map: &'a IndexedMapOfShape,
    l: Lin,
    lc_first: f64,
    lc_last: f64,
    ep: Vec<(Edge, f64, f64)>,
    vp: Vec<(Vertex, f64)>,
}

impl Selector<BndBox> for SelectorLine<'_> {
    type Error = Error;
    fn reject(&mut self, b: &BndBox) -> bool {
        b.is_out_lin(&self.l)
    }
    fn stop(&self) -> bool {
        false
    }
    fn accept(&mut self, obj: i32) -> Result<bool> {
        if obj as usize > self.map.extent() {
            return Ok(false);
        }
        let shp = self.map.find_key(obj as usize);
        match shp.shape_type() {
            ShapeEnum::Edge => {
                let e = Edge::from_shape_unchecked(shp.clone());
                let mut tsq = bt::tolerance_edge(&e);
                tsq *= tsq;
                let c = edge_curve(&e)?;
                if misses(&c, &self.l, tsq.sqrt())? {
                    return Ok(false);
                }
                let (f, l) = bt::range(&e);
                let lc = GeomAdaptorCurve::with_bounds(&line_curve(&self.l), self.lc_first, self.lc_last)?;
                let ext = ExtCC::with_ranges(&c, &lc, f, l, self.lc_first, self.lc_last, 1.0e-10, 1.0e-10)?;
                if ext.is_done() && !ext.is_parallel()? {
                    let mut inside = false;
                    for i in 1..=ext.nb_ext()? {
                        if ext.square_distance(i)? < tsq {
                            let (p1, p2) = ext.points(i)?;
                            self.ep.push((e.clone(), p1.parameter(), p2.parameter()));
                            inside = true;
                        }
                    }
                    if inside {
                        return Ok(true);
                    }
                }
            }
            ShapeEnum::Vertex => {
                let v = Vertex::from_shape_unchecked(shp.clone());
                let mut tsq = bt::tolerance_vertex(&v);
                tsq *= tsq;
                let mut ext = ExtPElC::new();
                ext.perform_lin(
                    &bt::pnt(&v),
                    &self.l,
                    precision::confusion(),
                    -precision::infinite(),
                    precision::infinite(),
                );
                if ext.is_done() && ext.nb_ext()? > 0 && ext.square_distance(1)? < tsq {
                    let pp = ext.point(1)?;
                    self.vp.push((v, pp.parameter()));
                    return Ok(true);
                }
            }
            _ => {}
        }
        Ok(false)
    }
}

// ------------------------------------------------------------------------------------------ helpers

/// gp_Dir::Crossed without the zero check.
fn dir_crossed(a: &Dir, b: &Dir) -> Dir {
    let c = a.xyz().crossed(b.xyz());
    let d = c.modulus();
    Dir::from_xyz_unchecked(c.divided(d))
}

/// FaceNormal: the normal of BRep_Tool::Surface(F) (the moved copy) at (U, V), reversed for a reversed face.
fn face_normal(f: &Face, u: f64, v: f64) -> Result<Option<Dir>> {
    let s = bt::surface_transformed(f)?.ok_or(Error::NoSuchObject("FaceNormal: no surface"))?;
    let r = s.d1(u, v)?;
    let n = r.d1u.crossed(&r.d1v);
    if n.magnitude() <= occt_gp::gp::resolution() {
        return Ok(None);
    }
    let m = n.magnitude();
    let n = Vec3::new(n.x() / m, n.y() / m, n.z() / m);
    let mut dn = dir_nc(n.x(), n.y(), n.z());
    if f.orientation() == Orientation::Reversed {
        dn = dn.reversed();
    }
    Ok(Some(dn))
}

/// GetNormalOnFaceBound
fn normal_on_face_bound(e: &Edge, f: &Face, param: f64) -> Result<Option<Dir>> {
    let (c2d, first, last, _) = bt::curve_on_surface(e, f);
    let Some(c2d) = c2d else { return Ok(None) };
    if param < first || param > last {
        return Ok(None);
    }
    use occt_geom::geom2d::GeomCurve2d;
    let p = c2d.d0(param)?;
    face_normal(f, p.x(), p.y())
}

/// GetTransi: 1 with the transition, 0 or -1 when undecided.
fn get_transi(f1: &Face, f2: &Face, e: &Edge, param: f64, l: &Lin) -> Result<(i32, TransitionOnCurve)> {
    let mut trans = TransitionOnCurve::Tangent;
    let Some(nf1) = normal_on_face_bound(e, f1, param)? else {
        return Ok((-1, trans));
    };
    let Some(nf2) = normal_on_face_bound(e, f2, param)? else {
        return Ok((-1, trans));
    };
    let ldir = l.direction();
    let ang = precision::angular();
    if ldir.dot(&nf1).abs() < ang || ldir.dot(&nf2).abs() < ang {
        return Ok((-1, trans));
    }
    if nf1.is_parallel(&nf2, ang) {
        let ang_d = nf1.dot(ldir);
        if ang_d.abs() < ang {
            return Ok((-1, trans));
        } else if ang_d > 0.0 {
            trans = TransitionOnCurve::Out;
        } else {
            trans = TransitionOnCurve::In;
        }
        return Ok((1, trans));
    }
    let n: XYZ = dir_crossed(&nf1, &nf2).xyz();
    let pl = n.crossed(ldir.xyz()).crossed(n);
    let proj = dir_nc(pl.x, pl.y, pl.z);
    let fad = nf1.dot(&proj);
    let sad = nf2.dot(&proj);
    if fad < -ang && sad < -ang {
        trans = TransitionOnCurve::In;
    } else if fad > ang && sad > ang {
        trans = TransitionOnCurve::Out;
    } else {
        return Ok((0, trans));
    }
    Ok((1, trans))
}

/// Trans(parmin, tran, state)
fn trans(parmin: f64, tran: &mut TransitionOnCurve, state: &mut i32) {
    if parmin < 0.0 {
        *tran = if *tran == TransitionOnCurve::Out { TransitionOnCurve::In } else { TransitionOnCurve::Out };
    }
    *state = if *tran == TransitionOnCurve::Out { 3 } else { 4 };
}

/// GetAddToParam
fn get_add_to_param(l: &Lin, p: f64, b: &BndBox) -> f64 {
    let Ok((xmin, ymin, zmin, xmax, ymax, zmax)) = b.get() else {
        return 0.0;
    };
    let x = [xmin, xmax];
    let y = [ymin, ymax];
    let z = [zmin, zmax];
    let mut par = p;
    let loc = l.location();
    for xi in x {
        for yj in y {
            for zk in z {
                let dx = (xi - loc.x()).abs();
                let dy = (yj - loc.y()).abs();
                let dz = (zk - loc.z()).abs();
                if dx < 1.0e20 && dy < 1.0e20 && dz < 1.0e20 {
                    let pp = elclib::parameter_lin(l, &Pnt::new(xi, yj, zk));
                    if pp > par {
                        par = pp;
                    }
                } else {
                    return 1.0e20;
                }
            }
        }
    }
    par - p
}

// ------------------------------------------------------------------------------------------ SolidExplorer

/// A point found in a face: the point, its (u, v) and the surface's D1U, D1V there.
pub type FacePoint = (Pnt, f64, f64, Vec3, Vec3);

/// BRepClass3d_SolidExplorer
pub struct SolidExplorer {
    shape: Shape,
    reject: bool,
    first_face: i32,
    param_on_edge: f64,
    /// The faces of the intersectors.
    faces: IndexedMapOfShape,
    inters: Vec<CurvesFaceIntersector>,
    map_ev: IndexedMapOfShape,
    tree: UBTree<BndBox>,
}

fn faces_of(s: &Shape) -> Vec<Face> {
    let mut v = Vec::new();
    let mut ex = Explorer::find(s, ShapeEnum::Face);
    while ex.more() {
        occt_parallel::tick();
        v.push(Face::from_shape_unchecked(ex.current().clone()));
        ex.next();
    }
    v
}

impl SolidExplorer {
    /// BRepClass3d_SolidExplorer(S) = InitShape(S)
    pub fn new(s: &Shape) -> Result<SolidExplorer> {
        let mut me = SolidExplorer {
            shape: s.clone(),
            reject: true,
            first_face: 0,
            param_on_edge: 0.512345,
            faces: IndexedMapOfShape::new(),
            inters: Vec::new(),
            map_ev: IndexedMapOfShape::new(),
            tree: UBTree::default(),
        };
        let faces = faces_of(s);
        for f in &faces {
            let inter = CurvesFaceIntersector::with_options(f, precision::confusion(), true, false)?;
            match me.faces.find_index(f) {
                0 => {
                    me.faces.add(f);
                    me.inters.push(inter);
                }
                k => me.inters[k - 1] = inter,
            }
            me.reject = false;
        }
        for f in &faces {
            if matches!(f.orientation(), Orientation::Internal | Orientation::External) {
                continue;
            }
            let mut exe = Explorer::find(f, ShapeEnum::Edge);
            while exe.more() {
                occt_parallel::tick();
                let e = exe.current();
                if !matches!(e.orientation(), Orientation::Internal | Orientation::External)
                    && !bt::degenerated(&Edge::from_shape_unchecked(e.clone()))
                {
                    top_exp::map_shapes_all(e, &mut me.map_ev, true, true);
                }
                exe.next();
            }
        }
        let mut filler = UBTreeFiller::default();
        for i in 1..=me.map_ev.extent() {
            let mut b = BndBox::default();
            occt_bnd::brep_bnd_lib::add(me.map_ev.find_key(i), &mut b, true)?;
            filler.add(i as i32, b);
        }
        filler.fill(&mut me.tree);
        Ok(me)
    }

    pub fn shape(&self) -> &Shape {
        &self.shape
    }
    pub fn reject(&self) -> bool {
        self.reject
    }
    pub fn first_face(&self) -> i32 {
        self.first_face
    }
    pub fn param_on_edge(&self) -> f64 {
        self.param_on_edge
    }

    /// The number of the face's intersector, 0 for a face without one.
    fn inter_index(&self, f: &Face) -> usize {
        self.faces.find_index(f.as_shape())
    }

    /// ClassifyUVPoint(Intersector, Surf, P2d)
    fn classify_uv_point(&mut self, ii: usize, surf: &BRepAdaptorSurface, p: &Pnt2d) -> Result<State> {
        let p3 = surf.d0(p.x(), p.y())?;
        let mut sel = SelectorPoint { map: &self.map_ev, p: p3, stop: false };
        if self.tree.select(&mut sel)? > 0 {
            return Ok(State::On);
        }
        self.inters[ii - 1].classify_uv_point(p)
    }

    /// FindAPointInTheFace(F, P, u, v, param, D1U, D1V)
    pub fn find_a_point_in_the_face(face0: &Face, param: f64) -> Result<Option<FacePoint>> {
        let face = face0.oriented(Orientation::Forward);
        let mut ex = Explorer::find(face.as_shape(), ShapeEnum::Edge);
        while ex.more() {
            occt_parallel::tick();
            let edge = Edge::from_shape_unchecked(ex.current().clone());
            ex.next();
            if bt::curve_on_surface(&edge, &face).0.is_none() {
                continue;
            }
            let c = BRepAdaptorCurve2d::new(&edge, &face)?;
            let r = c.d1((c.last_parameter() - c.first_parameter()) * param + c.first_parameter())?;
            let (mut p, mut t) = (r.p, r.d1);
            let (x, y) = (t.x(), t.y());
            if edge.orientation() == Orientation::Forward {
                t = occt_gp::Vec2d::new(-y, x);
            } else {
                t = occt_gp::Vec2d::new(y, -x);
            }
            let mut param_init = precision::infinite();
            let tol_init = 0.00001;
            let mut exist = false;
            let mut fc = PassiveClassifier::default();
            let m = t.magnitude();
            t = occt_gp::Vec2d::new(t.x() / m, t.y() / m);
            p = Pnt2d::new(p.x() + tol_init * t.x(), p.y() + tol_init * t.y());
            fc.reset(&Lin2d::new(p, dir2d_nc(t.x(), t.y())), param_init, f64::EPSILON);
            let mut nb_edges = 0;
            let mut oex = Explorer::find(face.as_shape(), ShapeEnum::Edge);
            while oex.more() {
                occt_parallel::tick();
                let other = Edge::from_shape_unchecked(oex.current().clone());
                if other.orientation() != Orientation::External && !other.as_shape().is_equal(edge.as_shape()) {
                    let ae = BRepClassEdge::new(&other, &face);
                    fc.compare(&ae, other.orientation())?;
                    if fc.closest_intersection() != 0 && param_init > fc.parameter() {
                        param_init = fc.parameter();
                        exist = true;
                    }
                }
                oex.next();
                nb_edges += 1;
            }
            if nb_edges == 1 {
                let ae = BRepClassEdge::new(&edge, &face);
                fc.compare(&ae, edge.orientation())?;
                if fc.closest_intersection() != 0 && param_init > fc.parameter() {
                    param_init = fc.parameter();
                    exist = true;
                }
            }
            // OCCT's `while (APointExist)`: the flag never changes in the loop, every exit is a return.
            if exist {
                let classifier = FClass2d::with_corners(&face, precision::confusion())?;
                let s = BRepAdaptorSurface::new(&face, false)?;
                loop {
                    occt_parallel::tick();
                    param_init *= 0.41234;
                    let u = p.x() + param_init * t.x();
                    let v = p.y() + param_init * t.y();
                    if classifier.perform(&Pnt2d::new(u, v), true)? != State::In {
                        return Ok(None);
                    }
                    let d = s.d1(u, v)?;
                    if d.d1u.cross_magnitude(&d.d1v) > occt_gp::gp::resolution() {
                        return Ok(Some((d.p, u, v, d.d1u, d.d1v)));
                    }
                    if param_init < precision::p_confusion() {
                        return Ok(None);
                    }
                }
            }
        }
        Ok(None)
    }

    /// PointInTheFace(Face, APoint, u, v, param, IndexPoint, surf, U1, V1, U2, V2, D1U, D1V)
    #[allow(clippy::too_many_arguments)]
    fn point_in_the_face(
        &mut self,
        face: &Face,
        apoint: &mut Pnt,
        u_: &mut f64,
        v_: &mut f64,
        index_point: &mut i32,
        surf: &BRepAdaptorSurface,
        (u1, v1, u2, v2): (f64, f64, f64, f64),
        d1: &mut (Vec3, Vec3),
    ) -> Result<bool> {
        let mut du = (u2 - u1) / 6.0;
        let mut dv = (v2 - v1) / 6.0;
        if du < 1e-12 {
            du = 1e-12;
        }
        if dv < 1e-12 {
            dv = 1e-12;
        }
        let not_uper = !surf.is_u_periodic();
        let not_vper = !surf.is_v_periodic();
        let mut nb = 0i32;
        let ii = self.inter_index(face);
        if ii != 0 {
            let mut inside = true;
            if not_uper {
                inside = *u_ >= u1 && *u_ <= u2;
            }
            if not_vper {
                inside &= *v_ >= v1 && *v_ <= v2;
            }
            if inside && self.classify_uv_point(ii, surf, &Pnt2d::new(*u_, *v_))? == State::In {
                let d = surf.d1(*u_, *v_)?;
                *d1 = (d.d1u, d.d1v);
                if d.p.square_distance(apoint) < precision::confusion() * precision::confusion() {
                    return Ok(true);
                }
            }
            macro_rules! try_uv {
                ($u:expr, $v:expr) => {{
                    nb += 1;
                    if nb >= *index_point && self.classify_uv_point(ii, surf, &Pnt2d::new($u, $v))? == State::In {
                        *u_ = $u;
                        *v_ = $v;
                        let d = surf.d1($u, $v)?;
                        *apoint = d.p;
                        *d1 = (d.d1u, d.d1v);
                        *index_point = nb;
                        return Ok(true);
                    }
                }};
            }
            let mid_u = (u1 + u2) * 0.5;
            let mid_v = (v1 + v2) * 0.5;
            let mut u = du + mid_u;
            while u < u2 {
                occt_parallel::tick();
                let mut v = dv + mid_v;
                while v < v2 {
                    occt_parallel::tick();
                    try_uv!(u, v);
                    v += dv;
                }
                u += du;
            }
            let mut u = -du + mid_u;
            while u > u1 {
                occt_parallel::tick();
                let mut v = -dv + mid_v;
                while v > v1 {
                    occt_parallel::tick();
                    try_uv!(u, v);
                    v -= dv;
                }
                u -= du;
            }
            let mut u = -du + mid_u;
            while u > u1 {
                occt_parallel::tick();
                let mut v = dv + mid_v;
                while v < v2 {
                    occt_parallel::tick();
                    try_uv!(u, v);
                    v += dv;
                }
                u -= du;
            }
            let mut u = du + mid_u;
            while u < u2 {
                occt_parallel::tick();
                let mut v = -dv + mid_v;
                while v > v1 {
                    occt_parallel::tick();
                    try_uv!(u, v);
                    v -= dv;
                }
                u += du;
            }
            du = (u2 - u1) / 37.0;
            dv = (v2 - v1) / 37.0;
            if du < 1e-12 {
                du = 1e-12;
            }
            if dv < 1e-12 {
                dv = 1e-12;
            }
            let mut u = du + u1;
            while u < u2 {
                occt_parallel::tick();
                let mut v = dv + v1;
                while v < v2 {
                    occt_parallel::tick();
                    try_uv!(u, v);
                    v += dv;
                }
                u += du;
            }
            let u = (u1 + u2) * 0.5;
            let v = (v1 + v2) * 0.5;
            try_uv!(u, v);
            *index_point = nb;
        }
        match Self::find_a_point_in_the_face(face, self.param_on_edge)? {
            Some((p, u, v, a, b)) => {
                *apoint = p;
                *u_ = u;
                *v_ = v;
                *d1 = (a, b);
                Ok(true)
            }
            None => Ok(false),
        }
    }

    /// Segment(P, L, Par)
    pub fn segment(&mut self, p: &Pnt) -> Result<(i32, Lin, f64)> {
        self.first_face = 0;
        self.other_segment(p)
    }

    /// OtherSegment(P, L, Par): the flag (0 segment found, 1 on a face, 2 degenerate face, 3 on the surface outside
    /// the face), the line and its length. OCCT leaves L and Par unwritten on some returns; they come back as the
    /// values passed in (`l0`, `par0`).
    pub fn other_segment(&mut self, p: &Pnt) -> Result<(i32, Lin, f64)> {
        self.other_segment_from(p, Lin::default(), 0.0)
    }

    fn other_segment_from(&mut self, p: &Pnt, mut l: Lin, mut par_out: f64) -> Result<(i32, Lin, f64)> {
        let tol_u = precision::p_confusion();
        let tol_v = tol_u;
        let mut apoint = Pnt::default();
        let mut d1 = (Vec3::default(), Vec3::default());
        let mut maxscal = 0.0;
        let mut ptfound = false;
        let mut index_point = 0i32;
        let mut nb_ok = 0;
        let mut restr = true;
        let mut test_invert = false;
        loop {
            occt_parallel::tick();
            self.first_face += 1;
            let faces = faces_of(&self.shape);
            for face0 in faces.iter().skip((self.first_face - 1).max(0) as usize) {
                if test_invert {
                    let cls = FClass2d::with_corners(face0, precision::confusion())?;
                    if cls.perform_infinite_point()? == State::In {
                        restr = false;
                        let k = self.inter_index(face0);
                        if k != 0 {
                            self.inters[k - 1] = CurvesFaceIntersector::with_options(face0, precision::confusion(), restr, false)?;
                        }
                    } else {
                        restr = true;
                    }
                }
                let surf = BRepAdaptorSurface::new(face0, restr)?;
                let (u1, v1, u2, v2) = (
                    surf.first_u_parameter(),
                    surf.first_v_parameter(),
                    surf.last_u_parameter(),
                    surf.last_v_parameter(),
                );
                let face = face0.oriented(Orientation::Forward);
                let eps = precision::p_confusion();
                let eps_u = (eps * u2.abs().max(u1.abs())).max(eps);
                let eps_v = (eps * v2.abs().max(v1.abs())).max(eps);
                if (u2 - u1).abs() < eps_u || (v2 - v1).abs() < eps_v {
                    return Ok((2, l, par_out));
                }
                let svparam = self.param_on_edge;
                let inf_flag = precision::is_infinite(u1)
                    || precision::is_infinite(v1)
                    || precision::is_infinite(u2)
                    || precision::is_infinite(v2);
                let mut u = (u1 + u2) * 0.5;
                let mut v = (v1 + v2) * 0.5;
                let gs = bt::surface_transformed(&face)?.ok_or(Error::NoSuchObject("OtherSegment: no surface"))?;
                let ga = SurfaceAdaptor::from(GeomAdaptorSurface::new(&gs)?);
                let ext = ExtPS::new(p, &ga, tol_u, tol_v, ExtFlag::Min, ExtAlgo::Grad)?;
                let mut nearest = None;
                if ext.is_done() && ext.nb_ext()? > 0 {
                    let mut i_near = 1;
                    let mut d2min = ext.square_distance(1)?;
                    for i in 2..=ext.nb_ext()? {
                        let (ux, vx) = ext.point(i)?.parameter();
                        if ux >= u1 && ux <= u2 && vx >= v1 && vx <= v2 {
                            let d2 = ext.square_distance(i)?;
                            if d2 < d2min {
                                d2min = d2;
                                i_near = i;
                            }
                        }
                    }
                    let px = ext.point(i_near)?;
                    let (au, av) = px.parameter();
                    nearest = Some((au, av, px.value(), d2min));
                }
                if let Some((au, av, ap, d2min)) = nearest {
                    if d2min < 1.0e-24 {
                        if inf_flag {
                            return Ok((1, l, par_out));
                        }
                        let mut c2 = FaceClassifier::new();
                        c2.perform(&face, &Pnt2d::new(au, av), precision::p_confusion(), false, 0.1)?;
                        let st = c2.state();
                        if st == State::In || st == State::On {
                            return Ok((1, l, par_out));
                        }
                        return Ok((3, l, par_out));
                    }
                    if inf_flag {
                        let vv = Vec3::from_points(p, &ap);
                        par_out = vv.magnitude();
                        l = Lin::from_pnt_dir(*p, dir_nc(vv.x(), vv.y(), vv.z()));
                        return Ok((0, l, par_out));
                    }
                    u = au;
                    v = av;
                    apoint = ap;
                }
                loop {
                    occt_parallel::tick();
                    index_point += 1;
                    if self.point_in_the_face(
                        &face,
                        &mut apoint,
                        &mut u,
                        &mut v,
                        &mut index_point,
                        &surf,
                        (u1, v1, u2, v2),
                        &mut d1,
                    )? {
                        nb_ok += 1;
                        let vv = Vec3::from_points(p, &apoint);
                        let par = vv.magnitude();
                        if par > occt_gp::gp::resolution()
                            && d1.0.magnitude() > occt_gp::gp::resolution()
                            && d1.1.magnitude() > occt_gp::gp::resolution()
                        {
                            let norm = d1.0.crossed(&d1.1);
                            let mut tt = norm.magnitude();
                            if tt > occt_gp::gp::resolution() {
                                tt = norm.dot(&vv).abs() / (tt * par);
                                if tt > maxscal {
                                    maxscal = tt;
                                    l = Lin::from_pnt_dir(*p, dir_nc(vv.x(), vv.y(), vv.z()));
                                    par_out = par;
                                    ptfound = true;
                                    if maxscal > 0.2 {
                                        self.param_on_edge = svparam;
                                        return Ok((0, l, par_out));
                                    }
                                }
                            }
                        }
                    }
                    if !(index_point < 200 && nb_ok < 16) {
                        break;
                    }
                }
                self.param_on_edge = svparam;
                if maxscal > 0.2 {
                    return Ok((0, l, par_out));
                }
                index_point = 0;
                // OCCT reads More() before the loop's Next(), so this is always true.
            }
            if faces.is_empty() {
                self.reject = true;
                return Ok((0, l, 0.0));
            }
            if ptfound {
                return Ok((0, l, par_out));
            }
            self.first_face = 0;
            let pe = self.param_on_edge;
            self.param_on_edge = if pe == 0.512345 {
                0.4
            } else if pe == 0.4 {
                0.6
            } else if pe == 0.6 {
                0.3
            } else if pe == 0.3 {
                0.7
            } else if pe == 0.7 {
                0.2
            } else if pe == 0.2 {
                0.8
            } else if pe == 0.8 {
                0.1
            } else if pe == 0.1 {
                0.9
            } else {
                let h = pe * 0.5;
                if h < 0.0001 {
                    self.param_on_edge = h;
                    return Ok((0, Self::bidon(p), 1.0));
                }
                h
            };
            test_invert = true;
        }
    }

    fn bidon(p: &Pnt) -> Lin {
        Lin::from_pnt_dir(*p, Dir::DX)
    }
}

// ------------------------------------------------------------------------------------------ Intersector3d

/// BRepClass3d_Intersector3d: the nearest point (W > -Tol) where a line meets a face, classified with
/// BRepClass_FaceClassifier. As in OCCT, `done` and `has_a_point` are never cleared by a later Perform, and a
/// tangent transition on a reversed face becomes In.
#[derive(Clone, Debug)]
pub struct Intersector3d {
    pub u: f64,
    pub v: f64,
    pub w: f64,
    pub pnt: Pnt,
    pub transition: TransitionOnCurve,
    pub state: State,
    pub face: Option<Face>,
    pub done: bool,
    pub has_a_point: bool,
}

impl Default for Intersector3d {
    fn default() -> Self {
        Intersector3d {
            u: 0.0,
            v: 0.0,
            w: 0.0,
            pnt: Pnt::default(),
            transition: TransitionOnCurve::Tangent,
            state: State::Unknown,
            face: None,
            done: false,
            has_a_point: false,
        }
    }
}

impl Intersector3d {
    /// Perform(L, Prm, Tol, Face)
    pub fn perform(&mut self, l: &Lin, tol: f64, face: &Face) -> Result<()> {
        let surface = BRepAdaptorSurface::new(face, true)?;
        let is_uper = surface.is_u_periodic();
        let is_vper = surface.is_v_periodic();
        let uperiod = if is_uper { surface.u_period()? } else { 0.0 };
        let vperiod = if is_vper { surface.v_period()? } else { 0.0 };
        let (u1, u2) = (surface.first_u_parameter(), surface.last_u_parameter());
        let (v1, v2) = (surface.first_v_parameter(), surface.last_v_parameter());
        let hics = HInter::perform(&GeomAdaptorCurve::new(&line_curve(l))?, &surface.to_surface())?;
        // One classifier for all the points: its 2D classifier keeps state between Performs.
        let mut c2 = FaceClassifier::new();
        self.w = REAL_LAST;
        if hics.done {
            for p in hics.points.iter().rev() {
                let (x, y) = (p.u, p.v);
                let (mut px, mut py) = (x, y);
                if is_uper {
                    let mut n1 = 0i32;
                    if x > u2 {
                        n1 = real_to_int((x - u1) / uperiod);
                    }
                    if x < u1 {
                        n1 = real_to_int((x - u2) / uperiod);
                    }
                    px = x - uperiod * n1 as f64;
                }
                if is_vper {
                    let mut n2 = 0i32;
                    if y > v2 {
                        n2 = real_to_int((y - v1) / vperiod);
                    }
                    if y < v1 {
                        n2 = real_to_int((y - v2) / vperiod);
                    }
                    py = y - vperiod * n2 as f64;
                }
                c2.perform(face, &Pnt2d::new(px, py), tol, false, 0.1)?;
                let st = c2.state();
                if (st == State::In || st == State::On) && self.w > p.w && p.w > -tol {
                    self.has_a_point = true;
                    self.u = p.u;
                    self.v = p.v;
                    self.w = p.w;
                    self.transition = p.trans;
                    self.pnt = p.p;
                    self.state = st;
                    self.face = Some(face.clone());
                    if face.orientation() == Orientation::Reversed {
                        self.transition = if self.transition == TransitionOnCurve::In {
                            TransitionOnCurve::Out
                        } else {
                            TransitionOnCurve::In
                        };
                    }
                }
                self.done = true;
            }
        }
        Ok(())
    }
}

/// BRepClass3d_SolidPassiveClassifier
#[derive(Clone, Debug)]
pub struct SolidPassiveClassifier {
    is_set: bool,
    lin: Lin,
    param: f64,
    tolerance: f64,
    state: State,
    has_intersect: bool,
    face: Option<Face>,
    intersector: Intersector3d,
}

impl Default for SolidPassiveClassifier {
    fn default() -> Self {
        SolidPassiveClassifier {
            is_set: false,
            lin: Lin::default(),
            param: 0.0,
            tolerance: 0.0,
            state: State::Unknown,
            has_intersect: false,
            face: None,
            intersector: Intersector3d::default(),
        }
    }
}

impl SolidPassiveClassifier {
    /// Reset(L, P, Tol)
    pub fn reset(&mut self, l: &Lin, tol: f64) {
        self.lin = *l;
        self.param = REAL_LAST;
        self.tolerance = tol;
        self.state = State::Unknown;
        self.is_set = true;
    }
    /// Compare(Face, Orientation)
    pub fn compare(&mut self, face: &Face) -> Result<()> {
        if !self.is_set {
            return Ok(());
        }
        self.has_intersect = false;
        self.intersector.perform(&self.lin, self.tolerance, face)?;
        if self.intersector.done && self.intersector.has_a_point {
            self.has_intersect = true;
            if self.intersector.w < self.param {
                self.param = self.intersector.w;
                self.face = self.intersector.face.clone();
                if self.param.abs() <= self.tolerance {
                    self.state = State::On;
                } else if self.intersector.transition == TransitionOnCurve::Out {
                    self.state = State::In;
                } else if self.intersector.transition == TransitionOnCurve::In {
                    self.state = State::Out;
                }
            }
        }
        Ok(())
    }
    pub fn parameter(&self) -> f64 {
        self.param
    }
    pub fn has_intersection(&self) -> bool {
        self.has_intersect
    }
    pub fn state(&self) -> State {
        self.state
    }
    pub fn face(&self) -> Option<&Face> {
        self.face.as_ref()
    }
    pub fn intersector(&self) -> &Intersector3d {
        &self.intersector
    }
}

// ------------------------------------------------------------------------------------------ SolidClassifier

/// BRepClass3d_SolidClassifier (with BRepClass3d_SClassifier).
pub struct SolidClassifier {
    pub explorer: SolidExplorer,
    state: i32,
    face: Option<Face>,
    doubled: bool,
}

impl SolidClassifier {
    /// BRepClass3d_SolidClassifier(S)
    pub fn new(s: &Shape) -> Result<SolidClassifier> {
        Ok(SolidClassifier { explorer: SolidExplorer::new(s)?, state: 0, face: None, doubled: false })
    }

    /// BRepClass3d_SolidClassifier::Load(S)
    pub fn load(&mut self, s: &Shape) -> Result<()> {
        self.explorer = SolidExplorer::new(s)?;
        self.state = 0;
        self.face = None;
        Ok(())
    }

    /// The raw SClassifier state: 0 none, 1 rejected/faulty, 2 on, 3 in, 4 out.
    pub fn raw_state(&self) -> i32 {
        self.state
    }
    pub fn state(&self) -> State {
        match self.state {
            2 => State::On,
            3 => State::In,
            _ => State::Out,
        }
    }
    pub fn rejected(&self) -> bool {
        self.state == 1
    }
    pub fn is_on_a_face(&self) -> bool {
        self.state == 2
    }
    pub fn face(&self) -> Option<&Face> {
        self.face.as_ref()
    }

    /// Perform(P, Tol)
    pub fn perform(&mut self, p: &Pnt, tol: f64) -> Result<()> {
        let se = &mut self.explorer;
        if se.reject {
            self.state = 3;
            return Ok(());
        }
        let mut sel = SelectorPoint { map: &se.map_ev, p: *p, stop: false };
        if se.tree.select(&mut sel)? > 0 {
            self.state = 2;
            return Ok(());
        }
        // The faces of each edge, made when the first line meets one.
        let mut map_ef: Option<IndexedDataMapOfShapeListOfShape> = None;
        let shells = shells_of(&se.shape);
        self.face = None;
        self.state = 0;
        let mut l = Lin::default();
        let mut par = 0.0;
        let mut faulty = true;
        let mut ind_face = 0;
        while faulty {
            occt_parallel::tick();
            if ind_face == 0 {
                se.first_face = 0;
            }
            let flag;
            (flag, l, par) = se.other_segment_from(p, l, par)?;
            if se.first_face > ind_face {
                ind_face = se.first_face;
            } else {
                self.state = 1;
                return Ok(());
            }
            match flag {
                1 => {
                    self.state = 2;
                    return Ok(());
                }
                2 => {
                    self.state = 4;
                    return Ok(());
                }
                3 => continue,
                _ => {}
            }
            faulty = false;
            let mut parmin = REAL_LAST;
            let mut near_fault = REAL_LAST;
            let mut sel = SelectorLine {
                map: &se.map_ev,
                l,
                lc_first: -precision::p_confusion(),
                lc_last: par,
                ep: Vec::new(),
                vp: Vec::new(),
            };
            if se.tree.select(&mut sel)? > 0 {
                let (ep, vp) = (sel.ep, sel.vp);
                let mut met = MapOfShape::new();
                for (v, lp) in &vp {
                    met.add(v.as_shape());
                    if lp.abs() < near_fault.abs() {
                        near_fault = *lp;
                    }
                }
                for (ee, param, lpar) in &ep {
                    let map_ef = map_ef.get_or_insert_with(|| {
                        let mut m = IndexedDataMapOfShapeListOfShape::new();
                        top_exp::map_shapes_and_ancestors(&se.shape, ShapeEnum::Edge, ShapeEnum::Face, &mut m);
                        m
                    });
                    let ffs = map_ef.seek(ee.as_shape()).ok_or(Error::NoSuchObject("mapEF.FindFromKey"))?;
                    let [f1, f2] = &ffs[..] else { continue };
                    let f1 = Face::from_shape_unchecked(f1.clone());
                    let f2 = Face::from_shape_unchecked(f2.clone());
                    let (v1, v2) = top_exp::vertices(ee, false);
                    if met.contains(v1.as_shape()) || met.contains(v2.as_shape()) {
                        continue;
                    }
                    let (tst, mut tran) = get_transi(&f1, &f2, ee, *param, &l)?;
                    if tst == 1 && lpar.abs() < parmin.abs() {
                        parmin = *lpar;
                        trans(parmin, &mut tran, &mut self.state);
                    } else if lpar.abs() < near_fault.abs() {
                        near_fault = *lpar;
                    }
                }
            }
            for shell in &shells {
                if faulty {
                    break;
                }
                for f in shell {
                    if faulty {
                        break;
                    }
                    let k = se.inter_index(f);
                    let Some(inter) = se.inters.get_mut(k.wrapping_sub(1)) else {
                        return Err(Error::NoSuchObject("BRepClass3d_SolidExplorer::Intersector"));
                    };
                    let least = (10.0 * tol).max(0.01 * par);
                    let mut add_w = least;
                    let boxf = inter.bounding();
                    if !boxf.is_void() && !boxf.is_whole() {
                        add_w = add_w.max(get_add_to_param(&l, par, &boxf));
                    }
                    inter.perform(&l, -least, (par * 10.0).min(par + add_w))?;
                    if inter.touched().is_some() {
                        // How often it goes through nobody can say: another one is needed.
                        faulty = true;
                        break;
                    }
                    if !inter.is_done() {
                        self.state = 1;
                        continue;
                    }
                    if inter.nb_pnt() == 0 && inter.is_parallel() {
                        let surf = BRepAdaptorSurface::new(f, false)?.to_surface();
                        let tol_uv = precision::p_confusion();
                        let proj = ExtPS::new(p, &surf, tol_uv, tol_uv, ExtFlag::Min, ExtAlgo::Grad)?;
                        let mut nearest = 0;
                        let mut d = REAL_LAST;
                        if proj.is_done() {
                            for i in 1..=proj.nb_ext()? {
                                if proj.square_distance(i)? < d {
                                    d = proj.square_distance(i)?;
                                    nearest = i;
                                }
                            }
                        }
                        if nearest > 0 && d <= tol * tol {
                            let (u, v) = proj.point(nearest)?.parameter();
                            let st = inter.classify_uv_point(&Pnt2d::new(u, v))?;
                            if st == State::In || st == State::On {
                                self.state = 2;
                                self.face = Some(f.clone());
                                parmin = 0.0;
                                break;
                            }
                        }
                    }
                    for i in 1..=inter.nb_pnt() {
                        if inter.w_parameter(i).abs() >= parmin.abs() - precision::p_confusion() {
                            continue;
                        }
                        parmin = inter.w_parameter(i);
                        let st = inter.state(i);
                        if parmin.abs() <= tol {
                            self.state = 2;
                            self.face = Some(f.clone());
                            break;
                        } else if st == State::In {
                            let mut tran = inter.transition(i);
                            if tran == TransitionOnCurve::Tangent {
                                continue;
                            }
                            trans(parmin, &mut tran, &mut self.state);
                            self.face = Some(f.clone());
                        } else if st == State::On {
                            // The line meets the boundary of the face: another one is needed.
                            faulty = true;
                            break;
                        }
                    }
                    if self.state == 2 {
                        break;
                    }
                }
                if self.state == 2 {
                    break;
                }
            }
            if near_fault != REAL_LAST && parmin.abs() >= near_fault.abs() - precision::p_confusion() {
                faulty = true;
            }
        }
        Ok(())
    }

    /// Whether the last answer of [`SolidClassifier::perform_infinite_point`] is a matter of the last digit: two walls lie in
    /// one place there, one crossed inwards and one outwards. No body without a fault has such walls.
    pub fn is_doubled(&self) -> bool {
        self.doubled
    }

    /// PerformInfinitePoint(Tol)
    pub fn perform_infinite_point(&mut self) -> Result<()> {
        let se = &mut self.explorer;
        if se.reject {
            self.state = 3;
            return Ok(());
        }
        let mut rng = BullardGenerator::default();
        self.face = None;
        self.doubled = false;
        self.state = 2;
        let faces: Vec<Face> = shells_of(&se.shape).into_iter().flatten().collect();
        for _ in 0..10 {
            for f in &faces {
                let param = 0.1 + 0.8 * rng.next_real();
                let Some((point, u, v, _, _)) = SolidExplorer::find_a_point_in_the_face(f, param)? else {
                    continue;
                };
                let Some(dn) = face_normal(f, u, v)? else { continue };
                let lin = Lin::from_pnt_dir(point, dn.reversed());
                let mut parmin = REAL_LAST;
                let mut state = State::Out;
                let mut transition = TransitionOnCurve::Tangent;
                let mut doubled = false;
                for cur in &faces {
                    let k = se.inter_index(cur);
                    let Some(inter) = se.inters.get_mut(k.wrapping_sub(1)) else {
                        return Err(Error::NoSuchObject("BRepClass3d_SolidExplorer::Intersector"));
                    };
                    inter.perform(&lin, -REAL_LAST, parmin + precision::confusion())?;
                    if inter.touched().is_some() {
                        state = State::Unknown;
                        break;
                    }
                    if !inter.is_done() {
                        continue;
                    }
                    for i in 1..=inter.nb_pnt() {
                        let (w, crossed) = (inter.w_parameter(i), inter.transition(i));
                        if w < parmin - precision::confusion() {
                            doubled = false;
                        } else if w <= parmin + precision::confusion() {
                            doubled |= crossed != transition;
                        }
                        // (Of two in one place the later face counts, but the first point of each.)
                        if w < parmin || (w == parmin && i == 1) {
                            (parmin, state, transition) = (w, inter.state(i), crossed);
                        }
                    }
                }
                if state == State::In {
                    self.state = match transition {
                        TransitionOnCurve::Out => 3,
                        TransitionOnCurve::In => 4,
                        TransitionOnCurve::Tangent => continue,
                    };
                    self.doubled = doubled;
                    return Ok(());
                }
            }
        }
        Ok(())
    }
}

/// The faces of each shell.
fn shells_of(s: &Shape) -> Vec<Vec<Face>> {
    let mut v = Vec::new();
    let mut ex = Explorer::find(s, ShapeEnum::Shell);
    while ex.more() {
        occt_parallel::tick();
        v.push(faces_of(ex.current()));
        ex.next();
    }
    v
}

/// BRepClass3d::OuterShell: the shell that bounds the solid from outside. A solid with one shell gives that one without
/// looking which way it is turned; `None` when there is none.
pub fn outer_shell(solid: &Solid) -> Result<Option<Shell>> {
    let shells: Vec<Shape> = direct_children(solid.as_shape()).filter(|s| s.shape_type() == ShapeEnum::Shell).collect();
    if let [s] = &shells[..] {
        return Ok(Some(Shell::from_shape_unchecked(s.clone())));
    }
    for s in shells {
        if direct_children(&s).next().is_some_and(|f| f.orientation() == Orientation::Internal) {
            continue;
        }
        let sdx = solid.as_shape().empty_copied();
        Builder.add(&sdx, &s)?;
        let mut sc = SolidClassifier::new(&sdx)?;
        sc.perform_infinite_point()?;
        if sc.state() == State::Out {
            return Ok(Some(Shell::from_shape_unchecked(s)));
        }
    }
    Ok(None)
}

/// What a TopoDS_Iterator goes through.
fn direct_children(s: &Shape) -> impl Iterator<Item = Shape> {
    let mut it = topods::Iterator::of(s);
    std::iter::from_fn(move || {
        it.more().then(|| {
            let s = it.value().clone();
            it.next();
            s
        })
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use occt_geom::BSplineCurve;

    fn part(i: usize, k: usize) -> f64 {
        ((i * 7919 + k * 104_729) % 10_007) as f64 / 10_007.0 - 0.5
    }

    /// A spline that is said to miss a line comes nowhere near it: open and closed ones, with weights and without.
    #[test]
    fn a_spline_that_misses_a_line_is_nowhere_near_it() {
        let (mut missed, mut near) = (0, 0);
        for i in 0..600 {
            let closed = i % 2 == 1;
            let n = 12;
            let poles: Vec<Pnt> = (0..n).map(|k| Pnt::new(part(i, 3 * k), part(i, 3 * k + 1), part(i, 3 * k + 2))).collect();
            let (knots, mults): (Vec<f64>, Vec<i32>) = if closed {
                ((0..=n).map(|k| k as f64).collect(), vec![1; n + 1])
            } else {
                ((0..=n - 3).map(|k| k as f64).collect(), (0..=n - 3).map(|k| if k % (n - 3) == 0 { 4 } else { 1 }).collect())
            };
            let c = if i % 3 == 0 {
                let weights = (0..n).map(|k| 1.0 + part(i, k + 90)).collect();
                BSplineCurve::new_rational(poles, weights, knots, mults, 3, closed, false).unwrap()
            } else {
                BSplineCurve::new(poles, knots, mults, 3, closed).unwrap()
            };
            let adaptor = GeomAdaptorCurve::new(&HCurve::new(Curve::BSpline(c))).unwrap();
            let c = AdCurve::new(CurveAdaptor::Geom(adaptor)).unwrap();
            let way = Dir::new(part(i, 50), part(i, 51), part(i, 52)).unwrap();
            let l = Lin::from_pnt_dir(Pnt::new(part(i, 53), part(i, 54), part(i, 55)), way);
            let least = (0..=4000)
                .map(|k| c.first_parameter() + (c.last_parameter() - c.first_parameter()) * k as f64 / 4000.0)
                .map(|t| l.distance(&CurveTool::value(&c, t).unwrap()))
                .fold(f64::MAX, f64::min);
            if misses(&c, &l, 0.01).unwrap() {
                missed += 1;
                assert!(least > 0.01, "{i}: {least}");
            } else {
                near += 1;
            }
        }
        assert!(missed > 100 && near > 100, "{missed} missed, {near} near");
    }
}
