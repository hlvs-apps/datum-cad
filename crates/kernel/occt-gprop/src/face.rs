// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepGProp_Face (ModelingAlgorithms/TKTopAlgo/BRepGProp/BRepGProp_Face.cxx/.lxx): a face seen as an integration
//! domain: its surface (a BRepAdaptor_Surface on the face's UV bounds), the current boundary pcurve (a
//! Geom2dAdaptor_Curve), the Gauss orders and subdivision knots OCCT picks for each surface and curve kind, and the
//! oriented surface normal `D1U ^ D1V`.

use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d};
use occt_brepadaptor::BRepAdaptorSurface;
use occt_geom::adaptor2d::Geom2dAdaptorCurve;
use occt_geom::{Curve, CurveType, GeomAdaptorCurve, HSurface, Surface, SurfaceType};
use occt_bnd::geom_bnd_lib2d::add_curve2d_range;
use occt_bnd::BndBox2d;
use occt_gp::{cmax, cmin, Ax2d, Dir2d, Pnt, Pnt2d, Vec2d, Vec3, XY};
use occt_math::integration::gauss_points_max;
use occt_math::poly::epsilon;
use occt_topo::brep::tool as bt;
use occt_topo::top_abs::Orientation;
use occt_topo::top_loc::Location;
use occt_topo::topods::{Edge, Face};

use crate::{Error, Result};

const PI: f64 = std::f64::consts::PI;

/// GeomAbs_IsoType (the two values BRepGProp_Face::Load uses).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IsoType {
    IsoU,
    IsoV,
}

/// BRepGProp_Face.
pub struct GFace {
    surface: Option<BRepAdaptorSurface>,
    face: Face,
    face_surface: Option<HSurface>,
    face_location: Location,
    is_face_context_ready: bool,
    s_reverse: bool,
    is_use_span: bool,
    curve: Option<Geom2dAdaptorCurve>,
}

#[inline]
fn real_to_int(x: f64) -> i32 {
    x as i32
}

const AS: f64 = -0.15;
const AL: f64 = -0.50;
const B: f64 = 1.0;
const C: f64 = 0.75;
const D: f64 = 0.25;

#[inline]
fn s_coeff(eps: f64) -> f64 {
    if eps < 0.1 {
        AS * (B + eps.log10()) + C
    } else {
        C
    }
}
#[inline]
fn l_coeff(eps: f64) -> f64 {
    if eps < 0.1 {
        AL * (B + eps.log10()) + D
    } else {
        D
    }
}

/// GetRealKnots: the knots strictly inside (theMin + Confusion, theMax - Confusion) framed by theMin and theMax.
fn get_real_knots(tmin: f64, tmax: f64, knots: &[f64]) -> Vec<f64> {
    let tol = occt_gp::precision::confusion();
    // OCCT indexes the knots from 1; `k(i)` is knots[i - 1].
    let k = |i: i32| knots[(i - 1) as usize];
    let iu = knots.len() as i32;
    let mut i = 0;
    let (mut start, mut end) = (0, 0);
    loop {
        occt_parallel::tick();
        i += 1;
        if i >= iu {
            break;
        }
        if start == 0 && k(i) > tmin + tol {
            start = i;
        }
        if end == 0 && k(i + 1) > tmax - tol {
            end = i;
        }
        if start != 0 && end != 0 {
            break;
        }
    }
    if start == 0 {
        start = iu;
    }
    let nb = 0.max(end - start + 1) + 2;
    let mut r = vec![0.0; nb as usize];
    r[0] = tmin;
    r[(nb - 1) as usize] = tmax;
    let mut idx = 1usize;
    let mut j = start;
    while j <= end {
        occt_parallel::tick();
        r[idx] = k(j);
        idx += 1;
        j += 1;
    }
    r
}

/// The curve that has the spans of `c`: an offset has those of what it is the offset of.
fn unwrap_basis_curve(mut c: &Curve) -> &Curve {
    loop {
        occt_parallel::tick();
        c = match c {
            Curve::Trimmed(t) => t.basis_curve(),
            Curve::Offset(o) => o.basis_curve(),
            _ => return c,
        };
    }
}

/// Along the curve of a swept face. OCCT takes 9 whatever the curve; one with more spans needs more (OCCT #1675).
fn basis_curve_int_order(c: &Curve) -> i32 {
    match unwrap_basis_curve(c) {
        Curve::Bezier(b) => 9.max(b.degree() + 1),
        Curve::BSpline(b) => 9.max((b.degree() + 1) * (b.nb_knots() - 1)),
        _ => 9,
    }
}

fn basis_curve_s_degree(c: &Curve) -> i32 {
    match unwrap_basis_curve(c) {
        Curve::Line(_) => 1,
        Curve::Bezier(b) => b.degree(),
        Curve::BSpline(b) => b.degree(),
        _ => 2,
    }
}

fn basis_curve_subs(c: &Curve) -> i32 {
    match unwrap_basis_curve(c) {
        Curve::Circle(_) | Curve::Ellipse(_) => 4,
        Curve::BSpline(b) => b.nb_knots(),
        _ => 2,
    }
}

/// A full turn in three parts.
fn fill_turn(knots: &mut [f64]) {
    for (knot, thirds) in knots.iter_mut().zip([0.0, 2.0, 4.0, 6.0]) {
        *knot = PI * thirds / 3.0;
    }
}

fn fill_basis_curve_knots(c: &Curve, first: f64, last: f64, knots: &mut [f64]) {
    match unwrap_basis_curve(c) {
        Curve::Circle(_) | Curve::Ellipse(_) => fill_turn(knots),
        Curve::BSpline(b) => {
            let src = b.knots();
            let n = knots.len();
            knots.copy_from_slice(&src[..n]);
        }
        _ => {
            knots[0] = first;
            knots[1] = last;
        }
    }
}

/// How the surface under an offset runs along U or V: the offset has the same spans. OCCT takes no notice of them.
enum Along<'a> {
    Spline(i32, &'a [f64]),
    Curve(&'a Curve),
    Round,
    Straight,
    Other,
}

impl Along<'_> {
    fn of(s: Option<&Surface>, is_u: bool) -> Along<'_> {
        let Some(mut s) = s else { return Along::Other };
        loop {
            occt_parallel::tick();
            return match s {
                Surface::Offset(o) => {
                    s = o.basis_surface();
                    continue;
                }
                Surface::RectangularTrimmed(t) => {
                    s = t.basis_surface();
                    continue;
                }
                Surface::BSpline(b) if is_u => Along::Spline(b.u_degree(), b.u_knots()),
                Surface::BSpline(b) => Along::Spline(b.v_degree(), b.v_knots()),
                Surface::LinearExtrusion(e) if is_u => Along::Curve(e.basis_curve()),
                Surface::LinearExtrusion(_) => Along::Straight,
                Surface::Revolution(_) if is_u => Along::Round,
                Surface::Revolution(r) => Along::Curve(r.basis_curve()),
                _ => Along::Other,
            };
        }
    }

    fn degree(&self) -> i32 {
        match self {
            Along::Spline(degree, _) => *degree,
            Along::Curve(c) => basis_curve_s_degree(c),
            Along::Straight => 1,
            Along::Round | Along::Other => 2,
        }
    }

    fn subs(&self) -> i32 {
        match self {
            Along::Spline(_, knots) => knots.len() as i32,
            Along::Curve(c) => basis_curve_subs(c),
            Along::Round => 4,
            Along::Straight | Along::Other => 2,
        }
    }

    fn fill_knots(&self, first: f64, last: f64, knots: &mut [f64]) {
        match self {
            Along::Spline(_, from) => knots.copy_from_slice(&from[..knots.len()]),
            Along::Curve(c) => fill_basis_curve_knots(c, first, last, knots),
            Along::Round => fill_turn(knots),
            Along::Straight | Along::Other => (knots[0], knots[1]) = (first, last),
        }
    }
}

/// The surface the adaptor was loaded with.
fn geom_surface(s: &BRepAdaptorSurface) -> Option<&Surface> {
    s.geom_surface().map(|h| &**h)
}

impl GFace {
    /// BRepGProp_Face(IsUseSpan)
    pub fn new(is_use_span: bool) -> GFace {
        GFace {
            surface: None,
            face: Face::default(),
            face_surface: None,
            face_location: Location::default(),
            is_face_context_ready: false,
            s_reverse: false,
            is_use_span,
            curve: None,
        }
    }

    /// BRepGProp_Face(F, IsUseSpan)
    pub fn with_face(f: &Face, is_use_span: bool) -> Result<GFace> {
        let mut g = GFace::new(is_use_span);
        g.load_face(f)?;
        Ok(g)
    }

    #[inline]
    fn s(&self) -> &BRepAdaptorSurface {
        self.surface
            .as_ref()
            .expect("BRepGProp_Face: no surface loaded")
    }
    #[inline]
    fn c(&self) -> &Geom2dAdaptorCurve {
        self.curve
            .as_ref()
            .expect("BRepGProp_Face: no curve loaded")
    }

    /// The surface adaptor (BRepAdaptor_Surface).
    pub fn surface(&self) -> &BRepAdaptorSurface {
        self.s()
    }

    /// The face as loaded (oriented FORWARD).
    pub fn face(&self) -> &Face {
        &self.face
    }

    /// Load(F)
    pub fn load_face(&mut self, f: &Face) -> Result<()> {
        let ff = f.oriented(Orientation::Forward);
        let (s, l) = bt::surface(&ff);
        if s.is_some() {
            self.surface = Some(BRepAdaptorSurface::new(&ff, true)?);
        }
        self.face = ff;
        self.face_surface = s;
        self.face_location = l;
        self.is_face_context_ready = self.face_surface.is_some();
        self.s_reverse = f.orientation() == Orientation::Reversed;
        Ok(())
    }

    /// Load(E): the pcurve of the edge on the face; false when the face has no surface or the edge no pcurve.
    pub fn load_edge(&mut self, e: &Edge) -> Result<bool> {
        if !self.is_face_context_ready {
            return Ok(false);
        }
        let (c, mut a, mut b, _) =
            bt::curve_on_surface_sl(e, self.face_surface.as_ref(), &self.face_location);
        let Some(mut c) = c else { return Ok(false) };
        if e.orientation() == Orientation::Reversed {
            let x = a;
            a = c.reversed_parameter(b);
            b = c.reversed_parameter(x);
            c = HCurve2d::new(c.reversed());
        }
        self.curve = Some(Geom2dAdaptorCurve::with_bounds(&c, a, b).map_err(Error::Geom)?);
        Ok(true)
    }

    /// Load(IsFirstParam, IsoType): an iso line of the parameter domain as the boundary curve.
    pub fn load_iso(&mut self, is_first_param: bool, iso: IsoType) -> Result<()> {
        let (u1, u2, v1, v2) = self.bounds();
        let (len, loc, dir) = match iso {
            IsoType::IsoU => {
                if is_first_param {
                    (v2 - v1, (u1, v2), (0., -1.))
                } else {
                    (v2 - v1, (u2, v1), (0., 1.))
                }
            }
            IsoType::IsoV => {
                if is_first_param {
                    (u2 - u1, (u1, v1), (1., 0.))
                } else {
                    (u2 - u1, (u2, v2), (-1., 0.))
                }
            }
        };
        let d = Dir2d::new(dir.0, dir.1).expect("unit direction");
        let lin = Line2d::new(Ax2d::new(Pnt2d(XY::new(loc.0, loc.1)), d));
        let c: HCurve2d = HCurve2d::new(Curve2d::Line(lin));
        self.curve = Some(Geom2dAdaptorCurve::with_bounds(&c, 0., len).map_err(Error::Geom)?);
        Ok(())
    }

    /// Bounds(U1, U2, V1, V2)
    #[inline]
    pub fn bounds(&self) -> (f64, f64, f64, f64) {
        let s = self.s();
        (
            s.first_u_parameter(),
            s.last_u_parameter(),
            s.first_v_parameter(),
            s.last_v_parameter(),
        )
    }

    /// Normal(U, V, P, VNor): the point and `D1U ^ D1V`, reversed on a REVERSED face.
    #[inline]
    pub fn normal(&self, u: f64, v: f64) -> Result<(Pnt, Vec3)> {
        let d = self.s().d1(u, v)?;
        let (p, mut n) = (d.p, d.d1u.crossed(&d.d1v));
        if self.s_reverse {
            n.reverse();
        }
        Ok((p, n))
    }

    /// D12d(U, P, V1) on the current curve.
    #[inline]
    pub fn d12d(&self, u: f64) -> Result<(Pnt2d, Vec2d)> {
        let d = self.c().d1(u).map_err(Error::Geom)?;
        Ok((d.p, d.d1))
    }
    #[inline]
    pub fn first_parameter(&self) -> f64 {
        self.c().first_parameter()
    }
    #[inline]
    pub fn last_parameter(&self) -> f64 {
        self.c().last_parameter()
    }

    /// UIntegrationOrder
    pub fn u_integration_order(&self) -> i32 {
        let s = self.s();
        let nu = match s.get_type() {
            SurfaceType::Plane => 4,
            SurfaceType::BezierSurface => 4.max(s.bezier().expect("Bezier").u_degree() + 1),
            SurfaceType::BSplineSurface => {
                let b = s.bspline().expect("B-spline");
                4.max((b.u_degree() + 1) * (b.nb_u_knots() - 1))
            }
            SurfaceType::SurfaceOfExtrusion => {
                if let Some(Surface::LinearExtrusion(e)) = geom_surface(s) {
                    basis_curve_int_order(e.basis_curve())
                } else {
                    9
                }
            }
            _ => 9,
        };
        8.max(2 * nu)
    }

    /// VIntegrationOrder
    pub fn v_integration_order(&self) -> i32 {
        let s = self.s();
        let nv = match s.get_type() {
            SurfaceType::Plane => 4,
            SurfaceType::BezierSurface => 4.max(s.bezier().expect("Bezier").v_degree() + 1),
            SurfaceType::BSplineSurface => {
                let b = s.bspline().expect("B-spline");
                4.max((b.v_degree() + 1) * (b.nb_v_knots() - 1))
            }
            SurfaceType::SurfaceOfRevolution => {
                if let Some(Surface::Revolution(r)) = geom_surface(s) {
                    basis_curve_int_order(r.basis_curve())
                } else {
                    9
                }
            }
            _ => 9,
        };
        8.max(2 * nv)
    }

    /// IntegrationOrder: the Gauss order along the current curve.
    pub fn integration_order(&self) -> i32 {
        let n = match self.c().get_type() {
            CurveType::Line => 2,
            CurveType::Circle | CurveType::Ellipse | CurveType::Hyperbola | CurveType::Parabola => {
                9
            }
            CurveType::BezierCurve => self.c().bezier().map(|b| b.degree() + 1).expect("Bezier"),
            CurveType::BSplineCurve => self.c().bspline().map(|b| (b.degree() + 1) * (b.nb_knots() - 1)).expect("B-spline"),
            _ => 9,
        };
        4.max(2 * n)
    }

    /// SIntOrder(Eps)
    pub fn s_int_order(&self, eps: f64) -> i32 {
        let s = self.s();
        let (nu, nv) = match s.get_type() {
            SurfaceType::Plane => (1, 1),
            SurfaceType::Cylinder | SurfaceType::Cone => (2, 1),
            SurfaceType::Sphere | SurfaceType::Torus => (2, 2),
            SurfaceType::BezierSurface => {
                let b = s.bezier().expect("Bezier");
                (b.u_degree(), b.v_degree())
            }
            SurfaceType::BSplineSurface => {
                let b = s.bspline().expect("B-spline");
                (b.u_degree(), b.v_degree())
            }
            SurfaceType::SurfaceOfRevolution => {
                let nv = if let Some(Surface::Revolution(r)) = geom_surface(s) {
                    basis_curve_s_degree(r.basis_curve())
                } else {
                    2
                };
                (2, nv)
            }
            SurfaceType::SurfaceOfExtrusion => {
                let nu = if let Some(Surface::LinearExtrusion(e)) = geom_surface(s) {
                    basis_curve_s_degree(e.basis_curve())
                } else {
                    2
                };
                (nu, 1)
            }
            SurfaceType::OffsetSurface => (Along::of(geom_surface(s), true).degree(), Along::of(geom_surface(s), false).degree()),
            _ => (2, 2),
        };
        real_to_int((s_coeff(eps) * (nu + 1).max(nv + 1) as f64).ceil()).min(gauss_points_max())
    }

    /// SUIntSubs
    pub fn su_int_subs(&self) -> i32 {
        let s = self.s();
        let n = match s.get_type() {
            SurfaceType::Plane => 2,
            SurfaceType::Cylinder
            | SurfaceType::Cone
            | SurfaceType::Sphere
            | SurfaceType::Torus
            | SurfaceType::SurfaceOfRevolution => 4,
            SurfaceType::BezierSurface => 2,
            SurfaceType::BSplineSurface => s.bspline().expect("B-spline").nb_u_knots(),
            SurfaceType::SurfaceOfExtrusion => {
                if let Some(Surface::LinearExtrusion(e)) = geom_surface(s) {
                    basis_curve_subs(e.basis_curve())
                } else {
                    2
                }
            }
            SurfaceType::OffsetSurface => Along::of(geom_surface(s), true).subs(),
            _ => 2,
        };
        n - 1
    }

    /// SVIntSubs
    pub fn sv_int_subs(&self) -> i32 {
        let s = self.s();
        let n = match s.get_type() {
            SurfaceType::Plane => 2,
            SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::SurfaceOfExtrusion => 2,
            SurfaceType::Sphere => 3,
            SurfaceType::Torus => 4,
            SurfaceType::BezierSurface => 2,
            SurfaceType::BSplineSurface => s.bspline().expect("B-spline").nb_v_knots(),
            SurfaceType::SurfaceOfRevolution => {
                if let Some(Surface::Revolution(r)) = geom_surface(s) {
                    basis_curve_subs(r.basis_curve())
                } else {
                    2
                }
            }
            SurfaceType::OffsetSurface => Along::of(geom_surface(s), false).subs(),
            _ => 2,
        };
        n - 1
    }

    /// UKnots(Knots): `knots` has SUIntSubs() + 1 entries.
    pub fn u_knots(&self, knots: &mut [f64]) {
        let s = self.s();
        match s.get_type() {
            SurfaceType::Cylinder
            | SurfaceType::Cone
            | SurfaceType::Sphere
            | SurfaceType::Torus
            | SurfaceType::SurfaceOfRevolution => fill_turn(knots),
            SurfaceType::BSplineSurface => {
                let src = s.bspline().expect("B-spline").u_knots();
                let n = knots.len();
                knots.copy_from_slice(&src[..n]);
            }
            SurfaceType::SurfaceOfExtrusion => {
                if let Some(Surface::LinearExtrusion(e)) = geom_surface(s) {
                    fill_basis_curve_knots(
                        e.basis_curve(),
                        s.first_u_parameter(),
                        s.last_u_parameter(),
                        knots,
                    );
                } else {
                    knots[0] = s.first_u_parameter();
                    knots[1] = s.last_u_parameter();
                }
            }
            SurfaceType::OffsetSurface => {
                Along::of(geom_surface(s), true).fill_knots(s.first_u_parameter(), s.last_u_parameter(), knots)
            }
            _ => {
                knots[0] = s.first_u_parameter();
                knots[1] = s.last_u_parameter();
            }
        }
    }

    /// VKnots(Knots): `knots` has SVIntSubs() + 1 entries.
    pub fn v_knots(&self, knots: &mut [f64]) {
        let s = self.s();
        match s.get_type() {
            SurfaceType::Sphere => {
                knots[0] = -PI / 2.0;
                knots[1] = 0.0;
                knots[2] = PI / 2.0;
            }
            SurfaceType::Torus => fill_turn(knots),
            SurfaceType::BSplineSurface => {
                let src = s.bspline().expect("B-spline").v_knots();
                let n = knots.len();
                knots.copy_from_slice(&src[..n]);
            }
            SurfaceType::SurfaceOfRevolution => {
                if let Some(Surface::Revolution(r)) = geom_surface(s) {
                    fill_basis_curve_knots(
                        r.basis_curve(),
                        s.first_v_parameter(),
                        s.last_v_parameter(),
                        knots,
                    );
                } else {
                    knots[0] = s.first_v_parameter();
                    knots[1] = s.last_v_parameter();
                }
            }
            SurfaceType::OffsetSurface => {
                Along::of(geom_surface(s), false).fill_knots(s.first_v_parameter(), s.last_v_parameter(), knots)
            }
            _ => {
                knots[0] = s.first_v_parameter();
                knots[1] = s.last_v_parameter();
            }
        }
    }

    /// LIntOrder(Eps)
    pub fn l_int_order(&self, eps: f64) -> Result<i32> {
        let c = self.c();
        let mut bx = BndBox2d::new();
        add_curve2d_range(c, c.first_parameter(), c.last_parameter(), 1.0e-7, &mut bx)?;
        let (_xmin, ymin, _xmax, ymax) = bx.get().map_err(occt_bnd::Error::from)?;
        let s = self.s();
        let vmin = s.first_v_parameter();
        let vmax = s.last_v_parameter();
        let dv = vmax - vmin;
        let r = if dv > epsilon(1.) {
            cmin((ymax - ymin) / dv, 1.)
        } else {
            1.
        };
        let r_int = real_to_int((self.sv_int_subs() as f64 * r).ceil());
        let l_subs = self.l_int_subs();
        let ns = (self.s_int_order(1.) * r_int / l_subs).max(1) as f64;
        let mut nl = match c.get_type() {
            CurveType::Line => 1.,
            CurveType::Circle | CurveType::Ellipse | CurveType::Parabola => 6.,
            CurveType::Hyperbola => 9.,
            CurveType::BezierCurve => c.bezier().map(|b| b.degree() as f64).expect("Bezier"),
            CurveType::BSplineCurve => c.bspline().map(|b| b.degree() as f64).expect("B-spline"),
            _ => 9.,
        };
        nl = cmax(nl, ns);
        let nn = real_to_int(if l_subs <= 4 {
            (l_coeff(eps) * (nl + 1.)).ceil()
        } else {
            nl + 1.
        });
        Ok(nn.min(gauss_points_max()))
    }

    /// LIntSubs
    pub fn l_int_subs(&self) -> i32 {
        let c = self.c();
        let n = match c.get_type() {
            CurveType::Line => 2,
            CurveType::Circle | CurveType::Ellipse => 4,
            CurveType::Parabola | CurveType::Hyperbola => 2,
            CurveType::BSplineCurve => c.bspline().map(|b| b.nb_knots()).expect("B-spline"),
            _ => 2,
        };
        n - 1
    }

    /// LKnots(Knots): `knots` has LIntSubs() + 1 entries.
    pub fn l_knots(&self, knots: &mut [f64]) {
        let c = self.c();
        match c.get_type() {
            CurveType::Circle | CurveType::Ellipse => fill_turn(knots),
            CurveType::BSplineCurve => {
                let b = c.bspline().expect("B-spline");
                    let n = knots.len();
                    knots.copy_from_slice(&b.knots()[..n]);
            }
            _ => {
                knots[0] = c.first_parameter();
                knots[1] = c.last_parameter();
            }
        }
    }

    /// GetUKnots(UMin, UMax): the span bounds in U when spans are used (B-spline surface, or extrusion of a
    /// B-spline curve), else [UMin, UMax].
    pub fn get_u_knots(&self, umin: f64, umax: f64) -> Result<Vec<f64>> {
        let s = self.s();
        let is_s_bspline = s.get_type() == SurfaceType::BSplineSurface;
        let mut basis = None;
        if !is_s_bspline {
            if let Some(Surface::LinearExtrusion(e)) = geom_surface(s) {
                let a = GeomAdaptorCurve::new(e.basis_curve()).map_err(Error::Geom)?;
                if a.get_type() == CurveType::BSplineCurve {
                    basis = Some(a);
                }
            }
        }
        if self.is_use_span && (is_s_bspline || basis.is_some()) {
            if is_s_bspline {
                Ok(get_real_knots(
                    umin,
                    umax,
                    s.bspline().expect("B-spline").u_knots(),
                ))
            } else {
                let a = basis.expect("basis");
                let b = a.bspline().map_err(Error::Geom)?;
                Ok(get_real_knots(umin, umax, b.knots()))
            }
        } else {
            Ok(vec![umin, umax])
        }
    }

    /// GetTKnots(TMin, TMax): the curve's span bounds when spans are used on a B-spline surface.
    pub fn get_t_knots(&self, tmin: f64, tmax: f64) -> Vec<f64> {
        let is_bspline = self.s().get_type() == SurfaceType::BSplineSurface;
        if self.is_use_span && is_bspline {
            // GetCurveKnots
            let c = self.c();
            if c.get_type() == CurveType::BSplineCurve {
                get_real_knots(tmin, tmax, c.bspline().expect("B-spline").knots())
            } else {
                vec![tmin, tmax]
            }
        } else {
            vec![tmin, tmax]
        }
    }
}
