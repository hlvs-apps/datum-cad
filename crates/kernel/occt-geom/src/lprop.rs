// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The local properties of a surface at a point: GeomLProp_SLProps (TKG3d/GeomLProp/GeomLProp_SLProps.hxx and
//! GeomLProp_SurfaceUtils.hxx). BRepLProp_SLProps and LProp_SLProps3d are the same class on an adaptor.

use crate::cslib;
use crate::surface::{GeomSurface, HSurface};
use crate::types::{SurfD1, SurfD2};
use crate::{Error, GeomAdaptorSurface};
use occt_gp::precision::{REAL_EPSILON, REAL_FIRST, REAL_LAST};
use occt_gp::{cmax, cmin, Dir, Pnt, Vec3};
use occt_math::poly::DirectPolynomialRoots;

/// A surface the properties are taken of.
pub trait PropsSurface {
    type Error: From<Error>;
    fn d0(&self, u: f64, v: f64) -> Result<Pnt, Self::Error>;
    fn d1(&self, u: f64, v: f64) -> Result<SurfD1, Self::Error>;
    fn d2(&self, u: f64, v: f64) -> Result<SurfD2, Self::Error>;
    /// The range of U and the range of V.
    fn ranges(&self) -> ((f64, f64), (f64, f64));
}

impl<S: PropsSurface + ?Sized> PropsSurface for &S {
    type Error = S::Error;
    fn d0(&self, u: f64, v: f64) -> Result<Pnt, S::Error> {
        (**self).d0(u, v)
    }
    fn d1(&self, u: f64, v: f64) -> Result<SurfD1, S::Error> {
        (**self).d1(u, v)
    }
    fn d2(&self, u: f64, v: f64) -> Result<SurfD2, S::Error> {
        (**self).d2(u, v)
    }
    fn ranges(&self) -> ((f64, f64), (f64, f64)) {
        (**self).ranges()
    }
}

impl PropsSurface for HSurface {
    type Error = Error;
    fn d0(&self, u: f64, v: f64) -> Result<Pnt, Error> {
        GeomSurface::d0(&**self, u, v)
    }
    fn d1(&self, u: f64, v: f64) -> Result<SurfD1, Error> {
        GeomSurface::d1(&**self, u, v)
    }
    fn d2(&self, u: f64, v: f64) -> Result<SurfD2, Error> {
        GeomSurface::d2(&**self, u, v)
    }
    fn ranges(&self) -> ((f64, f64), (f64, f64)) {
        let (u1, u2, v1, v2) = self.bounds();
        ((u1, u2), (v1, v2))
    }
}

impl PropsSurface for GeomAdaptorSurface {
    type Error = Error;
    fn d0(&self, u: f64, v: f64) -> Result<Pnt, Error> {
        GeomAdaptorSurface::d0(self, u, v)
    }
    fn d1(&self, u: f64, v: f64) -> Result<SurfD1, Error> {
        GeomAdaptorSurface::d1(self, u, v)
    }
    fn d2(&self, u: f64, v: f64) -> Result<SurfD2, Error> {
        GeomAdaptorSurface::d2(self, u, v)
    }
    fn ranges(&self) -> ((f64, f64), (f64, f64)) {
        let (u1, u2, v1, v2) = self.bounds();
        ((u1, u2), (v1, v2))
    }
}

/// The curvatures at a point.
#[derive(Clone, Copy, Debug)]
pub struct Curvatures {
    pub min: f64,
    pub max: f64,
    pub dir_min: Dir,
    pub dir_max: Dir,
    pub mean: f64,
    pub gaussian: f64,
}

/// LProp_Status, with the value it stands for.
#[derive(Clone, Copy, Debug)]
enum Status<T> {
    Undecided,
    Undefined,
    Defined(T),
}

/// GeomLProp_SLPropsBase
pub struct SLProps<S: PropsSurface> {
    surf: S,
    u: f64,
    v: f64,
    der_order: i32,
    lin_tol: f64,
    d: SurfD2,
    /// The order of the first derivative that is not null, in U and in V.
    u_tangent: Status<i32>,
    v_tangent: Status<i32>,
    normal: Status<Dir>,
    curvature: Status<Curvatures>,
}

impl<S: PropsSurface> SLProps<S> {
    /// SLProps(S, N, Resolution): `n` is the highest derivative computed at once (0 to 2).
    pub fn new(surf: S, n: i32, resolution: f64) -> Result<Self, S::Error> {
        if !(0..=2).contains(&n) {
            return Err(Error::OutOfRange("GeomLProp_SLPropsBase::GeomLProp_SLPropsBase()").into());
        }
        let zero = Vec3::default();
        Ok(SLProps {
            surf,
            u: REAL_LAST,
            v: REAL_LAST,
            der_order: n,
            lin_tol: resolution,
            d: SurfD2 { p: Pnt::default(), d1u: zero, d1v: zero, d2u: zero, d2v: zero, d2uv: zero },
            u_tangent: Status::Undecided,
            v_tangent: Status::Undecided,
            normal: Status::Undecided,
            curvature: Status::Undecided,
        })
    }

    /// SLProps(S, U, V, N, Resolution)
    pub fn at(surf: S, u: f64, v: f64, n: i32, resolution: f64) -> Result<Self, S::Error> {
        let mut p = SLProps::new(surf, n, resolution)?;
        p.set_parameters(u, v)?;
        Ok(p)
    }

    /// SetParameters(U, V)
    pub fn set_parameters(&mut self, u: f64, v: f64) -> Result<(), S::Error> {
        (self.u, self.v) = (u, v);
        self.evaluate()?;
        self.u_tangent = Status::Undecided;
        self.v_tangent = Status::Undecided;
        self.normal = Status::Undecided;
        self.curvature = Status::Undecided;
        Ok(())
    }

    /// EvalSurfDerivatives
    fn evaluate(&mut self) -> Result<(), S::Error> {
        match self.der_order {
            0 => self.d.p = self.surf.d0(self.u, self.v)?,
            1 => {
                let r = self.surf.d1(self.u, self.v)?;
                (self.d.p, self.d.d1u, self.d.d1v) = (r.p, r.d1u, r.d1v);
            }
            _ => self.d = self.surf.d2(self.u, self.v)?,
        }
        Ok(())
    }

    /// EnsureSurfDeriv
    fn ensure(&mut self, order: i32) -> Result<&SurfD2, S::Error> {
        if self.der_order < order {
            self.der_order = order;
            self.evaluate()?;
        }
        Ok(&self.d)
    }

    pub fn value(&self) -> Pnt {
        self.d.p
    }
    pub fn d1u(&mut self) -> Result<Vec3, S::Error> {
        Ok(self.ensure(1)?.d1u)
    }
    pub fn d1v(&mut self) -> Result<Vec3, S::Error> {
        Ok(self.ensure(1)?.d1v)
    }
    pub fn d2u(&mut self) -> Result<Vec3, S::Error> {
        Ok(self.ensure(2)?.d2u)
    }
    pub fn d2v(&mut self) -> Result<Vec3, S::Error> {
        Ok(self.ensure(2)?.d2v)
    }
    pub fn duv(&mut self) -> Result<Vec3, S::Error> {
        Ok(self.ensure(2)?.d2uv)
    }

    /// FindSurfTangentOrder. OCCT asks for the second derivative before it looks at the first.
    fn tangent_order(&self, d1: Vec3, d2: Vec3) -> Status<i32> {
        let tol2 = self.lin_tol * self.lin_tol;
        if d1.square_magnitude() > tol2 {
            Status::Defined(1)
        } else if d2.square_magnitude() > tol2 {
            Status::Defined(2)
        } else {
            Status::Undefined
        }
    }

    pub fn is_tangent_u_defined(&mut self) -> Result<bool, S::Error> {
        if let Status::Undecided = self.u_tangent {
            let d = *self.ensure(2)?;
            self.u_tangent = self.tangent_order(d.d1u, d.d2u);
        }
        Ok(matches!(self.u_tangent, Status::Defined(_)))
    }

    pub fn is_tangent_v_defined(&mut self) -> Result<bool, S::Error> {
        if let Status::Undecided = self.v_tangent {
            let d = *self.ensure(2)?;
            self.v_tangent = self.tangent_order(d.d1v, d.d2v);
        }
        Ok(matches!(self.v_tangent, Status::Defined(_)))
    }

    /// TangentU
    pub fn tangent_u(&mut self) -> Result<Dir, S::Error> {
        self.is_tangent_u_defined()?;
        let Status::Defined(order) = self.u_tangent else { return Err(Error::LPropNotDefined.into()) };
        if order == 1 {
            return Ok(dir(&self.d.d1u));
        }
        let (range, u, v) = (self.surf.ranges().0, self.u, self.v);
        self.chord_tangent(self.d.d2u, range, u, |s, x| s.d0(x, v))
    }

    /// TangentV
    pub fn tangent_v(&mut self) -> Result<Dir, S::Error> {
        self.is_tangent_v_defined()?;
        let Status::Defined(order) = self.v_tangent else { return Err(Error::LPropNotDefined.into()) };
        if order == 1 {
            return Ok(dir(&self.d.d1v));
        }
        let (range, u, v) = (self.surf.ranges().1, self.u, self.v);
        self.chord_tangent(self.d.d2v, range, v, |s, x| s.d0(u, x))
    }

    /// ComputeSurfTangent with the second derivative: it is turned the way of a chord.
    fn chord_tangent(
        &self,
        d2: Vec3,
        (inf, sup): (f64, f64),
        x: f64,
        at: impl Fn(&S, f64) -> Result<Pnt, S::Error>,
    ) -> Result<Dir, S::Error> {
        let range = if sup >= REAL_LAST || inf <= REAL_FIRST { 0.0 } else { sup - inf };
        let delta = cmax(range * 1.0e-3, 1.0e-7);
        let other = if x - inf < delta { x + delta } else { x - delta };
        let p1 = at(&self.surf, cmin(x, other))?;
        let p2 = at(&self.surf, cmax(x, other))?;
        let chord = Vec3(p2.xyz() - p1.xyz());
        Ok(dir(&if d2.dot(&chord) < 0.0 { d2.reversed() } else { d2 }))
    }

    /// IsNormalDefined: with the derivatives there are (OCCT does not compute more for it).
    pub fn is_normal_defined(&mut self) -> bool {
        if let Status::Undecided = self.normal {
            self.normal = match cslib::normal(&self.d.d1u, &self.d.d1v, self.lin_tol) {
                (_, Some(n)) => Status::Defined(n),
                _ => Status::Undefined,
            };
        }
        matches!(self.normal, Status::Defined(_))
    }

    pub fn normal(&mut self) -> Result<Dir, S::Error> {
        self.is_normal_defined();
        match self.normal {
            Status::Defined(n) => Ok(n),
            _ => Err(Error::LPropNotDefined.into()),
        }
    }

    pub fn is_curvature_defined(&mut self) -> Result<bool, S::Error> {
        if let Status::Undecided = self.curvature {
            self.curvature = Status::Undefined;
            if let (true, Status::Defined(n)) = (self.is_normal_defined(), self.normal) {
                if self.is_tangent_u_defined()? && self.is_tangent_v_defined()? {
                    let d = *self.ensure(2)?;
                    if let Some(c) = curvatures(&d, &n) {
                        self.curvature = Status::Defined(c);
                    }
                }
            }
        }
        Ok(matches!(self.curvature, Status::Defined(_)))
    }

    /// MinCurvature, MaxCurvature, CurvatureDirections, MeanCurvature and GaussianCurvature.
    pub fn curvatures(&mut self) -> Result<Curvatures, S::Error> {
        self.is_curvature_defined()?;
        match self.curvature {
            Status::Defined(c) => Ok(c),
            _ => Err(Error::LPropNotDefined.into()),
        }
    }

    /// IsUmbilic
    pub fn is_umbilic(&mut self) -> Result<bool, S::Error> {
        let c = self.curvatures()?;
        Ok((c.max - c.min).abs() < occt_math::poly::epsilon(c.max).abs())
    }
}

fn dir(v: &Vec3) -> Dir {
    Dir::from_xyz_no_check(v.xyz())
}

/// LProp_SurfaceUtils::ComputeSurfCurvatures, from the first and second derivatives and the normal. None where the
/// surface has no curvature.
pub fn curvatures(d: &SurfD2, normal: &Dir) -> Option<Curvatures> {
    let (d1u, d1v) = (&d.d1u, &d.d1v);
    let norm = Vec3(normal.xyz());
    let e = d1u.square_magnitude();
    let f = d1u.dot(d1v);
    let g = d1v.square_magnitude();
    let l = norm.dot(&d.d2u);
    let m = norm.dot(&d.d2uv);
    let n = norm.dot(&d.d2v);
    let a0 = e * m - f * l;
    let b0 = e * n - g * l;
    let c0 = f * n - g * m;
    let max_abc = cmax(cmax(a0.abs(), b0.abs()), c0.abs());
    if max_abc < REAL_EPSILON {
        if g < REAL_EPSILON {
            return None;
        }
        let k = n / g;
        return Some(Curvatures {
            min: k,
            max: k,
            dir_min: dir(d1u),
            dir_max: dir(&d1u.crossed(&norm)),
            mean: k,
            gaussian: k * k,
        });
    }
    let (a, b, c) = (a0 / max_abc, b0 / max_abc, c0 / max_abc);
    let two_roots = |a: f64, b: f64, c: f64| {
        let r = DirectPolynomialRoots::quadratic(a, b, c);
        match r.roots() {
            [r1, r2] => Some((*r1, *r2)),
            _ => None,
        }
    };
    let (k1, k2, v1, v2);
    if a.abs() > REAL_EPSILON {
        let (r1, r2) = two_roots(a, b, c)?;
        k1 = ((l * r1 + 2.0 * m) * r1 + n) / ((e * r1 + 2.0 * f) * r1 + g);
        k2 = ((l * r2 + 2.0 * m) * r2 + n) / ((e * r2 + 2.0 * f) * r2 + g);
        v1 = d1u.multiplied(r1).added(d1v);
        v2 = d1u.multiplied(r2).added(d1v);
    } else if c.abs() > REAL_EPSILON {
        let (r1, r2) = two_roots(c, b, a)?;
        k1 = ((n * r1 + 2.0 * m) * r1 + l) / ((g * r1 + 2.0 * f) * r1 + e);
        k2 = ((n * r2 + 2.0 * m) * r2 + l) / ((g * r2 + 2.0 * f) * r2 + e);
        v1 = d1u.added(&d1v.multiplied(r1));
        v2 = d1u.added(&d1v.multiplied(r2));
    } else {
        k1 = l / e;
        k2 = n / g;
        v1 = *d1u;
        v2 = *d1v;
    }
    let eg_ff = e * g - f * f;
    let mean = (n * e - 2.0 * m * f + l * g) / (2.0 * eg_ff);
    let gaussian = (l * n - m * m) / eg_ff;
    Some(if k1 < k2 {
        Curvatures { min: k1, max: k2, dir_min: dir(&v1), dir_max: dir(&v2), mean, gaussian }
    } else {
        Curvatures { min: k2, max: k1, dir_min: dir(&v2), dir_max: dir(&v1), mean, gaussian }
    })
}
