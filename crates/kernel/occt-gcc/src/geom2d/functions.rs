// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The equations of the iterative classes: Geom2dGcc_FunctionTanCirCu, FunctionTanCuPnt, FunctionTanObl,
//! FunctionTanCuCu, FunctionTanCuCuCu and FunctionTanCuCuOnCu.
//!
//! OCCT has one constructor per mix of curves, circles, lines and points and a switch over them (Geom2dGcc_Type1 to
//! Type3); here the mix is a list of [`Elem`]s. An exception of a curve is kept until [`take_error`] is asked for it.

use super::curve_tool;
use crate::error::{Error, Result};
use crate::util::{cmax, RESOLUTION};
use occt_geom::Geom2dAdaptorCurve;
use occt_gp::{elclib, Circ2d, Dir2d, Lin2d, Pnt2d, Vec2d, XY};
use occt_math::{
    Function, FunctionSet, FunctionSetRoot, FunctionSetWithDerivatives, FunctionWithDerivative, Matrix, Vector,
};

/// An argument of a set of equations.
#[derive(Clone, Copy)]
pub(super) enum Elem<'a> {
    Curve(&'a Geom2dAdaptorCurve),
    Circ(Circ2d),
    Lin(Lin2d),
    Pnt(Pnt2d),
}

impl Elem<'_> {
    /// The point at `u` and the first two derivatives.
    fn d2(&self, u: f64) -> Result<(Pnt2d, Vec2d, Vec2d)> {
        Ok(match self {
            Elem::Curve(c) => curve_tool::d2(c, u)?,
            Elem::Circ(c) => elclib::d2_circ2d(u, c),
            Elem::Lin(l) => {
                let (p, t) = elclib::d1_lin2d(u, l);
                (p, t, Vec2d::default())
            }
            Elem::Pnt(p) => (*p, Vec2d::default(), Vec2d::default()),
        })
    }
}

/// The first exception met while an algorithm of math evaluated the function.
macro_rules! errors {
    ($($name:ident),*) => {
        $(impl $name<'_> {
            fn keep<T>(&mut self, r: Result<T>) -> Option<T> {
                r.map_err(|e| self.err.get_or_insert(e)).ok()
            }
            pub(super) fn take_error(&mut self) -> Result<()> {
                self.err.take().map_or(Ok(()), Err)
            }
        })*
    };
}
errors!(
    FunctionTanCirCu,
    FunctionTanCuPnt,
    FunctionTanObl,
    FunctionTanCuCu,
    FunctionTanCuCuCu,
    FunctionTanCuCuOnCu
);

/// math_FunctionWithDerivative from `evaluate` (the value) and `both` (the value and the derivative).
macro_rules! function {
    ($($name:ident),*) => {
        $(impl Function for $name<'_> {
            fn value(&mut self, x: f64, f: &mut f64) -> bool {
                let r = self.evaluate(x);
                self.keep(r).map(|v| *f = v).is_some()
            }
        }
        impl FunctionWithDerivative for $name<'_> {
            fn derivative(&mut self, x: f64, d: &mut f64) -> bool {
                let r = self.both(x);
                self.keep(r).map(|v| *d = v.1).is_some()
            }
            fn values(&mut self, x: f64, f: &mut f64, d: &mut f64) -> bool {
                let r = self.both(x);
                self.keep(r).map(|v| (*f, *d) = v).is_some()
            }
        })*
    };
}
function!(FunctionTanCirCu, FunctionTanCuPnt, FunctionTanObl);

/// Geom2dGcc_FunctionTanCirCu: zero where the tangent of the curve touches the circle.
pub(super) struct FunctionTanCirCu<'a> {
    the_circ: Circ2d,
    curve: &'a Geom2dAdaptorCurve,
    my_weight: f64,
    err: Option<Error>,
}

impl<'a> FunctionTanCirCu<'a> {
    pub(super) fn new(the_circ: Circ2d, curve: &'a Geom2dAdaptorCurve) -> Result<FunctionTanCirCu<'a>> {
        // The weight brings the values near 1.
        let nb_samp = curve_tool::nb_samples(curve);
        let first = curve.first_parameter();
        let last = curve.last_parameter();
        let step = (last - first) / nb_samp as f64;
        let mut x = first + step / 2.0;
        let mut loc = XY::new(0.0, 0.0);
        while x <= last && step > 0.0 {
            occt_parallel::tick();
            loc += curve.value(x)?.xy();
            x += step;
        }
        let my_weight = cmax((loc - the_circ.location().xy()).square_modulus(), the_circ.radius());
        Ok(FunctionTanCirCu {
            the_circ,
            curve,
            my_weight,
            err: None,
        })
    }
    /// Value(X)
    pub(super) fn evaluate(&self, x: f64) -> Result<f64> {
        let (point, vect1) = curve_tool::d1(self.curve, x)?;
        let norme_d1 = vect1.magnitude();
        let the_direction = Vec2d::from_points(self.the_circ.location(), &point);
        let squaredir = the_direction.dot(&the_direction);
        let r = self.the_circ.radius();
        let mut fval =
            squaredir - r * r - (the_direction.dot(&vect1)) * (the_direction.dot(&vect1)) / (norme_d1 * norme_d1);
        fval /= self.my_weight;
        Ok(fval)
    }
    /// Values(X); Derivative is its second half.
    fn both(&self, x: f64) -> Result<(f64, f64)> {
        let (point, vect1, vect2) = curve_tool::d2(self.curve, x)?;
        let norme_d1 = vect1.square_magnitude();
        let the_direction = Vec2d::from_points(self.the_circ.location(), &point);
        let squaredir = the_direction.square_magnitude();
        let cp1dott = the_direction.dot(&vect1);
        let r = self.the_circ.radius();
        let mut fval = squaredir - r * r - cp1dott * cp1dott / norme_d1;
        fval /= self.my_weight;
        let mut deriv =
            -2.0 * (cp1dott / norme_d1) * ((the_direction.dot(&vect2)) - cp1dott * vect1.dot(&vect2) / norme_d1);
        deriv /= self.my_weight;
        Ok((fval, deriv))
    }
}

/// Geom2dGcc_FunctionTanCuPnt: zero where the tangent of the curve goes through the point.
pub(super) struct FunctionTanCuPnt<'a> {
    the_curv: &'a Geom2dAdaptorCurve,
    the_point: Pnt2d,
    err: Option<Error>,
}

impl<'a> FunctionTanCuPnt<'a> {
    pub(super) fn new(the_curv: &'a Geom2dAdaptorCurve, the_point: Pnt2d) -> FunctionTanCuPnt<'a> {
        FunctionTanCuPnt {
            the_curv,
            the_point,
            err: None,
        }
    }
    /// Value(X)
    pub(super) fn evaluate(&self, x: f64) -> Result<f64> {
        let (point, vect) = curve_tool::d1(self.the_curv, x)?;
        let norme_d1 = vect.magnitude();
        let the_direction = Vec2d::from_points(&self.the_point, &point);
        let norme_dir = the_direction.magnitude();
        Ok(the_direction.crossed(&vect) / (norme_d1 * norme_dir))
    }
    /// Values(X); Derivative is its second half.
    fn both(&self, x: f64) -> Result<(f64, f64)> {
        let (point, vec1, vec2) = curve_tool::d2(self.the_curv, x)?;
        let the_direction = Vec2d::from_points(&self.the_point, &point);
        let norme_d1 = vec1.magnitude();
        let norme_dir = the_direction.magnitude();
        let fval = the_direction.crossed(&vec1) / (norme_d1 * norme_dir);
        let deriv = the_direction.crossed(&vec2) / (norme_d1 * norme_dir)
            - (the_direction.crossed(&vec1) / (norme_d1 * norme_dir))
                * (vec1.dot(&vec2) / (norme_d1 * norme_d1) + vec1.dot(&the_direction) / (norme_dir * norme_dir));
        Ok((fval, deriv))
    }
}

/// Geom2dGcc_FunctionTanObl: zero where the tangent of the curve has the direction.
pub(super) struct FunctionTanObl<'a> {
    the_curv: &'a Geom2dAdaptorCurve,
    the_direction: Dir2d,
    err: Option<Error>,
}

impl<'a> FunctionTanObl<'a> {
    pub(super) fn new(the_curv: &'a Geom2dAdaptorCurve, the_direction: Dir2d) -> FunctionTanObl<'a> {
        FunctionTanObl {
            the_curv,
            the_direction,
            err: None,
        }
    }
    /// Value(X)
    pub(super) fn evaluate(&self, x: f64) -> Result<f64> {
        let (_, vect) = curve_tool::d1(self.the_curv, x)?;
        let norme_d1 = vect.magnitude();
        Ok(self.the_direction.xy().crossed(vect.xy()) / norme_d1)
    }
    /// Values(X); Derivative is its second half.
    fn both(&self, x: f64) -> Result<(f64, f64)> {
        let (_, vec1, vec2) = curve_tool::d2(self.the_curv, x)?;
        let norme_d1 = vec1.magnitude();
        let dir = self.the_direction.xy();
        let fval = dir.crossed(vec1.xy()) / norme_d1;
        let deriv = dir.crossed(vec2.xy()) / norme_d1 - vec1.xy().dot(vec2.xy()) * dir.crossed(vec1.xy()) / norme_d1;
        Ok((fval, deriv))
    }
}

/// math_FunctionSetRoot(F, Tolerance). Perform throws Standard_DimensionError when it is started from a point with
/// as many numbers as the tolerance and that is not the number of variables; this is found here.
pub(super) fn set_root<F: FunctionSetWithDerivatives>(f: &F, tolerance: &Vector) -> Result<FunctionSetRoot> {
    if f.nb_variables() != tolerance.length() {
        return Err(Error::Dimension);
    }
    Ok(FunctionSetRoot::with_tolerance(f, tolerance, 100))
}

/// math_FunctionSetWithDerivatives from `evaluate` and `jacobian`.
macro_rules! function_set {
    ($($name:ident: $n:expr),*) => {
        $(impl FunctionSet for $name<'_> {
            fn nb_variables(&self) -> i32 {
                $n
            }
            fn nb_equations(&self) -> i32 {
                $n
            }
            fn value(&mut self, x: &Vector, f: &mut Vector) -> bool {
                let r = self.evaluate(x, f);
                self.keep(r).is_some()
            }
        }
        impl FunctionSetWithDerivatives for $name<'_> {
            fn derivatives(&mut self, x: &Vector, d: &mut Matrix) -> bool {
                let r = self.jacobian(x, d);
                self.keep(r).is_some()
            }
            fn values(&mut self, x: &Vector, f: &mut Vector, d: &mut Matrix) -> bool {
                let r = self.values_of(x, f, d);
                self.keep(r).is_some()
            }
        })*
    };
}
function_set!(FunctionTanCuCu: 2, FunctionTanCuCuCu: 3, FunctionTanCuCuOnCu: 4);

/// Geom2dGcc_FunctionTanCuCu: zero where a line touches both arguments.
pub(super) struct FunctionTanCuCu<'a> {
    elems: [Elem<'a>; 2],
    err: Option<Error>,
}

impl<'a> FunctionTanCuCu<'a> {
    pub(super) fn new(c1: Elem<'a>, c2: Elem<'a>) -> FunctionTanCuCu<'a> {
        FunctionTanCuCu {
            elems: [c1, c2],
            err: None,
        }
    }
    /// Value(X, F)
    pub(super) fn evaluate(&self, x: &Vector, fval: &mut Vector) -> Result<()> {
        let (point1, vect11, _) = self.elems[0].d2(x[1])?;
        let (point2, vect21, _) = self.elems[1].d2(x[2])?;
        let norme_d11 = vect11.magnitude();
        let norme_d21 = vect21.magnitude();
        let the_direction = Vec2d::from_points(&point1, &point2);
        let squaredir = the_direction.dot(&the_direction);
        fval[1] = the_direction.crossed(&vect11) / (norme_d11 * squaredir);
        fval[2] = vect11.crossed(&vect21) / (norme_d11 * norme_d21);
        Ok(())
    }
    /// Derivatives(X, D)
    fn jacobian(&self, x: &Vector, deriv: &mut Matrix) -> Result<()> {
        let (point1, vect11, vect12) = self.elems[0].d2(x[1])?;
        let (point2, vect21, vect22) = self.elems[1].d2(x[2])?;
        let norme_d11 = vect11.magnitude();
        let norme_d21 = vect21.magnitude();
        let the_direction = Vec2d::from_points(&point1, &point2);
        let squaredir = the_direction.dot(&the_direction);
        *deriv.value_mut(1, 1) = the_direction.crossed(&vect12) / (norme_d11 * squaredir)
            + (the_direction.crossed(&vect11) * norme_d11 * norme_d11 * vect11.dot(&the_direction))
                / (norme_d11 * norme_d11 * norme_d11 * squaredir * squaredir * squaredir);
        *deriv.value_mut(1, 2) = vect21.crossed(&vect11) / (norme_d11 * squaredir)
            - (the_direction.crossed(&vect11) * norme_d11 * norme_d11 * vect21.dot(&the_direction))
                / (norme_d11 * norme_d11 * norme_d11 * squaredir * squaredir * squaredir);
        *deriv.value_mut(2, 1) = (vect12.crossed(&vect21)) / (norme_d11 * norme_d21)
            - (vect11.crossed(&vect21)) * (vect12.dot(&vect11)) * norme_d21 * norme_d21
                / (norme_d11 * norme_d11 * norme_d11 * norme_d21 * norme_d21 * norme_d21);
        *deriv.value_mut(2, 2) = (vect11.crossed(&vect22)) / (norme_d11 * norme_d21)
            - (vect11.crossed(&vect21)) * (vect22.dot(&vect21)) * norme_d11 * norme_d11
                / (norme_d11 * norme_d11 * norme_d11 * norme_d21 * norme_d21 * norme_d21);
        Ok(())
    }
    fn values_of(&self, x: &Vector, fval: &mut Vector, deriv: &mut Matrix) -> Result<()> {
        self.evaluate(x, fval)?;
        self.jacobian(x, deriv)
    }
}

/// `v / norm`, or zero for a vector without length.
fn unit(v: XY, norm: f64) -> XY {
    if norm >= RESOLUTION {
        v.divided(norm)
    } else {
        XY::new(0.0, 0.0)
    }
}

/// Geom2dGcc_FunctionTanCuCuCu: zero where a circle touches the three arguments.
pub(super) struct FunctionTanCuCuCu<'a> {
    elems: [Elem<'a>; 3],
    err: Option<Error>,
}

impl<'a> FunctionTanCuCuCu<'a> {
    pub(super) fn new(c1: Elem<'a>, c2: Elem<'a>, c3: Elem<'a>) -> FunctionTanCuCuCu<'a> {
        FunctionTanCuCuCu {
            elems: [c1, c2, c3],
            err: None,
        }
    }
    /// Value(X, F)
    pub(super) fn evaluate(&self, x: &Vector, fval: &mut Vector) -> Result<()> {
        let (point1, tan1, _) = self.elems[0].d2(x[1])?;
        let (point2, tan2, _) = self.elems[1].d2(x[2])?;
        let (point3, tan3, _) = self.elems[2].d2(x[3])?;
        // The sides of the triangle of the three points.
        let p1p2 = Vec2d::from_points(&point1, &point2).xy();
        let p2p3 = Vec2d::from_points(&point2, &point3).xy();
        let p3p1 = Vec2d::from_points(&point3, &point1).xy();
        let p1p2 = unit(p1p2, p1p2.modulus());
        let p2p3 = unit(p2p3, p2p3.modulus());
        let p3p1 = unit(p3p1, p3p1.modulus());
        // The normals of the arguments, turned towards the centre of the triangle.
        let normal = |t: &Vec2d| unit(XY::new(-t.y(), t.x()), t.xy().modulus());
        let (nor1, nor2, nor3) = (normal(&tan1), normal(&tan2), normal(&tan3));
        let pcenter = (point1.xy() + point2.xy() + point3.xy()).divided(3.0);
        let sign = |nor: XY, p: &Pnt2d| if nor.dot(pcenter - p.xy()) <= 0.0 { -1.0 } else { 1.0 };
        let (signe1, signe2, signe3) = (sign(nor1, &point1), sign(nor2, &point2), sign(nor3, &point3));
        fval[1] = signe1 * nor1.dot(p1p2) + signe2 * nor2.dot(p1p2);
        fval[2] = signe2 * nor2.dot(p2p3) + signe3 * nor3.dot(p2p3);
        fval[3] = signe3 * nor3.dot(p3p1) + signe1 * nor1.dot(p3p1);
        Ok(())
    }
    /// OCCT's Derivatives says it succeeded and writes nothing.
    fn jacobian(&self, _: &Vector, _: &mut Matrix) -> Result<()> {
        Ok(())
    }
    /// OCCT's Values says it succeeded and writes nothing.
    fn values_of(&self, _: &Vector, _: &mut Vector, _: &mut Matrix) -> Result<()> {
        Ok(())
    }
}

/// Geom2dGcc_FunctionTanCuCuOnCu: zero where a circle around a point of the third argument touches the other two.
pub(super) struct FunctionTanCuCuOnCu<'a> {
    elems: [Elem<'a>; 3],
    first_rad: f64,
    err: Option<Error>,
}

impl<'a> FunctionTanCuCuOnCu<'a> {
    pub(super) fn new(c1: Elem<'a>, c2: Elem<'a>, on: Elem<'a>, first_rad: f64) -> FunctionTanCuCuOnCu<'a> {
        FunctionTanCuCuOnCu {
            elems: [c1, c2, on],
            first_rad,
            err: None,
        }
    }
    /// Value(X, F)
    pub(super) fn evaluate(&self, x: &Vector, fval: &mut Vector) -> Result<()> {
        let (point1, tan1, _) = self.elems[0].d2(x[1])?;
        let (point2, tan2, _) = self.elems[1].d2(x[2])?;
        let (point3, _, _) = self.elems[2].d2(x[3])?;
        let first_rad = self.first_rad;
        let p2p3 = Vec2d::from_points(&point2, &point3);
        let p3p1 = Vec2d::from_points(&point3, &point1);
        let nnor1 = tan1.magnitude();
        let nnor2 = tan2.magnitude();
        fval[1] = (p3p1.dot(&p3p1) - x[4] * x[4]) / (first_rad * first_rad);
        fval[2] = (p2p3.dot(&p2p3) - x[4] * x[4]) / (first_rad * first_rad);
        fval[3] = p3p1.dot(&tan1) / (nnor1 * first_rad);
        fval[4] = p2p3.dot(&tan2) / (nnor2 * first_rad);
        Ok(())
    }
    /// Derivatives(X, D)
    fn jacobian(&self, x: &Vector, deriv: &mut Matrix) -> Result<()> {
        let (point1, tan1, d21) = self.elems[0].d2(x[1])?;
        let (point2, tan2, d22) = self.elems[1].d2(x[2])?;
        let (point3, tan3, _) = self.elems[2].d2(x[3])?;
        let first_rad = self.first_rad;
        let p2p3 = Vec2d::from_points(&point2, &point3);
        let p3p1 = Vec2d::from_points(&point3, &point1);
        let nnor1 = tan1.magnitude();
        let nnor2 = tan2.magnitude();
        *deriv.value_mut(1, 1) = 2.0 * tan1.dot(&p3p1) / (first_rad * first_rad);
        *deriv.value_mut(1, 2) = 0.0;
        *deriv.value_mut(1, 3) = -2.0 * tan3.dot(&p3p1) / (first_rad * first_rad);
        *deriv.value_mut(1, 4) = -2.0 * x[4] / (first_rad * first_rad);
        *deriv.value_mut(2, 1) = 0.0;
        *deriv.value_mut(2, 2) = -2.0 * tan2.dot(&p2p3) / (first_rad * first_rad);
        *deriv.value_mut(2, 3) = 2.0 * tan3.dot(&p2p3) / (first_rad * first_rad);
        *deriv.value_mut(2, 4) = -2.0 * x[4] / (first_rad * first_rad);
        *deriv.value_mut(3, 1) = (p3p1.dot(&d21) + tan1.dot(&tan1)) / (first_rad * nnor1)
            - (p3p1.dot(&tan1) * d21.dot(&tan1)) / (first_rad * nnor1 * nnor1 * nnor1);
        *deriv.value_mut(3, 2) = 0.0;
        *deriv.value_mut(3, 3) = -(tan3.dot(&tan1)) / (first_rad * nnor1);
        *deriv.value_mut(3, 4) = 0.0;
        *deriv.value_mut(4, 1) = 0.0;
        *deriv.value_mut(4, 2) = (p2p3.dot(&d22) - tan2.dot(&tan2)) / (first_rad * nnor2)
            - p2p3.dot(&tan2) * tan2.dot(&d22) / (first_rad * nnor2 * nnor2 * nnor2);
        // OCCT divides by the length of the first tangent, not of the second.
        *deriv.value_mut(4, 3) = tan3.dot(&tan2) / (first_rad * nnor1);
        *deriv.value_mut(4, 4) = 0.0;
        Ok(())
    }
    fn values_of(&self, x: &Vector, fval: &mut Vector, deriv: &mut Matrix) -> Result<()> {
        self.evaluate(x, fval)?;
        self.jacobian(x, deriv)
    }
}
