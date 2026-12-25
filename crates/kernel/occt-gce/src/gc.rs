// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GC: GC_MakeArcOfCircle.cxx, MakeArcOfCircle2d, MakeArcOfEllipse, MakeArcOfEllipse2d, MakeArcOfHyperbola,
//! MakeArcOfHyperbola2d, MakeArcOfParabola, MakeArcOfParabola2d, MakeCircle, MakeCircle2d, MakeConicalSurface,
//! MakeCylindricalSurface, MakeEllipse, MakeEllipse2d, MakeHyperbola, MakeHyperbola2d, MakeLine, MakeLine2d,
//! MakeParabola2d, MakePlane, MakeSegment, MakeSegment2d, MakeTrimmedCone and MakeTrimmedCylinder.
//!
//! GC's transformations are gp's in a handle, so [`crate::gce`]'s do for them. A constructor that only puts a gp shape
//! into a handle is left out where the Geom type has it: GC_MakeCircle(gp_Circ) is `Circle::from_circ`.

use crate::error::{Error, Result};
use crate::gce::{self, nearest_middle, RESOLUTION};
pub use crate::gce::{
    MakeMirror, MakeMirror2d, MakeRotation, MakeRotation2d, MakeScale, MakeScale2d, MakeTranslation, MakeTranslation2d,
};
use occt_extrema::ext_pelc::ExtPElC;
use occt_extrema2::ext_elc::ExtElC;
use occt_geom::geom2d::{Circle2d, Curve2d, Ellipse2d, Hyperbola2d, Line2d, Parabola2d, TrimmedCurve2d};
use occt_geom::{
    Circle, ConicalSurface, Curve, CylindricalSurface, Ellipse, Hyperbola, Line, Parabola, Plane,
    RectangularTrimmedSurface, Surface, TrimmedCurve,
};
use occt_gp::{
    elclib, Ax1, Ax2, Ax22d, Ax2d, Circ, Circ2d, Cone, Cylinder, Dir, Dir2d, Elips, Elips2d, Hypr, Hypr2d, Lin, Lin2d,
    Parab, Parab2d, Pln, Pnt, Pnt2d, Vec2d, Vec3,
};
use occt_intana::ana2d::AnaIntersection;
use std::f64::consts::PI;
use std::sync::Arc;

/// Geom_TrimmedCurve(C, U1, U2, Sense)
fn trimmed(c: Curve, u1: f64, u2: f64, sense: bool) -> Result<TrimmedCurve> {
    Ok(TrimmedCurve::new(Arc::new(c), u1, u2, sense, true)?)
}
/// Geom2d_TrimmedCurve(C, U1, U2, Sense)
fn trimmed_2d(c: Curve2d, u1: f64, u2: f64, sense: bool) -> Result<TrimmedCurve2d> {
    Ok(TrimmedCurve2d::new(Arc::new(c), u1, u2, sense, true)?)
}

/// The constructors that cut an arc from a conic: between two points, from a point to a parameter, between two
/// parameters.
macro_rules! arc {
    ($name:ident, $conic:ident, $pnt:ident, $parameter:path, $make:expr, $cut:ident -> $ret:ident) => {
        impl $name {
            /// From the first point to the second, in the sense of the curve or against it.
            pub fn between(curve: &$conic, p1: &$pnt, p2: &$pnt, sense: bool) -> Result<$ret> {
                $name::between_parameters(curve, $parameter(curve, p1), $parameter(curve, p2), sense)
            }
            /// From the point to the parameter.
            pub fn from_point(curve: &$conic, p: &$pnt, alpha: f64, sense: bool) -> Result<$ret> {
                $name::between_parameters(curve, $parameter(curve, p), alpha, sense)
            }
            /// From the first parameter to the second.
            pub fn between_parameters(curve: &$conic, alpha1: f64, alpha2: f64, sense: bool) -> Result<$ret> {
                $cut($make(curve), alpha1, alpha2, sense)
            }
        }
    };
}

/// GC_MakeArcOfCircle
pub struct MakeArcOfCircle;
arc!(MakeArcOfCircle, Circ, Pnt, elclib::parameter_circ, |c| Curve::Circle(Circle::from_circ(c)), trimmed -> TrimmedCurve);

impl MakeArcOfCircle {
    /// From the first point over the second to the third.
    pub fn pnt_pnt_pnt(p1: &Pnt, p2: &Pnt, p3: &Pnt) -> Result<TrimmedCurve> {
        let c = gce::MakeCirc::pnt_pnt_pnt(p1, p2, p3)?;
        MakeArcOfCircle::between_parameters(&c, 0.0, elclib::parameter_circ(&c, p3), true)
    }
    /// From the first point, where it has the tangent `v`, to the second.
    pub fn pnt_vec_pnt(p1: &Pnt, v: &Vec3, p2: &Pnt) -> Result<TrimmedCurve> {
        let dir = *gce::MakeLin::pnt_pnt(p1, p2)?.direction();
        let dbid = Dir::from_vec(*v)?;
        let daxe = dbid.crossed(&dir)?;
        let middle = Pnt::new(
            (p1.x() + p2.x()) / 2.0,
            (p1.y() + p2.y()) / 2.0,
            (p1.z() + p2.z()) / 2.0,
        );
        let bis = Lin::from_pnt_dir(middle, daxe.crossed(&dir)?);
        let d = dbid.crossed(&daxe)?;
        let norm = Lin::from_pnt_dir(*p1, d);
        let center = nearest_middle(&ExtElC::lin_lin(&bis, &norm))?;
        let rad = (center.distance(p1) + center.distance(p2)) / 2.0;
        MakeArcOfCircle::between(&Circ::new(Ax2::new(center, daxe, d)?, rad)?, p1, p2, true)
    }
}

/// GC_MakeArcOfCircle2d
pub struct MakeArcOfCircle2d;
arc!(MakeArcOfCircle2d, Circ2d, Pnt2d, elclib::parameter_circ2d, |c| Curve2d::Circle(Circle2d::from_circ2d(c)), trimmed_2d -> TrimmedCurve2d);

impl MakeArcOfCircle2d {
    /// From the first point over the second to the third.
    pub fn pnt_pnt_pnt(p1: &Pnt2d, p2: &Pnt2d, p3: &Pnt2d) -> Result<TrimmedCurve2d> {
        MakeArcOfCircle2d::between(&gce::MakeCirc2d::pnt_pnt_pnt(p1, p2, p3)?, p1, p3, true)
    }
    /// From the first point, where it has the tangent `v`, to the second.
    pub fn pnt_vec_pnt(p1: &Pnt2d, v: &Vec2d, p2: &Pnt2d) -> Result<TrimmedCurve2d> {
        let dir = *gce::MakeLin2d::pnt_pnt(p1, p2)?.direction();
        let middle = Pnt2d::new((p1.x() + p2.x()) / 2.0, (p1.y() + p2.y()) / 2.0);
        let bis = Lin2d::new(middle, Dir2d::new(-dir.y(), dir.x())?);
        let norm = Lin2d::new(*p1, Dir2d::new(-v.y(), v.x())?);
        let intp = AnaIntersection::lin_lin(&bis, &norm);
        if !intp.is_done() || intp.is_empty()? {
            return Err(Error::ConfusedPoints);
        }
        let center = *intp.point(1)?.value();
        let rad = (center.distance(p1) + center.distance(p2)) / 2.0;
        let cir = gce::MakeCirc2d::pnt_radius(&center, rad, true)?;
        MakeArcOfCircle2d::between(&cir, p1, p2, v.crossed(&Vec2d::from_dir(&dir)) > 0.0)
    }
}

/// GC_MakeArcOfEllipse
pub struct MakeArcOfEllipse;
arc!(MakeArcOfEllipse, Elips, Pnt, elclib::parameter_elips, |c| Curve::Ellipse(Ellipse::from_elips(c)), trimmed -> TrimmedCurve);

/// GC_MakeArcOfEllipse2d
pub struct MakeArcOfEllipse2d;

impl MakeArcOfEllipse2d {
    /// From the first point to the second, in the sense of the curve or against it.
    pub fn between(curve: &Elips2d, p1: &Pnt2d, p2: &Pnt2d, sense: bool) -> Result<TrimmedCurve2d> {
        let alpha1 = elclib::parameter_elips2d(curve, p1)?;
        MakeArcOfEllipse2d::between_parameters(curve, alpha1, elclib::parameter_elips2d(curve, p2)?, sense)
    }
    /// From the point to the parameter.
    pub fn from_point(curve: &Elips2d, p: &Pnt2d, alpha: f64, sense: bool) -> Result<TrimmedCurve2d> {
        MakeArcOfEllipse2d::between_parameters(curve, elclib::parameter_elips2d(curve, p)?, alpha, sense)
    }
    /// From the first parameter to the second.
    pub fn between_parameters(curve: &Elips2d, alpha1: f64, alpha2: f64, sense: bool) -> Result<TrimmedCurve2d> {
        trimmed_2d(Curve2d::Ellipse(Ellipse2d::from_elips2d(curve)), alpha1, alpha2, sense)
    }
}

/// GC_MakeArcOfHyperbola
pub struct MakeArcOfHyperbola;
arc!(MakeArcOfHyperbola, Hypr, Pnt, elclib::parameter_hypr, |c| Curve::Hyperbola(Hyperbola::from_hypr(c)), trimmed -> TrimmedCurve);

/// GC_MakeArcOfHyperbola2d
pub struct MakeArcOfHyperbola2d;
arc!(MakeArcOfHyperbola2d, Hypr2d, Pnt2d, elclib::parameter_hypr2d, |c| Curve2d::Hyperbola(Hyperbola2d::from_hypr2d(c)), trimmed_2d -> TrimmedCurve2d);

/// GC_MakeArcOfParabola
pub struct MakeArcOfParabola;
arc!(MakeArcOfParabola, Parab, Pnt, elclib::parameter_parab, |c| Curve::Parabola(Parabola::from_parab(c)), trimmed -> TrimmedCurve);

/// GC_MakeArcOfParabola2d
pub struct MakeArcOfParabola2d;
arc!(MakeArcOfParabola2d, Parab2d, Pnt2d, elclib::parameter_parab2d, |c| Curve2d::Parabola(Parabola2d::from_parab2d(c)), trimmed_2d -> TrimmedCurve2d);

/// Classes that put a shape of gce into a handle.
macro_rules! forward {
    ($(#[$doc:meta])* $name:ident: $class:ident -> $ret:ident by $make:expr; $($fun:ident($($arg:ident: $ty:ty),*);)*) => {
        $(#[$doc])*
        pub struct $name;

        impl $name {
            $(
            #[doc = concat!("[`gce::", stringify!($class), "::", stringify!($fun), "`]")]
            pub fn $fun($($arg: $ty),*) -> Result<$ret> {
                Ok($make(&gce::$class::$fun($($arg),*)?))
            })*
        }
    };
}
forward! {
    /// GC_MakeCircle
    MakeCircle: MakeCirc -> Circle by Circle::from_circ;
    ax2(a2: &Ax2, radius: f64);
    circ_pnt(circ: &Circ, point: &Pnt);
    circ_dist(circ: &Circ, dist: f64);
    pnt_pnt_pnt(p1: &Pnt, p2: &Pnt, p3: &Pnt);
    pnt_dir(point: &Pnt, norm: &Dir, radius: f64);
    pnt_pnt(point: &Pnt, pt_axis: &Pnt, radius: f64);
    ax1(axis: &Ax1, radius: f64);
}
forward! {
    /// GC_MakeCircle2d
    MakeCircle2d: MakeCirc2d -> Circle2d by Circle2d::from_circ2d;
    ax2d(a: &Ax2d, radius: f64, sense: bool);
    ax22d(a: &Ax22d, radius: f64);
    circ_pnt(circ: &Circ2d, point: &Pnt2d);
    circ_dist(circ: &Circ2d, dist: f64);
    pnt_pnt_pnt(p1: &Pnt2d, p2: &Pnt2d, p3: &Pnt2d);
    pnt_radius(point: &Pnt2d, radius: f64, sense: bool);
    pnt_pnt(center: &Pnt2d, point: &Pnt2d, sense: bool);
}
forward! {
    /// GC_MakeConicalSurface
    MakeConicalSurface: MakeCone -> ConicalSurface by ConicalSurface::from_cone;
    ax2(a2: &Ax2, ang: f64, radius: f64);
    pnt_pnt_pnt_pnt(p1: &Pnt, p2: &Pnt, p3: &Pnt, p4: &Pnt);
    pnt_pnt(p1: &Pnt, p2: &Pnt, r1: f64, r2: f64);
}
forward! {
    /// GC_MakeCylindricalSurface
    MakeCylindricalSurface: MakeCylinder -> CylindricalSurface by CylindricalSurface::from_cylinder;
    ax2(a2: &Ax2, radius: f64);
    ax1(a1: &Ax1, radius: f64);
    circ(circ: &Circ);
    pnt_pnt_pnt(p1: &Pnt, p2: &Pnt, p3: &Pnt);
    cylinder_pnt(cyl: &Cylinder, point: &Pnt);
}
forward! {
    /// GC_MakeEllipse2d
    MakeEllipse2d: MakeElips2d -> Ellipse2d by Ellipse2d::from_elips2d;
    ax22d(axis: &Ax22d, major_radius: f64, minor_radius: f64);
    ax2d(major_axis: &Ax2d, major_radius: f64, minor_radius: f64, sense: bool);
    pnt_pnt_pnt(s1: &Pnt2d, s2: &Pnt2d, center: &Pnt2d);
}
forward! {
    /// GC_MakeHyperbola
    MakeHyperbola: MakeHypr -> Hyperbola by Hyperbola::from_hypr;
    ax2(a2: &Ax2, major_radius: f64, minor_radius: f64);
    pnt_pnt_pnt(s1: &Pnt, s2: &Pnt, center: &Pnt);
}
forward! {
    /// GC_MakeHyperbola2d
    MakeHyperbola2d: MakeHypr2d -> Hyperbola2d by Hyperbola2d::from_hypr2d;
    ax2d(major_axis: &Ax2d, major_radius: f64, minor_radius: f64, sense: bool);
    ax22d(axis: &Ax22d, major_radius: f64, minor_radius: f64);
    pnt_pnt_pnt(s1: &Pnt2d, s2: &Pnt2d, center: &Pnt2d);
}

impl MakeCylindricalSurface {
    /// The cylinder at a distance *inside* another one: OCCT takes `dist` off the radius here, where
    /// gce_MakeCylinder adds it.
    pub fn cylinder_dist(cyl: &Cylinder, dist: f64) -> Result<CylindricalSurface> {
        let mut c = *cyl;
        c.set_radius((cyl.radius() - dist).abs())?;
        Ok(CylindricalSurface::from_cylinder(&c))
    }
}

/// GC_MakeEllipse
pub struct MakeEllipse;

impl MakeEllipse {
    pub fn ax2(a2: &Ax2, major_radius: f64, minor_radius: f64) -> Result<Ellipse> {
        if minor_radius < 0.0 {
            Err(Error::NegativeRadius)
        } else if major_radius < minor_radius {
            Err(Error::InvertAxis)
        } else {
            Ok(Ellipse::from_elips(&Elips::new(*a2, major_radius, minor_radius)?))
        }
    }
    /// [`gce::MakeElips::pnt_pnt_pnt`]
    pub fn pnt_pnt_pnt(s1: &Pnt, s2: &Pnt, center: &Pnt) -> Result<Ellipse> {
        Ok(Ellipse::from_elips(&gce::MakeElips::pnt_pnt_pnt(s1, s2, center)?))
    }
}

/// GC_MakeLine
pub struct MakeLine;

impl MakeLine {
    /// [`gce::MakeLin::pnt_pnt`]
    pub fn pnt_pnt(p1: &Pnt, p2: &Pnt) -> Result<Line> {
        Ok(Line::from_lin(&gce::MakeLin::pnt_pnt(p1, p2)?))
    }
    /// [`gce::MakeLin::lin_pnt`]
    pub fn lin_pnt(lin: &Lin, point: &Pnt) -> Line {
        Line::from_lin(&gce::MakeLin::lin_pnt(lin, point))
    }
}

/// GC_MakeLine2d
pub struct MakeLine2d;

impl MakeLine2d {
    /// [`gce::MakeLin2d::pnt_pnt`]
    pub fn pnt_pnt(p1: &Pnt2d, p2: &Pnt2d) -> Result<Line2d> {
        Ok(Line2d::from_lin2d(&gce::MakeLin2d::pnt_pnt(p1, p2)?))
    }
    /// [`gce::MakeLin2d::lin_pnt`]
    pub fn lin_pnt(lin: &Lin2d, point: &Pnt2d) -> Line2d {
        Line2d::from_lin2d(&gce::MakeLin2d::lin_pnt(lin, point))
    }
    /// [`gce::MakeLin2d::lin_dist`]
    pub fn lin_dist(lin: &Lin2d, dist: f64) -> Line2d {
        Line2d::from_lin2d(&gce::MakeLin2d::lin_dist(lin, dist))
    }
}

/// GC_MakeParabola2d
pub struct MakeParabola2d;

impl MakeParabola2d {
    /// [`gce::MakeParab2d::ax2d`]
    pub fn ax2d(mirror_axis: &Ax2d, focal: f64, sense: bool) -> Result<Parabola2d> {
        Ok(Parabola2d::from_parab2d(&gce::MakeParab2d::ax2d(
            mirror_axis,
            focal,
            sense,
        )?))
    }
    /// [`gce::MakeParab2d::ax22d`]
    pub fn ax22d(axis: &Ax22d, focal: f64) -> Result<Parabola2d> {
        Ok(Parabola2d::from_parab2d(&gce::MakeParab2d::ax22d(axis, focal)?))
    }
    /// From the directrix and the focus.
    pub fn ax2d_pnt(d: &Ax2d, f: &Pnt2d, sense: bool) -> Parabola2d {
        Parabola2d::from_parab2d(&gce::MakeParab2d::ax2d_pnt(d, f, sense))
    }
    /// With its focus at `s1` and its vertex at `o`.
    pub fn pnt_pnt(s1: &Pnt2d, o: &Pnt2d) -> Result<Parabola2d> {
        Ok(Parabola2d::from_parab2d(&gce::MakeParab2d::pnt_pnt(s1, o, true)?))
    }
}

/// GC_MakePlane
pub struct MakePlane;

impl MakePlane {
    /// a x + b y + c z + d = 0
    pub fn coefficients(a: f64, b: f64, c: f64, d: f64) -> Result<Plane> {
        if (a * a + b * b + c * c).sqrt() <= RESOLUTION {
            return Err(Error::BadEquation);
        }
        Ok(Plane::from_pln(&Pln::from_coefficients(a, b, c, d)?))
    }
    /// [`gce::MakePln::pnt_pnt_pnt`]
    pub fn pnt_pnt_pnt(p1: &Pnt, p2: &Pnt, p3: &Pnt) -> Result<Plane> {
        Ok(Plane::from_pln(&gce::MakePln::pnt_pnt_pnt(p1, p2, p3)?))
    }
    /// [`gce::MakePln::pln_dist`]
    pub fn pln_dist(pl: &Pln, dist: f64) -> Result<Plane> {
        Ok(Plane::from_pln(&gce::MakePln::pln_dist(pl, dist)?))
    }
    /// [`gce::MakePln::pln_pnt`]
    pub fn pln_pnt(pl: &Pln, point: &Pnt) -> Result<Plane> {
        Ok(Plane::from_pln(&gce::MakePln::pln_pnt(pl, point)?))
    }
    /// [`gce::MakePln::ax1`]
    pub fn ax1(axis: &Ax1) -> Plane {
        Plane::from_pln(&gce::MakePln::ax1(axis))
    }
}

/// GC_MakeSegment
pub struct MakeSegment;

impl MakeSegment {
    /// From the first point to the second. Points that are the same are an error, as OCCT throws StdFail_NotDone.
    pub fn pnt_pnt(p1: &Pnt, p2: &Pnt) -> Result<TrimmedCurve> {
        trimmed(Curve::Line(MakeLine::pnt_pnt(p1, p2)?), 0.0, p1.distance(p2), true)
    }
    /// On the line from the point to the parameter.
    pub fn lin_pnt(line: &Lin, point: &Pnt, u: f64) -> Result<TrimmedCurve> {
        MakeSegment::lin(line, elclib::parameter_lin(line, point), u)
    }
    /// On the line between two points.
    pub fn lin_pnt_pnt(line: &Lin, p1: &Pnt, p2: &Pnt) -> Result<TrimmedCurve> {
        MakeSegment::lin(line, elclib::parameter_lin(line, p1), elclib::parameter_lin(line, p2))
    }
    /// On the line between two parameters.
    pub fn lin(line: &Lin, u1: f64, u2: f64) -> Result<TrimmedCurve> {
        trimmed(Curve::Line(Line::from_lin(line)), u1, u2, true)
    }
}

/// GC_MakeSegment2d
pub struct MakeSegment2d;

impl MakeSegment2d {
    /// From the point in the direction as far as to the second point.
    pub fn pnt_dir_pnt(p1: &Pnt2d, v: &Dir2d, p2: &Pnt2d) -> Result<TrimmedCurve2d> {
        let line = Lin2d::new(*p1, *v);
        let ulast = elclib::parameter_lin2d(&line, p2);
        if ulast.abs() > RESOLUTION {
            MakeSegment2d::lin(&line, 0.0, ulast)
        } else {
            Err(Error::ConfusedPoints)
        }
    }
    /// From the first point to the second.
    pub fn pnt_pnt(p1: &Pnt2d, p2: &Pnt2d) -> Result<TrimmedCurve2d> {
        let dist = p1.distance(p2);
        if dist > RESOLUTION {
            trimmed_2d(Curve2d::Line(MakeLine2d::pnt_pnt(p1, p2)?), 0.0, dist, true)
        } else {
            Err(Error::ConfusedPoints)
        }
    }
    /// On the line from the point to the parameter.
    pub fn lin_pnt(line: &Lin2d, point: &Pnt2d, u: f64) -> Result<TrimmedCurve2d> {
        MakeSegment2d::lin(line, elclib::parameter_lin2d(line, point), u)
    }
    /// On the line between two points.
    pub fn lin_pnt_pnt(line: &Lin2d, p1: &Pnt2d, p2: &Pnt2d) -> Result<TrimmedCurve2d> {
        MakeSegment2d::lin(
            line,
            elclib::parameter_lin2d(line, p1),
            elclib::parameter_lin2d(line, p2),
        )
    }
    /// On the line between two parameters.
    pub fn lin(line: &Lin2d, u1: f64, u2: f64) -> Result<TrimmedCurve2d> {
        trimmed_2d(Curve2d::Line(Line2d::from_lin2d(line)), u1, u2, true)
    }
}

/// Geom_RectangularTrimmedSurface once around and `height` along.
fn once_around(s: Surface, height: f64) -> Result<RectangularTrimmedSurface> {
    Ok(RectangularTrimmedSurface::new(
        Arc::new(s),
        0.0,
        2.0 * PI,
        0.0,
        height,
        true,
        true,
    )?)
}

/// GC_MakeTrimmedCone
pub struct MakeTrimmedCone;

impl MakeTrimmedCone {
    /// Around the line through `p1` and `p2`, from `p3` to `p4`.
    pub fn pnt_pnt_pnt_pnt(p1: &Pnt, p2: &Pnt, p3: &Pnt, p4: &Pnt) -> Result<RectangularTrimmedSurface> {
        let cone: Cone = gce::MakeCone::pnt_pnt_pnt_pnt(p1, p2, p3, p4)?;
        let l1 = Lin::from_pnt_dir(*p1, Dir::from_xyz(p2.xyz() - p1.xyz())?);
        let foot = |p: &Pnt| -> Result<Pnt> {
            let mut ext = ExtPElC::new();
            ext.perform_lin(p, &l1, 1.0e-7, -2.0e100, 2.0e100);
            Ok(ext.point(1)?.value())
        };
        let d = foot(p4)?.distance(&foot(p3)?) / cone.semi_angle().cos();
        once_around(Surface::Cone(ConicalSurface::from_cone(&cone)), d)
    }
    /// From the radius `r1` at `p1` to `r2` at `p2`.
    pub fn pnt_pnt(p1: &Pnt, p2: &Pnt, r1: f64, r2: f64) -> Result<RectangularTrimmedSurface> {
        let cone = gce::MakeCone::pnt_pnt(p1, p2, r1, r2)?;
        let d = p2.distance(p1) / cone.semi_angle().cos();
        once_around(Surface::Cone(ConicalSurface::from_cone(&cone)), d)
    }
}

/// GC_MakeTrimmedCylinder
pub struct MakeTrimmedCylinder;

impl MakeTrimmedCylinder {
    /// Around the line from `p1` to `p2`, as long as it, through `p3`.
    pub fn pnt_pnt_pnt(p1: &Pnt, p2: &Pnt, p3: &Pnt) -> Result<RectangularTrimmedSurface> {
        let cyl = MakeCylindricalSurface::pnt_pnt_pnt(p1, p2, p3)?;
        once_around(Surface::Cylinder(cyl), p2.distance(p1))
    }
    /// On the circle.
    pub fn circ(circ: &Circ, height: f64) -> Result<RectangularTrimmedSurface> {
        once_around(Surface::Cylinder(MakeCylindricalSurface::circ(circ)?), height)
    }
    /// Around the axis.
    pub fn ax1(a1: &Ax1, radius: f64, height: f64) -> Result<RectangularTrimmedSurface> {
        once_around(Surface::Cylinder(MakeCylindricalSurface::ax1(a1, radius)?), height)
    }
}
