// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomConvert_Units: curves in the parameters of a surface, turned over from the units of the kernel to those of a file
//! and back.

use occt_geom::geom2d::{Curve2d, GeomCurve2d};
use occt_geom::{Result, Surface};
use occt_gp::{gp2d, Dir2d, GTrsf2d, Pnt2d, Trsf2d};

use crate::geom2d_convert::curve_to_bspline_curve;
use crate::ParameterisationType::TgtThetaOver2;

/// The factors of a direction with angles and of one with lengths: `None` if the parameters of the surface have no unit.
/// `cone` is the factor along a cone, whose parameter in a file goes along the axis.
fn factors(surface: &Surface, angle: f64, length: f64, cone: impl Fn(f64) -> f64) -> Option<(f64, f64)> {
    match surface {
        Surface::Sphere(_) | Surface::Torus(_) => Some((angle, angle)),
        Surface::Cylinder(_) => Some((angle, length)),
        Surface::Revolution(_) => Some((angle, 1.)),
        Surface::Cone(s) => Some((angle, cone(s.semi_angle().cos()))),
        Surface::Plane(_) => Some((length, length)),
        _ => None,
    }
}

/// Parabolas, hyperbolas, Bezier curves and trimmed curves stay as they are, as in OCCT.
fn convert(curve: &Curve2d, on_plane: bool, u_fact: f64, v_fact: f64) -> Result<Curve2d> {
    let round = matches!(curve, Curve2d::Circle(_) | Curve2d::Ellipse(_));
    let mut curve = curve.clone();
    if round && on_plane {
        let mut t = Trsf2d::default();
        t.set_scale(&gp2d::ORIGIN2D, u_fact);
        curve.transform(&t)?;
        return Ok(curve);
    }
    if round {
        curve = Curve2d::BSpline(curve_to_bspline_curve(&curve, TgtThetaOver2)?);
    }
    match &mut curve {
        Curve2d::Line(line) => {
            let (location, direction) = (*line.location(), *line.direction());
            line.set_location(Pnt2d::new(location.x() * u_fact, location.y() * v_fact));
            line.set_direction(Dir2d::new(direction.x() * u_fact, direction.y() * v_fact)?);
        }
        Curve2d::BSpline(spline) => {
            let (mut in_u, mut in_v) = (GTrsf2d::default(), GTrsf2d::default());
            in_u.set_affinity(&gp2d::OY2D, u_fact);
            in_v.set_affinity(&gp2d::OX2D, v_fact);
            for i in 1..=spline.nb_poles() {
                let mut xy = spline.pole(i)?.0;
                in_u.transforms(&mut xy);
                in_v.transforms(&mut xy);
                spline.set_pole(i, Pnt2d(xy))?;
            }
        }
        _ => {}
    }
    Ok(curve)
}

/// RadianToDegree: from the units of the kernel to those of a file. `length_factor`: the millimetres in its unit.
pub fn radian_to_degree(curve: &Curve2d, surface: &Surface, length_factor: f64, factor_radian_degree: f64) -> Result<Curve2d> {
    let length = 1. / length_factor;
    match factors(surface, factor_radian_degree, length, |cos| length * cos) {
        Some((u, v)) => convert(curve, matches!(surface, Surface::Plane(_)), u, v),
        None => Ok(curve.clone()),
    }
}

/// DegreeToRadian: from the units of a file to those of the kernel.
pub fn degree_to_radian(curve: &Curve2d, surface: &Surface, length_factor: f64, factor_degree_radian: f64) -> Result<Curve2d> {
    match factors(surface, factor_degree_radian, length_factor, |cos| length_factor / cos) {
        Some((u, v)) => convert(curve, matches!(surface, Surface::Plane(_)), u, v),
        None => Ok(curve.clone()),
    }
}

/// MirrorPCurve: the curve on the other side of the axis of the first parameter.
pub fn mirror_pcurve(curve: &Curve2d) -> Result<Curve2d> {
    let mut t = Trsf2d::default();
    t.set_mirror_ax2d(&gp2d::OX2D);
    let mut mirrored = curve.clone();
    mirrored.transform(&t)?;
    Ok(mirrored)
}
