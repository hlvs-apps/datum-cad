// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The geometry of a `.brep` file, written as text or as bytes: PrintCurve, PrintCurve2d and PrintSurface (compact) of
//! GeomTools, and WriteCurve, WriteCurve2d and WriteSurface of BinTools. Both formats hold the same numbers in the
//! same order; a [`Sink`] knows how one is written.

use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{Curve, GeomCurve, GeomSurface, HCurve, HSurface, Surface};
use occt_gp::{Ax2, Ax22d, Ax3, Dir, Pnt};

/// An ostream of a `.brep` file.
pub(crate) trait Sink {
    /// The number that names the kind of a curve or a surface.
    fn kind(&mut self, k: u8);
    fn degree(&mut self, d: i32);
    fn int(&mut self, i: i32);
    fn boolean(&mut self, b: bool);
    fn real(&mut self, x: f64);
    /// Blanks and line ends, which only the text has.
    fn gap(&mut self, s: &str);
}

fn pnt(p: &Pnt, o: &mut impl Sink) {
    for x in [p.x(), p.y(), p.z()] {
        o.real(x);
        o.gap(" ");
    }
}

fn dir(d: &Dir, o: &mut impl Sink) {
    for x in [d.x(), d.y(), d.z()] {
        o.real(x);
        o.gap(" ");
    }
}

fn xy(x: f64, y: f64, o: &mut impl Sink) {
    for x in [x, y] {
        o.real(x);
        o.gap(" ");
    }
}

fn ax2(a: &Ax2, o: &mut impl Sink) {
    pnt(a.location(), o);
    dir(a.direction(), o);
    dir(a.x_direction(), o);
    dir(a.y_direction(), o);
}

fn ax3(a: &Ax3, o: &mut impl Sink) {
    pnt(a.location(), o);
    dir(a.direction(), o);
    dir(a.x_direction(), o);
    dir(a.y_direction(), o);
}

fn ax22d(a: &Ax22d, o: &mut impl Sink) {
    xy(a.location().x(), a.location().y(), o);
    xy(a.x_direction().x(), a.x_direction().y(), o);
    xy(a.y_direction().x(), a.y_direction().y(), o);
}

/// The first field of an entry.
fn start(k: u8, o: &mut impl Sink) {
    o.kind(k);
    o.gap(" ");
}

/// Numbers with blanks between them, then a line end.
fn line(v: &[f64], o: &mut impl Sink) {
    for (i, x) in v.iter().enumerate() {
        if i > 0 {
            o.gap(" ");
        }
        o.real(*x);
    }
    o.gap("\n");
}

/// A pole's weight.
fn weight(w: Option<f64>, o: &mut impl Sink) {
    if let Some(w) = w {
        o.gap(" ");
        o.real(w);
    }
}

fn flags(v: &[bool], o: &mut impl Sink) {
    for b in v {
        o.boolean(*b);
        o.gap(" ");
    }
}

fn counts(v: &[i32], o: &mut impl Sink) {
    for n in v {
        o.int(*n);
        o.gap(" ");
    }
}

/// The knots of a curve, in one line.
fn knots(k: &[f64], m: &[i32], o: &mut impl Sink) {
    for (k, m) in k.iter().zip(m) {
        o.gap(" ");
        o.real(*k);
        o.gap(" ");
        o.int(*m);
    }
    o.gap("\n");
}

/// The knots of a surface, a line for each.
fn surface_knots(k: &[f64], m: &[i32], o: &mut impl Sink) {
    for (k, m) in k.iter().zip(m) {
        o.real(*k);
        o.gap(" ");
        o.int(*m);
        o.gap("\n");
    }
    o.gap("\n");
}

/// GeomTools_CurveSet::PrintCurve, BinTools_CurveSet::WriteCurve
pub(crate) fn write_curve(c: &HCurve, o: &mut impl Sink) {
    match &**c {
        Curve::Line(l) => {
            start(1, o);
            pnt(l.position().location(), o);
            dir(l.position().direction(), o);
            o.gap("\n");
        }
        Curve::Circle(x) => {
            start(2, o);
            ax2(x.position(), o);
            line(&[x.radius()], o);
        }
        Curve::Ellipse(x) => {
            start(3, o);
            ax2(x.position(), o);
            line(&[x.major_radius(), x.minor_radius()], o);
        }
        Curve::Parabola(x) => {
            start(4, o);
            ax2(x.position(), o);
            line(&[x.focal()], o);
        }
        Curve::Hyperbola(x) => {
            start(5, o);
            ax2(x.position(), o);
            line(&[x.major_radius(), x.minor_radius()], o);
        }
        Curve::Bezier(b) => {
            start(6, o);
            flags(&[b.is_rational()], o);
            o.degree(b.degree());
            o.gap(" ");
            for (i, p) in b.poles().iter().enumerate() {
                pnt(p, o);
                weight(b.weights_opt().filter(|_| b.is_rational()).map(|w| w[i]), o);
                o.gap(" ");
            }
            o.gap("\n");
        }
        Curve::BSpline(b) => {
            start(7, o);
            flags(&[b.is_rational(), b.is_periodic()], o);
            o.gap(" ");
            o.degree(b.degree());
            o.gap(" ");
            counts(&[b.nb_poles(), b.nb_knots()], o);
            for (i, p) in b.poles().iter().enumerate() {
                o.gap(" ");
                pnt(p, o);
                weight(b.weights_opt().filter(|_| b.is_rational()).map(|w| w[i]), o);
            }
            o.gap("\n");
            knots(b.knots(), b.multiplicities(), o);
        }
        Curve::Trimmed(t) => {
            start(8, o);
            line(&[t.first_parameter(), t.last_parameter()], o);
            write_curve(t.basis_curve(), o);
        }
        Curve::Offset(x) => {
            start(9, o);
            line(&[x.offset()], o);
            dir(x.direction(), o);
            o.gap("\n");
            write_curve(x.basis_curve(), o);
        }
    }
}

/// GeomTools_Curve2dSet::PrintCurve2d, BinTools_Curve2dSet::WriteCurve2d
pub(crate) fn write_curve2d(c: &HCurve2d, o: &mut impl Sink) {
    match &**c {
        Curve2d::Line(l) => {
            start(1, o);
            xy(l.location().x(), l.location().y(), o);
            xy(l.direction().x(), l.direction().y(), o);
            o.gap("\n");
        }
        Curve2d::Circle(x) => {
            start(2, o);
            ax22d(x.position(), o);
            line(&[x.radius()], o);
        }
        Curve2d::Ellipse(x) => {
            start(3, o);
            ax22d(x.position(), o);
            line(&[x.major_radius(), x.minor_radius()], o);
        }
        Curve2d::Parabola(x) => {
            start(4, o);
            ax22d(x.position(), o);
            line(&[x.focal()], o);
        }
        Curve2d::Hyperbola(x) => {
            start(5, o);
            ax22d(x.position(), o);
            line(&[x.major_radius(), x.minor_radius()], o);
        }
        Curve2d::Bezier(b) => {
            start(6, o);
            flags(&[b.is_rational()], o);
            o.degree(b.degree());
            o.gap(" ");
            for (i, p) in b.poles().iter().enumerate() {
                xy(p.x(), p.y(), o);
                weight(b.weights_opt().filter(|_| b.is_rational()).map(|w| w[i]), o);
                o.gap(" ");
            }
            o.gap("\n");
        }
        Curve2d::BSpline(b) => {
            start(7, o);
            flags(&[b.is_rational(), b.is_periodic()], o);
            o.gap(" ");
            o.degree(b.degree());
            o.gap(" ");
            counts(&[b.nb_poles(), b.nb_knots()], o);
            for (i, p) in b.poles().iter().enumerate() {
                o.gap(" ");
                xy(p.x(), p.y(), o);
                weight(b.weights_opt().filter(|_| b.is_rational()).map(|w| w[i]), o);
            }
            o.gap("\n");
            knots(b.knots(), b.multiplicities(), o);
        }
        Curve2d::Trimmed(t) => {
            start(8, o);
            line(&[t.first_parameter(), t.last_parameter()], o);
            write_curve2d(t.basis_curve(), o);
        }
        Curve2d::Offset(x) => {
            start(9, o);
            line(&[x.offset()], o);
            write_curve2d(x.basis_curve(), o);
        }
        // OCCT writes nothing either.
        Curve2d::Other(_) => {}
    }
}

/// GeomTools_SurfaceSet::PrintSurface, BinTools_SurfaceSet::WriteSurface
pub(crate) fn write_surface(s: &HSurface, o: &mut impl Sink) {
    match &**s {
        Surface::Plane(x) => {
            start(1, o);
            ax3(x.position(), o);
            o.gap("\n");
        }
        Surface::Cylinder(x) => {
            start(2, o);
            ax3(x.position(), o);
            line(&[x.radius()], o);
        }
        Surface::Cone(x) => {
            start(3, o);
            ax3(x.position(), o);
            line(&[x.ref_radius()], o);
            line(&[x.semi_angle()], o);
        }
        Surface::Sphere(x) => {
            start(4, o);
            ax3(x.position(), o);
            line(&[x.radius()], o);
        }
        Surface::Torus(x) => {
            start(5, o);
            ax3(x.position(), o);
            line(&[x.major_radius(), x.minor_radius()], o);
        }
        Surface::LinearExtrusion(x) => {
            start(6, o);
            dir(x.direction(), o);
            o.gap("\n");
            write_curve(x.basis_curve(), o);
        }
        Surface::Revolution(x) => {
            start(7, o);
            pnt(x.location(), o);
            dir(x.direction(), o);
            o.gap("\n");
            write_curve(x.basis_curve(), o);
        }
        Surface::Bezier(b) => {
            let rational = b.is_u_rational() || b.is_v_rational();
            start(8, o);
            flags(&[b.is_u_rational(), b.is_v_rational()], o);
            for d in [b.u_degree(), b.v_degree()] {
                o.degree(d);
                o.gap(" ");
            }
            for i in 1..=b.nb_u_poles() {
                for j in 1..=b.nb_v_poles() {
                    pnt(&b.pole(i, j).expect("a pole of the surface"), o);
                    weight(rational.then(|| b.weight(i, j).expect("a pole of the surface")), o);
                    o.gap(" ");
                }
                o.gap("\n");
            }
            o.gap("\n");
        }
        Surface::BSpline(b) => {
            let rational = b.is_u_rational() || b.is_v_rational();
            start(9, o);
            flags(&[b.is_u_rational(), b.is_v_rational(), b.is_u_periodic(), b.is_v_periodic()], o);
            for d in [b.u_degree(), b.v_degree()] {
                o.degree(d);
                o.gap(" ");
            }
            counts(&[b.nb_u_poles(), b.nb_v_poles(), b.nb_u_knots(), b.nb_v_knots()], o);
            for i in 1..=b.nb_u_poles() {
                for j in 1..=b.nb_v_poles() {
                    pnt(&b.pole(i, j).expect("a pole of the surface"), o);
                    weight(rational.then(|| b.weight(i, j).expect("a pole of the surface")), o);
                    o.gap(" ");
                }
                o.gap("\n");
            }
            o.gap("\n");
            surface_knots(b.u_knots(), b.u_multiplicities(), o);
            surface_knots(b.v_knots(), b.v_multiplicities(), o);
        }
        Surface::RectangularTrimmed(t) => {
            let (u1, u2, v1, v2) = t.bounds();
            start(10, o);
            line(&[u1, u2, v1, v2], o);
            write_surface(t.basis_surface(), o);
        }
        Surface::Offset(x) => {
            start(11, o);
            line(&[x.offset()], o);
            write_surface(x.basis_surface(), o);
        }
    }
}
