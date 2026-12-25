// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Bisector_BisecAna: the bisector of lines, circles and points, which is a line or a conic.

use std::any::Any;
use std::f64::consts::PI;
use std::sync::Arc;

use occt_geom::geom2d::{
    Circle2d, Curve2d, Ellipse2d, GeomCurve2d, Hyperbola2d, Line2d, OtherGeomCurve2d, Parabola2d, TrimmedCurve2d,
};
use occt_geom::{Curve2dD1, Curve2dD2, Curve2dD3, Shape};
use occt_gp::{elclib, precision, Circ2d, D2d, Dir2d, Lin2d, Pnt2d, Trsf2d, Vec2d, XY};

use super::JoinType;
use crate::gcc_ana::{lin_pnt_2d_bisec, pnt_2d_bisec, Bisec as GccBisec, Circ2dBisec, CircLin2dBisec, CircPnt2dBisec};
use crate::{Error, Result};

/// Bisector_BisecAna. The parameters are those of the line or conic; the trim shows the part that counts.
#[derive(Debug, Clone)]
pub struct BisecAna {
    bisector: TrimmedCurve2d,
}

/// What Bisector_BisecAna::Distance finds out about a solution.
struct Placed {
    distance: f64,
    parameter: f64,
    sense: bool,
    status: bool,
}

/// The sector a bisector has to start in.
#[derive(Clone, Copy)]
struct Sector {
    point: Pnt2d,
    first: Vec2d,
    second: Vec2d,
    reference: Vec2d,
    /// The reference decides even where the vectors do.
    by_reference: bool,
    direction: f64,
}

/// Distance: how far the point is from the bisector, and which way along it the sector lies. With `sense` true only
/// the status is wanted: does the curve leave the point between the two vectors?
fn distance(s: &Sector, bisector: &GccBisec, mut sense: bool, is_bisec_of_two_lines: bool) -> Result<Placed> {
    let mut status = true;
    let p = &s.point;
    let (parameter, (point, tangent)) = match bisector {
        GccBisec::Lin(l) => {
            let u = elclib::parameter_lin2d(l, p);
            (u, elclib::d1_lin2d(u, l))
        }
        GccBisec::Cir(c) => {
            let u = elclib::parameter_circ2d(c, p);
            (u, elclib::d1_circ2d(u, c))
        }
        GccBisec::Hpr(h) => {
            let u = elclib::parameter_hypr2d(h, p);
            (u, elclib::d1_hypr2d(u, h))
        }
        GccBisec::Par(pa) => {
            let u = elclib::parameter_parab2d(pa, p);
            (u, elclib::d1_parab2d(u, pa))
        }
        GccBisec::Ell(e) => {
            let u = elclib::parameter_elips2d(e, p)?;
            (u, elclib::d1_elips2d(u, e))
        }
    };
    let distance = p.distance(&point);

    // A null vector has no direction. OCCT goes on with numbers that are none, and every comparison with them is false.
    let dir = |v: &Vec2d| Dir2d::from_vec(v).unwrap_or(Dir2d::from_xy_unchecked(XY::new(f64::NAN, f64::NAN)));
    let first = dir(&s.first);
    let second = dir(&s.second);
    let tang = dir(&tangent);
    let sec_rev = second.reversed();

    if sense {
        // The tangent of the bisector has to be the bisector of the two vectors.
        if first.crossed(&second).abs() < 1.0e-3 {
            if first.dot(&second) >= 0.0 {
                if tang.dot(&first).abs() < 0.5 {
                    status = false;
                }
            } else if tang.dot(&first).abs() > 0.5 {
                status = false;
            }
        } else if first.crossed(&tang) * tang.crossed(&second) < -1.0e-8 {
            status = false;
        }
    } else {
        sense = true;
        if !is_bisec_of_two_lines {
            const TOL: f64 = 1.0e-4;
            let turn = first.crossed(&sec_rev) * s.direction;
            let (on_first, on_second) = (first.crossed(&tang) * s.direction, sec_rev.crossed(&tang) * s.direction);
            if turn < -0.1 {
                if on_first < TOL && on_second < TOL {
                    sense = false;
                }
            } else if turn > 0.1 {
                if on_first < TOL || on_second < TOL {
                    sense = false;
                }
            } else if first.dot(&sec_rev) > 0. {
                // Tangent.
                if on_first < 0. {
                    sense = false;
                }
            } else if first.dot(&tang) < 0. {
                // The contour turns back.
                sense = false;
            }
            let decided = turn.abs() > 0.1 || (first.dot(&sec_rev) > 0. && on_first.abs() > 0.1);
            if s.reference.square_magnitude() != 0. && (s.by_reference || !decided) {
                let dir_ref = Dir2d::from_vec(&s.reference)?;
                if tang.dot(&dir_ref) < 0. {
                    sense = false;
                }
            }
        }
    }
    Ok(Placed { distance, parameter, sense, status })
}

/// Degenerate: a conic that is as thin as the tolerance becomes the line along its axis.
fn degenerate(b: GccBisec, tolerance: f64) -> GccBisec {
    match b {
        GccBisec::Hpr(h) => {
            let mut r = b;
            if h.major_radius() < tolerance {
                r = GccBisec::Lin(Lin2d::from_ax2d(h.y_axis()));
            }
            if h.minor_radius() < tolerance {
                r = GccBisec::Lin(Lin2d::from_ax2d(h.x_axis()));
            }
            r
        }
        GccBisec::Par(p) if p.focal() < tolerance => GccBisec::Lin(Lin2d::from_ax2d(p.mirror_axis())),
        GccBisec::Ell(e) if e.minor_radius() < tolerance => GccBisec::Lin(Lin2d::from_ax2d(e.x_axis())),
        _ => b,
    }
}

const INF: f64 = precision::infinite();

fn trim(c: Curve2d, u1: f64, u2: f64) -> Result<TrimmedCurve2d> {
    Ok(TrimmedCurve2d::with_defaults(c, u1, u2)?)
}
fn trim_line(l: &Lin2d, u1: f64, u2: f64) -> Result<TrimmedCurve2d> {
    trim(Line2d::from_lin2d(l).into(), u1, u2)
}
/// A half line or an open conic, from the first parameter to infinity.
fn trim_open(c: Curve2d, first: f64, sense: bool) -> Result<TrimmedCurve2d> {
    trim(c, first, if sense { INF } else { -INF })
}
/// A closed conic, once round from the first parameter.
fn trim_closed(c: Curve2d, first: f64, sense: bool) -> Result<TrimmedCurve2d> {
    let (u1, u2) = if sense { (first, first + 2.0 * PI) } else { (first - 2.0 * PI, first) };
    Ok(TrimmedCurve2d::new(Arc::new(c), u1, u2, sense, true)?)
}

/// The basis of a trimmed curve, else the curve.
pub(super) fn basis(c: &Curve2d) -> &Curve2d {
    match c {
        Curve2d::Trimmed(t) => t.basis_curve(),
        _ => c,
    }
}

impl BisecAna {
    /// Perform(Cu1, Cu2, P, V1, V2, Sense, jointype, Tolerance, oncurve): the bisector of two lines or circles.
    /// `on_curve`: the point is where the curves meet.
    #[allow(clippy::too_many_arguments)]
    pub fn from_curves(
        first_curve: &Curve2d,
        second_curve: &Curve2d,
        point: &Pnt2d,
        first_vector: &Vec2d,
        second_vector: &Vec2d,
        direction: f64,
        join_type: JoinType,
        tolerance: f64,
        on_curve: bool,
    ) -> Result<BisecAna> {
        let d1 = first_curve.d1(first_curve.last_parameter())?;
        let d2 = second_curve.d1(second_curve.first_parameter())?;
        let (pnt1, mut tan1) = (d1.p, d1.d1);
        let (pnt2, tan2) = (d2.p, d2.d1);
        let mut line_bis_vec = Vec2d::new(0., 0.);
        if !on_curve {
            line_bis_vec = Vec2d::from_points(&pnt1, &pnt2);
            line_bis_vec.rotate(PI / 2.);
        }
        tan1.reverse();

        // The sector between the curves, and the one between the given vectors.
        // The ends of the curves say little about the way when one is a long arc. OCCT goes by them always; with round
        // corners they count here only where the sector leaves it open.
        let by_reference = join_type != JoinType::Arc;
        let between =
            Sector { point: *point, first: tan1, second: tan2, reference: line_bis_vec, by_reference, direction };
        let inside = if on_curve {
            Sector { first: tan2, second: tan1, ..between }
        } else {
            Sector { first: *first_vector, second: *second_vector, ..between }
        };

        let bisector = match (basis(first_curve), basis(second_curve)) {
            (Curve2d::Circle(c1), Curve2d::Circle(c2)) => {
                let ends = (first_curve.d0(first_curve.last_parameter())?, second_curve.d0(second_curve.first_parameter())?);
                circle_circle(c1.circ2d(), c2.circ2d(), ends, &between, &inside, tolerance, on_curve)?
            }
            (Curve2d::Circle(c), Curve2d::Line(l)) | (Curve2d::Line(l), Curve2d::Circle(c)) => {
                circle_line(c.circ2d(), &l.lin2d(), &between, &inside, join_type, tolerance, on_curve)?
            }
            (Curve2d::Line(l1), Curve2d::Line(l2)) => line_line(&l1.lin2d(), &l2.lin2d(), &inside, on_curve)?,
            _ => return Err(Error::NotDone("Bisector_BisecAna::Perform")),
        };
        Ok(BisecAna { bisector })
    }

    /// Perform(Cu, Pnt, P, V1, V2, Sense, Tolerance, oncurve): the bisector of a line or circle and a point.
    #[allow(clippy::too_many_arguments)]
    pub fn from_curve_point(
        first_curve: &Curve2d,
        second_point: &Pnt2d,
        point: &Pnt2d,
        first_vector: &Vec2d,
        second_vector: &Vec2d,
        direction: f64,
        tolerance: f64,
        on_curve: bool,
    ) -> Result<BisecAna> {
        let sector = Sector {
            point: *point,
            first: *first_vector,
            second: *second_vector,
            reference: Vec2d::new(0., 0.),
            by_reference: false,
            direction,
        };
        let bisector = match basis(first_curve) {
            Curve2d::Circle(c) => {
                let circle = c.circ2d();
                let solutions = CircPnt2dBisec::new(&circle, second_point, tolerance);
                let mut distance_mini = INF;
                let mut best: Option<(GccBisec, Placed)> = None;
                for i in 1..=solutions.nb_solutions() {
                    let solution = degenerate(solutions.this_solution(i)?, tolerance);
                    let r = distance(&sector, &solution, false, false)?;
                    if r.distance <= distance_mini {
                        distance_mini = r.distance;
                        best = Some((solution, r));
                    }
                }
                let Some((solution, r)) = best else { return Err(Error::NotDone("Bisector_BisecAna::Perform")) };
                let (first, sense) = (r.parameter, r.sense);
                match solution {
                    GccBisec::Lin(line) => {
                        // The point is on the circle. A bisector on the side of the centre ends there: it is an ellipse
                        // without width.
                        let mut second = elclib::parameter_lin2d(&line, circle.location());
                        if !sense {
                            second = if second > first { -INF } else { second - 1.0e-8 };
                        } else {
                            second = if second < first { INF } else { second + 1.0e-8 };
                        }
                        trim_line(&line, first, second)?
                    }
                    GccBisec::Cir(c) => trim_closed(Circle2d::from_circ2d(&c).into(), first, sense)?,
                    GccBisec::Hpr(h) => trim_open(Hyperbola2d::from_hypr2d(&h).into(), first, sense)?,
                    GccBisec::Ell(e) => trim_closed(Ellipse2d::from_elips2d(&e).into(), first, sense)?,
                    GccBisec::Par(_) => return Err(Error::NotDone("Bisector_BisecAna::Perform")),
                }
            }
            Curve2d::Line(l) => {
                let solution = degenerate(lin_pnt_2d_bisec(&l.lin2d(), second_point)?, tolerance);
                let curve: Curve2d = match &solution {
                    GccBisec::Lin(l) => Line2d::from_lin2d(l).into(),
                    GccBisec::Par(p) => Parabola2d::from_parab2d(p).into(),
                    _ => return Err(Error::NotDone("Bisector_BisecAna::Perform")),
                };
                let r = distance(&sector, &solution, false, false)?;
                let (first, sense) = if r.status || !on_curve { (r.parameter, r.sense) } else { (0., false) };
                trim_open(curve, first, sense)?
            }
            _ => return Err(Error::NotDone("Bisector_BisecAna::Perform")),
        };
        Ok(BisecAna { bisector })
    }

    /// Perform(Pnt, Cu, P, V1, V2, Sense, Tolerance, oncurve): the bisector of a point and a line or circle.
    #[allow(clippy::too_many_arguments)]
    pub fn from_point_curve(
        first_point: &Pnt2d,
        second_curve: &Curve2d,
        point: &Pnt2d,
        first_vector: &Vec2d,
        second_vector: &Vec2d,
        direction: f64,
        on_curve: bool,
    ) -> Result<BisecAna> {
        Self::from_curve_point(second_curve, first_point, point, second_vector, first_vector, -direction, 0., on_curve)
    }

    /// Perform(Pnt1, Pnt2, P, V1, V2, Sense, Tolerance, oncurve): the bisector of two points.
    pub fn from_points(
        first_point: &Pnt2d,
        second_point: &Pnt2d,
        point: &Pnt2d,
        first_vector: &Vec2d,
        second_vector: &Vec2d,
        direction: f64,
        on_curve: bool,
    ) -> Result<BisecAna> {
        let line = pnt_2d_bisec(first_point, second_point)?;
        let sector = Sector {
            point: *point,
            first: *first_vector,
            second: *second_vector,
            reference: Vec2d::new(0., 0.),
            by_reference: false,
            direction,
        };
        let r = distance(&sector, &GccBisec::Lin(line), false, false)?;
        if r.status || !on_curve {
            Ok(BisecAna { bisector: trim_open(Line2d::from_lin2d(&line).into(), r.parameter, r.sense)? })
        } else {
            Err(Error::NotDone("Bisector_BisecAna::Perform"))
        }
    }

    /// Init(bisector)
    pub fn new(bisector: TrimmedCurve2d) -> BisecAna {
        BisecAna { bisector }
    }

    /// A half line from a point, as Bisector_Bisec makes them.
    pub fn half_line(p: &Pnt2d, d: Dir2d, length: f64) -> Result<BisecAna> {
        Ok(BisecAna { bisector: trim_line(&Lin2d::new(*p, d), 0., length)? })
    }

    /// Geom2dCurve: the line or conic.
    pub fn geom2d_curve(&self) -> &Arc<Curve2d> {
        self.bisector.basis_curve()
    }

    /// SetTrim(uf, ul)
    pub fn set_trim(&mut self, uf: f64, ul: f64) -> Result<()> {
        Ok(self.bisector.set_trim(uf, ul, true, true)?)
    }

    /// Parameter(P)
    pub fn parameter(&self, p: &Pnt2d) -> Result<f64> {
        Ok(match &**self.geom2d_curve() {
            Curve2d::Line(l) => elclib::parameter_lin2d(&l.lin2d(), p),
            Curve2d::Circle(c) => elclib::parameter_circ2d(&c.circ2d(), p),
            Curve2d::Hyperbola(h) => elclib::parameter_hypr2d(&h.hypr2d(), p),
            Curve2d::Parabola(pa) => elclib::parameter_parab2d(&pa.parab2d(), p),
            Curve2d::Ellipse(e) => elclib::parameter_elips2d(&e.elips2d(), p)?,
            _ => 0.,
        })
    }
}

/// The bisector of two circles. `ends`: the end of the first arc and the start of the second.
fn circle_circle(
    mut circle1: Circ2d,
    mut circle2: Circ2d,
    ends: (Pnt2d, Pnt2d),
    between: &Sector,
    inside: &Sector,
    tolerance: f64,
    on_curve: bool,
) -> Result<TrimmedCurve2d> {
    let pre_conf = precision::confusion();
    let mut radius1 = circle1.radius();
    let mut radius2 = circle2.radius();
    let point = &between.point;
    let (tan1, tan2) = (&between.first, &between.second);

    if circle1.location().is_equal(circle2.location(), pre_conf) && (radius1 - radius2).abs() <= pre_conf {
        // Twice the same circle: a line through the centre.
        let (p1, p2) = ends;
        let p_mil = Pnt2d::new((p1.x() + p2.x()) / 2., (p1.y() + p2.y()) / 2.);
        let c = *circle1.location();
        let line = if !c.is_equal(&p_mil, pre_conf) {
            Lin2d::new(p_mil, Dir2d::new(c.x() - p_mil.x(), c.y() - p_mil.y())?)
        } else if radius1 >= pre_conf {
            Lin2d::new(c, Dir2d::new(p1.y() - c.y(), c.x() - p1.x())?)
        } else {
            Lin2d::new(c, Dir2d::from_d(D2d::X))
        };
        let r = distance(inside, &GccBisec::Lin(line), false, false)?;
        return if !r.sense {
            trim_line(&line, r.parameter, -INF)
        } else {
            let parameter2 = elclib::parameter_lin2d(&line, &c) + 1.0e-8;
            trim_line(&line, r.parameter, parameter2)
        };
    }

    if radius1 < radius2 {
        std::mem::swap(&mut circle1, &mut circle2);
        std::mem::swap(&mut radius1, &mut radius2);
    }

    // Circles that are almost tangent become tangent where the point is on both.
    let entre_axe = circle1.location().distance(circle2.location());
    let mut d1 = 0.5 * (radius1 - entre_axe - radius2);
    let mut circles_tangent = false;
    if on_curve && d1.abs() < pre_conf && tan1.is_parallel(tan2, 1.0e-8)? {
        // Circle 2 inside circle 1.
        circle1.set_radius(radius1 - d1)?;
        circle2.set_radius(radius2 + d1)?;
        circles_tangent = true;
    } else {
        d1 = 0.5 * (radius1 - entre_axe + radius2);
        if on_curve && d1.abs() < pre_conf && tan1.is_parallel(tan2, 1.0e-8)? {
            circle1.set_radius(radius1 - d1)?;
            circle2.set_radius(radius2 - d1)?;
            circles_tangent = true;
        }
    }

    let solutions = Circ2dBisec::new(&circle1, &circle2);
    let mut distance_mini = INF;
    let mut best: Option<(GccBisec, f64, bool)> = None;
    for i in 1..=solutions.nb_solutions() {
        let solution = degenerate(solutions.this_solution(i)?, tolerance);
        let ok = if on_curve { distance(between, &solution, true, false)?.status } else { true };
        if ok {
            let r = distance(inside, &solution, false, false)?;
            if r.distance <= distance_mini {
                best = Some((solution, r.parameter, r.sense));
                distance_mini = r.distance;
            }
        }
    }
    let Some((solution, mut first, sense)) = best else { return Err(Error::NotDone("Bisector_BisecAna::Perform")) };
    match solution {
        GccBisec::Lin(gpline) => {
            let mut line = gpline;
            let mut second = if sense { INF } else { -INF };
            if on_curve && circles_tangent {
                // A line that misses the common point is turned towards it.
                if distance_mini > tolerance {
                    let loc = *gpline.location();
                    let new_line = Lin2d::new(loc, Dir2d::from_xy(point.xy() - loc.xy())?);
                    if new_line.distance(circle2.location()) <= 1.0e-3 {
                        first = elclib::parameter_lin2d(&new_line, point);
                        line = new_line;
                    }
                }
                if tan1.dot(tan2) < 0. {
                    // The contour goes straight on: the bisector ends at the first centre it meets.
                    let par1 = elclib::parameter_lin2d(&gpline, circle1.location());
                    let par2 = elclib::parameter_lin2d(&gpline, circle2.location());
                    let min_par = if par2 < par1 { par2 } else { par1 };
                    let max_par = if par1 < par2 { par2 } else { par1 };
                    if !sense {
                        if max_par < first {
                            second = max_par - 1.0e-8;
                        } else if min_par < first {
                            second = min_par - 1.0e-8;
                        }
                    } else if min_par > first {
                        second = min_par + 1.0e-8;
                    } else if max_par > first {
                        second = max_par + 1.0e-8;
                    }
                }
            }
            trim_line(&line, first, second)
        }
        GccBisec::Cir(c) => trim_closed(Circle2d::from_circ2d(&c).into(), first, sense),
        GccBisec::Hpr(h) => trim_open(Hyperbola2d::from_hypr2d(&h).into(), first, sense),
        GccBisec::Ell(e) => trim_closed(Ellipse2d::from_elips2d(&e).into(), first, sense),
        GccBisec::Par(_) => Err(Error::NotDone("Bisector_BisecAna::Perform")),
    }
}

/// The bisector of a circle and a line.
fn circle_line(
    mut circle1: Circ2d,
    line2: &Lin2d,
    between: &Sector,
    inside: &Sector,
    join_type: JoinType,
    tolerance: f64,
    on_curve: bool,
) -> Result<TrimmedCurve2d> {
    // A circle that almost touches the line is made to touch it where the point is on both.
    if on_curve {
        let radius1 = circle1.radius();
        let d1 = line2.distance(circle1.location()) - radius1;
        if d1.abs() < precision::confusion() && between.first.is_parallel(&between.second, 1.0e-8)? {
            circle1.set_radius(radius1 + d1)?;
        }
    }
    let solutions = CircLin2dBisec::new(&circle1, line2);
    let mut distance_mini = INF;
    let mut best: Option<(GccBisec, f64, bool)> = None;
    for i in 1..=solutions.nb_solutions() {
        let solution = degenerate(solutions.this_solution(i)?, tolerance);
        let ok = distance(between, &solution, true, false)?.status;
        if ok || !on_curve {
            let r = distance(inside, &solution, false, false)?;
            if r.distance <= distance_mini {
                best = Some((solution, r.parameter, r.sense));
                distance_mini = r.distance + 1.0e-8;
            }
        }
    }
    let Some((solution, first, sense)) = best else { return Err(Error::NotDone("Bisector_BisecAna::Perform")) };
    match solution {
        GccBisec::Lin(gpline) => {
            // The line touches the circle. On the side of the centre the bisector ends there: it is a parabola
            // without width.
            let mut second = elclib::parameter_lin2d(&gpline, circle1.location());
            if !sense {
                second = if second > first { -INF } else { second - 1.0e-8 };
            } else {
                second = if second < first { INF } else { second + 1.0e-8 };
            }
            trim_line(&gpline, first, second)
        }
        GccBisec::Par(p) => {
            let curve: Curve2d = Parabola2d::from_parab2d(&p).into();
            let apex = curve.d0(0.)?;
            let first_pnt = curve.d0(first)?;
            let chord_len = apex.distance(&first_pnt);
            const TOL_PAR: f64 = 1.0e-5;
            let mut second = INF;
            // With sharp corners a bisector that starts far from the apex ends there.
            let far = join_type == JoinType::Intersection && chord_len >= circle1.radius();
            if !sense {
                if far && TOL_PAR < first {
                    second = 0.;
                }
                trim(curve, first, -second)
            } else {
                if far && first < -TOL_PAR {
                    second = 0.;
                }
                trim(curve, first, second)
            }
        }
        _ => Err(Error::NotDone("Bisector_BisecAna::Perform")),
    }
}

/// The bisector of two lines.
fn line_line(line1: &Lin2d, line2: &Lin2d, inside: &Sector, on_curve: bool) -> Result<TrimmedCurve2d> {
    let (direc1, direc2) = (line1.direction(), line2.direction());
    let point = inside.point;
    if direc1.is_parallel(direc2, 1.0e-8) {
        let line = if line1.distance(line2.location()) / 2. <= precision::confusion() {
            Lin2d::new(point, Dir2d::new(-direc1.y(), direc1.x())?)
        } else {
            Lin2d::new(point, *direc2)
        };
        let r = distance(inside, &GccBisec::Lin(line), false, false)?;
        trim_open(Line2d::from_lin2d(&line).into(), r.parameter, r.sense)
    } else {
        let l = Lin2d::new(point, Dir2d::from_xy(direc2.xy() - direc1.xy())?);
        let r = distance(inside, &GccBisec::Lin(l), false, !on_curve)?;
        let sense = if r.status || !on_curve { r.sense } else { false };
        trim_open(Line2d::from_lin2d(&l).into(), 0., sense)
    }
}

impl GeomCurve2d for BisecAna {
    fn d0(&self, u: f64) -> occt_geom::Result<Pnt2d> {
        self.geom2d_curve().d0(u)
    }
    fn d1(&self, u: f64) -> occt_geom::Result<Curve2dD1> {
        self.geom2d_curve().d1(u)
    }
    fn d2(&self, u: f64) -> occt_geom::Result<Curve2dD2> {
        self.geom2d_curve().d2(u)
    }
    fn d3(&self, u: f64) -> occt_geom::Result<Curve2dD3> {
        self.geom2d_curve().d3(u)
    }
    fn dn(&self, u: f64, n: i32) -> occt_geom::Result<Vec2d> {
        self.geom2d_curve().dn(u, n)
    }
    fn first_parameter(&self) -> f64 {
        self.bisector.first_parameter()
    }
    fn last_parameter(&self) -> f64 {
        self.bisector.last_parameter()
    }
    fn is_closed(&self) -> bool {
        self.geom2d_curve().is_closed()
    }
    fn is_periodic(&self) -> bool {
        self.geom2d_curve().is_periodic()
    }
    fn continuity(&self) -> Shape {
        self.bisector.continuity()
    }
    fn is_cn(&self, n: i32) -> occt_geom::Result<bool> {
        self.bisector.is_cn(n)
    }
    fn reversed_parameter(&self, u: f64) -> f64 {
        self.bisector.reversed_parameter(u)
    }
    fn reverse(&mut self) {
        self.bisector.reverse();
    }
    fn transform(&mut self, t: &Trsf2d) -> occt_geom::Result<()> {
        self.bisector.transform(t)
    }
}

impl OtherGeomCurve2d for BisecAna {
    /// Copy() trims anew, which moves the parameters of a closed conic into its period.
    fn copy(&self) -> Box<dyn OtherGeomCurve2d> {
        let t = &self.bisector;
        let copied = TrimmedCurve2d::with_defaults(t.basis_curve().clone(), t.first_parameter(), t.last_parameter());
        // Trimming a curve to the range it has cannot fail.
        Box::new(BisecAna { bisector: copied.unwrap_or_else(|_| t.clone()) })
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
    fn as_any_mut(&mut self) -> &mut dyn Any {
        self
    }
    fn type_name(&self) -> &'static str {
        "Bisector_BisecAna"
    }
    fn can_reverse(&self) -> bool {
        true
    }
}
