// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Bisector_Bisec: the bisector of two elements of a contour, cut to the part that starts at a given point.

use occt_geom::geom2d::{BSplineCurve2d, Curve2d, GeomCurve2d, HCurve2d, Line2d, OtherCurve2d, TrimmedCurve2d};
use occt_gp::{gp, precision, Ax2d, Dir2d, Pnt2d, Vec2d};

use super::ana::basis;
use super::{is_convex, trimmed, BisecAna, BisecCC, BisecPC, JoinType, Rules};
use crate::{Error, Result};

const INF: f64 = precision::infinite();

/// Bisector_Bisec
#[derive(Clone, Debug)]
pub struct Bisec {
    bisector: TrimmedCurve2d,
}

/// A bisector before its last trim: the curve and the range.
struct Raw {
    bis: OtherCurve2d,
    first: f64,
    last: f64,
}

impl Raw {
    fn ana(b: BisecAna) -> Raw {
        let (first, last) = (b.first_parameter(), b.last_parameter());
        Raw { bis: OtherCurve2d::new(b), first, last }
    }
    /// `new Geom2d_TrimmedCurve(Bis, UFirst, ULast)`, the range cut to that of the curve.
    fn trim(self) -> Result<Bisec> {
        let (bf, bl) = (self.bis.first_parameter(), self.bis.last_parameter());
        let first = if self.first < bf { bf } else { self.first };
        let last = if bl < self.last { bl } else { self.last };
        Ok(Bisec { bisector: trimmed(self.bis, first, last)? })
    }
}

fn is_line_or_circle(c: &Curve2d) -> bool {
    matches!(c, Curve2d::Line(_) | Curve2d::Circle(_))
}

/// GC_MakeSegment2d(P1, P2)
pub(crate) fn make_segment2d(p1: &Pnt2d, p2: &Pnt2d) -> Result<TrimmedCurve2d> {
    let dist = p1.distance(p2);
    if dist > gp::resolution() {
        let line = Line2d::new(Ax2d::new(*p1, Dir2d::from_xy(p2.xy() - p1.xy())?));
        Ok(TrimmedCurve2d::with_defaults(Curve2d::Line(line), 0., dist)?)
    } else {
        Err(Error::NotDone("GC_MakeSegment2d"))
    }
}

/// A B-spline that is one very short segment is taken as a line.
fn short_segment(b: &BSplineCurve2d) -> Result<Option<Curve2d>> {
    if b.degree() == 1 && b.nb_poles() == 2 {
        let (p1, p2) = (b.pole(1)?, b.pole(2)?);
        if p1.distance(&p2) < 1.0e-4 {
            return Ok(Some(make_segment2d(&p1, &p2)?.into()));
        }
    }
    Ok(None)
}

/// The direction of the half line that stands in for an empty bisector.
fn between(first: &Vec2d, second: &Vec2d, direction: f64) -> Result<Dir2d> {
    let (dir1, dir2) = (Dir2d::from_vec(first)?, Dir2d::from_vec(second)?);
    let mut nx = -dir1.x() - dir2.x();
    let mut ny = -dir1.y() - dir2.y();
    if nx.abs() <= gp::resolution() && ny.abs() <= gp::resolution() {
        nx = -first.y();
        ny = first.x();
    }
    Ok(Dir2d::new(direction * nx, direction * ny)?)
}

/// IsMaxRC: the radius of curvature is larger at `u` than at the other end; the radius.
fn is_max_rc(c: &Curve2d, u: f64) -> Result<Option<f64>> {
    let (us, ul) = (c.first_parameter(), c.last_parameter());
    let k = |u: f64| -> Result<f64> {
        let d = c.d2(u)?;
        let norm2 = d.d1.square_magnitude();
        Ok(if norm2 < gp::resolution() { 0.0 } else { d.d1.crossed(&d.d2).abs() / (norm2 * norm2.sqrt()) })
    };
    let (kf, kl) = (k(us)?, k(ul)?);
    let (here, there) = if u == ul { (kl, kf) } else { (kf, kl) };
    Ok(if here < there { Some(if here == 0.0 { INF } else { 1. / here }) } else { None })
}

impl Bisec {
    /// Perform(Cu1, Cu2, P, V1, V2, Sense, jointype, Tolerance, oncurve): between two curves. `on_curve`: they meet in
    /// the point.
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
        rules: Rules,
    ) -> Result<Bisec> {
        let mut segments = [None, None];
        for (c, s) in [first_curve, second_curve].into_iter().zip(&mut segments) {
            if let Curve2d::BSpline(b) = basis(c) {
                *s = short_segment(b)?;
            }
        }
        let first_curve = segments[0].as_ref().unwrap_or(first_curve);
        let second_curve = segments[1].as_ref().unwrap_or(second_curve);

        let raw = if is_line_or_circle(basis(first_curve)) && is_line_or_circle(basis(second_curve)) {
            Raw::ana(BisecAna::from_curves(
                first_curve,
                second_curve,
                point,
                first_vector,
                second_vector,
                direction,
                join_type,
                tolerance,
                on_curve,
                rules,
            )?)
        } else {
            let mut is_line = false;
            if on_curve {
                let fd = Dir2d::from_vec(first_vector)?;
                let sd = Dir2d::from_vec(second_vector)?;
                if fd.dot(&sd) < (2. * precision::angular()).sqrt() - 1. {
                    is_line = true;
                }
            }
            if is_line {
                // The curves go on into each other: a half line at right angles.
                let n = Dir2d::new(-direction * first_vector.y(), direction * first_vector.x())?;
                Raw::ana(BisecAna::half_line(point, n, INF)?)
            } else {
                let bis = BisecCC::new(second_curve, first_curve, direction, direction, point)?;
                if bis.is_empty() {
                    let p1 = first_curve.d0(first_curve.last_parameter())?;
                    let p2 = second_curve.d0(second_curve.first_parameter())?;
                    let pm = Pnt2d::from_xy(0.5 * (p1.xy() + p2.xy()));
                    let n = if pm.distance(point) > 10. * precision::confusion() {
                        let mut nx = point.x() - pm.x();
                        let mut ny = point.y() - pm.y();
                        if direction < 0. {
                            nx = -nx;
                            ny = -ny;
                        }
                        Dir2d::new(direction * nx, direction * ny)?
                    } else {
                        between(first_vector, second_vector, direction)?
                    };
                    Raw::ana(BisecAna::half_line(point, n, INF)?)
                } else {
                    replace_by_line_if_too_small(bis)?
                }
            }
        };
        raw.trim()
    }

    /// Perform(Cu, Pnt, P, V1, V2, Sense, Tolerance, oncurve): between a curve and a point.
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
    ) -> Result<Bisec> {
        if is_line_or_circle(basis(first_curve)) {
            return Raw::ana(BisecAna::from_curve_point(
                first_curve,
                second_point,
                point,
                first_vector,
                second_vector,
                direction,
                tolerance,
                on_curve,
            )?)
            .trim();
        }
        let u = first_curve.last_parameter();
        algo_or_line(first_curve, u, point, first_vector, second_vector, direction, on_curve, || {
            BisecPC::new(&first_curve.reversed(), second_point, -direction)
        })
    }

    /// Perform(Pnt, Cu, P, V1, V2, Sense, Tolerance, oncurve): between a point and a curve.
    pub fn from_point_curve(
        first_point: &Pnt2d,
        second_curve: &Curve2d,
        point: &Pnt2d,
        first_vector: &Vec2d,
        second_vector: &Vec2d,
        direction: f64,
        on_curve: bool,
    ) -> Result<Bisec> {
        if is_line_or_circle(basis(second_curve)) {
            return Raw::ana(BisecAna::from_point_curve(
                first_point,
                second_curve,
                point,
                first_vector,
                second_vector,
                direction,
                on_curve,
            )?)
            .trim();
        }
        let u = second_curve.first_parameter();
        algo_or_line(second_curve, u, point, first_vector, second_vector, direction, on_curve, || {
            BisecPC::new(second_curve, first_point, direction)
        })
    }

    /// Perform(Pnt1, Pnt2, P, V1, V2, Sense, Tolerance, oncurve): between two points.
    pub fn from_points(
        first_point: &Pnt2d,
        second_point: &Pnt2d,
        point: &Pnt2d,
        first_vector: &Vec2d,
        second_vector: &Vec2d,
        direction: f64,
        on_curve: bool,
    ) -> Result<Bisec> {
        let bis =
            BisecAna::from_points(first_point, second_point, point, first_vector, second_vector, direction, on_curve)?;
        let raw = Raw::ana(bis);
        Ok(Bisec { bisector: trimmed(raw.bis, raw.first, raw.last)? })
    }

    /// A trimmed curve on an analytic bisector that is taken over as it is.
    pub(crate) fn from_trimmed_ana(b: BisecAna, first: f64, last: f64) -> Result<Bisec> {
        let bis = Curve2d::Other(OtherCurve2d::new(b));
        Ok(Bisec { bisector: TrimmedCurve2d::with_defaults(bis, first, last)? })
    }

    /// Value(): the bisector as a trimmed curve on a Bisector_Curve.
    pub fn value(&self) -> &TrimmedCurve2d {
        &self.bisector
    }
    /// ChangeValue()
    pub fn change_value(&mut self) -> &mut TrimmedCurve2d {
        &mut self.bisector
    }
    /// The bisector as a handle, for the adaptors.
    pub fn handle(&self) -> HCurve2d {
        std::sync::Arc::new(Curve2d::Trimmed(self.bisector.clone()))
    }
}

/// The two ways of a curve and a point that is one of its ends (`u` its parameter): a half line where the curve bends
/// away from the point or less than at its other end, else the computed bisector.
#[allow(clippy::too_many_arguments)]
fn algo_or_line(
    curve: &Curve2d,
    u: f64,
    point: &Pnt2d,
    first_vector: &Vec2d,
    second_vector: &Vec2d,
    direction: f64,
    on_curve: bool,
    make: impl FnOnce() -> Result<BisecPC>,
) -> Result<Bisec> {
    let mut is_line = false;
    let mut rc = INF;
    if on_curve {
        if is_convex(curve, direction)? {
            is_line = true;
        } else if let Some(r) = is_max_rc(curve, u)? {
            rc = r;
            is_line = true;
        }
    }
    if is_line {
        let n = Dir2d::new(-direction * first_vector.y(), direction * first_vector.x())?;
        return Raw::ana(BisecAna::half_line(point, n, rc)?).trim();
    }
    let bis = make()?;
    if bis.is_empty() {
        let n = between(first_vector, second_vector, direction)?;
        return Raw::ana(BisecAna::half_line(point, n, rc)?).trim();
    }
    let first = bis.parameter(point)?;
    let last = bis.last_parameter();
    if first >= last {
        // Go on in a straight line.
        let v = Vec2d::from_points(&bis.d0(bis.first_parameter())?, &bis.d0(last)?);
        return Raw::ana(BisecAna::half_line(point, Dir2d::from_vec(&v)?, rc)?).trim();
    }
    Raw { bis: OtherCurve2d::new(bis), first, last }.trim()
}

/// ReplaceByLineIfIsToSmall: a computed bisector without length becomes a half line.
fn replace_by_line_if_too_small(bis: BisecCC) -> Result<Raw> {
    let (first, last) = (bis.first_parameter(), bis.last_parameter());
    if (last - first).abs() <= 2. * precision::p_confusion() * 10. {
        let pf = bis.d0(first)?;
        let pl = bis.d0(last)?;
        if pf.distance(&pl) <= precision::confusion() * 10. {
            let t1 = bis.dn(first, 1)?;
            return Ok(Raw::ana(BisecAna::half_line(&pf, Dir2d::from_vec(&t1)?, INF)?));
        }
    }
    Ok(Raw { bis: OtherCurve2d::new(bis), first, last })
}
