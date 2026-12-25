// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ChFi2d_FilletAlgo: the fillets between two edges of any kind on a plane.
//!
//! For a point of the first curve, the centre of a circle of the given radius lies on the normal there. The algorithm
//! looks for the zeros of the difference between the square distance from that centre to the second curve and the
//! square of the radius, by dividing the first curve and Newton steps, on both sides of the curve.

use crate::error::{Error, Result};
use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepbuilder::make_edge::MakeEdge;
use occt_extrema::geom_api::ProjectPointOnCurve;
use occt_extrema2::extrema2d::ProjectPointOnCurve2d;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d};
use occt_geom::{Circle, Curve, CurveType, Geom2dAdaptorCurve, GeomCurve, Plane, Surface};
use occt_gp::{elclib, elslib, precision, Ax2, Circ, Dir2d, Pln, Pnt, Pnt2d, Vec2d};
use occt_int2d::InterCurveCurve;
use occt_projapprox::geom_proj_lib;
use occt_topo::brep::tool;
use occt_topo::topods::{Edge, Iterator as TopIterator, Wire};
use std::f64::consts::PI;
use std::sync::Arc;

/// The two edges of a wire; the first two if it has more.
pub(crate) fn edges_of_wire(wire: &Wire) -> Result<(Edge, Edge)> {
    let mut edges = TopIterator::of(wire.as_shape()).map(|s| occt_topo::topods::edge(&s));
    let mut next = || edges.next().unwrap_or(Ok(Edge::default()));
    Ok((next()?, next()?))
}

/// An edge, its curve on the plane and its range.
#[derive(Clone, Debug, Default)]
struct Side {
    edge: Edge,
    curve: Option<HCurve2d>,
    start: f64,
    end: f64,
}

impl Side {
    fn curve(&self) -> Result<&HCurve2d> {
        self.curve
            .as_ref()
            .ok_or(Error::NullObject("ChFi2d_FilletAlgo: a curve that has no projection"))
    }
}

/// ChFi2d_FilletAlgo
#[derive(Clone, Debug, Default)]
pub struct FilletAlgo {
    side1: Side,
    side2: Side,
    plane: Pln,
    radius: f64,
    /// The parameters on the first curve where a fillet starts, and on which side of the curve it lies.
    results: Vec<(f64, bool)>,
    start_side: bool,
    edges_exchanged: bool,
    degree_of_recursion: i32,
}

impl FilletAlgo {
    /// ChFi2d_FilletAlgo(Wire, Plane): the wire has two edges.
    pub fn from_wire(wire: &Wire, plane: &Pln) -> Result<FilletAlgo> {
        let mut a = FilletAlgo::default();
        a.init_wire(wire, plane)?;
        Ok(a)
    }
    /// ChFi2d_FilletAlgo(Edge1, Edge2, Plane)
    pub fn from_edges(edge1: &Edge, edge2: &Edge, plane: &Pln) -> Result<FilletAlgo> {
        let mut a = FilletAlgo::default();
        a.init_edges(edge1, edge2, plane)?;
        Ok(a)
    }

    /// Init(Wire, Plane)
    pub fn init_wire(&mut self, wire: &Wire, plane: &Pln) -> Result<()> {
        let (e1, e2) = edges_of_wire(wire)?;
        if e1.is_null() || e2.is_null() {
            return Err(Error::Construction(
                "The fillet algorithms expects a wire consisting of two edges.",
            ));
        }
        self.init_edges(&e1, &e2, plane)
    }

    /// Init(Edge1, Edge2, Plane)
    pub fn init_edges(&mut self, edge1: &Edge, edge2: &Edge, plane: &Pln) -> Result<()> {
        if edge1.is_null() || edge2.is_null() {
            return Err(Error::NullObject("ChFi2d_FilletAlgo: an edge"));
        }
        self.plane = *plane;
        // The first curve is the more complicated one, of two of a kind the one with the shorter range.
        let type1 = BRepAdaptorCurve::new(edge1)?.get_type() as i32;
        let type2 = BRepAdaptorCurve::new(edge2)?.get_type() as i32;
        self.edges_exchanged = type1 < type2;
        let (e1, e2) = if self.edges_exchanged {
            (edge2, edge1)
        } else {
            (edge1, edge2)
        };
        self.side1 = projected(e1, plane)?;
        self.side2 = projected(e2, plane)?;
        if type1 == type2 && self.side2.end - self.side2.start < self.side1.end - self.side1.start {
            std::mem::swap(&mut self.side1, &mut self.side2);
            self.edges_exchanged = true;
        }
        Ok(())
    }

    /// Perform(Radius): whether there is a fillet.
    pub fn perform(&mut self, radius: f64) -> Result<bool> {
        self.degree_of_recursion = 0;
        self.results.clear();
        let gac = Geom2dAdaptorCurve::new(self.side1.curve()?)?;
        let nb_steps = match gac.get_type() {
            CurveType::Line => 2.0,
            CurveType::Circle => 4.0,
            CurveType::Ellipse => 5.0,
            CurveType::BSplineCurve => (2 + gac.degree()? * gac.nb_poles()?) as f64,
            _ => 100.0,
        };
        self.radius = radius;
        let (start, end) = (self.side1.start, self.side1.end);
        let step = (end - start) / nb_steps;
        let dstep = 1.0e-4 * step;
        // An empty range would never end the loop below.
        if step.is_nan() || step <= 0.0 {
            return Ok(false);
        }
        for start_side in [false, true] {
            self.start_side = start_side;
            let mut left: Option<FilletPoint> = None;
            let mut param = start + step;
            while param < end || (end - param).abs() < precision::confusion() {
                occt_parallel::tick();
                let mut l = match left.take() {
                    Some(l) => l,
                    None => {
                        let mut l = FilletPoint::new(param - step);
                        self.fill_point(&mut l, param)?;
                        self.fill_diff(&mut l, dstep, true)?;
                        l
                    }
                };
                let mut right = FilletPoint::new(param);
                self.fill_point(&mut right, param - step)?;
                self.fill_diff(&mut right, dstep, false)?;
                l.filter_points(&right)?;
                self.perform_newton(&l, &right)?;
                left = Some(right);
                param += step;
            }
        }
        // The loop over the sides leaves the first one behind.
        self.start_side = false;
        Ok(!self.results.is_empty())
    }

    /// NbResults(Point): the number of fillets.
    pub fn nb_results(&mut self, _point: &Pnt) -> Result<i32> {
        let mut nb = 0;
        for (param, start_side) in self.results.clone() {
            self.start_side = start_side;
            let mut point = FilletPoint::new(param);
            self.fill_point(&mut point, param + 1.0)?;
            if point.has_solution(self.radius).is_some() {
                nb += 1;
            }
        }
        Ok(nb)
    }

    /// Result(Point, Edge1, Edge2, Solution): the fillet of this number, or the one nearest to the point for -1, and
    /// what is left of the two edges. `None`: there is no such fillet.
    pub fn result(&mut self, the_point: &Pnt, i_solution: i32) -> Result<Option<(Edge, Edge, Edge)>> {
        let position = *self.plane.position();
        let (x, y) = elslib::plane_parameters(&position, the_point);
        let target = Pnt2d::new(x, y);

        // The nearest circle.
        let mut nearest: Option<FilletPoint> = None;
        let mut distance = 0.0;
        let mut i_sol = 1;
        for (param, start_side) in self.results.clone() {
            self.start_side = start_side;
            let mut point = FilletPoint::new(param);
            self.fill_point(&mut point, param + 1.0)?;
            if point.has_solution(self.radius).is_none() {
                continue;
            }
            let p = if i_solution == -1 {
                (point.center.distance(&target) - self.radius).abs()
            } else if i_solution == i_sol {
                0.0
            } else {
                f64::MAX
            };
            if nearest.is_none() || p < distance {
                nearest = Some(point);
                distance = p;
            }
            if i_solution == i_sol {
                break;
            }
            i_sol += 1;
        }
        let Some(nearest) = nearest else { return Ok(None) };

        let on_plane = |p: &Pnt2d| elslib::plane_value(p.x(), p.y(), &position);
        let center = on_plane(&nearest.center);
        let circ = Circ::new(Ax2::from_pnt_dir(center, *self.plane.axis().direction()), self.radius)?;
        let circle = Arc::new(Curve::Circle(Circle::from_circ(&circ)));
        let point1 = on_plane(&self.side1.curve()?.d0(nearest.param)?);
        let point2 = on_plane(&self.side2.curve()?.d0(nearest.param2)?);

        let proj = ProjectPointOnCurve::new(the_point, &circle)?;
        let mut target_param = proj.lower_distance_parameter()?;
        let point_on_circle = proj.nearest_point()?;
        // OCCT does not trust the projection near the parameter 0.
        if elclib::value_circ(0.0, &circ).distance(the_point) < point_on_circle.distance(the_point) {
            target_param = 0.0;
        }
        let param1 = ProjectPointOnCurve::new(&point1, &circle)?.lower_distance_parameter()?;
        let param2 = ProjectPointOnCurve::new(&point2, &circle)?.lower_distance_parameter()?;
        let mut is_out =
            (param1 < target_param && param2 < target_param) || (param1 > target_param && param2 > target_param);
        if param1 > param2 {
            is_out = !is_out;
        }
        let (a, b) = if is_out { (param2, param1) } else { (param1, param2) };
        let fillet = MakeEdge::curve_params(&MakeEdge::circle(&circ), a, b)?.edge()?.clone();

        // The edge on the side of the fillet that goes on from it.
        let divide = |side: &Side, param: f64, param_on_circle: f64, starts: bool| -> Result<Edge> {
            let (curve, mut start, mut end) = tool::curve_transformed(&side.edge)?;
            let curve = curve.ok_or(Error::NullObject("ChFi2d_FilletAlgo: an edge without a 3D curve"))?;
            let dir = curve.d1(param)?.d1;
            let circle_dir = circle.d1(param_on_circle)?.d1;
            if (circle_dir.angle(&dir)? > PI / 2.0) != starts {
                start = param;
            } else {
                end = param;
            }
            // An edge of which nothing is left keeps the smallest length.
            if (start - end).abs() < precision::confusion() {
                end = start + precision::confusion();
            }
            Ok(MakeEdge::curve_params(&curve, start, end)?.edge()?.clone())
        };
        let left1 = divide(&self.side1, nearest.param, param1, is_out)?;
        let left2 = divide(&self.side2, nearest.param2, param2, !is_out)?;
        Ok(Some(if self.edges_exchanged {
            (fillet, left2, left1)
        } else {
            (fillet, left1, left2)
        }))
    }

    /// FillPoint: the values of the function at the parameter of the point, or at the first one after it, towards the
    /// limit, that is not on the second curve.
    fn fill_point(&self, point: &mut FilletPoint, limit: f64) -> Result<()> {
        let (curve1, curve2) = (self.side1.curve()?, self.side2.curve()?);
        let mut valid = false;
        let mut step = precision::confusion();
        let (mut center, mut on_curve) = (Pnt2d::default(), Pnt2d::default());
        let mut param = point.param;
        if limit < param {
            step = -step;
        }
        while !((param - step - limit) * (param - limit) <= 0.0) {
            occt_parallel::tick();
            step *= 2.0;
            let d = curve1.d1(param)?;
            on_curve = d.p;
            let vec = d.d1;
            if vec.square_magnitude() >= precision::confusion() {
                let s = if self.start_side { -1.0 } else { 1.0 };
                let mut perp = Vec2d::new(s * vec.y(), -s * vec.x());
                perp.normalize()?;
                perp.multiply(self.radius);
                center = on_curve.translated(&perp);
                let proj = ProjectPointOnCurve2d::init(&on_curve, curve2, self.side2.start, self.side2.end)?;
                if proj.nb_points() == 0 || on_curve.distance(&proj.nearest_point()?) > precision::confusion() {
                    valid = true;
                    break;
                }
            }
            param += step;
        }
        if valid {
            point.param = param;
            point.center = center;
            valid = !is_radius_intersected(curve2, self.side2.start, self.side2.end, &on_curve, &center, true)?;
        }

        let proj = ProjectPointOnCurve2d::new(&center, curve2)?;
        for a in (1..=proj.nb_points()).rev() {
            let p = proj.point(a)?;
            if on_curve.square_distance(&p) < precision::confusion() {
                continue;
            }
            let valid2 = valid && !is_radius_intersected(curve1, self.side1.start, self.side1.end, &center, &p, false)?;
            let mut param_proj = proj.parameter(a)?;
            while curve2.is_periodic() && param_proj < self.side2.start {
                occt_parallel::tick();
                param_proj += curve2.last_parameter() - curve2.first_parameter();
            }
            let d = proj.distance(a)?;
            point.append_value(
                d * d - self.radius * self.radius,
                param_proj >= self.side2.start && param_proj <= self.side2.end && valid2,
            );
            if (d - self.radius).abs() < precision::confusion() {
                point.param2 = param_proj;
            }
        }
        Ok(())
    }

    /// FillDiff: the derivatives, from the difference to a point near by.
    fn fill_diff(&self, point: &mut FilletPoint, diff_step: f64, front: bool) -> Result<()> {
        let delta = if front { diff_step } else { -diff_step };
        let mut diff = FilletPoint::new(point.param + delta);
        self.fill_point(&mut diff, delta * 999.0)?;
        if !point.calculate_diff(&diff) {
            // As in OCCT the values of the first point are not taken out before those of the second go in.
            diff.param = point.param - delta;
            self.fill_point(&mut diff, -delta * 999.0)?;
            point.calculate_diff(&diff);
        }
        Ok(())
    }

    /// ProcessPoint: divides the interval at the parameter. False when it is outside.
    fn process_point(&mut self, left: &FilletPoint, right: &FilletPoint, mut parameter: f64) -> Result<bool> {
        if !(parameter >= left.param && parameter < right.param) {
            return Ok(false);
        }
        let dx = right.param - left.param;
        if parameter - left.param < dx / 100.0 {
            parameter = left.param + dx / 100.0;
        }
        if right.param - parameter < dx / 100.0 {
            parameter = right.param - dx / 100.0;
        }
        self.degree_of_recursion += 1;
        let mut diffx = 0.001 * dx;
        if self.degree_of_recursion > 100 {
            diffx *= 10.0;
            if self.degree_of_recursion > 1000 {
                diffx *= 10.0;
                if self.degree_of_recursion > 3000 {
                    return Ok(true);
                }
            }
        }
        let mut point1 = left.copy();
        let mut point2 = FilletPoint::new(parameter);
        self.fill_point(&mut point2, point1.param)?;
        self.fill_diff(&mut point2, diffx, true)?;
        point1.filter_points(&point2)?;
        self.perform_newton(&point1, &point2)?;
        point2.filter_points(right)?;
        self.perform_newton(&point2, right)?;
        Ok(true)
    }

    /// PerformNewton: looks for zeros between two points, by parabolas through the values and derivatives.
    fn perform_newton(&mut self, left: &FilletPoint, right: &FilletPoint) -> Result<()> {
        if let Some(a) = left.has_solution(self.radius) {
            if left.values[a].valid {
                self.results.push((left.param, self.start_side));
            }
            return Ok(());
        }
        let dx = right.param - left.param;
        if dx < 1.0e-6 * precision::confusion() {
            if right.has_solution(self.radius).is_some_and(|a| right.values[a].valid) {
                self.results.push((right.param, self.start_side));
            }
            return Ok(());
        }
        let half = left.param + dx / 2.0;
        for i in 0..left.values.len() {
            let near = *left.near.get(i).ok_or(OUT_OF_RANGE)?;
            let v = left.values[i];
            let a = (right.values.get(near).ok_or(OUT_OF_RANGE)?.d - v.d) / dx;
            let b = v.d - a * left.param;
            let c = v.v - v.d * left.param + a * left.param * left.param / 2.0;
            let det = b * b - 2.0 * a * c;
            let inside = |x: f64| x > left.param && x < right.param;
            if a.abs() < precision::confusion() {
                // A straight line.
                if b.abs() > 10e-20 {
                    let x0 = -c / b;
                    if inside(x0) {
                        self.process_point(left, right, x0)?;
                    }
                } else {
                    self.process_point(left, right, half)?;
                }
            } else if b.abs() > (det * 1000000.0).abs() {
                // The numbers are too inaccurate.
                self.process_point(left, right, half)?;
            } else if det > 0.0 {
                let det = det.sqrt();
                if !self.process_point(left, right, (-b + det) / a)?
                    && !self.process_point(left, right, (-b - det) / a)?
                {
                    self.process_point(left, right, half)?;
                }
            } else {
                let x0 = -b / a;
                self.process_point(left, right, if inside(x0) { x0 } else { half })?;
            }
        }
        Ok(())
    }
}

const OUT_OF_RANGE: Error = Error::OutOfRange("NCollection_Sequence::Value");

/// The edge with its curve projected on the plane.
fn projected(e: &Edge, plane: &Pln) -> Result<Side> {
    let (curve, start, mut end) = tool::curve_transformed(e)?;
    let curve = curve.ok_or(Error::NullObject("ChFi2d_FilletAlgo: an edge without a 3D curve"))?;
    let surface = Arc::new(Surface::Plane(Plane::from_pln(plane)));
    let c2d = geom_proj_lib::curve2d_fl(&curve, start, end, &surface)?
        .ok_or(Error::NullObject("ChFi2d_FilletAlgo: a curve that has no projection"))?;
    if c2d.is_periodic() {
        let period = c2d.last_parameter() - c2d.first_parameter();
        end = occt_gp::few_turns(end, period);
        while start >= end && period > 0.0 {
            occt_parallel::tick();
            end += period;
        }
    }
    Ok(Side {
        edge: e.clone(),
        curve: Some(c2d),
        start,
        end,
    })
}

/// IsRadiusIntersected: whether the segment from one end of the fillet's radius to the other meets the curve.
fn is_radius_intersected(
    curve: &HCurve2d,
    curve_min: f64,
    curve_max: f64,
    start: &Pnt2d,
    end: &Pnt2d,
    start_connected: bool,
) -> Result<bool> {
    if start.square_distance(end) < precision::square_confusion() {
        return Ok(false);
    }
    let dir = Dir2d::from_vec(&Vec2d::from_points(start, end))?;
    let line = Arc::new(Curve2d::Line(Line2d::from_pnt_dir(*start, dir)));
    let inter = InterCurveCurve::new(curve, &line, precision::confusion())?;
    // Whether the point lies on the segment, except at a start that is on the curve anyway.
    let hits = |p: &Pnt2d| -> Result<bool> {
        Ok((p.distance(start) < precision::confusion() && !start_connected)
            || p.distance(end) < precision::confusion()
            || Vec2d::from_points(p, start).is_opposite(&Vec2d::from_points(p, end), precision::angular())?)
    };
    // OCCT compares the parameter, not the distance, of the projection on the edge with the tolerance.
    for a in (1..=inter.nb_points()).rev() {
        let p = inter.point(a)?;
        let proj = ProjectPointOnCurve2d::init(&p, curve, curve_min, curve_max)?;
        if proj.nb_points() < 1 || proj.lower_distance_parameter()? > precision::confusion() {
            continue;
        }
        if hits(&p)? {
            return Ok(true);
        }
    }
    // Of a segment OCCT looks at the ends of the curve.
    for _ in 0..inter.nb_segments() {
        for u in [curve.first_parameter(), curve.last_parameter()] {
            let p = curve.d0(u)?;
            let proj = ProjectPointOnCurve2d::init(&p, curve, curve_min, curve_max)?;
            if proj.nb_points() > 0 && proj.lower_distance_parameter()? < precision::confusion() && hits(&p)? {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// A value of the function: one for every projection of the centre on the second curve.
#[derive(Clone, Copy, Debug)]
struct Value {
    v: f64,
    /// The derivative.
    d: f64,
    /// Whether the radii of the fillet meet no curve on their way.
    valid: bool,
}

/// FilletPoint: a point of the first curve with the function there.
#[derive(Clone, Debug)]
struct FilletPoint {
    param: f64,
    /// The parameter on the second curve.
    param2: f64,
    center: Pnt2d,
    /// Sorted by value.
    values: Vec<Value>,
    has_diffs: bool,
    /// The value of the next point that belongs to each value, from 0.
    near: Vec<usize>,
}

impl FilletPoint {
    fn new(param: f64) -> FilletPoint {
        FilletPoint {
            param,
            param2: 0.0,
            center: Pnt2d::default(),
            values: Vec::new(),
            has_diffs: false,
            near: Vec::new(),
        }
    }

    /// Copy: the values without what they are near to, and without the centre.
    fn copy(&self) -> FilletPoint {
        FilletPoint {
            values: self.values.clone(),
            has_diffs: self.has_diffs,
            ..FilletPoint::new(self.param)
        }
    }

    fn append_value(&mut self, v: f64, valid: bool) {
        let i = self.values.iter().position(|x| v < x.v).unwrap_or(self.values.len());
        self.values.insert(i, Value { v, d: 0.0, valid });
    }

    /// calculateDiff: true when both points have as many values, so that they belong to each other in their order.
    /// Otherwise each value takes the one nearest to it, unless it has a smaller derivative already.
    fn calculate_diff(&mut self, point: &FilletPoint) -> bool {
        let dx = point.param - self.param;
        let set = self.has_diffs;
        self.has_diffs = self.has_diffs || !self.values.is_empty();
        if point.values.len() == self.values.len() {
            for (a, b) in self.values.iter_mut().zip(&point.values) {
                a.d = (b.v - a.v) / dx;
            }
            return true;
        }
        let mut dy: f64 = 0.0;
        for a in &mut self.values {
            for (i, b) in point.values.iter().enumerate() {
                if i == 0 || (b.v - a.v).abs() < dy.abs() {
                    dy = b.v - a.v;
                }
            }
            if !set || (dy / dx).abs() < a.d.abs() {
                a.d = dy / dx;
            }
        }
        false
    }

    /// FilterPoints: keeps the values that have a partner in the next point, one for each.
    fn filter_points(&mut self, point: &FilletPoint) -> Result<()> {
        let mut diffs: Vec<f64> = Vec::new();
        let dx = point.param - self.param;
        let mut a = 0;
        while a < self.values.len() {
            occt_parallel::tick();
            let va = self.values[a];
            let y = va.v + va.d * dx;
            let mut near = None;
            let mut diff = dx * 10000.0;
            for (b, vb) in point.values.iter().enumerate() {
                let y2 = y + dx * (vb.d - va.d) / 2.0;
                if near.is_none() || (y2 - vb.v).abs() < diff.abs() {
                    near = Some(b);
                    diff = y2 - vb.v;
                }
            }
            // Values that stay on one side of zero and do not turn towards it are of no use.
            let useful = near.filter(|&b| {
                let vb = point.values[b];
                if va.v * vb.v > 0.0 {
                    if va.v * va.d > 0.0 {
                        if va.d.abs() > precision::confusion() {
                            return false;
                        }
                    } else if va.v.abs() > vb.v.abs() && vb.v * vb.d < 0.0 && vb.d.abs() > precision::confusion() {
                        return false;
                    }
                    if (va.v + va.d * dx) * va.v > precision::confusion()
                        && (vb.v + vb.d * dx) * vb.v > precision::confusion()
                    {
                        return false;
                    }
                }
                !((diff / dx).abs() > 1.0e7)
            });
            let Some(near) = useful else {
                self.values.remove(a);
                continue;
            };
            match self.near.iter().position(|&n| n == near) {
                Some(b) if diffs.get(b).ok_or(OUT_OF_RANGE)?.abs() < diff.abs() => {
                    self.values.remove(a);
                }
                Some(b) => {
                    // The old partner goes, and this value moves to its place.
                    self.values.remove(b);
                    self.near.remove(b);
                    diffs.remove(b);
                    self.near.push(near);
                    diffs.push(diff);
                }
                None => {
                    self.near.push(near);
                    diffs.push(diff);
                    a += 1;
                }
            }
        }
        Ok(())
    }

    /// hasSolution: the first value at which the circle touches the second curve.
    fn has_solution(&self, radius: f64) -> Option<usize> {
        self.values
            .iter()
            .position(|x| ((x.v.abs() + radius * radius).abs().sqrt() - radius).abs() < precision::confusion())
    }
}
