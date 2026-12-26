// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! MAT2d_Tool2d: the geometry of the map: bisectors, their points and tangents, counted from 1 in the order they are
//! made.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_extrema2::ext_pc2d::ExtPC2d;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d, Line2d, TrimmedCurve2d};
use occt_geom::{CurveType, Geom2dAdaptorCurve};
use occt_gp::{elclib, precision, Ax2d, Dir2d, Pnt2d, Vec2d};
use occt_int2d::{Domain, GInter};

use super::{at, at_mut, Circuit, Geometry};
use crate::bisector::{Bisec, BisectorCurve, Inter, JoinType, Rules};
use crate::mat::{BisectorId, Pool, Side};
use crate::{Error, Result};

const TOLCONF: f64 = 1.0e-7;
const INF: f64 = precision::infinite();

/// MAT2d_Tool2d
#[derive(Clone, Debug)]
pub struct Tool2d {
    direction: f64,
    join_type: JoinType,
    circuit: Circuit,
    /// The parallel of an open line stays open: the ring has two ends.
    is_open: bool,
    rules: Rules,
    geom_bisectors: Vec<Bisec>,
    geom_pnts: Vec<Pnt2d>,
    geom_vecs: Vec<Vec2d>,
}

/// AreNeighbours: the two elements follow each other in a ring of `nb_edge`.
fn are_neighbours(iedge1: i32, iedge2: i32, nb_edge: i32) -> bool {
    let d = (iedge1 - iedge2).abs();
    d == 1 || d == nb_edge - 1
}

/// Domain: the range of a bisector for an intersection, cut where it leaves the drawing.
fn domain(bisector1: &TrimmedCurve2d, tolerance: f64) -> Result<Domain> {
    let param1 = bisector1.first_parameter();
    let mut param2 = bisector1.last_parameter();
    if param2 > 10000. {
        param2 = 10000.;
        if let Some(BisectorCurve::Ana(a)) = BisectorCurve::of(bisector1.basis_curve()) {
            const LIMIT: f64 = 50000.;
            match &**a.geom2d_curve() {
                Curve2d::Parabola(p) => {
                    let val1 = (LIMIT * p.parab2d().focal()).sqrt();
                    let val2 = (LIMIT * LIMIT).sqrt();
                    param2 = if val1 <= val2 { val1 } else { val2 };
                }
                Curve2d::Hyperbola(h) => {
                    let h = h.hypr2d();
                    let valu1 = LIMIT / h.major_radius();
                    let valu2 = LIMIT / h.minor_radius();
                    let val1 = (valu1 + (valu1 * valu1 - 1.).sqrt()).ln();
                    let val2 = (valu2 + (valu2 * valu2 + 1.).sqrt()).ln();
                    param2 = if val1 <= val2 { val1 } else { val2 };
                }
                _ => {}
            }
        }
    }
    let mut d =
        Domain::new(&bisector1.d0(param1)?, param1, tolerance, &bisector1.d0(param2)?, param2, tolerance);
    if bisector1.basis_curve().is_periodic() {
        d.set_equivalent_parameters(0., 2. * PI)?;
    }
    Ok(d)
}

/// SetTrim: a bisector ends where it first meets the line.
fn set_trim(bis: &mut Bisec, line1: &HCurve2d) -> Result<()> {
    let bisector = bis.value();
    let domain1 = domain(bisector, TOLCONF)?;
    let ub1 = bisector.first_parameter();
    let ub2 = bisector.last_parameter();
    let first_point = bisector.d0(ub1)?;
    let mut u_trim = INF;
    let adap_bisector = Geom2dAdaptorCurve::new(&bis.handle())?;
    let adap_line1 = Geom2dAdaptorCurve::new(line1)?;
    let mut inter = GInter::new();
    // Perform(C1, D1, C2, TolConf, Tol): the second domain comes from the curve.
    let domain2 = GInter::compute_domain(&adap_line1, TOLCONF)?;
    inter.perform_domains(&adap_bisector, &domain1, &adap_line1, &domain2, TOLCONF, TOLCONF)?;
    if inter.is_done() {
        for p in inter.points() {
            let distance = first_point.distance(p.value());
            if distance > 10. * TOLCONF && p.param_on_first() < u_trim {
                u_trim = p.param_on_first();
            }
        }
    }
    if u_trim < ub2 && u_trim > ub1 {
        bis.change_value().set_trim(ub1, u_trim, true, true)?;
    }
    Ok(())
}

/// CheckEnds: one end of the element is as far from the point as given.
fn check_ends(elt: &Geometry, p_com: &Pnt2d, distance: f64, tol: f64) -> Result<bool> {
    if elt.is_point() {
        return Ok(false);
    }
    let curve = elt.trimmed()?;
    let df = p_com.distance(&curve.start_point()?);
    let dl = p_com.distance(&curve.end_point()?);
    Ok((df - distance).abs() <= tol || (dl - distance).abs() <= tol)
}

/// The number of the element an edge of the tree stands for.
fn edge_numbers(pool: &Pool, b: BisectorId) -> Result<(i32, i32)> {
    const NO_EDGE: Error = Error::NoSuchObject("MAT_Bisector: no edge");
    Ok((pool[pool[b].first_edge.ok_or(NO_EDGE)?].edge_number, pool[pool[b].second_edge.ok_or(NO_EDGE)?].edge_number))
}

impl Tool2d {
    /// Sense, SetJoinType and InitItems.
    pub fn new(side: Side, join_type: JoinType, circuit: Circuit, is_open: bool, rules: Rules) -> Tool2d {
        Tool2d {
            direction: if side == Side::Left { 1. } else { -1. },
            join_type,
            circuit,
            is_open,
            rules,
            geom_bisectors: Vec::new(),
            geom_pnts: Vec::new(),
            geom_vecs: Vec::new(),
        }
    }

    pub fn rules(&self) -> Rules {
        self.rules
    }
    pub fn number_of_items(&self) -> i32 {
        self.circuit.number_of_items()
    }
    /// ToleranceOfConfusion
    pub fn tolerance_of_confusion(&self) -> f64 {
        2. * TOLCONF
    }
    pub fn circuit(&self) -> &Circuit {
        &self.circuit
    }
    /// GeomBis(Index)
    pub fn geom_bis(&self, index: i32) -> Result<&Bisec> {
        at(&self.geom_bisectors, index)
    }
    /// GeomElt(Index)
    pub fn geom_elt(&self, index: i32) -> Result<&Geometry> {
        self.circuit.value(index)
    }
    /// GeomPnt(Index)
    pub fn geom_pnt(&self, index: i32) -> Result<&Pnt2d> {
        at(&self.geom_pnts, index)
    }
    fn geom_vec(&self, index: i32) -> Result<&Vec2d> {
        at(&self.geom_vecs, index)
    }
    fn add_vec(&mut self, v: Vec2d) -> i32 {
        self.geom_vecs.push(v);
        self.geom_vecs.len() as i32
    }

    /// FirstPoint: the start of the bisector between an item and the one before, with its distance from the item.
    pub fn first_point(&mut self, item: i32) -> Result<(i32, f64)> {
        let (p, dist) = if let Some(c) = self.circuit.connexion(item) {
            let (p1, p2) = (c.point_on_first, c.point_on_second);
            (Pnt2d::new((p1.x() + p2.x()) * 0.5, (p1.y() + p2.y()) * 0.5), p1.distance(&p2) * 0.5)
        } else {
            match self.circuit.value(item)? {
                Geometry::Curve(c) => (c.d0(c.first_parameter())?, 0.),
                Geometry::Point(p) => (*p, 0.),
            }
        };
        self.geom_pnts.push(p);
        Ok((self.geom_pnts.len() as i32, dist))
    }

    /// TangentBefore: the tangent at the end of an item.
    pub fn tangent_before(&mut self, item: i32, is_open_result: bool) -> Result<i32> {
        let last = item == self.number_of_items();
        let next = match (last, is_open_result) {
            (false, _) => item + 1,
            (true, false) => 1,
            (true, true) => item - 1,
        };
        let v = if let Some(c) = self.circuit.connexion(next) {
            let ((x1, y1), (x2, y2)) = (c.point_on_first.coord(), c.point_on_second.coord());
            Vec2d::new(x2 - x1, y2 - y1)
        } else if let Geometry::Curve(c) = self.circuit.value(item)? {
            c.dn(c.last_parameter(), 1)?
        } else {
            let c = self.circuit.value(next)?.curve()?;
            c.dn(if is_open_result && last { c.last_parameter() } else { c.first_parameter() }, 1)?
        };
        Ok(self.add_vec(v))
    }

    /// TangentAfter: the reversed tangent at the start of an item.
    pub fn tangent_after(&mut self, item: i32, is_open_result: bool) -> Result<i32> {
        if let Some(c) = self.circuit.connexion(item) {
            let ((x1, y1), (x2, y2)) = (c.point_on_first.coord(), c.point_on_second.coord());
            return Ok(self.add_vec(Vec2d::new(x1 - x2, y1 - y2)));
        }
        let v = if let Geometry::Curve(c) = self.circuit.value(item)? {
            c.dn(c.first_parameter(), 1)?
        } else {
            let previous = match (item == 1, is_open_result) {
                (false, _) => item - 1,
                (true, false) => self.number_of_items(),
                (true, true) => 2,
            };
            let c = self.circuit.value(previous)?.curve()?;
            c.dn(if is_open_result && item == 1 { c.first_parameter() } else { c.last_parameter() }, 1)?
        };
        Ok(self.add_vec(v.reversed()))
    }

    /// Tangent: the tangent at the end of a bisector.
    pub fn tangent(&mut self, bisector: i32) -> Result<i32> {
        let b = self.geom_bis(bisector)?.value();
        let v = b.dn(b.last_parameter(), 1)?;
        Ok(self.add_vec(v))
    }

    /// CreateBisector: the geometry of a bisector of the tree.
    pub fn create_bisector(&mut self, pool: &mut Pool, b: BisectorId) -> Result<()> {
        let (edge1, edge2) = edge_numbers(pool, b)?;
        let initial_neighbour = are_neighbours(edge1, edge2, self.number_of_items());
        let on_the_line = initial_neighbour && self.circuit.connexion(edge2).is_none();
        let (elt1, elt2) = (self.circuit.value(edge1)?, self.circuit.value(edge2)?);
        let p = self.geom_pnt(pool[b].issue_point)?;
        let v1 = self.geom_vec(pool[b].first_vector)?;
        let v2 = self.geom_vec(pool[b].second_vector)?;
        let d = self.direction;
        let mut bisector = match (elt1, elt2) {
            (Geometry::Curve(c1), Geometry::Curve(c2)) => {
                Bisec::from_curves(c1, c2, p, v1, v2, d, self.join_type, TOLCONF, on_the_line, self.rules)?
            }
            (Geometry::Point(p1), Geometry::Point(p2)) => Bisec::from_points(p1, p2, p, v1, v2, d, on_the_line)?,
            (Geometry::Point(p1), Geometry::Curve(c2)) => Bisec::from_point_curve(p1, c2, p, v1, v2, d, on_the_line)?,
            (Geometry::Curve(c1), Geometry::Point(p2)) => {
                Bisec::from_curve_point(c1, p2, p, v1, v2, d, TOLCONF, on_the_line)?
            }
        };
        self.trim_bisec(&mut bisector, edge1, initial_neighbour, true)?;
        self.trim_bisec(&mut bisector, edge2, initial_neighbour, false)?;
        self.geom_bisectors.push(bisector);
        pool[b].bisector_number = self.geom_bisectors.len() as i32;
        pool[b].sense = 1.;
        Ok(())
    }

    /// TrimBisec: a bisector of a circle that a connection joins to its neighbour ends at the ray from the centre
    /// through the connection.
    fn trim_bisec(&self, b1: &mut Bisec, index_edge: i32, initial_neighbour: bool, start: bool) -> Result<()> {
        if initial_neighbour {
            return Ok(());
        }
        let Geometry::Curve(_) = self.circuit.value(index_edge)? else { return Ok(()) };
        let Curve2d::Circle(circle) = &**self.circuit.value(index_edge)?.trimmed()?.basis_curve() else {
            return Ok(());
        };
        let next = if index_edge == self.number_of_items() { 1 } else { index_edge + 1 };
        let p2 = if start {
            self.circuit.connexion(index_edge).map(|c| c.point_on_first)
        } else {
            self.circuit.connexion(next).map(|c| c.point_on_second)
        };
        if let Some(p2) = p2 {
            let ori = *circle.circ2d().location();
            let line = Line2d::new(Ax2d::new(ori, Dir2d::new(p2.x() - ori.x(), p2.y() - ori.y())?));
            let ray = TrimmedCurve2d::with_defaults(Curve2d::Line(line), 0., INF)?;
            set_trim(b1, &Arc::new(ray.into()))?;
        }
        Ok(())
    }

    /// TrimBisector(abisector): the bisector ends at its first parameter.
    pub fn trim_bisector(&mut self, pool: &Pool, b: BisectorId) -> Result<bool> {
        let mut param = pool[b].first_parameter;
        let bisector = at_mut(&mut self.geom_bisectors, pool[b].bisector_number)?.change_value();
        if bisector.basis_curve().is_periodic() && param == INF {
            param = bisector.first_parameter() + 2. * PI;
        }
        if param > bisector.basis_curve().last_parameter() {
            param = bisector.basis_curve().last_parameter();
        }
        if bisector.first_parameter() == param {
            return Ok(false);
        }
        bisector.set_trim(bisector.first_parameter(), param, true, true)?;
        Ok(true)
    }

    /// TrimBisector(abisector, apoint): the bisector ends at a point.
    pub fn trim_bisector_at(&mut self, pool: &Pool, b: BisectorId, point: i32) -> Result<bool> {
        let p = *self.geom_pnt(point)?;
        let bisector = at_mut(&mut self.geom_bisectors, pool[b].bisector_number)?.change_value();
        let mut param = BisectorCurve::of_trimmed(bisector)?.parameter(&p)?;
        if bisector.basis_curve().is_periodic() && bisector.first_parameter() > param {
            param += 2. * PI;
        }
        if bisector.first_parameter() >= param || bisector.last_parameter() < param {
            return Ok(false);
        }
        bisector.set_trim(bisector.first_parameter(), param, true, true)?;
        Ok(true)
    }

    /// Projection: the distance of a point from an element; None in the first place when it does not project.
    fn projection(&self, iedge: i32, p_com: &Pnt2d) -> Result<(bool, f64)> {
        let elt = self.circuit.value(iedge)?;
        if let Geometry::Point(p) = elt {
            return Ok((true, p_com.distance(p)));
        }
        let mut distance = INF;
        let curve = elt.trimmed()?;
        // The range of the curve, between its connections if there are any.
        let mut param_min = curve.first_parameter();
        let mut param_max = curve.last_parameter();
        if let Some(c) = self.circuit.connexion(iedge) {
            param_min = c.parameter_on_second;
        }
        let next = if iedge == self.number_of_items() { 1 } else { iedge + 1 };
        if let Some(c) = self.circuit.connexion(next) {
            param_max = c.parameter_on_first;
            if curve.basis_curve().is_periodic() {
                (param_min, param_max) = elclib::adjust_periodic(0., 2. * PI, TOLCONF, param_min, param_max);
            }
        }
        let c1 = Geom2dAdaptorCurve::new(elt.curve()?)?;
        let circle = if c1.get_type() == CurveType::Circle { Some(c1.circle()?) } else { None };
        if let Some(c) = &circle {
            let r = c.radius();
            let mut eps_circ = 100. * TOLCONF;
            if r < 1. {
                eps_circ = TOLCONF / r;
            }
            if (param_max - param_min + 2. * eps_circ) < 2. * PI {
                param_max += eps_circ;
                param_min -= eps_circ;
            }
        } else {
            param_max += TOLCONF;
            param_min -= TOLCONF;
        }
        let ext = ExtPC2d::with_range(p_com, &c1, param_min, param_max, 1.0e-10)?;
        if ext.is_done() {
            let nb = ext.nb_ext()?;
            if nb < 1 {
                return Ok((false, INF));
            }
            for i in 1..=nb {
                let d = ext.square_distance(i)?;
                if d < distance {
                    distance = d;
                }
            }
            distance = distance.sqrt();
        } else if let Some(c) = &circle {
            distance = c.radius();
        }
        Ok((true, distance))
    }

    /// A corner is the nearest place of the contour only between the normals of the curves that meet there.
    fn is_in_sector(&self, iedge: i32, p_com: &Pnt2d) -> Result<bool> {
        let Geometry::Point(p) = self.circuit.value(iedge)? else { return Ok(true) };
        let nb = self.number_of_items();
        let v = Vec2d::from_points(p, p_com);
        const TOL: f64 = TOLCONF * 300.;
        // The curves before and behind the corner, unless a connection to another contour lies between.
        if (iedge > 1 || !self.is_open) && self.circuit.connexion(iedge).is_none() {
            if let Geometry::Curve(c) = self.circuit.value(if iedge == 1 { nb } else { iedge - 1 })? {
                let t = c.dn(c.last_parameter(), 1)?;
                if v.dot(&t) < -TOL * t.magnitude() {
                    return Ok(false);
                }
            }
        }
        let next = if iedge == nb { 1 } else { iedge + 1 };
        if (iedge < nb || !self.is_open) && self.circuit.connexion(next).is_none() {
            if let Geometry::Curve(c) = self.circuit.value(next)? {
                let t = c.dn(c.first_parameter(), 1)?;
                if v.dot(&t) > TOL * t.magnitude() {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    /// IsSameDistance: the point is as far from all elements the two bisectors separate; the distance, infinite when
    /// it is not.
    fn is_same_distance(&self, edges: [i32; 4], p_com: &Pnt2d) -> Result<(bool, f64)> {
        // OCCT takes the point also where it lies beside the sector of a corner. The two bisectors of the corner then lead
        // to a point behind it, and the older bisectors that should be taken back stay.
        if self.rules == Rules::Repaired {
            for e in edges {
                if !self.is_in_sector(e, p_com)? {
                    return Ok((false, INF));
                }
            }
        }
        const EPS: f64 = 1.0e-7;
        let mut dist = [0.; 4];
        let tol = |d: f64| {
            let t = EPS * d;
            if precision::confusion() < t {
                t
            } else {
                precision::confusion()
            }
        };
        // An element that the point does not project on counts with its ends, if they are as far as the other element.
        let pair = |d: &mut [f64; 4], done: (bool, bool), i: usize, j: usize| -> Result<()> {
            let (missing, given) = match done {
                (true, false) => (j, i),
                (false, true) => (i, j),
                _ => return Ok(()),
            };
            if check_ends(self.circuit.value(edges[missing])?, p_com, d[given], tol(d[given]))? {
                d[missing] = d[given];
            }
            Ok(())
        };
        let (done1, d1) = self.projection(edges[0], p_com)?;
        let (done2, d2) = self.projection(edges[1], p_com)?;
        (dist[0], dist[1]) = (d1, d2);
        pair(&mut dist, (done1, done2), 0, 1)?;
        let mut done = [true, true];
        for (k, i) in [2, 3].into_iter().enumerate() {
            if edges[i] == edges[0] {
                dist[i] = dist[0];
            } else if edges[i] == edges[1] {
                dist[i] = dist[1];
            } else {
                (done[k], dist[i]) = self.projection(edges[i], p_com)?;
            }
        }
        pair(&mut dist, (done[0], done[1]), 2, 3)?;

        const EPS_DIST: f64 = TOLCONF * 300.;
        let intersection = self.join_type == JoinType::Intersection;
        let mut distance = dist[0];
        if intersection && precision::is_infinite(distance) {
            if let Some(d) = dist[1..].iter().find(|d| !precision::is_infinite(**d)) {
                distance = *d;
            }
        }
        for d in dist {
            if intersection && precision::is_infinite(d) {
                continue;
            }
            if (d - distance).abs() > EPS_DIST {
                return Ok((false, INF));
            }
        }
        Ok((true, distance))
    }

    /// IntersectBisector: where two neighbouring bisectors meet: the distance from the elements, infinite when they do
    /// not. `int_pnt` becomes the number of the point.
    pub fn intersect_bisector(
        &mut self,
        pool: &mut Pool,
        one: BisectorId,
        two: BisectorId,
        int_pnt: &mut i32,
    ) -> Result<f64> {
        let nb = self.number_of_items();
        let (if1, is1) = edge_numbers(pool, one)?;
        let (if2, is2) = edge_numbers(pool, two)?;
        // OCCT answers infinity for a bisector whose geometry is missing.
        let (n1, n2) = (pool[one].bisector_number, pool[two].bisector_number);
        let (Ok(b1), Ok(b2)) = (self.geom_bis(n1), self.geom_bis(n2)) else { return Ok(INF) };
        let (bisector1, bisector2) = (b1.value(), b2.value());

        // Bisectors that start at the two sides of one connection start at the same point, which does not count.
        let neighbours1 = are_neighbours(if1, is1, nb);
        let neighbours2 = are_neighbours(if2, is2, nb);
        if neighbours1 && neighbours2 {
            if let (Some(c2), Some(c1)) = (self.circuit.connexion(is2), self.circuit.connexion(is1)) {
                if c2.first_line == c1.second_line && c1.first_line == c2.second_line {
                    return Ok(INF);
                }
            }
        }

        let domain1 = domain(bisector1, TOLCONF)?;
        let domain2 = domain(bisector2, TOLCONF)?;
        if domain1.last_parameter()? - domain1.first_parameter()? < TOLCONF
            || domain2.last_parameter()? - domain2.first_parameter()? < TOLCONF
        {
            return Ok(INF);
        }
        let inter = Inter::new(b1, &domain1, b2, &domain2, TOLCONF, TOLCONF, true)?;
        if !inter.is_done() || inter.is_empty()? {
            return Ok(INF);
        }

        // Of the points as far from all elements, the one nearest to the starts of the bisectors.
        let edges = [if1, is1, if2, is2];
        let mut distance_mini = INF;
        let (mut param1, mut param2) = (INF, INF);
        let mut solution = Pnt2d::default();
        let mut valid = false;
        for segment in inter.segments() {
            // A short segment is searched for such a point.
            let mut found: Option<(Pnt2d, f64)> = None;
            if segment.has_first_point() && segment.has_last_point() {
                let p1 = *segment.first_point()?.value();
                let p2 = *segment.last_point()?.value();
                let length = p1.distance(&p2);
                if length <= TOLCONF {
                    let (ok, d) = self.is_same_distance(edges, &p1)?;
                    if ok {
                        found = Some((p1, d));
                    }
                } else if length <= 10. * TOLCONF {
                    let dir = Dir2d::new(p2.x() - p1.x(), p2.y() - p1.y())?;
                    let mut dist = 0.;
                    while dist <= length + TOLCONF {
                        occt_parallel::tick();
                        let p = p1.translated(&(dist * Vec2d::from_dir(&dir)));
                        let (ok, d) = self.is_same_distance(edges, &p)?;
                        if ok {
                            found = Some((p, d));
                            break;
                        }
                        dist += TOLCONF;
                    }
                }
            }
            if let Some((p, d)) = found {
                let a = BisectorCurve::of_trimmed(bisector1)?.parameter(&p)?;
                let b = BisectorCurve::of_trimmed(bisector2)?.parameter(&p)?;
                if a < param1 && b < param2 {
                    (param1, param2) = (a, b);
                    distance_mini = d;
                    solution = p;
                    valid = true;
                }
            }
        }
        if let [p] = inter.points() {
            solution = *p.value();
            param1 = p.param_on_first();
            param2 = p.param_on_second();
            (valid, distance_mini) = self.is_same_distance(edges, &solution)?;
        } else {
            for p in inter.points() {
                let (ok, d) = self.is_same_distance(edges, p.value())?;
                if ok && d > TOLCONF {
                    let (a, b) = (p.param_on_first(), p.param_on_second());
                    if a < param1 && b < param2 {
                        (param1, param2) = (a, b);
                        distance_mini = d;
                        solution = *p.value();
                        valid = true;
                    }
                }
            }
        }
        if !valid {
            return Ok(INF);
        }

        // A point at the start of one of the bisectors does not count, but for a bisector from a connection between
        // neighbours: the middle of the connection may lie on the other bisector (a rectangle in a rectangle, joined
        // from a corner to a side).
        let mut check_start = true;
        if neighbours1 && neighbours2 && is1 == if2 {
            if self.circuit.connexion(is1).is_some() {
                check_start = false;
                param1 += TOLCONF;
            }
            if self.circuit.connexion(is2).is_some() {
                check_start = false;
                param2 += TOLCONF;
            }
        }
        let starts = (bisector1.start_point()?, bisector2.start_point()?);
        self.geom_pnts.push(solution);
        *int_pnt = self.geom_pnts.len() as i32;
        if check_start && (starts.0.distance(&solution) < TOLCONF || starts.1.distance(&solution) < TOLCONF) {
            return Ok(INF);
        }
        let second = pool[one].second_parameter;
        if second < INF && second < param1 * (1. - TOLCONF) {
            return Ok(INF);
        }
        let first = pool[two].first_parameter;
        if first < INF && first < param2 * (1. - TOLCONF) {
            return Ok(INF);
        }
        pool[one].second_parameter = param1;
        pool[two].first_parameter = param2;
        Ok(distance_mini)
    }

    /// Distance: how far two points of a bisector are apart.
    pub fn distance(&self, pool: &Pool, b: BisectorId, param1: f64, param2: f64) -> Result<f64> {
        if param1 != INF && param2 != INF {
            let bis = self.geom_bis(pool[b].bisector_number)?.value();
            return Ok(bis.d0(param1)?.distance(&bis.d0(param2)?));
        }
        Ok(INF)
    }

    /// BisecFusion: the first bisector goes on over the second, which separates the same elements.
    pub fn bisec_fusion(&mut self, i1: i32, i2: i32) -> Result<()> {
        let bisector1 = self.geom_bis(i1)?.value();
        let bisector2 = self.geom_bis(i2)?.value();
        let fused = match BisectorCurve::of_trimmed(bisector1)? {
            BisectorCurve::CC(bcc1) => {
                // A computed bisector starts at a point and does not go beyond it: it is made anew from the last point
                // of the second and ends at the last point of the first.
                let bid = Vec2d::new(1., 0.);
                let p2 = bisector2.d0(bisector2.last_parameter())?;
                let p1 = bisector1.d0(bisector1.last_parameter())?;
                let mut bis = Bisec::from_curves(
                    bcc1.curve2(),
                    bcc1.curve1(),
                    &p2,
                    &bid,
                    &bid,
                    self.direction,
                    self.join_type,
                    TOLCONF,
                    false,
                    self.rules,
                )?;
                let BisectorCurve::CC(b) = BisectorCurve::of_trimmed(bis.value())? else {
                    return Err(Error::NoSuchObject("Bisector_BisecCC"));
                };
                let (uf1, ul1) = (b.first_parameter(), b.parameter(&p1)?);
                bis.change_value().set_trim(uf1, ul1, true, true)?;
                bis
            }
            BisectorCurve::Ana(bana) => {
                let du = bisector2.last_parameter() - bisector2.first_parameter();
                let uf1 = bisector1.first_parameter() - du;
                let ul1 = bisector1.last_parameter();
                let mut bana = bana.clone();
                // OCCT trims a closed conic too. The curve then takes the length of the trim for its period, and the
                // next trim moves by multiples of that.
                if !bana.geom2d_curve().is_periodic() || self.rules == Rules::Occt {
                    bana.set_trim(uf1, ul1)?;
                }
                Bisec::from_trimmed_ana(bana, uf1, ul1)?
            }
            BisectorCurve::PC(b) => {
                // The bisector of a curve and a point runs along the whole curve: its trim goes back to the end of the
                // second. OCCT takes it for a Bisector_BisecAna and follows a null pointer.
                let uf1 = b.parameter(&bisector2.d0(bisector2.last_parameter())?)?;
                if uf1 >= bisector1.first_parameter() {
                    return Err(Error::NoSuchObject("Bisector_BisecAna"));
                }
                let mut fused = self.geom_bis(i1)?.clone();
                fused.change_value().set_trim(uf1, bisector1.last_parameter(), true, true)?;
                fused
            }
        };
        *at_mut(&mut self.geom_bisectors, i1)? = fused;
        Ok(())
    }
}
