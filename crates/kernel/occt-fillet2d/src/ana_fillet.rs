// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ChFi2d_AnaFilletAlgo: the fillet between two edges that are segments or arcs of circles, in closed form.

use crate::error::{Error, Result};
use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder::make_face::{plane, MakeFace};
use occt_brepbuilder::make_wire::MakeWire;
use occt_brepbuilder2::make_edge::MakeEdgeP;
use occt_extrema2::ext_cc::ExtremaCurveCurve;
use occt_geom::{CurveType, GeomCurve};
use occt_gp::{elslib, precision, Ax2, Ax22d, Ax2d, Circ, Circ2d, Dir2d, Lin2d, Pln, Pnt, Pnt2d, Vec2d, Vec3};
use occt_intana::ana2d::AnaIntersection;
use occt_shapeanalysis::shape_analysis::ShapeAnalysisWire;
use occt_topo::brep::tool;
use occt_topo::top_exp;
use occt_topo::topods::{Edge, Iterator as TopIterator, Vertex, Wire};
use occt_topo::Orientation;
use std::f64::consts::{FRAC_PI_2, PI};

/// gp::Resolution()
const RESOLUTION: f64 = precision::REAL_SMALL;

/// One of the two edges on the plane.
#[derive(Clone, Debug, Default)]
struct Side {
    edge: Edge,
    is_segment: bool,
    first: Pnt2d,
    last: Pnt2d,
    /// Of an arc.
    center: Pnt2d,
    radius: f64,
    is_cw: bool,
}

/// The arc of a fillet on the plane.
struct Arc2d {
    center: Pnt2d,
    is_cw: bool,
    /// How much of the edges it takes away, in their parameters.
    start: f64,
    end: f64,
    /// Where it meets an arc, if that was computed.
    start_point: Option<Pnt2d>,
    end_point: Option<Pnt2d>,
}

/// ChFi2d_AnaFilletAlgo
#[derive(Clone, Debug, Default)]
pub struct AnaFilletAlgo {
    plane: Pln,
    side1: Side,
    side2: Side,
    fillet: Edge,
    shrinked1: Edge,
    shrinked2: Edge,
}

impl AnaFilletAlgo {
    /// ChFi2d_AnaFilletAlgo(Wire, Plane): the wire has two edges.
    pub fn from_wire(wire: &Wire, plane: &Pln) -> Result<AnaFilletAlgo> {
        let mut a = AnaFilletAlgo::default();
        a.init_wire(wire, plane)?;
        Ok(a)
    }
    /// ChFi2d_AnaFilletAlgo(Edge1, Edge2, Plane): the edges have a common point.
    pub fn from_edges(edge1: &Edge, edge2: &Edge, plane: &Pln) -> Result<AnaFilletAlgo> {
        let mut a = AnaFilletAlgo::default();
        a.init_edges(edge1, edge2, plane)?;
        Ok(a)
    }

    /// Init(Wire, Plane). As in OCCT, an algorithm that has its edges keeps them and takes only another plane.
    pub fn init_wire(&mut self, wire: &Wire, plane: &Pln) -> Result<()> {
        self.plane = *plane;
        for e in TopIterator::of(wire.as_shape()) {
            let e = occt_topo::topods::edge(&e)?;
            if self.side1.edge.is_null() {
                self.side1.edge = e;
            } else if self.side2.edge.is_null() {
                self.side2.edge = e;
            }
        }
        if self.side1.edge.is_null() || self.side2.edge.is_null() {
            return Err(Error::TypeMismatch(
                "The algorithm expects a wire consisting of two linear or circular edges.",
            ));
        }
        self.side1 = side(&self.side1.edge, plane)?;
        self.side2 = side(&self.side2.edge, plane)?;
        Ok(())
    }

    /// Init(Edge1, Edge2, Plane): turns the edges so that they follow each other and makes a wire of them.
    pub fn init_edges(&mut self, edge1: &Edge, edge2: &Edge, plane: &Pln) -> Result<()> {
        let (v11, v12) = finite_vertices(edge1)?;
        let (v21, v22) = finite_vertices(edge2)?;
        let (p11, p12, p21, p22) = (tool::pnt(&v11), tool::pnt(&v12), tool::pnt(&v21), tool::pnt(&v22));
        let common = if is_equal(&p11, &p21) || is_equal(&p11, &p22) {
            p11
        } else if is_equal(&p12, &p21) || is_equal(&p12, &p22) {
            p12
        } else {
            return Err(Error::Failure("The edges have no common point."));
        };
        let first_reversed = is_equal(&common, &p11);
        let second_reversed = !first_reversed && is_equal(&common, &p22);
        let e1 = if first_reversed {
            edge1.reversed()
        } else {
            edge1.clone()
        };
        let e2 = if second_reversed {
            edge2.reversed()
        } else {
            edge2.clone()
        };
        let wire = MakeWire::from_edges(&[e1, e2])?;
        if !wire.is_done() {
            return Err(Error::Failure("Can't make a wire."));
        }
        self.init_wire(wire.wire()?, plane)
    }

    /// Perform(Radius): whether there is a fillet.
    pub fn perform(&mut self, radius: f64) -> Result<bool> {
        if self.side1.edge.is_null() || self.side2.edge.is_null() || radius < precision::confusion() {
            return Ok(false);
        }
        // The formulas are for arcs that do not cross, so the edges are cut where they do.
        let mut is_cut = false;
        if !self.side1.is_segment || !self.side2.is_segment {
            let wire = MakeWire::from_edges(&[self.side1.edge.clone(), self.side2.edge.clone()])?;
            let face = MakeFace::surface(&plane(&self.plane), precision::confusion())?;
            if wire.is_done() && face.is_done() {
                let mut analyzer = ShapeAnalysisWire::new();
                analyzer.init_wire(wire.wire()?, face.face_result()?, precision::confusion())?;
                if analyzer.check_self_intersection()? {
                    is_cut = true;
                    if !self.cut()? {
                        return Ok(false);
                    }
                }
            }
        }

        let ac1 = BRepAdaptorCurve::new(&self.side1.edge)?;
        let ac2 = BRepAdaptorCurve::new(&self.side2.edge)?;
        let Some(mut arc) = self.solve(radius)? else {
            return Ok(false);
        };
        let mut circ = self.circle(&arc, radius)?;

        // A fillet makes an edge shorter, never longer.
        let delta1 = ac1.last_parameter() - ac1.first_parameter();
        let delta2 = ac2.last_parameter() - ac2.first_parameter();
        if !is_cut && (arc.start > delta1 || arc.end > delta2) {
            // An edge that all but disappears gets a slightly smaller radius.
            let little = 100.0 * precision::confusion();
            if !((arc.start - delta1).abs() < little || (arc.end - delta2).abs() < little) {
                return Ok(false);
            }
            let Some(smaller) = self.solve(radius - little)? else {
                return Ok(false);
            };
            // As in OCCT the circle keeps the side it was turned to before.
            circ.set_location(elslib::value_pln(smaller.center.x(), smaller.center.y(), &self.plane));
            // The radius may be below zero now, which OCCT does not check: such a circle misses the edges.
            circ = Circ::new_unchecked(*circ.position(), radius - little);
            arc = smaller;
        }

        let forward1 = self.side1.edge.orientation() == Orientation::Forward;
        let forward2 = self.side2.edge.orientation() == Orientation::Forward;
        let on_plane = |p: &Pnt2d| elslib::value_pln(p.x(), p.y(), &self.plane);
        let pstart = match &arc.start_point {
            Some(p) => on_plane(p),
            None if forward1 => ac1.d0(ac1.last_parameter() - arc.start)?,
            None => ac1.d0(ac1.first_parameter() + arc.start)?,
        };
        let pend = match &arc.end_point {
            Some(p) => on_plane(p),
            None if forward2 => ac2.d0(ac2.first_parameter() + arc.end)?,
            None => ac2.d0(ac2.last_parameter() - arc.end)?,
        };
        let made = MakeEdgeP::curve_points(&MakeEdge::circle(&circ), &pstart, &pend)?;
        if !made.is_done() {
            return Ok(false);
        }
        self.fillet = made.edge()?.clone();

        let (p1, p2) = if forward1 {
            (ac1.d0(ac1.first_parameter())?, pstart)
        } else {
            (pstart, ac1.d0(ac1.last_parameter())?)
        };
        self.shrinked1 = shrinked(&ac1, &p1, &p2)?;
        // OCCT asks the first edge here too.
        let (p1, p2) = if forward1 {
            (pend, ac2.d0(ac2.last_parameter())?)
        } else {
            (ac2.d0(ac2.first_parameter())?, pend)
        };
        self.shrinked2 = shrinked(&ac2, &p1, &p2)?;
        Ok(!self.shrinked1.is_null() && !self.shrinked2.is_null())
    }

    /// Result(): the fillet and what is left of the two edges.
    pub fn result(&self) -> (&Edge, &Edge, &Edge) {
        (&self.fillet, &self.shrinked1, &self.shrinked2)
    }

    /// The formula for the kinds of the two edges.
    fn solve(&self, radius: f64) -> Result<Option<Arc2d>> {
        match (self.side1.is_segment, self.side2.is_segment) {
            (true, true) => self.segment_fillet_segment(radius),
            (true, false) => self.segment_fillet_arc(radius),
            (false, true) => self.arc_fillet_segment(radius),
            (false, false) => self.arc_fillet_arc(radius),
        }
    }

    /// The circle of the fillet in space.
    fn circle(&self, arc: &Arc2d, radius: f64) -> Result<Circ> {
        let position = self.plane.position();
        let cw = arc.is_cw == position.direct();
        let center = elslib::value_pln(arc.center.x(), arc.center.y(), &self.plane);
        let normal = *position.direction();
        Ok(Circ::new(
            Ax2::from_pnt_dir(center, if cw { normal.reversed() } else { normal }),
            radius,
        )?)
    }

    /// SegmentFilletSegment
    fn segment_fillet_segment(&self, radius: f64) -> Result<Option<Arc2d>> {
        let (p11, p12, p22) = (self.side1.first, self.side1.last, self.side2.last);
        if is_equal_2d(&p12, &p11) || is_equal_2d(&p12, &p22) {
            return Ok(None);
        }
        let mut v1 = Vec2d::from_points(&p12, &p11);
        let mut v2 = Vec2d::from_points(&p12, &p22);
        v1.normalize()?;
        v2.normalize()?;
        let mut bisec = 0.5 * (v1 + v2);
        if bisec.square_magnitude() < precision::square_confusion() {
            return Ok(None);
        }
        bisec.normalize()?;
        let beta = v1.angle(&bisec)?;
        // The way along the bisecting line to the centre.
        let l = radius / beta.abs().sin();
        let start = (l * l - radius * radius).sqrt();
        Ok(Some(Arc2d {
            center: p12.translated(&(l * bisec)),
            is_cw: beta > 0.0,
            start,
            end: start,
            start_point: None,
            end_point: None,
        }))
    }

    /// SegmentFilletArc
    fn segment_fillet_arc(&self, radius: f64) -> Result<Option<Arc2d>> {
        let (p11, p12, pc2) = (self.side1.first, self.side1.last, self.side2.center);
        if p11.square_distance(&p12) < RESOLUTION {
            return Ok(None);
        }
        let v1 = Vec2d::from_points(&p12, &p11);
        let mut v2 = Vec2d::from_points(&p12, &pc2);
        // Tangent to the arc.
        v2.rotate(if self.side2.is_cw { FRAC_PI_2 } else { -FRAC_PI_2 });
        let Some(c) = mixed(
            v1,
            v2,
            true,
            &p12,
            &p11,
            &pc2,
            self.side2.radius,
            radius,
            precision::confusion(),
        )?
        else {
            return Ok(None);
        };
        Ok(Some(Arc2d {
            center: c.center,
            is_cw: c.v1.angle(&c.v2)? > 0.0,
            start: c.on_segment,
            end: c.on_arc,
            start_point: None,
            end_point: c.meets_arc,
        }))
    }

    /// ArcFilletSegment
    fn arc_fillet_segment(&self, radius: f64) -> Result<Option<Arc2d>> {
        let (p12, p22, pc1) = (self.side1.last, self.side2.last, self.side1.center);
        if p12.square_distance(&p22) < RESOLUTION {
            return Ok(None);
        }
        let mut v1 = Vec2d::from_points(&p12, &pc1);
        let v2 = Vec2d::from_points(&p12, &p22);
        // Tangent to the arc.
        v1.rotate(if self.side1.is_cw { -FRAC_PI_2 } else { FRAC_PI_2 });
        let found = mixed(
            v1,
            v2,
            false,
            &p12,
            &p22,
            &pc1,
            self.side1.radius,
            radius,
            precision::square_confusion(),
        )?;
        let Some(c) = found else { return Ok(None) };
        Ok(Some(Arc2d {
            center: c.center,
            is_cw: c.v2.angle(&c.v1)? < 0.0,
            start: c.on_arc,
            end: c.on_segment,
            start_point: c.meets_arc,
            end_point: None,
        }))
    }

    /// ArcFilletArc
    fn arc_fillet_arc(&self, radius: f64) -> Result<Option<Arc2d>> {
        let (pc1, pc2, p12) = (self.side1.center, self.side2.center, self.side1.last);
        let mut v1 = Vec2d::from_points(&pc1, &p12);
        let mut v2 = Vec2d::from_points(&pc2, &p12);
        // Tangent to the arcs.
        v1.rotate(if self.side1.is_cw { FRAC_PI_2 } else { -FRAC_PI_2 });
        v2.rotate(if self.side2.is_cw { -FRAC_PI_2 } else { FRAC_PI_2 });
        v1.normalize()?;
        v2.normalize()?;
        let bisec = 0.5 * (v1 + v2);
        if bisec.square_magnitude() < RESOLUTION {
            return Ok(None);
        }
        let checkp = p12.translated(&(radius * bisec));
        let c1 = parallel_circle(&pc1, self.side1.radius, radius, &checkp);
        let c2 = parallel_circle(&pc2, self.side2.radius, radius, &checkp);
        let intersector = AnaIntersection::circ_circ(&c1, &c2);
        // The crossing nearest to the point beside the corner.
        let Some(pc) = nearest(&intersector, |p| checkp.square_distance(p)) else {
            return Ok(None);
        };
        let angle = v1.angle(&v2)?;
        let is_cw = if angle.abs() < precision::angular() {
            Vec2d::from_points(&pc, &pc1).angle(&Vec2d::from_points(&pc, &pc2))? < 0.0
        } else {
            angle > 0.0
        };
        let shrink = |c: &Pnt2d| Ok::<_, Error>(Vec2d::from_points(c, &p12).angle(&Vec2d::from_points(c, &pc))?.abs());
        Ok(Some(Arc2d {
            center: pc,
            is_cw,
            start: shrink(&pc1)?,
            end: shrink(&pc2)?,
            start_point: None,
            end_point: None,
        }))
    }

    /// Cut: shortens the edges to where they cross.
    fn cut(&mut self) -> Result<bool> {
        let no_curve = Error::NullObject("ChFi2d_AnaFilletAlgo: an edge without a 3D curve");
        let (c1, f1, l1) = tool::curve_transformed(&self.side1.edge)?;
        let (c2, f2, l2) = tool::curve_transformed(&self.side2.edge)?;
        let (Some(c1), Some(c2)) = (c1, c2) else {
            return Err(no_curve);
        };
        let extrema = ExtremaCurveCurve::with_ranges(&c1, &c2, f1, l1, f2, l2)?;
        for i in 1..=extrema.nb_extrema() {
            if extrema.distance(i)? >= precision::confusion() {
                continue;
            }
            let (param1, param2) = extrema.parameters(i)?;
            if (l1 - param1).abs() > precision::confusion() && (f2 - param2).abs() > precision::confusion() {
                let e1 = MakeEdge::curve_params(&c1, f1, param1)?;
                if !e1.is_done() {
                    return Ok(false);
                }
                self.side1.edge = e1.edge()?.clone();
                let e2 = MakeEdge::curve_params(&c2, param2, l2)?;
                if !e2.is_done() {
                    return Ok(false);
                }
                self.side2.edge = e2.edge()?.clone();
                let p = project(&self.plane, &extrema.points(i)?.1);
                self.side1.last = p;
                self.side2.first = p;
                return Ok(true);
            }
        }
        Ok(false)
    }
}

/// What SegmentFilletArc and ArcFilletSegment have in common: a fillet between a segment and an arc.
struct Mixed {
    center: Pnt2d,
    on_segment: f64,
    on_arc: f64,
    meets_arc: Option<Pnt2d>,
    v1: Vec2d,
    v2: Vec2d,
}

/// `v1` and `v2` are the directions of the edges away from the corner `p12`, `is_first` tells which of them the segment
/// is, which ends at `end`.
#[allow(clippy::too_many_arguments)]
fn mixed(
    mut v1: Vec2d,
    mut v2: Vec2d,
    is_first: bool,
    p12: &Pnt2d,
    end: &Pnt2d,
    pc: &Pnt2d,
    arc_radius: f64,
    radius: f64,
    tol: f64,
) -> Result<Option<Mixed>> {
    // Edges that run into each other without a corner, or back on themselves, have no fillet.
    if v1.angle(&v2)?.abs() < precision::angular() {
        return Ok(None);
    }
    v2.normalize()?;
    v1.normalize()?;
    let mut bisec = 0.5 * (v1 + v2);
    if bisec.square_magnitude() < RESOLUTION {
        return Ok(None);
    }
    bisec.normalize()?;
    let nearp = p12.translated(&(radius * bisec));
    let nearl = Lin2d::new(*p12, Dir2d::from_vec(&bisec)?);

    // The parallel to the segment on the side of the corner.
    let mut d = if is_first { v1 } else { v2 };
    let mut line = Lin2d::new(*end, Dir2d::from_vec(&-d)?);
    d.rotate(FRAC_PI_2);
    line.translate(&(radius * d));
    if line.distance(&nearp) > radius {
        line.translate(&(-2.0 * radius * d));
    }
    let circ = parallel_circle(pc, arc_radius, radius, &nearp);

    // The centre is the crossing nearest to the bisecting line.
    let Some(center) = nearest(&AnaIntersection::lin_circ(&line, &circ), |p| nearl.distance(p)) else {
        return Ok(None);
    };
    let rf2 = radius * radius;
    let on_segment = (center.square_distance(p12) - rf2).sqrt();
    let pcc = Vec2d::from_points(pc, &center);
    let on_arc = Vec2d::from_points(pc, p12).angle(&pcc)?.abs();

    // The point where the fillet meets the arc.
    let line = Lin2d::new(*pc, Dir2d::from_vec(&pcc)?);
    let circ = Circ2d::new(&Ax2d::new(*pc, Dir2d::DX), arc_radius, true)?;
    let intersector = AnaIntersection::lin_circ(&line, &circ);
    if !intersector.is_done() || intersector.points().is_empty() {
        return Ok(None);
    }
    let meets_arc = intersector
        .points()
        .iter()
        .map(|p| *p.value())
        .find(|p| (p.square_distance(&center) - rf2).abs() < tol);
    Ok(Some(Mixed {
        center,
        on_segment,
        on_arc,
        meets_arc,
        v1,
        v2,
    }))
}

/// The circle at the distance of the fillet radius from an arc, on the side of the point. The radius is not checked, as
/// in OCCT.
fn parallel_circle(center: &Pnt2d, arc_radius: f64, radius: f64, near: &Pnt2d) -> Circ2d {
    let position = Ax22d::from_ax2d(&Ax2d::new(*center, Dir2d::DX), true);
    let circ = Circ2d::from_parts_unchecked(position, arc_radius + radius);
    if arc_radius > radius && circ.distance(near) > radius {
        return Circ2d::from_parts_unchecked(position, arc_radius - radius);
    }
    circ
}

/// The first of the points with the smallest distance.
fn nearest(intersector: &AnaIntersection, distance: impl Fn(&Pnt2d) -> f64) -> Option<Pnt2d> {
    let (mut min_dist, mut found) = (f64::MAX, None);
    if intersector.is_done() {
        for p in intersector.points() {
            let d = distance(p.value());
            if d < min_dist {
                min_dist = d;
                found = Some(*p.value());
            }
        }
    }
    found
}

/// The ends of the edge as it is oriented; an error for an infinite one.
fn finite_vertices(e: &Edge) -> Result<(Vertex, Vertex)> {
    if e.is_null() {
        return Err(Error::NullObject("ChFi2d_AnaFilletAlgo: an edge"));
    }
    let (v1, v2) = top_exp::vertices(e, true);
    if v1.is_null() || v2.is_null() {
        return Err(Error::Failure("An infinite edge."));
    }
    Ok((v1, v2))
}

/// ProjLib::Project(Pln, Pnt)
fn project(plane: &Pln, p: &Pnt) -> Pnt2d {
    let (u, v) = elslib::parameters_pln(plane, p);
    Pnt2d::new(u, v)
}

/// Reads an edge.
fn side(e: &Edge, plane: &Pln) -> Result<Side> {
    let ac = BRepAdaptorCurve::new(e)?;
    let is_segment = match ac.get_type() {
        CurveType::Line => true,
        CurveType::Circle => false,
        _ => return Err(Error::TypeMismatch("A segment or an arc of circle is expected.")),
    };
    let (v1, v2) = finite_vertices(e)?;
    let mut s = Side {
        edge: e.clone(),
        is_segment,
        first: project(plane, &tool::pnt(&v1)),
        last: project(plane, &tool::pnt(&v2)),
        ..Side::default()
    };
    if !is_segment {
        let c = ac.circle()?;
        s.center = project(plane, c.location());
        s.radius = c.radius();
        s.is_cw = is_cw(&ac)?;
    }
    Ok(s)
}

/// isCW: whether the arc runs clockwise around the axis of its circle.
fn is_cw(ac: &BRepAdaptorCurve) -> Result<bool> {
    let (f, l) = (ac.first_parameter(), ac.last_parameter());
    let circ = ac.circle()?;
    let center = *circ.location();
    let axis = Vec3::from_dir(circ.position().direction());
    // OCCT takes the middle from the curve without the location of the edge.
    let curve = ac
        .geom_curve()
        .curve()
        .ok_or(Error::NullObject("ChFi2d_AnaFilletAlgo: no circle"))?;
    let m = curve.d0(0.5 * (f + l))?;
    let startv = Vec3::from_points(&center, &ac.d0(f)?);
    let angle_to = |p: &Pnt| -> Result<f64> {
        let mut a = startv.angle_with_ref(&Vec3::from_points(&center, p), &axis)?;
        while a < 0.0 {
            occt_parallel::tick();
            a += 2.0 * PI;
        }
        Ok(a)
    };
    Ok(angle_to(&m)? > angle_to(&ac.d0(l)?)?)
}

/// The edge on the curve between two points, or a null edge.
fn shrinked(ac: &BRepAdaptorCurve, p1: &Pnt, p2: &Pnt) -> Result<Edge> {
    let curve = ac
        .geom_curve()
        .curve()
        .ok_or(Error::NullObject("ChFi2d_AnaFilletAlgo: no curve"))?;
    let made = MakeEdgeP::curve_points(curve, p1, p2)?;
    Ok(if made.is_done() {
        made.edge()?.clone()
    } else {
        Edge::default()
    })
}

/// IsEqual
fn is_equal(p1: &Pnt, p2: &Pnt) -> bool {
    p1.square_distance(p2) < precision::square_confusion()
}
fn is_equal_2d(p1: &Pnt2d, p2: &Pnt2d) -> bool {
    p1.square_distance(p2) < precision::square_confusion()
}
