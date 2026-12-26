// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep_Intersector`: two edges in the projection plane (HLRBRep_CInter), and the line of sight through a
//! point with the hiding face (HLRBRep_InterCSurf). Those two are the templates of occt-int2d and occt-extrema2.

use super::curve::HlrCurve;
use super::edge_data::EdgeData;
use super::surface::HlrSurface;
use crate::{Error, Result};
use occt_extrema::curve_tool::CurveTool;
use occt_extrema2::curve::Curve3;
use occt_extrema2::int_cs::polygon::Polygon;
use occt_extrema2::int_cs::intf::BoundSortBox;
use occt_extrema2::int_cs::polyhedron::Polyhedron;
use occt_extrema2::int_cs::{HInter, IntersectionPoint as CSPoint};
use occt_geom::{BSplineCurve, BezierCurve, CurveType, Shape as Continuity, SurfaceType};
use occt_gp::{elclib, elslib, precision, Circ, Elips, Hypr, Lin, Parab, Pnt, Vec3};
use occt_int2d::intres2d::{Position, Transition};
use occt_int2d::tool::determine_transition_tan;
use occt_int2d::{Domain, GInter, IntersectionPoint, IntersectionSegment};
use occt_intana::IntConicQuad;

type ER<T> = occt_extrema::Result<T>;

/// HLRBRep_LineTool: a whole line as the curve of HLRBRep_InterCSurf.
struct LineOfSight(Lin);

impl CurveTool for LineOfSight {
    fn first_parameter(&self) -> f64 {
        precision::REAL_FIRST
    }
    fn last_parameter(&self) -> f64 {
        precision::REAL_LAST
    }
    fn get_type(&self) -> CurveType {
        CurveType::Line
    }
    fn nb_intervals(&self, _s: Continuity) -> ER<i32> {
        Ok(1)
    }
    fn intervals(&self, _s: Continuity) -> ER<Vec<f64>> {
        Ok(vec![precision::REAL_FIRST, precision::REAL_LAST])
    }
    fn is_periodic(&self) -> ER<bool> {
        Ok(false)
    }
    fn period(&self) -> ER<f64> {
        Ok(0.0)
    }
    fn resolution(&self, r3d: f64) -> f64 {
        r3d
    }
    fn value(&self, u: f64) -> ER<Pnt> {
        Ok(elclib::value_lin(u, &self.0))
    }
    fn d1(&self, u: f64) -> ER<(Pnt, Vec3)> {
        Ok(elclib::d1_lin(u, &self.0))
    }
    fn d2(&self, u: f64) -> ER<(Pnt, Vec3, Vec3)> {
        let (p, v) = elclib::d1_lin(u, &self.0);
        Ok((p, v, Vec3::default()))
    }
    fn dn(&self, u: f64, n: i32) -> ER<Vec3> {
        Ok(if n == 1 { elclib::d1_lin(u, &self.0).1 } else { Vec3::default() })
    }
    fn line(&self) -> ER<Lin> {
        Ok(self.0)
    }
    fn circle(&self) -> ER<Circ> {
        Err(no_conic())
    }
    fn ellipse(&self) -> ER<Elips> {
        Err(no_conic())
    }
    fn hyperbola(&self) -> ER<Hypr> {
        Err(no_conic())
    }
    fn parabola(&self) -> ER<Parab> {
        Err(no_conic())
    }
    fn bezier(&self) -> ER<&BezierCurve> {
        Err(no_conic())
    }
    fn bspline(&self) -> ER<&BSplineCurve> {
        Err(no_conic())
    }
}

fn no_conic() -> occt_extrema::Error {
    occt_extrema::Error::NoSuchObject("HLRBRep_LineTool: a line")
}

impl Curve3 for LineOfSight {
    fn is_closed(&self) -> ER<bool> {
        Ok(false)
    }
    fn degree(&self) -> ER<i32> {
        Ok(1)
    }
    fn nb_poles(&self) -> ER<i32> {
        Ok(0)
    }
    fn is_rational(&self) -> ER<bool> {
        Ok(false)
    }
    fn for_thread(&self) -> Option<Box<dyn Curve3 + Send>> {
        Some(Box::new(LineOfSight(self.0)))
    }
}

/// HLRBRep_Intersector
#[derive(Clone, Default)]
pub struct Intersector {
    /// The result of `simulate_one_point`; else that of the curves counts.
    single: Option<IntersectionPoint>,
    inter: GInter,
    /// Of the surface that rays go through, with the grids of their triangles: OCCT's, and a fine one.
    polyhedra: [Option<(Polyhedron, BoundSortBox)>; 2],
}

/// One end of an edge moved in by a multiple of `pdist`, or by a part of the edge where that is too far.
struct End {
    decal: f64,
}

impl End {
    fn shift(&mut self, c: &HlrCurve, u: f64, d: f64, part: f64, pdist: f64) -> Result<f64> {
        if part == 0.0 {
            return Ok(0.0);
        }
        let qwe = c.d1_2d(u)?.1.magnitude();
        if qwe > 1e-12 {
            let dd = pdist * self.decal / qwe;
            if dd < d * 0.4 {
                return Ok(dd);
            }
        }
        self.decal = -1.0;
        Ok(d * part)
    }
}

impl Intersector {
    pub fn new() -> Self {
        let mut me = Self::default();
        const MIN_NB_HLR_SAMPLES: i32 = 4;
        me.inter.set_min_nb_samples(MIN_NB_HLR_SAMPLES);
        me
    }

    /// Perform(E1, da1, db1): an edge with itself.
    pub fn perform_self(&mut self, e1: &EdgeData, da1: f64, db1: f64) -> Result<()> {
        self.single = None;
        let c1 = &e1.geometry;
        let (mut a, ta, mut b, tb) = e1.status.bounds();
        let d = b - a;
        if da1 != 0.0 {
            a += d * da1;
        }
        if db1 != 0.0 {
            b -= d * db1;
        }
        let pa = c1.value_2d(a)?;
        let pb = c1.value_2d(b)?;
        let d1 = Domain::new(&pa, c1.parameter_2d(a), ta as f64, &pb, c1.parameter_2d(b), tb as f64);
        let tol = precision::confusion();
        Ok(self.inter.perform_self_domain(c1, &d1, tol, tol)?)
    }

    /// Perform(nA, E1, da1, db1, nB, E2, da2, db2, EnBout): `en_bout` when the edges have a vertex in common; the
    /// ends that lie there are moved in, by more and more as long as they lie on each other.
    #[allow(clippy::too_many_arguments)]
    pub fn perform(
        &mut self,
        e1: &EdgeData,
        da1: f64,
        db1: f64,
        e2: &EdgeData,
        da2: f64,
        db2: f64,
        en_bout: bool,
    ) -> Result<()> {
        self.single = None;
        let (c1, c2) = (&e1.geometry, &e2.geometry);
        let tol = precision::confusion();
        let pdist = if tol < 0.0000001 { 0.0000001 } else { tol };
        let new_end = || End { decal: 100.0 };
        let (mut a1e, mut b1e, mut a2e, mut b2e) = (new_end(), new_end(), new_end(), new_end());
        let domain = |e: &EdgeData, da: f64, db: f64, ae: &mut End, be: &mut End| -> Result<Domain> {
            let c = &e.geometry;
            let (mut a, mut ta, mut b, mut tb) = e.status.bounds();
            let d = b - a;
            a += ae.shift(c, a, d, da, pdist)?;
            b -= be.shift(c, b, d, db, pdist)?;
            let pa = c.value_2d(a)?;
            let pb = c.value_2d(b)?;
            if en_bout {
                ta = -1.0;
                tb = -1.0;
            }
            for t in [&mut ta, &mut tb] {
                if *t as f64 > tol {
                    *t = tol as f32;
                }
            }
            Ok(Domain::new(&pa, c.parameter_2d(a), ta as f64, &pb, c.parameter_2d(b), tb as f64))
        };
        loop {
            occt_parallel::tick();
            let d1 = domain(e1, da1, db1, &mut a1e, &mut b1e)?;
            let d2 = domain(e2, da2, db2, &mut a2e, &mut b2e)?;
            let mut pas_bon = false;
            if en_bout {
                let ends = |d: &Domain| -> Result<_> { Ok((*d.first_point()?, *d.last_point()?)) };
                let ((pa1, pb1), (pa2, pb2)) = (ends(&d1)?, ends(&d2)?);
                let apart = |on: bool, p: &occt_gp::Pnt2d, q: &occt_gp::Pnt2d| if on { p.distance(q) } else { f64::MAX };
                let mut mindist = apart(da1 != 0.0 || da2 != 0.0, &pa1, &pa2);
                let mut cote = 1;
                for (k, dist) in [
                    (2, apart(da1 != 0.0 || db2 != 0.0, &pa1, &pb2)),
                    (3, apart(db1 != 0.0 || da2 != 0.0, &pb1, &pa2)),
                    (4, apart(db1 != 0.0 || db2 != 0.0, &pb1, &pb2)),
                ] {
                    if mindist > dist {
                        mindist = dist;
                        cote = k;
                    }
                }
                if mindist < tol * 1000.0 {
                    let (x, y) = match cote {
                        1 => (&mut a1e, &mut a2e),
                        2 => (&mut a1e, &mut b2e),
                        3 => (&mut b1e, &mut a2e),
                        _ => (&mut b1e, &mut b2e),
                    };
                    x.decal *= 2.0;
                    y.decal *= 2.0;
                    pas_bon = !(a1e.decal < 0.0 || a2e.decal < 0.0 || b1e.decal < 0.0 || b2e.decal <= 0.0);
                }
            }
            if !pas_bon {
                return Ok(self.inter.perform_curves(c1, &d1, c2, &d2, tol, tol)?);
            }
        }
    }

    /// SimulateOnePoint(E1, U, E2, V): the crossing found before, from the other edge's side.
    pub fn simulate_one_point(&mut self, e1: &EdgeData, u: f64, e2: &EdgeData, v: f64) -> Result<()> {
        let (c1, c2) = (&e1.geometry, &e2.geometry);
        let (u3, v3) = (c1.parameter_3d(u), c2.parameter_3d(v));
        let (p13, t13) = c1.d1_2d(u3)?;
        let (_, t23) = c2.d1_2d(v3)?;
        let (mut tr1, mut tr2) = (Transition::default(), Transition::default());
        determine_transition_tan(Position::Middle, &t13, &mut tr1, Position::Middle, &t23, &mut tr2);
        self.single = Some(IntersectionPoint::new(p13, u, v, tr1, tr2, false));
        Ok(())
    }

    /// Load(Surface): the next rays go through another surface.
    pub fn load(&mut self) {
        self.polyhedra = [None, None];
    }

    /// Perform(L, P): the points of the line of sight on the surface; those behind the parameter P do not matter. When
    /// `fine`, a surface without a simple form is cut into nine times as many triangles as in OCCT.
    pub fn perform_ray(&mut self, l: &Lin, p: f64, s: &HlrSurface, fine: bool) -> Result<Vec<CSPoint>> {
        let line = LineOfSight(*l);
        if let Some(points) = ray_through_simple(&line, s)? {
            return Ok(points);
        }
        let (ph, grid) = self.polyhedron_of(s, fine)?;
        let polygon = polygon_of(&line, p, ph)?;
        Ok(HInter::perform_polygon_polyhedron_on_grid(&line, &polygon, s.surface(), ph, grid)?.points)
    }

    /// Shows `wanted` the points of the line of sight on the surface before the parameter `before`, up to the first that it
    /// takes, or all of a simple surface. `p` is that of `perform_ray`. See `HInter::any_point_on_grid`.
    pub fn any_on_ray(&mut self, l: &Lin, p: f64, before: f64, s: &HlrSurface, mut wanted: impl FnMut(&CSPoint) -> Result<bool>) -> Result<()> {
        let line = LineOfSight(*l);
        if let Some(points) = ray_through_simple(&line, s)? {
            return points.iter().try_for_each(|p| wanted(p).map(|_| ()));
        }
        let (ph, grid) = self.polyhedron_of(s, false)?;
        let polygon = polygon_of(&line, p, ph)?;
        let mut error = None;
        let taken = |p: &CSPoint| wanted(p).unwrap_or_else(|e| {
            error = Some(e);
            true
        });
        HInter::any_point_on_grid(&line, &polygon, s.surface(), ph, grid, before, taken)?;
        error.map_or(Ok(()), Err)
    }

    /// The triangles of the surface with their grid, made for the first ray after `load`.
    fn polyhedron_of(&mut self, s: &HlrSurface, fine: bool) -> Result<&(Polyhedron, BoundSortBox)> {
        let place = &mut self.polyhedra[fine as usize];
        if place.is_none() {
            let ph = polyhedron_of(s, if fine { 3 } else { 1 })?;
            let grid = BoundSortBox::new(ph.bounding(), ph.components_bounding())?;
            *place = Some((ph, grid));
        }
        place.as_ref().ok_or(Error::NoSuchObject("HLRBRep_Intersector: no polyhedron"))
    }

    pub fn is_done(&self) -> bool {
        self.single.is_some() || self.inter.is_done()
    }
    /// Point(1), Point(2), ...
    pub fn points(&self) -> &[IntersectionPoint] {
        match &self.single {
            Some(p) => std::slice::from_ref(p),
            None => self.inter.points(),
        }
    }
    /// Segment(1), Segment(2), ...
    pub fn segments(&self) -> &[IntersectionSegment] {
        match self.single {
            Some(_) => &[],
            None => self.inter.segments(),
        }
    }
}

/// The points on a surface of a simple form; None for another one.
fn ray_through_simple(line: &LineOfSight, s: &HlrSurface) -> Result<Option<Vec<CSPoint>>> {
    Ok(match s.get_type() {
        SurfaceType::Plane if s.surface().get_type()? == SurfaceType::BezierSurface => Some(ray_through_bilinear(line, s)?),
        SurfaceType::Plane | SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere | SurfaceType::Torus => {
            Some(HInter::perform(line, s.surface())?.points)
        }
        _ => None,
    })
}

/// The piece of the line of sight that is in the box of the triangles and not behind the parameter `p`.
fn polygon_of(line: &LineOfSight, p: f64, ph: &Polyhedron) -> Result<Polygon> {
    let (x0, y0, z0, x1, y1, z1) = ph.bounding().get().map_err(|_| Error::ConstructionError("Bnd_Box is void"))?;
    let (mut pmin, mut pmax) = (f64::MAX, -f64::MAX);
    for x in [x0, x1] {
        for y in [y0, y1] {
            for z in [z0, z1] {
                let q = elclib::parameter_lin(&line.0, &Pnt::new(x, y, z));
                if pmin > q {
                    pmin = q;
                }
                if pmax < q {
                    pmax = q;
                }
            }
        }
    }
    pmin -= 0.000001;
    pmax += 0.000001;
    if pmin > p {
        // Out of the box, so that the boxes reject it.
        pmin = pmax + 1.0;
        pmax += 2.0;
    } else if pmax > p {
        pmax = p + 0.0000001;
    }
    Ok(Polygon::with_range(line, pmin, pmax, 3)?)
}

/// HLRBRep_ThePolyhedronOfInterCSurf over the whole surface, with the samples of HLRBRep_SurfaceTool `times` as close.
fn polyhedron_of(s: &HlrSurface, times: i32) -> Result<Polyhedron> {
    use occt_intss::adaptor::hsurface_tool::{nb_samples_u, nb_samples_v};
    let a = s.surface();
    // An extrusion or revolution counts as an OtherSurface.
    let (nbsu, nbsv) = match s.get_type() {
        SurfaceType::OtherSurface => (10, 10),
        _ => (nb_samples_u(a)?, nb_samples_v(a)?),
    };
    let (u1, v1) = (a.first_u_parameter(), a.first_v_parameter());
    let (u2, v2) = (a.last_u_parameter(), a.last_v_parameter());
    Ok(Polyhedron::new(a, nbsu * times, nbsv * times, u1, v1, u2, v2)?)
}

/// A bilinear Bezier surface counts as a plane, and OCCT takes the parameters on that plane for those on the surface.
fn ray_through_bilinear(line: &LineOfSight, s: &HlrSurface) -> Result<Vec<CSPoint>> {
    let pl = s.plane()?;
    let ana = IntConicQuad::lin_pln(&line.0, &pl, 1.0e-12, 0.0, 0.0);
    let mut points = Vec::new();
    if !ana.is_done() || ana.is_in_quadric()? || ana.is_parallel()? {
        return Ok(points);
    }
    for i in 1..=ana.nb_points()? {
        let (u, v) = elslib::parameters_pln(&pl, ana.point(i)?);
        points.extend(occt_extrema2::int_cs::compute_append_point(line, ana.param_on_conic(i)?, s.surface(), u, v)?);
    }
    Ok(points)
}
