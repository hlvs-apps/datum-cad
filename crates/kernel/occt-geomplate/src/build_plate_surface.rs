// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomPlate_BuildPlateSurface: the surface that fills a contour and goes through given curves and points, with the tangent
//! planes and curvatures that they ask for.
//!
//! The curves are put on an initial surface, a plane as a rule. The plate then says how that surface is deformed. After each
//! round the errors between the points decide whether more points are needed.

use crate::average_plane::{Aij, AxesOption, BuildAveragePlane, NormalOption};
use crate::constraint::{CurveConstraint, PointConstraint};
use crate::continuity::{g2_gaps, LocalProps};
use crate::error::{Error, Result};
use crate::make_approx::MakeApprox;
use crate::plate::{FreeGtoCConstraint, GtoCConstraint, PinpointConstraint, Plate, D1, D2};
use crate::surface::PlateSurface;
use crate::vec::{acute_angle, angle, is_equal, is_opposite, unit};
use occt_brepadaptor::{Curve2dAdaptor, CurveAdaptor, CurveOnSurface, SurfaceAdaptor};
use occt_brepbuilder2::gcpnts::AbscissaPoint;
use occt_extrema2::ext_ps::ExtPS;
use occt_geom::geom2d::{BezierCurve2d, Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{CurveType, Geom2dAdaptorCurve, GeomAdaptorSurface, GeomSurface, HSurface, RectangularTrimmedSurface, Shape, Surface, SurfD1, SurfD2};
use occt_geomfill::law::funcs::LawInterpol;
use occt_geomfill::law::LawFunction;
use occt_gp::{precision, Pnt, Pnt2d, Vec2d, Vec3, XY, XYZ};
use occt_int2d::GInter;
use occt_projapprox::hcomp::{approx_curve_on_surface, CompProjectedCurve};
use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

/// The numbers of a GeomPlate_BuildPlateSurface; [`Settings::default`] holds OCCT's defaults.
#[derive(Clone, Copy, Debug)]
pub struct Settings {
    /// The power of the Laplacian, at least 2.
    pub degree: i32,
    /// The mean number of points on a curve. With 0 each curve keeps its own number.
    pub nb_pts_on_cur: i32,
    /// The largest number of rounds, at least 1.
    pub nb_iter: i32,
    pub tol2d: f64,
    pub tol3d: f64,
    pub tol_ang: f64,
}

impl Default for Settings {
    fn default() -> Self {
        Settings { degree: 3, nb_pts_on_cur: 10, nb_iter: 3, tol2d: 0.00001, tol3d: 0.0001, tol_ang: 0.01 }
    }
}

/// Parameters on each curve, two by two the ends of an interval.
type Intervals = Vec<Vec<f64>>;

/// GeomPlate_BuildPlateSurface.
#[derive(Clone, Debug)]
pub struct BuildPlateSurface {
    settings: Settings,
    lin_cont: Vec<CurveConstraint>,
    pnt_cont: Vec<PointConstraint>,
    /// The parameters of the points on each curve, and of those that the plate takes.
    par_cont: Vec<Vec<f64>>,
    plate_cont: Vec<Vec<f64>>,
    surf_init: Option<HSurface>,
    planar_surf_init: Option<HSurface>,
    surf_init_is_given: bool,
    plate_surface: Option<PlateSurface>,
    plate: Plate,
    prev_plate: Plate,
    /// 1 for a curve that runs against the contour.
    sense: Vec<i32>,
    /// For each curve as it was added its place in the contour, from 0.
    init_order: Vec<usize>,
    g0_error: f64,
    g1_error: f64,
    g2_error: f64,
    proj: Option<ExtPS>,
    tol_u: f64,
    tol_v: f64,
    nb_bounds: usize,
    is_linear: bool,
    free: bool,
}

/// -PP + P3d as OCCT adds them.
fn difference(from: &Pnt, to: &Pnt) -> XYZ {
    XYZ::new(-from.x() + to.x(), -from.y() + to.y(), -from.z() + to.z())
}

fn plate_d1(d: &SurfD1) -> D1 {
    D1 { du: d.d1u.xyz(), dv: d.d1v.xyz() }
}

fn plate_d1_of(d: &SurfD2) -> D1 {
    D1 { du: d.d1u.xyz(), dv: d.d1v.xyz() }
}

/// OCCT gives Plate_D2 the second derivatives in the order UU, VV, UV, but Plate_D2 takes them for UU, UV, VV.
fn plate_d2(d: &SurfD2) -> D2 {
    D2 { duu: d.d2u.xyz(), duv: d.d2v.xyz(), dvv: d.d2uv.xyz() }
}

/// gp_Vec2d::Angle, NaN for a null vector, folded above a right angle.
fn curve_angle(v1: &Vec2d, v2: &Vec2d) -> f64 {
    let a = v1.angle(v2).unwrap_or(f64::NAN);
    if a > FRAC_PI_2 {
        PI - a
    } else {
        a
    }
}

/// The interval of `param` with a radius of `radius`.
fn add_interval(intervals: &mut Vec<f64>, param: f64, radius: f64) {
    intervals.push(param - radius);
    intervals.push(param + radius);
}

/// Whether a parameter lies in one of the intervals. OCCT looks at them only up to the first that holds it.
fn in_interval(intervals: &[f64], param: f64) -> bool {
    intervals.chunks_exact(2).any(|i| param > i[0] && param < i[1])
}

impl BuildPlateSurface {
    /// GeomPlate_BuildPlateSurface(Degree, NbPtsOnCur, NbIter, Tol2d, Tol3d, TolAng, ..). TolCurv and Anisotropie have no
    /// effect in OCCT.
    pub fn new(settings: Settings) -> Result<Self> {
        if settings.nb_iter < 1 {
            return Err(Error::Construction("GeomPlate :  Number of iteration must be >= 1"));
        }
        if settings.degree < 2 {
            return Err(Error::Construction("GeomPlate : the degree resolution must be upper of 2"));
        }
        Ok(BuildPlateSurface {
            settings,
            lin_cont: vec![],
            pnt_cont: vec![],
            par_cont: vec![],
            plate_cont: vec![],
            surf_init: None,
            planar_surf_init: None,
            surf_init_is_given: false,
            plate_surface: None,
            plate: Plate::new(),
            prev_plate: Plate::new(),
            sense: vec![],
            init_order: vec![],
            g0_error: 0.,
            g1_error: 0.,
            g2_error: 0.,
            proj: None,
            tol_u: 0.,
            tol_v: 0.,
            nb_bounds: 0,
            is_linear: true,
            free: false,
        })
    }

    /// GeomPlate_BuildPlateSurface(Surf, Degree, ..): with an initial surface.
    pub fn with_surface(surf: HSurface, settings: Settings) -> Result<Self> {
        let mut b = Self::new(settings)?;
        b.load_init_surface(surf);
        Ok(b)
    }

    /// GeomPlate_BuildPlateSurface(NPoints, TabCurve, Tang, Degree, NbIter, Tol2d, Tol3d, TolAng, ..): curves with their
    /// numbers of points and their orders.
    pub fn from_curves(curves: Vec<(CurveAdaptor, i32, i32)>, degree: i32, nb_iter: i32, tol2d: f64, tol3d: f64, tol_ang: f64) -> Result<Self> {
        if curves.is_empty() {
            return Err(Error::Construction("GeomPlate : the bounds Array is null"));
        }
        if curves.iter().map(|c| c.1).sum::<i32>() == 0 {
            return Err(Error::Construction("GeomPlate : the resolution is impossible if the number of constraints points is 0"));
        }
        let mut b = Self::new(Settings { degree, nb_pts_on_cur: 0, nb_iter, tol2d, tol3d, tol_ang })?;
        for (curve, nb_points, order) in curves {
            b.add_curve(CurveConstraint::new(curve, order, nb_points, 0.0001, 0.01, 0.1)?);
        }
        Ok(b)
    }

    /// Init(): forgets the constraints.
    pub fn init(&mut self) {
        self.lin_cont.clear();
        self.pnt_cont.clear();
    }
    /// LoadInitSurface(Surf).
    pub fn load_init_surface(&mut self, surf: HSurface) {
        self.surf_init = Some(surf);
        self.surf_init_is_given = true;
    }
    /// Add(Cont): a curve.
    pub fn add_curve(&mut self, cont: CurveConstraint) {
        self.lin_cont.push(cont);
    }
    /// Add(Cont): a point.
    pub fn add_point(&mut self, cont: PointConstraint) {
        self.pnt_cont.push(cont);
    }
    /// SetNbBounds: how many of the first curves make the contour. Without it all do.
    pub fn set_nb_bounds(&mut self, nb_bounds: usize) {
        self.nb_bounds = nb_bounds;
    }

    fn init_surface(&self) -> Result<&HSurface> {
        self.surf_init.as_ref().ok_or(Error::Failure("GeomPlate_BuildPlateSurface: no initial surface"))
    }

    fn geom_adaptor(surf: &HSurface) -> Result<SurfaceAdaptor> {
        Ok(SurfaceAdaptor::Geom(GeomAdaptorSurface::new(surf)?))
    }

    /// Prepares the projection of points on the initial surface.
    fn init_projection(&mut self) -> Result<()> {
        let surf = self.init_surface()?.clone();
        let (u1, u2, v1, v2) = surf.bounds();
        let adaptor = Self::geom_adaptor(&surf)?;
        self.tol_u = adaptor.u_resolution(self.settings.tol3d)?;
        self.tol_v = adaptor.v_resolution(self.settings.tol3d)?;
        let mut proj = ExtPS::empty(&adaptor);
        proj.initialize(&adaptor, u1, u2, v1, v2, self.tol_u, self.tol_v)?;
        self.proj = Some(proj);
        Ok(())
    }

    /// ProjectCurve: a curve on the initial surface as a B-spline, a point as a Bezier curve without length, or None.
    fn project_curve(&self, curv: &CurveAdaptor) -> Result<Option<HCurve2d>> {
        let hsur = Self::geom_adaptor(self.init_surface()?)?;
        let tol3d = self.settings.tol3d;
        let projector = CompProjectedCurve::with_tols(&hsur, curv, tol3d / 10., tol3d / 10.)?;
        let (first, last) = projector.bounds(1)?;
        if projector.nb_curves() != 1
            || (curv.first_parameter() - first).abs() > precision::p_confusion()
            || (curv.last_parameter() - last).abs() > precision::p_confusion()
        {
            let (single, p2d) = projector.is_single_pnt(1)?;
            return Ok(if single { Some(Arc::new(Curve2d::Bezier(BezierCurve2d::new(vec![p2d, p2d])?))) } else { None });
        }
        let max_seg = 20 + projector.build_intervals(Shape::C3)?.len() as i32 - 1;
        let appr = approx_curve_on_surface(&projector, &hsur, (first, last), tol3d, max_seg, 10, Shape::C1, false, true)?;
        Ok(appr.curve2d().map(|b| Arc::new(Curve2d::BSpline(b.clone()))))
    }

    /// ProjectPoint: the nearest place on the initial surface.
    fn project_point(&mut self, p3d: &Pnt) -> Result<Pnt2d> {
        let proj = self.proj.as_mut().ok_or(Error::Failure("GeomPlate_BuildPlateSurface: no initial surface"))?;
        proj.perform(p3d)?;
        let mut nearest = 1;
        if proj.nb_ext()? > 1 {
            let mut dist2mini = proj.square_distance(1)?;
            for i in 2..=proj.nb_ext()? {
                let d = proj.square_distance(i)?;
                if d < dist2mini {
                    dist2mini = d;
                    nearest = i;
                }
            }
        }
        let (u, v) = proj.point(nearest)?.parameter();
        Ok(Pnt2d::new(u, v))
    }

    /// The place of a point of a curve on the initial surface: from the projected curve, the 2D curve, or the projection of
    /// the point.
    fn place_on_curve(&mut self, i: usize, u: f64) -> Result<Pnt2d> {
        let c = &self.lin_cont[i];
        if let Some(projected) = c.projected_curve() {
            return Ok(projected.value(u)?);
        }
        if let Some(c2d) = c.curve2d_on_surf()? {
            return Ok(c2d.value(u)?);
        }
        let p = c.d0(u)?;
        self.project_point(&p)
    }

    /// Puts all points on the initial surface; with `again` false only those that have no place yet.
    fn project_points(&mut self, again: bool) -> Result<()> {
        for i in 0..self.pnt_cont.len() {
            if again || !self.pnt_cont[i].has_pnt2d_on_surf() {
                let p = self.pnt_cont[i].d2().p;
                let place = self.project_point(&p)?;
                self.pnt_cont[i].set_pnt2d_on_surf(place);
            }
        }
        Ok(())
    }

    /// TrierTab: from the curves of the contour to the places of the curves as they were added.
    fn sort_init_order(&mut self) {
        let mut sorted = vec![0; self.init_order.len()];
        for (i, from) in self.init_order.iter().enumerate() {
            sorted[*from] = i;
        }
        self.init_order = sorted;
    }

    /// Perform(): computes the surface. When that fails without an exception, [`BuildPlateSurface::is_done`] or a missing
    /// [`BuildPlateSurface::surface`] tell.
    pub fn perform(&mut self) -> Result<()> {
        self.plate_surface = None;
        if self.nb_bounds == 0 {
            self.nb_bounds = self.lin_cont.len();
        }
        if self.nb_bounds > self.lin_cont.len() {
            return Err(Error::OutOfRange("GeomPlate_BuildPlateSurface: NbBounds"));
        }
        self.plate.init();
        let nb_lin = self.lin_cont.len();
        if nb_lin + self.pnt_cont.len() == 0 {
            return Ok(());
        }
        if !self.surf_init_is_given {
            self.compute_surf_init()?;
        } else if nb_lin >= 2 {
            self.init_order = (0..nb_lin).collect();
            self.courbe_jointive(self.settings.tol3d)?;
            self.sort_init_order();
        } else if nb_lin > 0 {
            self.sense = vec![0];
            self.init_order = vec![0];
        }
        if self.surf_init.is_none() {
            return Ok(());
        }
        self.init_projection()?;
        self.place_constraints()?;
        if nb_lin != 0 && self.settings.nb_pts_on_cur != 0 {
            self.calcul_nb_pts_init()?;
        }
        let (pnt_inter, pnt_g1g1) = self.intersect()?;

        self.free = !self.is_linear;
        let mut nb_boucle = 0;
        loop {
            occt_parallel::tick();
            nb_boucle += 1;
            if nb_lin != 0 {
                self.discretise(&pnt_inter, &pnt_g1g1)?;
                self.load_curve(nb_boucle, 2)?;
                if !self.pnt_cont.is_empty() {
                    self.load_point(2)?;
                }
            } else {
                self.load_point(2)?;
            }
            // ComputeAnisotropie always gives 1.
            self.plate.solve_ti(self.settings.degree, 1.0)?;
            if !self.plate.is_done() {
                return Ok(());
            }
            let mut surface = PlateSurface::new(self.init_surface()?.clone(), self.plate.clone());
            let (umin, umax, vmin, vmax) = self.plate.uv_box()?;
            surface.set_bounds(umin, umax, vmin, vmax)?;
            self.plate_surface = Some(surface);
            // The last round counts even when the goal is not reached.
            let fini = nb_lin == 0 || self.verif_surface(nb_boucle)? || nb_boucle >= self.settings.nb_iter;
            if fini {
                self.verif_points()?;
                return Ok(());
            }
        }
    }

    /// The part of Perform that puts the curves and points on the initial surface. When a curve does not fit there, a
    /// B-spline surface through the bounds and then the plane take its place.
    fn place_constraints(&mut self) -> Result<()> {
        let mut ok = true;
        for i in 0..self.lin_cont.len() {
            if self.lin_cont[i].curve2d_on_surf()?.is_none() {
                match self.project_curve(&self.lin_cont[i].curve3d())? {
                    Some(c) => self.lin_cont[i].set_curve2d_on_surf(Some(c)),
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
        }
        if !ok {
            let tol3d = self.settings.tol3d;
            // Without a first plate OCCT reads a null handle here.
            let plate = self.plate_surface.as_ref().ok_or(Error::Failure("GeomPlate_BuildPlateSurface: a curve has no projection"))?;
            let app = MakeApprox::new(plate, tol3d, 1, 3, 15. * tol3d, -1, Shape::C0, 1.3)?;
            self.surf_init = Some(Arc::new(Surface::BSpline(app.surface().clone())));
            self.init_projection()?;
            ok = true;
            for i in 0..self.lin_cont.len() {
                match self.project_curve(&self.lin_cont[i].curve3d())? {
                    Some(c) => self.lin_cont[i].set_curve2d_on_surf(Some(c)),
                    None => {
                        ok = false;
                        break;
                    }
                }
            }
            if ok {
                self.project_points(true)?;
            } else {
                self.surf_init = self.planar_surf_init.clone();
                self.init_projection()?;
                for i in 0..self.lin_cont.len() {
                    let c = self.project_curve(&self.lin_cont[i].curve3d())?;
                    self.lin_cont[i].set_curve2d_on_surf(c);
                }
            }
        }
        self.project_points(false)
    }

    /// The parameter in the middle between the points `i` and `i + 1` of a curve.
    fn middle(&self, c: usize, i: usize) -> Result<f64> {
        match self.par_cont[c].get(i..i + 2) {
            Some(p) => Ok((p[0] + p[1]) / 2.),
            None => Err(Error::OutOfRange("GeomPlate_BuildPlateSurface: fewer than 3 points on a curve")),
        }
    }

    /// EcartContraintesMil: the distance, the angle and the difference of curvature between each two points of a curve.
    fn ecart_contraintes_mil(&mut self, c: usize) -> Result<Vec<[f64; 3]>> {
        let nb_pt = match self.par_cont[c].len() {
            n if n < 3 => 4,
            n => n,
        };
        let order = self.lin_cont[c].order();
        let mut errors = Vec::with_capacity(nb_pt - 1);
        for i in 0..nb_pt - 1 {
            let u = self.middle(c, i)?;
            let place = self.place_on_curve(c, u)?;
            let cont = &self.lin_cont[c];
            let plate = self.plate_surface.as_ref().ok_or(Error::Failure("GeomPlate_BuildPlateSurface: no surface"))?;
            errors.push(match order {
                0 => [plate.d0(place.x(), place.y())?.distance(&cont.d0(u)?), 0., 0.],
                1 => {
                    let want = cont.d1(u)?;
                    let have = plate.d1(place.x(), place.y())?;
                    let angle = acute_angle(&have.d1u.crossed(&have.d1v), &want.d1u.crossed(&want.d1v));
                    [have.p.distance(&want.p), angle, 0.]
                }
                2 => {
                    let have = LocalProps::new(plate.d2(place.x(), place.y())?, 0.001);
                    let gaps = g2_gaps(&have, &cont.lprop_surf(u)?)?;
                    [gaps.distance, gaps.angle, gaps.curvature]
                }
                _ => [0.; 3],
            });
        }
        Ok(errors)
    }

    /// Calls `f` with the parameters at which Disc2dContour and Disc3dContour sample a curve: its first point, and for each
    /// interval from the second on the quarters and the end.
    fn contour_parameters(par: &[f64]) -> Vec<f64> {
        let mut all: Vec<f64> = par.first().copied().into_iter().collect();
        for w in par.windows(2).skip(1) {
            let (uj, ujp1) = (w[0], w[1]);
            all.extend([(ujp1 + 3. * uj) / 4., (ujp1 + uj) / 2., (3. * ujp1 + uj) / 4., ujp1]);
        }
        all
    }

    /// The points that Perform has put on a curve.
    fn points_on_curve(&self, i: usize) -> Result<&[f64]> {
        let points = self.par_cont.get(i).filter(|_| i < self.lin_cont.len());
        points.map(Vec::as_slice).ok_or(Error::OutOfRange("GeomPlate_BuildPlateSurface: no points on the curve"))
    }

    /// Disc2dContour(4, Seq2d): the places of the constraints on the initial surface.
    pub fn disc_2d_contour(&mut self) -> Result<Vec<XY>> {
        let mut seq2d = vec![];
        self.init_projection()?;
        for p in &self.pnt_cont {
            if p.order() != -1 {
                seq2d.push(p.pnt2d_on_surf().xy());
            }
        }
        for i in 0..self.lin_cont.len() {
            if self.lin_cont[i].order() != -1 {
                for u in Self::contour_parameters(self.points_on_curve(i)?) {
                    seq2d.push(self.place_on_curve(i, u)?.xy());
                }
            }
        }
        Ok(seq2d)
    }

    /// Disc3dContour(4, iordre, Seq3d): the same points in space, or with `iordre` 1 the normals there.
    pub fn disc_3d_contour(&mut self, iordre: i32) -> Result<Vec<XYZ>> {
        let mut seq3d = vec![];
        self.init_projection()?;
        for p in &self.pnt_cont {
            if p.order() != -1 {
                let d = p.d2();
                seq3d.push(if iordre == 0 { d.p.xyz() } else { d.d1u.crossed(&d.d1v).xyz() });
            }
        }
        for (i, cont) in self.lin_cont.iter().enumerate() {
            if cont.order() != -1 {
                for u in Self::contour_parameters(self.points_on_curve(i)?) {
                    seq3d.push(if iordre == 0 {
                        cont.d0(u)?.xyz()
                    } else {
                        let d = cont.d1(u)?;
                        d.d1u.crossed(&d.d1v).xyz()
                    });
                }
            }
        }
        Ok(seq3d)
    }

    pub fn is_done(&self) -> bool {
        self.plate.is_done()
    }
    /// Surface(): the filled surface.
    pub fn surface(&self) -> Option<&PlateSurface> {
        self.plate_surface.as_ref()
    }
    /// SurfInit().
    pub fn surf_init(&self) -> Option<&HSurface> {
        self.surf_init.as_ref()
    }
    /// The places in the contour that Perform has given to the curves that are there now.
    fn places_in_contour(&self) -> Result<&[usize]> {
        let n = self.lin_cont.len();
        let places = self.init_order.get(..n).filter(|places| places.iter().all(|at| *at < n));
        places.ok_or(Error::OutOfRange("GeomPlate_BuildPlateSurface: a curve has no place in the contour"))
    }
    /// Sense(): for each curve as it was added whether it runs against the contour (1) or not (0).
    pub fn sense(&self) -> Result<Vec<i32>> {
        Ok(self.places_in_contour()?.iter().map(|at| self.sense[*at]).collect())
    }
    /// Curves2d(): the curves on the initial surface, in the order in which they were added.
    pub fn curves2d(&self) -> Result<Vec<Option<HCurve2d>>> {
        self.places_in_contour()?.iter().map(|at| self.lin_cont[*at].curve2d_on_surf()).collect()
    }
    /// Order(): for each curve of the contour the place, from 1, at which it was added.
    pub fn order(&self) -> Result<Vec<usize>> {
        let places = self.places_in_contour()?;
        let mut result = vec![0; places.len()];
        for (i, at) in places.iter().enumerate() {
            result[*at] = i + 1;
        }
        Ok(result)
    }
    /// G0Error(): the largest distance from the curves.
    pub fn g0_error(&self) -> f64 {
        self.g0_error
    }
    /// G1Error(): the largest angle.
    pub fn g1_error(&self) -> f64 {
        self.g1_error
    }
    /// G2Error(): the largest difference of curvature.
    pub fn g2_error(&self) -> f64 {
        self.g2_error
    }
    /// G0Error(Index), G1Error(Index) and G2Error(Index) for one curve of the contour, counted from 1. OCCT keeps the
    /// numbers in a table for NbPtsOnCur points, reads what it has not set there and writes past its end.
    pub fn errors_of(&mut self, index: usize) -> Result<[f64; 3]> {
        let at = index.checked_sub(1).ok_or(Error::OutOfRange("GeomPlate_BuildPlateSurface::G0Error"))?;
        self.points_on_curve(at)?;
        let mut max = [0.; 3];
        for e in self.ecart_contraintes_mil(at)? {
            for (m, x) in max.iter_mut().zip(e) {
                if x > *m {
                    *m = x;
                }
            }
        }
        Ok(max)
    }
    /// CurveConstraint(order), counted from 1 along the contour.
    pub fn curve_constraint(&self, order: usize) -> Option<&CurveConstraint> {
        self.lin_cont.get(order.wrapping_sub(1))
    }
    /// PointConstraint(order), counted from 1.
    pub fn point_constraint(&self, order: usize) -> Option<&PointConstraint> {
        self.pnt_cont.get(order.wrapping_sub(1))
    }

    /// CourbeJointive: puts the curves of the contour one behind the other; true when it is closed.
    fn courbe_jointive(&mut self, tolerance: f64) -> Result<bool> {
        self.sense = vec![0; self.lin_cont.len()];
        let mut result = true;
        for j in 0..self.nb_bounds.saturating_sub(1) {
            let cj = &self.lin_cont[j];
            let end = if self.sense[j] == 1 { cj.first_parameter() } else { cj.last_parameter() };
            let p1 = cj.d0(end)?;
            let mut found = None;
            for i in j + 1..self.nb_bounds {
                let ci = &self.lin_cont[i];
                if p1.distance(&ci.d0(ci.first_parameter())?) < tolerance {
                    found = Some((i, 0));
                } else if p1.distance(&ci.d0(ci.last_parameter())?) < tolerance {
                    found = Some((i, 1));
                }
                if found.is_some() {
                    break;
                }
            }
            match found {
                Some((i, sense)) => {
                    self.lin_cont.swap(j + 1, i);
                    self.init_order.swap(j + 1, i);
                    self.sense[j + 1] = sense;
                }
                None => result = false,
            }
        }
        let last = self.nb_bounds.checked_sub(1).ok_or(Error::OutOfRange("GeomPlate_BuildPlateSurface: no bounds"))?;
        let (c_last, c_first) = (&self.lin_cont[last], &self.lin_cont[0]);
        let p2 = c_first.d0(c_first.first_parameter())?;
        let end = if self.sense[last] == 1 { c_last.first_parameter() } else { c_last.last_parameter() };
        Ok(result && c_last.d0(end)?.distance(&p2) < tolerance)
    }

    fn is_order_g1(&self) -> bool {
        self.lin_cont.iter().all(|c| c.order() >= 1)
    }

    /// The start of a curve along the contour and the way from there to its end.
    fn start_and_way(&self, i: usize) -> (f64, f64) {
        let (first, last) = (self.lin_cont[i].first_parameter(), self.lin_cont[i].last_parameter());
        let way = last - first;
        if self.sense[i] == 1 {
            (last, -way)
        } else {
            (first, way)
        }
    }

    /// The plane as initial surface, three times as large as the points on it.
    fn set_plane(&mut self, bap: &BuildAveragePlane) -> Result<()> {
        let (u1, u2, v1, v2) = bap.min_max_box();
        let (du, dv) = (u2 - u1, v2 - v1);
        let plane = Arc::new(Surface::Plane(bap.plane()?.clone()));
        let trimmed = RectangularTrimmedSurface::new(plane, u1 - du, u2 + du, v1 - dv, v2 + dv, true, true)?;
        self.surf_init = Some(Arc::new(Surface::RectangularTrimmed(trimmed)));
        Ok(())
    }

    /// ComputeSurfInit: the plane that lies best between the constraints. When the curves are much longer than their
    /// projections on it, a first plate of order 2 becomes the initial surface.
    fn compute_surf_init(&mut self) -> Result<()> {
        let (nb_lin, nb_pnt) = (self.lin_cont.len(), self.pnt_cont.len());
        self.init_order = (0..nb_lin).collect();
        let joined = nb_lin != 0 && self.courbe_jointive(self.settings.tol3d)?;
        let mut has_plane = false;
        if joined && self.is_order_g1() {
            has_plane = self.plane_from_normals()?;
            self.is_linear = self.is_linear && has_plane;
        }
        self.sort_init_order();
        if !has_plane {
            const NB_POINT: usize = 20;
            let n_option = if nb_pnt != 0 || !joined || nb_lin != self.nb_bounds { NormalOption::Inertia } else { NormalOption::MaxFlow };
            let mut pts = Vec::with_capacity(NB_POINT * nb_lin + nb_pnt);
            for i in 0..nb_lin {
                let (start, way) = self.start_and_way(i);
                for j in 0..NB_POINT {
                    pts.push(self.lin_cont[i].d0(start + j as f64 * way / NB_POINT as f64)?);
                }
            }
            pts.extend(self.pnt_cont.iter().map(|p| p.d2().p));
            if !joined {
                self.nb_bounds = 0;
            }
            let tol = self.settings.tol3d / 1000.;
            let bap = BuildAveragePlane::from_points(&pts, NB_POINT * self.nb_bounds, tol, AxesOption::Inertia, n_option)?;
            if !bap.is_plane() {
                return Ok(());
            }
            self.set_plane(&bap)?;
        }
        if nb_lin != 0 && self.is_linear {
            self.is_linear = self.metrics_agree()?;
        }
        if !self.is_linear {
            self.surface_of_order_2()?;
        }
        Ok(())
    }

    /// The plane that all normals of the constraints look at from one side; false when there is none.
    fn plane_from_normals(&mut self) -> Result<bool> {
        const LIN_TOL: f64 = 0.001;
        const ANG_TOL: f64 = 0.001;
        const NB_POINT: usize = 20;
        const DISCR: usize = NB_POINT / 4;
        let known = |vecs: &[Vec3], n: &Vec3| vecs.iter().any(|v| is_equal(v, n, LIN_TOL, ANG_TOL));
        let mut pts = Vec::with_capacity((NB_POINT + 1) * self.lin_cont.len() + self.pnt_cont.len());
        let mut vecs: Vec<Vec3> = vec![];
        let mut aset: Vec<Aij> = vec![];
        let mut last_vec = Vec3::new(0., 0., 0.);
        for i in 0..self.lin_cont.len() {
            let mut new_vecs: Vec<Vec3> = vec![];
            let (start, way) = self.start_and_way(i);
            let cont = &self.lin_cont[i];
            let mut to_reverse = false;
            if i > 0 {
                let d = cont.d1(start)?;
                to_reverse = is_opposite(&last_vec, &d.d1u.crossed(&d.d1v), ANG_TOL);
            }
            let mut normal = Vec3::new(0., 0., 0.);
            for j in 0..=NB_POINT {
                let inter = j as f64 * way / NB_POINT as f64;
                if j % DISCR != 0 {
                    pts.push(cont.d0(start + inter)?);
                    continue;
                }
                let d = cont.d1(start + inter)?;
                pts.push(d.p);
                normal = unit(&d.d1u.crossed(&d.d1v));
                if to_reverse {
                    normal = -normal;
                }
                if !known(&vecs, &normal) && !known(&new_vecs, &normal) {
                    new_vecs.push(normal);
                }
            }
            if !BuildAveragePlane::half_space(&new_vecs, &mut vecs, &mut aset, LIN_TOL, ANG_TOL) {
                return Ok(false);
            }
            last_vec = normal;
        }
        for cont in &self.pnt_cont {
            let d = cont.d2();
            pts.push(d.p);
            if cont.order() < 1 {
                continue;
            }
            let normal = unit(&d.d1u.crossed(&d.d1v));
            if !known(&vecs, &normal) {
                // The normal of a point may look to either side.
                let fits = BuildAveragePlane::half_space(&[normal], &mut vecs, &mut aset, LIN_TOL, ANG_TOL)
                    || BuildAveragePlane::half_space(&[-normal], &mut vecs, &mut aset, LIN_TOL, ANG_TOL);
                if !fits {
                    return Ok(false);
                }
            }
        }
        vecs.retain(|v| v.square_magnitude() != 0.);
        let bap = BuildAveragePlane::from_normals(&vecs, &pts)?;
        self.set_plane(&bap)?;
        Ok(true)
    }

    /// Whether the curves are neither much longer nor much shorter than their projections on the plane.
    fn metrics_agree(&self) -> Result<bool> {
        const R1: f64 = 2.;
        const R2: f64 = 0.6;
        const NB_POINT: i32 = 20;
        let Surface::RectangularTrimmed(trimmed) = &**self.init_surface()? else {
            return Err(Error::Failure("GeomPlate_BuildPlateSurface: the initial surface is no trimmed plane"));
        };
        let hsur = Self::geom_adaptor(trimmed.basis_surface())?;
        let tol3d = self.settings.tol3d;
        for cont in &self.lin_cont {
            let (first, last) = (cont.first_parameter(), cont.last_parameter());
            let step = (last - first) / f64::from(NB_POINT);
            let curve = cont.curve3d();
            let projected = CompProjectedCurve::with_tols(&hsur, &curve, tol3d, tol3d)?;
            let a_proj = CurveOnSurface::new(Curve2dAdaptor::Other(Box::new(projected)), hsur.clone())?;
            for j in 1..NB_POINT {
                let inter = first + f64::from(j) * step;
                let a1 = curve.d1(inter)?.d1.magnitude();
                let a2 = a_proj.d1(inter)?.d1.magnitude();
                let ratio = if a2 <= 1.0e-20 { 1.0e20 } else { a1 / a2 };
                if ratio > R1 || ratio < R2 {
                    return Ok(false);
                }
            }
        }
        Ok(true)
    }

    /// The end of ComputeSurfInit: a plate through the points alone, as a B-spline surface.
    fn surface_of_order_2(&mut self) -> Result<()> {
        self.planar_surf_init = self.surf_init.clone();
        self.init_projection()?;
        for i in 0..self.lin_cont.len() {
            if self.lin_cont[i].curve2d_on_surf()?.is_none() {
                let c = self.project_curve(&self.lin_cont[i].curve3d())?;
                self.lin_cont[i].set_curve2d_on_surf(c);
            }
        }
        self.project_points(false)?;
        if !self.lin_cont.is_empty() && self.settings.nb_pts_on_cur != 0 {
            self.calcul_nb_pts_init()?;
        }
        let (pnt_inter, pnt_g1g1) = self.intersect()?;
        self.discretise(&pnt_inter, &pnt_g1g1)?;
        self.load_curve(0, 0)?;
        if !self.pnt_cont.is_empty() {
            self.load_point(0)?;
        }
        self.plate.solve_ti(2, 1.0)?;
        if !self.plate.is_done() {
            return Ok(());
        }
        let tol3d = self.settings.tol3d;
        let plate = PlateSurface::new(self.init_surface()?.clone(), self.plate.clone());
        let app = MakeApprox::new(&plate, tol3d, 1, 3, 15. * tol3d, -1, Shape::C0, 1.1)?;
        self.plate_surface = Some(plate);
        self.surf_init = Some(Arc::new(Surface::BSpline(app.surface().clone())));
        self.surf_init_is_given = true;
        self.plate.init();
        for c in &mut self.lin_cont {
            c.set_curve2d_on_surf(None);
        }
        Ok(())
    }

    /// The 2D curve of a constraint, which has to be there.
    fn curve2d(&self, i: usize) -> Result<HCurve2d> {
        self.lin_cont[i].curve2d_on_surf()?.ok_or(Error::Failure("GeomPlate_BuildPlateSurface: a curve has no projection"))
    }

    /// Intersect: where the curves meet on the initial surface. The first table holds the intervals in which a curve gives up
    /// its points because the other one has them, the second those in which the tangent planes of two curves do not agree.
    fn intersect(&self) -> Result<(Intervals, Intervals)> {
        let n = self.lin_cont.len();
        let mut pnt_inter = vec![vec![]; n];
        let mut pnt_g1g1 = vec![vec![]; n];
        let Settings { tol2d, tol3d, tol_ang, .. } = self.settings;
        for i in 0..n {
            let curve_i = self.curve2d(i)?;
            let ci = Geom2dAdaptorCurve::new(&curve_i)?;
            for j in i..n {
                let curve_j = self.curve2d(j)?;
                let cj = Geom2dAdaptorCurve::new(&curve_j)?;
                let mut intersection = GInter::new();
                if i == j {
                    intersection.perform_self(&ci, tol2d * 10., tol2d * 10.)?;
                } else {
                    intersection.perform(&ci, &cj, tol2d * 10., tol2d * 10.)?;
                }
                if intersection.is_empty()? {
                    continue;
                }
                let (cont_i, cont_j) = (&self.lin_cont[i], &self.lin_cont[j]);
                for int2d in intersection.points() {
                    let (par_i, par_j) = (int2d.param_on_first(), int2d.param_on_second());
                    let dist = cont_i.d0(par_i)?.distance(&cont_j.d0(par_j)?);
                    if !(dist < tol3d) {
                        // Two points far from each other have the same place.
                        add_interval(&mut pnt_inter[i], par_i, ci.resolution(dist));
                        if j != i {
                            add_interval(&mut pnt_inter[j], par_j, cj.resolution(dist));
                        }
                        continue;
                    }
                    let mut tolint = ci.resolution(tol3d);
                    let speed = ci.d1(par_i)?.d1.magnitude();
                    if speed > 1.0e-7 {
                        let aux = tol3d / speed;
                        if aux > 100. * tolint {
                            tolint *= 100.;
                        } else {
                            tolint = aux;
                        }
                    } else {
                        tolint *= 100.;
                    }
                    add_interval(&mut pnt_inter[i], par_i, tolint);
                    let places = || -> Result<f64> { Ok(curve_angle(&curve_i.d1(par_i)?.d1, &curve_j.d1(par_j)?.d1)) };
                    // Curves that run on into each other need more room.
                    let room = |a1: f64| if (a1.abs() - PI).abs() < tol_ang { 100000. * tol3d } else { 100. * tol3d };
                    match (cont_i.order(), cont_j.order()) {
                        (1, 1) => {
                            let (di, dj) = (cont_i.d2(par_i)?, cont_j.d2(par_j)?);
                            let v16 = di.d1u.crossed(&di.d1v);
                            let v26 = dj.d1u.crossed(&dj.d1v);
                            let ant = acute_angle(&v16, &v26);
                            if (v16.dot(&di.d2uv) - v16.dot(&dj.d2uv)).abs() > tol3d / 1000. || ant.abs() > tol3d / 1000. {
                                let tol = room(places()?);
                                add_interval(&mut pnt_g1g1[i], par_i, ci.resolution(tol));
                                add_interval(&mut pnt_g1g1[j], par_j, cj.resolution(tol));
                            }
                        }
                        (0, 1) | (1, 0) => {
                            let i_is_g0 = cont_i.order() == 0;
                            let (vec, d) = if i_is_g0 {
                                (cont_i.curve3d().d1(par_i)?.d1, cont_j.d1(par_j)?)
                            } else {
                                (cont_j.curve3d().d1(par_j)?.d1, cont_i.d1(par_i)?)
                            };
                            let angle = (FRAC_PI_2 - angle(&vec, &d.d1u.crossed(&d.d1v))).abs();
                            if angle > tol_ang / 10. {
                                let tol = room(places()?);
                                let (c, par, k) = if i_is_g0 { (&cj, par_j, j) } else { (&ci, par_i, i) };
                                let mut coin = c.resolution(tol);
                                coin *= angle / tol_ang * 10.;
                                add_interval(&mut pnt_g1g1[k], par, coin);
                            }
                        }
                        _ => {}
                    }
                }
            }
        }
        Ok((pnt_inter, pnt_g1g1))
    }

    /// Discretise: the parameters of the points on the curves, close together at the ends, and which of them the plate takes.
    /// Where tangent planes do not agree, the plate gets the point alone.
    fn discretise(&mut self, pnt_inter: &Intervals, pnt_g1g1: &Intervals) -> Result<()> {
        let n = self.lin_cont.len();
        self.plate_cont = vec![vec![]; n];
        self.par_cont = vec![vec![]; n];
        const NBINT: i32 = 20;
        let share = |i: i32, n: i32| (1. - (f64::from(i) * PI / f64::from(n)).cos()) / 2.;
        for i in 0..n {
            let cont = &self.lin_cont[i];
            let (uinit, ufinal) = (cont.first_parameter(), cont.last_parameter());
            // The parameter as a law of the length of the 2D curve.
            let c2d = cont.curve2d_on_surf()?;
            let mut law = match &c2d {
                Some(c2d) => {
                    let ac2d = Geom2dAdaptorCurve::new(c2d)?;
                    let length2d = AbscissaPoint::length(&ac2d, uinit, ufinal, None)?;
                    let mut tab = vec![Pnt2d::new(0., uinit)];
                    for ii in 1..NBINT {
                        let u = uinit + (ufinal - uinit) * share(ii, NBINT);
                        tab.push(Pnt2d::new(AbscissaPoint::length(&ac2d, uinit, u, None)?, u));
                    }
                    tab.push(Pnt2d::new(length2d, ufinal));
                    Some((LawInterpol::build(&tab, false)?, length2d))
                }
                None => None,
            };
            let nb_pnt = cont.nb_points();
            for j in 1..=nb_pnt {
                let inter = if j == nb_pnt {
                    ufinal
                } else if let Some((law, length2d)) = &mut law {
                    // OCCT halves the product, not the share.
                    let cur_length = *length2d * (1. - (f64::from(j - 1) * PI / f64::from(nb_pnt - 1)).cos()) / 2.;
                    law.value(cur_length)?
                } else {
                    uinit + (ufinal - uinit) * share(j - 1, nb_pnt - 1)
                };
                self.par_cont[i].push(inter);
                if in_interval(&pnt_inter[i], inter) {
                    continue;
                }
                if !pnt_g1g1[i].is_empty() {
                    if in_interval(&pnt_g1g1[i], inter) {
                        let c2d = c2d.as_ref().ok_or(Error::Failure("GeomPlate_BuildPlateSurface: a curve has no projection"))?;
                        let place = Geom2dAdaptorCurve::new(c2d)?.d0(inter)?;
                        let p3d = self.lin_cont[i].d0(inter)?;
                        self.load_place(&place, &p3d)?;
                        continue;
                    }
                } else if pnt_inter[i].is_empty() {
                    // The ends count only on a plane, and not on a circle, whose ends are one point.
                    let inner = j > 1 && j < nb_pnt;
                    if !inner && (self.surf_init_is_given || Geom2dAdaptorCurve::new(&self.curve2d(i)?)?.get_type() == CurveType::Circle) {
                        continue;
                    }
                }
                self.plate_cont[i].push(inter);
            }
        }
        Ok(())
    }

    /// Loads the way from the initial surface to a point.
    fn load_place(&mut self, place: &Pnt2d, p3d: &Pnt) -> Result<()> {
        let pp = self.init_surface()?.d0(place.x(), place.y())?;
        self.plate.load(&PinpointConstraint::new(place.xy(), difference(&pp, p3d), 0, 0));
        Ok(())
    }

    /// CalculNbPtsInit: the numbers of points from the lengths of the curves.
    fn calcul_nb_pts_init(&mut self) -> Result<()> {
        let lengths = self.lin_cont.iter().map(|c| c.length()).collect::<Result<Vec<f64>>>()?;
        let len_t = lengths.iter().fold(0., |s, l| s + l);
        let nt_point = f64::from(self.settings.nb_pts_on_cur * self.lin_cont.len() as i32);
        for (c, length) in self.lin_cont.iter_mut().zip(lengths) {
            match c.order() {
                0 => c.set_nb_points((1.2 * nt_point * length / len_t) as i32),
                1 => c.set_nb_points((nt_point * length / len_t) as i32),
                2 => c.set_nb_points((0.7 * nt_point * length / len_t) as i32),
                _ => {}
            }
            if c.nb_points() < 3 {
                c.set_nb_points(3);
            }
        }
        Ok(())
    }

    /// LoadCurve: gives the points on the curves to the plate, with the tangent planes and curvatures up to `order_max`.
    fn load_curve(&mut self, nb_boucle: i32, order_max: i32) -> Result<()> {
        for i in 0..self.lin_cont.len() {
            let tang = self.lin_cont[i].order().min(order_max);
            if tang == -1 {
                continue;
            }
            for k in 0..self.plate_cont[i].len() {
                let u = self.plate_cont[i][k];
                let p3d = self.lin_cont[i].d0(u)?;
                let place = self.place_on_curve(i, u)?;
                self.load_place(&place, &p3d)?;
                let init = self.init_surface()?;
                if tang == 1 {
                    let want = self.lin_cont[i].d1(u)?;
                    let init = init.d1(place.x(), place.y())?;
                    self.load_tangent(&place, &init, &want, nb_boucle)?;
                } else if tang == 2 {
                    let want = self.lin_cont[i].d2(u)?;
                    let init = init.d2(place.x(), place.y())?;
                    self.load_curvature(&place, &init, &want)?;
                }
            }
        }
        Ok(())
    }

    /// A tangent plane: G1 across the initial surface, or free along the plane when that surface was no plane.
    fn load_tangent(&mut self, place: &Pnt2d, init: &SurfD1, want: &SurfD1, nb_boucle: i32) -> Result<()> {
        let d1 = (plate_d1(init), plate_d1(want));
        if !self.free {
            self.plate.load(&GtoCConstraint::g1(place.xy(), d1, None)?);
        } else if nb_boucle == 1 {
            self.plate.load(&FreeGtoCConstraint::g1(place.xy(), d1, 1., 0)?);
        } else {
            let mut normal = want.d1u.crossed(&want.d1v);
            let norm = normal.magnitude();
            if norm > 1.0e-12 {
                normal.divide(norm);
            }
            let [der_u, der_v] = self.prev_plate.evaluate_derivatives(place.xy(), [(1, 0), (0, 1)]).map(Vec3);
            for (init, der, iu, iv) in [(init.d1u, der_u, 1, 0), (init.d1v, der_v, 0, 1)] {
                let mut d = Vec3::new(0., 0., 0.);
                d.set_linear_form_a1_v2(-(init + der).dot(&normal), &normal, &der);
                self.plate.load(&PinpointConstraint::new(place.xy(), d.xyz(), iu, iv));
            }
        }
        Ok(())
    }

    fn load_curvature(&mut self, place: &Pnt2d, init: &SurfD2, want: &SurfD2) -> Result<()> {
        let gcc = GtoCConstraint::g2(place.xy(), (plate_d1_of(init), plate_d1_of(want)), (plate_d2(init), plate_d2(want)), None)?;
        self.plate.load(&gcc);
        Ok(())
    }

    /// LoadPoint: gives the point constraints to the plate.
    fn load_point(&mut self, order_max: i32) -> Result<()> {
        for i in 0..self.pnt_cont.len() {
            let cont = &self.pnt_cont[i];
            let (place, want, tang) = (cont.pnt2d_on_surf(), *cont.d2(), cont.order().min(order_max));
            self.load_place(&place, &want.p)?;
            let init = self.init_surface()?;
            if tang == 1 {
                let init = init.d1(place.x(), place.y())?;
                let want = SurfD1 { p: want.p, d1u: want.d1u, d1v: want.d1v };
                // Always as in the first round.
                self.load_tangent(&place, &init, &want, 1)?;
            } else if tang == 2 {
                let init = init.d2(place.x(), place.y())?;
                self.load_curvature(&place, &init, &want)?;
            }
        }
        Ok(())
    }

    /// VerifSurface: the errors between the points. Curves outside their tolerance get more points; then the result is false.
    fn verif_surface(&mut self, nb_boucle: i32) -> Result<bool> {
        let mut result = true;
        (self.g0_error, self.g1_error, self.g2_error) = (0., 0., 0.);
        for i in 0..self.lin_cont.len() {
            if self.lin_cont[i].order() == -1 {
                continue;
            }
            let errors = self.ecart_contraintes_mil(i)?;
            let nb_pts = errors.len() + 1;
            let cont = &self.lin_cont[i];
            let (mut diff_dist_max, mut diff_ang_max) = (0., 0.);
            let (mut ndiff_dist, mut ndiff_ang) = (0, 0);
            for (j, [dist, ang, courb]) in errors.into_iter().enumerate() {
                if dist > self.g0_error {
                    self.g0_error = dist;
                }
                if ang > self.g1_error {
                    self.g1_error = ang;
                }
                if courb > self.g2_error {
                    self.g2_error = courb;
                }
                let u = if self.par_cont[i].len() > 3 {
                    self.middle(i, j)?
                } else {
                    let (first, last) = (cont.first_parameter(), cont.last_parameter());
                    first + (last - first) * j as f64 / (nb_pts - 2) as f64
                };
                let g0 = cont.g0_criterion(u)?;
                let diff_dist = dist - g0;
                let diff_ang = if cont.order() > 0 { ang - cont.g1_criterion(u)? } else { 0. };
                if diff_dist > 0. {
                    let diff_dist = diff_dist / g0;
                    if diff_dist > diff_dist_max {
                        diff_dist_max = diff_dist;
                    }
                    ndiff_dist += 1;
                } else if diff_ang > 0. && cont.order() == 1 {
                    let diff_ang = diff_ang / cont.g1_criterion(u)?;
                    if diff_ang > diff_ang_max {
                        diff_ang_max = diff_ang;
                    }
                    ndiff_ang += 1;
                }
            }
            let nb = f64::from(cont.nb_points());
            let coef = if ndiff_dist > 0 {
                // The least factor is 1.2: 7.4 is e^(1.2/0.6), 3.3 is e^1.2.
                let mut coef = if cont.order() == 0 { 0.6 * f64::ln(diff_dist_max + 7.4) } else { f64::ln(diff_dist_max + 3.3) };
                if coef > 3. {
                    coef = 3.;
                }
                if nb_boucle > 1 && diff_dist_max > 2. {
                    coef = 1.6;
                }
                if nb >= (nb * coef).floor() {
                    coef = 2.;
                }
                coef
            } else if ndiff_ang > 0 {
                if nb + 1. >= (nb * 1.5).floor() {
                    2.
                } else {
                    1.5
                }
            } else {
                continue;
            };
            self.lin_cont[i].set_nb_points((nb * coef) as i32);
            result = false;
        }
        if !result {
            if self.free && nb_boucle == 1 {
                self.prev_plate = self.plate.clone();
            }
            self.plate.init();
        }
        Ok(result)
    }

    /// VerifPoints: OCCT computes the errors at the points and throws them away. What is left is the exception when a
    /// curvature is not defined.
    fn verif_points(&self) -> Result<()> {
        let plate = self.plate_surface.as_ref().ok_or(Error::Failure("GeomPlate_BuildPlateSurface: no surface"))?;
        for cont in self.pnt_cont.iter().filter(|c| c.order() == 2) {
            let place = cont.pnt2d_on_surf();
            g2_gaps(&LocalProps::new(plate.d2(place.x(), place.y())?, 0.001), &cont.lprop_surf()?)?;
        }
        Ok(())
    }
}
