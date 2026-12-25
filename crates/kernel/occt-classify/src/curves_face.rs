// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! IntCurvesFace_Intersector: the points where a line (or a curve) meets a face, classified IN or ON the face, sorted
//! by curve parameter. Faces on planes, cylinders, cones, spheres and tori go through HInter::Perform; the others
//! through a polyhedron built once with the face (sample counts from BRepTopAdaptor_TopolTool), the line's
//! Intf_Tool::LinBox range and a Bnd_BoundSortBox over the triangles.
//! IntCurvesFace_ShapeIntersector: the same with all faces of a shape.
//!
//! A line at one of the other faces does not go through the polyhedron but through [`crate::pieces::Crosser`]: what lay
//! between the points of the polyhedron was lost without a word.

use std::sync::Arc;

use occt_bnd::BndBox;
use occt_brepadaptor::{BRepAdaptorSurface, SurfaceAdaptor};
use occt_extrema::geom_api::ProjectPointOnCurve;
use occt_geom::{GeomAdaptorCurve, Shape, SurfaceType};
use occt_gp::precision::{self, REAL_FIRST, REAL_LAST};
use occt_gp::{Lin, Pnt, Pnt2d};
use occt_topo::brep::tool as bt;
use occt_topo::top_abs::{Orientation, ShapeEnum, State};
use occt_topo::top_exp::Explorer;
use occt_topo::topods::{Edge, Face, Shape as TopoShape};

use occt_extrema2::int_cs::intf::{BoundSortBox, Tool};
use occt_extrema2::int_cs::polygon::Polygon;
use occt_extrema2::int_cs::polyhedron::Polyhedron;
use occt_extrema2::int_cs::{compute_append_point, cvtt, nb_samples, real_to_int, Curve, HInter, IntersectionPoint, TransitionOnCurve};

use crate::fclass2d::FClass2d;
use crate::pieces::{Crosser, Line, Met};
use crate::{Error, Result};

/// The shapes a TopExp_Explorer finds.
fn sub_shapes(s: &TopoShape, t: ShapeEnum) -> Vec<TopoShape> {
    let mut v = Vec::new();
    let mut ex = Explorer::find(s, t);
    while ex.more() {
        occt_parallel::tick();
        v.push(ex.current().clone());
        ex.next();
    }
    v
}

/// BRepTopAdaptor_TopolTool, what Classify needs of it: the FClass2d is made at the first call, with its tolerance.
pub struct TopolTool {
    face: Face,
    fclass: Option<FClass2d>,
}

impl TopolTool {
    pub fn new(f: &Face) -> TopolTool {
        TopolTool { face: f.oriented(Orientation::Forward), fclass: None }
    }
    /// Classify(P, Tol, RecadreOnPeriodic = true)
    pub fn classify(&mut self, p: &Pnt2d, tol: f64) -> Result<State> {
        let fclass = match self.fclass.take() {
            Some(c) => c,
            None => FClass2d::new(&self.face, tol)?,
        };
        let state = fclass.perform(p, true);
        self.fclass = Some(fclass);
        state
    }
}

/// BRepTopAdaptor_TopolTool::NbSamplesU / NbSamplesV (ComputeSamplePoints, the counts only).
pub fn topol_nb_samples(s: &SurfaceAdaptor) -> Result<(i32, i32)> {
    let (mut uinf, mut usup) = (s.first_u_parameter(), s.last_u_parameter());
    let (mut vinf, mut vsup) = (s.first_v_parameter(), s.last_v_parameter());
    if usup < uinf {
        std::mem::swap(&mut uinf, &mut usup);
    }
    if vsup < vinf {
        std::mem::swap(&mut vinf, &mut vsup);
    }
    if uinf == REAL_FIRST && usup == REAL_LAST {
        uinf = -1.0e5;
        usup = 1.0e5;
    } else if uinf == REAL_FIRST {
        uinf = usup - 2.0e5;
    } else if usup == REAL_LAST {
        usup = uinf + 2.0e5;
    }
    if vinf == REAL_FIRST && vsup == REAL_LAST {
        vinf = -1.0e5;
        vsup = 1.0e5;
    } else if vinf == REAL_FIRST {
        vinf = vsup - 2.0e5;
    } else if vsup == REAL_LAST {
        vsup = vinf + 2.0e5;
    }
    let typ = s.get_type()?;
    let (mut nbsu, mut nbsv) = match typ {
        SurfaceType::Plane => (2, 2),
        SurfaceType::BezierSurface => (3 + s.nb_u_poles()?, 3 + s.nb_v_poles()?),
        SurfaceType::BSplineSurface => {
            let b = s.bspline()?;
            ((b.nb_u_knots() * b.u_degree()).max(4), (b.nb_v_knots() * b.v_degree()).max(4))
        }
        SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere | SurfaceType::Torus => {
            let nu = cvtt(8.0 * (usup - uinf)).clamp(5, 30);
            let nv = cvtt(7.0 * (vsup - vinf)).clamp(5, 15);
            (nu, nv)
        }
        SurfaceType::SurfaceOfRevolution | SurfaceType::SurfaceOfExtrusion => (25, 15),
        _ => (10, 10),
    };
    nbsu = nbsu.max(10);
    nbsv = nbsv.max(10);
    if nbsu > 10 || nbsv > 10 {
        let analyse = |poles: &[Pnt], nbup: i32, nbvp: i32| -> (i32, i32) {
            let at = |i: i32, j: i32| poles[((i - 1) * nbvp + (j - 1)) as usize].xyz();
            let mut sh = 1;
            let sd = |a: occt_gp::XYZ, b: occt_gp::XYZ, c: occt_gp::XYZ| {
                occt_gp::XYZ::new(c.x() - b.x() - b.x() + a.x(), c.y() - b.y() - b.y() + a.y(), c.z() - b.z() - b.z() + a.z())
            };
            let mut nbch = 0;
            if nbvp > 2 {
                for i in 2..nbup {
                    let mut vi = sd(at(i, 1), at(i, 2), at(i, 3));
                    let mut loc = 0;
                    for j in 3..nbvp {
                        let vip1 = sd(at(i, j - 1), at(i, j), at(i, j + 1));
                        let pd = vi.dot(vip1);
                        vi = vip1;
                        if pd > 1.0e-7 || pd < -1.0e-7 {
                            if pd > 0.0 {
                                if sh == -1 {
                                    sh = 1;
                                    loc += 1;
                                }
                            } else if sh == 1 {
                                sh = -1;
                                loc += 1;
                            }
                        }
                    }
                    if loc > nbch {
                        nbch = loc;
                    }
                }
            }
            let nv = nbch + 5;
            nbch = 0;
            if nbup > 2 {
                for j in 2..nbvp {
                    let mut vi = sd(at(1, j), at(2, j), at(3, j));
                    let mut loc = 0;
                    for i in 3..nbup {
                        let vip1 = sd(at(i - 1, j), at(i, j), at(i + 1, j));
                        let pd = vi.dot(vip1);
                        vi = vip1;
                        if pd > 1.0e-7 || pd < -1.0e-7 {
                            if pd > 0.0 {
                                if sh == -1 {
                                    sh = 1;
                                    loc += 1;
                                }
                            } else if sh == 1 {
                                sh = -1;
                                loc += 1;
                            }
                        }
                    }
                    if loc > nbch {
                        nbch = loc;
                    }
                }
            }
            (nbch + 5, nv)
        };
        if typ == SurfaceType::BSplineSurface {
            let b = s.bspline()?;
            (nbsu, nbsv) = analyse(b.poles(), b.nb_u_poles(), b.nb_v_poles());
        } else if typ == SurfaceType::BezierSurface {
            let b = s.bezier()?;
            (nbsu, nbsv) = analyse(b.poles(), b.nb_u_poles(), b.nb_v_poles());
        }
    }
    Ok((nbsu.max(10), nbsv.max(10)))
}

/// ComputeSamplePars (IntCurvesFace_Intersector.cxx)
fn compute_sample_pars(s: &SurfaceAdaptor, nbsu: i32, nbsv: i32) -> Result<(Vec<f64>, Vec<f64>)> {
    let one = |ints: Vec<f64>, nbs: i32| -> Vec<f64> {
        let nb = ints.len() - 1;
        let t = 1.0 / (ints[nb] - ints[0]);
        let subs: Vec<i32> =
            (0..nb).map(|i| (real_to_int(nbs as f64 * (ints[i + 1] - ints[i]) * t)) + 1).collect();
        let mut out = Vec::new();
        for i in 0..nb {
            out.push(ints[i]);
            let dt = (ints[i + 1] - ints[i]) / subs[i] as f64;
            let mut tt = ints[i];
            for _ in 1..subs[i] {
                tt += dt;
                out.push(tt);
            }
        }
        out.push(ints[nb]);
        out
    };
    Ok((one(s.u_intervals(Shape::C2)?, nbsu), one(s.v_intervals(Shape::C2)?, nbsv)))
}

/// IntCurvesFace_Intersector
pub struct CurvesFaceIntersector {
    face: Face,
    tol: f64,
    use_bound_tol: bool,
    surf: SurfaceAdaptor,
    topol: TopolTool,
    /// Neither a plane, a cylinder, a cone, a sphere nor a torus.
    free: bool,
    /// Of a free face, to cross it with lines. (Not of one that goes on beyond its outline.)
    crosser: Option<Crosser>,
    /// The line of the last call touched the face, or ran along it: how far beside it (mm) another one may be told.
    touched: Option<f64>,
    polyhedron: Option<Polyhedron>,
    bsb: Option<BoundSortBox>,
    ready: bool,
    done: bool,
    pts: Vec<IntersectionPoint>,
    states: Vec<i32>,
    parallel: bool,
}

impl CurvesFaceIntersector {
    /// IntCurvesFace_Intersector(Face, aTol), with the defaults of the C++: the surface cut to the face, and the
    /// tolerances of the face and its edges taken for the border.
    pub fn new(face: &Face, tol: f64) -> Result<CurvesFaceIntersector> {
        CurvesFaceIntersector::with_options(face, tol, true, true)
    }

    /// IntCurvesFace_Intersector(Face, aTol, aRestr, UseBToler)
    pub fn with_options(face: &Face, tol: f64, restr: bool, use_b_toler: bool) -> Result<CurvesFaceIntersector> {
        let surf = BRepAdaptorSurface::new(face, restr)?.to_surface();
        let topol = TopolTool::new(face);
        let free = !matches!(
            surf.get_type()?,
            SurfaceType::Plane | SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere | SurfaceType::Torus
        );
        let ends = [surf.first_u_parameter(), surf.last_u_parameter(), surf.first_v_parameter(), surf.last_v_parameter()];
        let bounded = !ends.iter().any(|x| precision::is_infinite(*x));
        let mut me = CurvesFaceIntersector {
            face: face.clone(),
            tol,
            use_bound_tol: use_b_toler,
            surf,
            topol,
            free,
            crosser: if free && restr && bounded { Some(Crosser::new(face)?) } else { None },
            touched: None,
            polyhedron: None,
            bsb: None,
            ready: !free,
            done: false,
            pts: Vec::new(),
            states: Vec::new(),
            parallel: false,
        };
        if free && me.crosser.is_none() {
            me.make_polyhedron()?;
        }
        Ok(me)
    }

    /// The polyhedron of a free face, unless that is too narrow for one.
    fn make_polyhedron(&mut self) -> Result<()> {
        if !self.free || self.polyhedron.is_some() {
            return Ok(());
        }
        // Kept for later, see `occt_parallel::work`.
        let _aside = occt_parallel::work::Aside::begin();
        let s = &self.surf;
        let (u0, u1, v0, v1) = (s.first_u_parameter(), s.last_u_parameter(), s.first_v_parameter(), s.last_v_parameter());
        let (mut nbsu, mut nbsv) = topol_nb_samples(s)?;
        let ures = s.u_resolution(1.0)?;
        let vres = s.v_resolution(1.0)?;
        const TRESH: f64 = 100.0;
        let mut min_samples = 20;
        const MAX: i32 = 40;
        const MAX2: i32 = MAX * MAX;
        let du = (u1 - u0) / ures;
        let dv = (v1 - v0) / vres;
        nbsu = nbsu.max(min_samples).min(MAX);
        nbsv = nbsv.max(min_samples).min(MAX);
        if !(du > precision::confusion() && dv > precision::confusion()) {
            return Ok(());
        }
        if du.max(dv) > du.min(dv) * TRESH {
            min_samples = 10;
            nbsu = cvtt((du / dv).sqrt() * MAX as f64);
            if nbsu < min_samples {
                nbsu = min_samples;
            }
            nbsv = MAX2 / nbsu;
            if nbsv < min_samples {
                nbsv = min_samples;
                nbsu = MAX2 / min_samples;
            }
        }
        let nbu = s.nb_u_intervals(Shape::C2)?;
        let nbv = s.nb_v_intervals(Shape::C2)?;
        self.polyhedron = Some(if nbu > 1 || nbv > 1 {
            let (up, vp) = compute_sample_pars(s, nbsu, nbsv)?;
            Polyhedron::with_params(s, &up, &vp)?
        } else {
            Polyhedron::new(s, nbsu, nbsv, u0, v0, u1, v1)?
        });
        self.ready = true;
        Ok(())
    }

    fn internal_call(&mut self, hics: &HInter, parinf: f64, parsup: f64) -> Result<()> {
        if hics.done && !hics.points.is_empty() {
            // The tolerance of the 2D classifier.
            let edges: Vec<Edge> =
                sub_shapes(self.face.as_shape(), ShapeEnum::Edge).into_iter().map(Edge::from_shape_unchecked).collect();
            let mut mintol3d = bt::tolerance_face(&self.face);
            let mut maxtol3d = mintol3d;
            for e in &edges {
                let curtol = bt::tolerance_edge(e);
                mintol3d = if curtol < mintol3d { curtol } else { mintol3d };
                maxtol3d = if maxtol3d < curtol { curtol } else { maxtol3d };
            }
            let resolution = |tol: f64| -> Result<f64> { Ok(self.surf.u_resolution(tol)?.max(self.surf.v_resolution(tol)?)) };
            let mintol2d = resolution(mintol3d)?.max(self.tol);
            let maxtol2d = resolution(maxtol3d)?.max(self.tol);
            let mut additional: Option<TopolTool> = None;
            for p in hics.points.iter().rev() {
                let puv = Pnt2d::new(p.u, p.v);
                let mut st = self.topol.classify(&puv, if self.use_bound_tol { mintol2d } else { 0.0 })?;
                if self.use_bound_tol && st == State::Out && maxtol2d > mintol2d {
                    st = additional.get_or_insert_with(|| TopolTool::new(&self.face)).classify(&puv, maxtol2d)?;
                    if st == State::On {
                        // It is on the border only if an edge is as near in space.
                        st = State::Out;
                        for e in &edges {
                            let (Some(c), f, l) = bt::curve_transformed(e)? else {
                                return Err(Error::NoSuchObject("IntCurvesFace_Intersector: an edge without a curve"));
                            };
                            let proj = ProjectPointOnCurve::with_range(&p.p, &c, f, l)?;
                            if proj.nb_points() > 0 && proj.lower_distance()? <= maxtol3d {
                                st = State::On;
                                break;
                            }
                        }
                    }
                }
                if (st == State::In || st == State::On) && p.w >= parinf && p.w <= parsup {
                    let mut tr = p.trans;
                    if tr != TransitionOnCurve::Tangent && self.face.orientation() == Orientation::Reversed {
                        tr = if tr == TransitionOnCurve::In { TransitionOnCurve::Out } else { TransitionOnCurve::In };
                    }
                    let ist = if st == State::In { 0 } else { 1 };
                    let b = self.pts.iter().position(|q| q.w >= p.w).unwrap_or(self.pts.len());
                    self.pts.insert(b, IntersectionPoint { trans: tr, ..*p });
                    self.states.insert(b, ist);
                }
            }
        } else if hics.done {
            self.parallel = hics.parallel;
        }
        Ok(())
    }

    fn grid(&mut self) -> Result<()> {
        if self.bsb.is_none() {
            let _aside = occt_parallel::work::Aside::begin();
            let ph = self.polyhedron.as_ref().expect("polyhedron");
            self.bsb = Some(BoundSortBox::new(ph.bounding(), ph.components_bounding())?);
        }
        Ok(())
    }

    /// Perform(L, ParMin, ParMax)
    pub fn perform(&mut self, l: &Lin, par_min: f64, par_max: f64) -> Result<()> {
        self.done = false;
        self.touched = None;
        self.pts.clear();
        self.states.clear();
        let hc = Arc::new(occt_geom::Curve::Line(occt_geom::Line::new(*l.position())));
        let hll = GeomAdaptorCurve::new(&hc)?;
        if let Some(crosser) = &self.crosser {
            let mut hics = HInter { done: true, points: Vec::new(), parallel: false };
            match crosser.crossings(&Line::new(l, [par_min, par_max]))? {
                Met::Crosses(places) => {
                    for c in places {
                        let [u, v] = c.parameters;
                        hics.points.extend(compute_append_point(&hll, c.at, &self.surf, u, v)?);
                    }
                }
                Met::Touches(aside) => {
                    self.touched = Some(aside);
                    return Ok(());
                }
            }
            (self.done, self.parallel) = (true, false);
            return self.internal_call(&hics, par_min, par_max);
        }
        if !self.ready {
            return Ok(());
        }
        self.done = true;
        let (mut parinf, mut parsup) = (par_min, par_max);
        let hics = match &self.polyhedron {
            None => HInter::perform(&hll, &self.surf)?,
            Some(ph) => {
                let mut tool = Tool::new();
                tool.lin_box(l, ph.bounding());
                if tool.nb_segments() == 0 {
                    return Ok(());
                }
                for nbseg in 1..=tool.nb_segments() {
                    let mut pinf = tool.begin_param(nbseg)?;
                    let mut psup = tool.end_param(nbseg)?;
                    let pppp = 0.05 * (psup - pinf);
                    pinf -= pppp;
                    psup += pppp;
                    if (psup - pinf) < 1e-10 {
                        pinf -= 1e-10;
                        psup += 1e-10;
                    }
                    if nbseg == 1 {
                        parinf = pinf;
                        parsup = psup;
                    } else {
                        if parinf > pinf {
                            parinf = pinf;
                        }
                        if parsup < psup {
                            parsup = psup;
                        }
                    }
                }
                if parinf > par_max || parsup < par_min {
                    return Ok(());
                }
                if parinf < par_min {
                    parinf = par_min;
                }
                if parsup > par_max {
                    parsup = par_max;
                }
                if parinf > (parsup - 1e-9) {
                    return Ok(());
                }
                let pg = Polygon::with_range(&hll, parinf, parsup, 2)?;
                self.grid()?;
                let ph = self.polyhedron.as_ref().expect("polyhedron");
                HInter::perform_polygon_polyhedron_bsb(&hll, &pg, &self.surf, ph, self.bsb.as_ref().expect("grid"))?
            }
        };
        self.internal_call(&hics, parinf, parsup)
    }

    /// Perform(HCu, ParMin, ParMax)
    pub fn perform_curve<C: Curve + ?Sized>(&mut self, c: &C, par_min: f64, par_max: f64) -> Result<()> {
        self.done = false;
        self.touched = None;
        self.make_polyhedron()?;
        if !self.ready {
            return Ok(());
        }
        self.done = true;
        self.pts.clear();
        self.states.clear();
        let (mut parinf, mut parsup) = (par_min, par_max);
        let hics = match &self.polyhedron {
            None => HInter::perform(c, &self.surf)?,
            Some(_) => {
                parinf = c.first_parameter();
                parsup = c.last_parameter();
                if parinf < par_min {
                    parinf = par_min;
                }
                if parsup > par_max {
                    parsup = par_max;
                }
                if parinf > (parsup - 1e-9) {
                    return Ok(());
                }
                let nbs = nb_samples(c, parinf, parsup)?;
                let pg = Polygon::with_range(c, parinf, parsup, nbs)?;
                self.grid()?;
                let ph = self.polyhedron.as_ref().expect("polyhedron");
                HInter::perform_polygon_polyhedron_bsb(c, &pg, &self.surf, ph, self.bsb.as_ref().expect("grid"))?
            }
        };
        self.internal_call(&hics, parinf, parsup)
    }

    pub fn is_done(&self) -> bool {
        self.done
    }
    pub fn nb_pnt(&self) -> usize {
        self.pts.len()
    }
    /// Point(i), 1-based.
    pub fn point(&self, i: usize) -> &IntersectionPoint {
        &self.pts[i - 1]
    }
    pub fn u_parameter(&self, i: usize) -> f64 {
        self.pts[i - 1].u
    }
    pub fn v_parameter(&self, i: usize) -> f64 {
        self.pts[i - 1].v
    }
    pub fn w_parameter(&self, i: usize) -> f64 {
        self.pts[i - 1].w
    }
    pub fn pnt(&self, i: usize) -> Pnt {
        self.pts[i - 1].p
    }
    pub fn transition(&self, i: usize) -> TransitionOnCurve {
        self.pts[i - 1].trans
    }
    pub fn state(&self, i: usize) -> State {
        if self.states[i - 1] == 0 {
            State::In
        } else {
            State::On
        }
    }
    pub fn is_parallel(&self) -> bool {
        self.parallel
    }
    /// The call was not done because the line touches the face or runs along it. Another one, this far (mm) beside it, may
    /// be told.
    pub fn touched(&self) -> Option<f64> {
        self.touched
    }
    /// Bounding(): the box of a free face, void for others.
    pub fn bounding(&self) -> BndBox {
        match (&self.polyhedron, &self.crosser) {
            (Some(polyhedron), _) => *polyhedron.bounding(),
            (None, Some(crosser)) => crosser.around(),
            _ => BndBox::default(),
        }
    }
    /// ClassifyUVPoint(Puv)
    pub fn classify_uv_point(&mut self, p: &Pnt2d) -> Result<State> {
        Ok(self.topol.classify(p, 1e-7)?)
    }
    pub fn surface(&self) -> &SurfaceAdaptor {
        &self.surf
    }
    pub fn face(&self) -> &Face {
        &self.face
    }
    pub fn polyhedron(&self) -> Option<&Polyhedron> {
        self.polyhedron.as_ref()
    }
}

/// IntCurvesFace_ShapeIntersector
#[derive(Default)]
pub struct ShapeIntersector {
    done: bool,
    nb_faces: usize,
    intersectors: Vec<CurvesFaceIntersector>,
    /// How often each place of `index_nums` held the nearest face (myPtrNums), with more than two faces only.
    nums: Vec<i32>,
    /// The faces in the order in which PerformNearest asks them (myPtrIndexNums), from 0.
    index_nums: Vec<usize>,
    /// (face, its point from 1, parameter), sorted by the parameter.
    points: Vec<(usize, usize, f64)>,
}

impl ShapeIntersector {
    pub fn new() -> ShapeIntersector {
        ShapeIntersector::default()
    }

    /// Load(theShape, theTol): faces are added to those of an earlier call, but only as many as the last shape has
    /// are asked.
    pub fn load(&mut self, s: &TopoShape, tol: f64) -> Result<()> {
        self.nb_faces = 0;
        for f in sub_shapes(s, ShapeEnum::Face) {
            self.nb_faces += 1;
            self.intersectors.push(CurvesFaceIntersector::new(&Face::from_shape_unchecked(f), tol)?);
        }
        Ok(())
    }

    /// Perform(theL, theParMin, theParMax)
    pub fn perform(&mut self, l: &Lin, par_min: f64, par_max: f64) -> Result<()> {
        self.done = false;
        for i in self.intersectors.iter_mut().take(self.nb_faces) {
            i.perform(l, par_min, par_max)?;
        }
        self.sort_result();
        Ok(())
    }

    /// PerformNearest(theL, theParMin, theParMax): faces that lie behind the nearest point found so far are not asked;
    /// they keep the points of the call before.
    pub fn perform_nearest(&mut self, l: &Lin, par_min: f64, par_max: f64) -> Result<()> {
        let nb = self.nb_faces;
        if nb > 2 && self.nums.is_empty() {
            self.nums = vec![0; nb];
            self.index_nums = (0..nb).collect();
        }
        let mut index_face = None;
        let mut nearest = par_max;
        self.done = false;
        for ii in 0..nb {
            let i = self.index_nums.get(ii).copied().unwrap_or(ii);
            if par_min < nearest {
                let inter = &mut self.intersectors[i];
                inter.perform(l, par_min, nearest)?;
                if !inter.is_done() {
                    return Ok(());
                }
                for j in 1..=inter.nb_pnt() {
                    let w = inter.w_parameter(j);
                    if w < nearest {
                        nearest = w;
                        index_face = Some(ii);
                    }
                }
            }
        }
        // The face that was hit is asked earlier the next time.
        if let (Some(mut i), false) = (index_face, self.nums.is_empty()) {
            self.nums[i] += 1;
            while i >= 1 && self.nums[i] > self.nums[i - 1] {
                occt_parallel::tick();
                self.index_nums.swap(i, i - 1);
                self.nums.swap(i, i - 1);
                i -= 1;
            }
        }
        self.sort_result();
        Ok(())
    }

    /// Perform(theHCurve, theParMin, theParMax)
    pub fn perform_curve<C: Curve + ?Sized>(&mut self, c: &C, par_min: f64, par_max: f64) -> Result<()> {
        self.done = false;
        for i in self.intersectors.iter_mut().take(self.nb_faces) {
            i.perform_curve(c, par_min, par_max)?;
        }
        self.sort_result();
        Ok(())
    }

    fn sort_result(&mut self) {
        self.done = true;
        self.points.clear();
        for (f, inter) in self.intersectors.iter().take(self.nb_faces).enumerate() {
            if !inter.is_done() {
                self.done = false;
                return;
            }
            self.points.extend((1..=inter.nb_pnt()).map(|j| (f, j, inter.w_parameter(j))));
        }
        // OCCT swaps neighbours until all are in order, which keeps equal ones as they were.
        self.points.sort_by(|a, b| a.2.partial_cmp(&b.2).unwrap_or(std::cmp::Ordering::Equal));
    }

    pub fn is_done(&self) -> bool {
        self.done
    }
    pub fn nb_pnt(&self) -> usize {
        self.points.len()
    }
    /// The face and the point `i`, 1-based.
    pub fn face(&self, i: usize) -> &Face {
        self.intersectors[self.points[i - 1].0].face()
    }
    pub fn point(&self, i: usize) -> &IntersectionPoint {
        let (f, j, _) = self.points[i - 1];
        self.intersectors[f].point(j)
    }
    pub fn u_parameter(&self, i: usize) -> f64 {
        self.point(i).u
    }
    pub fn v_parameter(&self, i: usize) -> f64 {
        self.point(i).v
    }
    pub fn w_parameter(&self, i: usize) -> f64 {
        self.point(i).w
    }
    pub fn pnt(&self, i: usize) -> Pnt {
        self.point(i).p
    }
    pub fn transition(&self, i: usize) -> TransitionOnCurve {
        self.point(i).trans
    }
    pub fn state(&self, i: usize) -> State {
        let (f, j, _) = self.points[i - 1];
        self.intersectors[f].state(j)
    }
}
