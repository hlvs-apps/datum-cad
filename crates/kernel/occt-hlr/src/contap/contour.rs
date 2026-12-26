// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `Contap_Contour.{hxx,lxx,cxx}`: the outline of a face seen from a direction or an eye.

use crate::brep_top_adaptor::TopolTool;
use crate::contap::{hcont_tool, surf_props, ArcFunction, ContAna, ContapLine, ContapPoint, IType, SurfFunction, View};
use crate::{Error, Result};
use occt_classify::top_trans::CurveTransition;
use occt_geom::{CurveType, SurfaceType};
use occt_gp::{elclib, elslib, gp, precision, Circ, Dir, Lin, Pnt, Pnt2d, Vec2d, Vec3};
use occt_intss::adaptor::{ArcDomain, Surface};
use occt_intss::intstart::search_inside::SearchInside;
use occt_intss::intstart::search_on_boundaries::SearchOnBoundaries;
use occt_intss::intsurf::interior_point::InteriorPoint;
use occt_intss::intsurf::path_point::PathPoint;
use occt_intss::intsurf::util::make_transition;
use occt_intss::intsurf::{LineOn2S, PntOn2S, Transition, TypeTrans};
use occt_intss::intwalk::IWalking;
use occt_math::function::FunctionSetWithDerivatives;
use occt_math::{FunctionSetRoot, Matrix, Vector};
use occt_topo::top_abs::{Orientation, State};
use occt_topo::Vertex;
use std::f64::consts::PI;

type Search = SearchOnBoundaries<Vertex>;

/// For squared distances.
const TOL_PETIT: f64 = 1.0e-10;
const TOLE: f64 = 5.0e-6;
/// A bisection that is not done after this many steps never ends in OCCT.
const MAX_HALVINGS: i32 = 10_000;

/// `Contap_Contour`.
#[derive(Clone, Debug)]
pub struct Contour {
    view: View,
    done: bool,
    slin: Vec<ContapLine>,
}

impl Contour {
    /// Init(Direction), Init(Eye), Init(Direction, Angle)
    pub fn new(view: View) -> Self {
        Contour { view, done: false, slin: Vec::new() }
    }
    pub fn view(&self) -> &View {
        &self.view
    }
    pub fn is_done(&self) -> bool {
        self.done
    }
    pub fn is_empty(&self) -> bool {
        self.slin.is_empty()
    }
    /// Line(1), Line(2), ...
    pub fn lines(&self) -> &[ContapLine] {
        &self.slin
    }

    /// Perform(Surf, Domain)
    pub fn perform(&mut self, surf: &Surface, domain: &mut TopolTool) -> Result<()> {
        self.done = false;
        self.slin.clear();
        let mut sfunc = SurfFunction::new(surf, self.view)?;
        let mut afunc = ArcFunction::new(surf, self.view, sfunc.mean());
        match surf.get_type()? {
            SurfaceType::Plane | SurfaceType::Sphere | SurfaceType::Cylinder | SurfaceType::Cone => {
                self.perform_ana(domain, &mut sfunc, &mut afunc)
            }
            _ => self.perform_general(domain, &mut sfunc, &mut afunc),
        }
    }

    /// PerformAna(Domain)
    fn perform_ana(&mut self, domain: &mut TopolTool, sfunc: &mut SurfFunction, afunc: &mut ArcFunction) -> Result<()> {
        let tol_arc = 1.0e-5;
        let surf = sfunc.surface();
        let mut contana = ContAna::new();
        let mut perform_sol_rst = true;
        let typ_s = surf.get_type()?;
        match typ_s {
            SurfaceType::Plane => {
                let pl = surf.plane()?;
                let dirpln = *pl.axis().direction();
                // Where no point of the plane is a solution, none on a restriction is.
                perform_sol_rst = match &self.view {
                    View::Direction(d) => d.dot(&dirpln).abs() <= precision::angular(),
                    View::Eye(eye) => pl.distance(eye) <= precision::confusion(),
                    View::Draft(d, angle, _) => (d.dot(&dirpln) + angle.sin()).abs() <= precision::angular(),
                };
            }
            SurfaceType::Sphere => {
                let s = surf.sphere()?;
                match &self.view {
                    View::Direction(d) => contana.perform_sphere_dir(&s, d)?,
                    View::Eye(eye) => contana.perform_sphere_eye(&s, eye)?,
                    View::Draft(d, angle, _) => contana.perform_sphere_dir_angle(&s, d, *angle)?,
                }
            }
            SurfaceType::Cylinder => {
                let c = surf.cylinder()?;
                match &self.view {
                    View::Direction(d) => contana.perform_cylinder_dir(&c, d)?,
                    View::Eye(eye) => contana.perform_cylinder_eye(&c, eye)?,
                    View::Draft(d, angle, _) => contana.perform_cylinder_dir_angle(&c, d, *angle)?,
                }
            }
            _ => {
                let c = surf.cone()?;
                match &self.view {
                    View::Direction(d) => contana.perform_cone_dir(&c, d)?,
                    View::Eye(eye) => contana.perform_cone_eye(&c, eye)?,
                    View::Draft(d, angle, _) => contana.perform_cone_dir_angle(&c, d, *angle)?,
                }
            }
        }
        if typ_s != SurfaceType::Plane {
            if !contana.is_done() {
                return Ok(());
            }
            let nb_cont = contana.nb_contours()?;
            if nb_cont == 0 {
                self.done = true;
                return Ok(());
            }
            match contana.type_contour()? {
                CurveType::Circle => {
                    let circ = contana.circle()?;
                    let mut line = ContapLine::new();
                    line.set_circle(&circ);
                    line.set_transition_on_s(compute_transition_on_gp_circle(sfunc, &circ)?);
                    self.slin.push(line);
                }
                CurveType::Line => {
                    for i in 1..=nb_cont {
                        let lin = contana.line(i)?;
                        let mut line = ContapLine::new();
                        line.set_line(&lin);
                        line.set_transition_on_s(compute_transition_on_gp_line(sfunc, &lin)?);
                        self.slin.push(line);
                    }
                }
                _ => {}
            }
        }
        if perform_sol_rst {
            let mut solrst = Search::new();
            solrst.perform(afunc, domain, tol_arc, tol_arc, false)?;
            if !solrst.is_done() {
                return Ok(());
            }
            if solrst.nb_points() != 0 {
                put_points_on_line(&solrst, surf, &mut self.slin)?;
            }
            if solrst.nb_segments() != 0 {
                process_segments(&solrst, &mut self.slin, tol_arc, sfunc, domain)?;
            }
            // Every line but the restrictions is replaced by its parts inside the face, which go to the end.
            let nblinto = self.slin.len();
            let mut to_destroy = Vec::new();
            for i in 0..nblinto {
                if self.slin[i].type_contour() != IType::Restriction {
                    let l = self.slin[i].clone();
                    line_constructor(&mut self.slin, domain, l, surf)?;
                    to_destroy.push(i);
                }
            }
            for i in to_destroy.into_iter().rev() {
                self.slin.remove(i);
            }
        }
        self.done = true;
        Ok(())
    }

    /// Perform(Domain)
    fn perform_general(&mut self, domain: &mut TopolTool, sfunc: &mut SurfFunction, afunc: &mut ArcFunction) -> Result<()> {
        let surf = sfunc.surface();
        let mut tol_arc = precision::confusion();
        let eps_u = surf.u_resolution(precision::confusion())?;
        let eps_v = surf.v_resolution(precision::confusion())?;
        let preci = if eps_v < eps_u { eps_v } else { eps_u };
        let mut fleche = 0.01;
        let pas = 0.005;
        let (uinf, usup) = (surf.first_u_parameter(), surf.last_u_parameter());
        let (vinf, vsup) = (surf.first_v_parameter(), surf.last_v_parameter());
        let infinite = precision::is_negative_infinite(uinf)
            || precision::is_positive_infinite(usup)
            || precision::is_negative_infinite(vinf)
            || precision::is_positive_infinite(vsup);
        let mut dx = 1.0;
        if !infinite {
            let b = occt_extrema2::bnd_surface::surface_box(surf, uinf, usup, vinf, vsup, 1e-8)?;
            let (x0, y0, z0, x1, y1, z1) = b.get().map_err(|_| Error::ConstructionError("Bnd_Box is void"))?;
            dx = x1 - x0;
            for d in [y1 - y0, z1 - z0] {
                if dx < d {
                    dx = d;
                }
            }
            if dx > 10000.0 {
                dx = 10000.0;
            }
        }
        fleche *= dx;
        tol_arc *= dx;
        sfunc.set_tolerance(precision::confusion());

        let mut solrst = Search::new();
        solrst.perform(afunc, domain, tol_arc, tol_arc, true)?;
        if !solrst.is_done() {
            return Ok(());
        }
        let nb_point_rst = solrst.nb_points();
        let mut seqpdep: Vec<PathPoint> = Vec::new();
        // Destination(1) is the first; 0 when the point is not taken yet.
        let mut destination = vec![0i32; nb_point_rst + 1];
        if nb_point_rst != 0 {
            compute_tangency(&solrst, domain, sfunc, &mut seqpdep, &mut destination)?;
        }

        let mut solins = SearchInside::new();
        solins.perform(sfunc, surf, domain, precision::confusion())?;
        let mut seqpins: Vec<InteriorPoint> = Vec::new();
        if !solins.points().is_empty() {
            let mut keep_all = false;
            if solrst.nb_segments() == 0 {
                if let View::Direction(proj) = &self.view {
                    if surf.get_type()? == SurfaceType::Torus {
                        keep_all = surf.torus()?.axis().direction().dot(proj) < precision::confusion();
                    }
                }
            }
            if keep_all {
                seqpins.extend(solins.points());
            } else {
                keep_inside_points(&solins, &solrst, surf, &mut seqpins)?;
            }
        }

        if !seqpdep.is_empty() || !seqpins.is_empty() {
            let mut iwalk = IWalking::new(preci, fleche, pas, true);
            iwalk.perform(&seqpdep, &seqpins, sfunc, surf, false)?;
            if !iwalk.is_done() {
                return Ok(());
            }
            for j in 1..=iwalk.nb_lines()? {
                let iwline = iwalk.value(j)?;
                let nbpts = iwline.nb_points();
                let mut theline = ContapLine::new();
                theline.set_line_on_2s(iwline.line().clone());
                let (tgline, k) = iwline.tangent_vector();
                let (u, v) = on_s2(iwline.line(), k)?;
                theline.set_transition_on_s(compute_transition_on_line(sfunc, u, v, &tgline)?);
                let ends = [
                    (iwline.has_first_point().then(|| iwline.first_point_index()), iwline.is_tangent_at_begining(), 1),
                    (iwline.has_last_point().then(|| iwline.last_point_index()), iwline.is_tangent_at_end(), nbpts),
                ];
                let mut tline = Transition::default();
                let mut tarc = Transition::default();
                for (end, (index, tangent, at)) in ends.into_iter().enumerate() {
                    let Some(index) = index else {
                        let (u, v) = on_s2(iwline.line(), at)?;
                        let mut pt = ContapPoint::from_pnt(*theline.point(at as usize)?.value(), u, v);
                        pt.set_parameter(at as f64);
                        theline.add_vertex(pt);
                        continue;
                    };
                    let index = index?;
                    let ppoint = seqpdep.get(index as usize - 1).ok_or(Error::OutOfRange("Contap_Contour: seqpdep"))?;
                    let mut themult = ppoint.multiplicity();
                    for i in (1..=nb_point_rst).rev() {
                        if destination[i] != index {
                            continue;
                        }
                        let (u, v) = ppoint.parameters(themult)?;
                        let mut pt = ContapPoint::from_pnt(*ppoint.value(), u, v);
                        pt.set_parameter(at as f64);
                        let pstart = solrst.point(i)?;
                        if !tangent {
                            let c = pstart.arc().d1(pstart.parameter())?;
                            let mut dir = ppoint.direction_3d()?;
                            if end == 1 {
                                dir.reverse();
                            }
                            arc_transition(surf, &c.p, &c.d1, &dir, &mut tline, &mut tarc)?;
                        } else {
                            tline.set_undecided();
                            tarc.set_undecided();
                        }
                        pt.set_arc(pstart.arc().clone(), pstart.parameter(), tline, tarc);
                        if !pstart.is_new() {
                            pt.set_vertex(pstart.vertex()?.clone());
                        }
                        theline.add_vertex(pt);
                        themult -= 1;
                    }
                }
                compute_internal_points(&mut theline, sfunc, eps_u, eps_v)?;
                line_constructor(&mut self.slin, domain, theline, surf)?;
            }
            self.mark_common_ends(tol_arc);
        }

        if solrst.nb_segments() != 0 {
            process_segments(&solrst, &mut self.slin, tol_arc, sfunc, domain)?;
            self.put_ends_on_restrictions(surf, preci)?;
        }
        self.done = true;
        Ok(())
    }

    /// Ends of two lines inside the face that lie on each other are multiple.
    fn mark_common_ends(&mut self, tol_arc: f64) {
        let nblines = self.slin.len();
        for j in 0..nblines.saturating_sub(1) {
            for iv1 in 0..self.slin[j].svtx.len() {
                if self.slin[j].svtx[iv1].is_on_arc() {
                    continue;
                }
                let p1 = self.slin[j].svtx[iv1].value();
                for k in j + 1..nblines {
                    for iv2 in 0..self.slin[k].svtx.len() {
                        let v2 = &mut self.slin[k].svtx[iv2];
                        if !v2.is_on_arc() && p1.distance(&v2.value()) <= tol_arc {
                            v2.set_multiple();
                            self.slin[j].svtx[iv1].set_multiple();
                        }
                    }
                }
            }
        }
    }

    /// The end of a walked line that lies on a restriction of the outline without knowing it is set on its arc.
    fn put_ends_on_restrictions(&mut self, surf: &Surface, preci: f64) -> Result<()> {
        let nblines = self.slin.len();
        let mut tline = Transition::default();
        let mut tarc = Transition::default();
        for j in 0..nblines {
            if self.slin[j].type_contour() != IType::Walking {
                continue;
            }
            for iv1 in 0..self.slin[j].svtx.len() {
                let ptvt = self.slin[j].svtx[iv1].clone();
                if ptvt.is_on_arc() || ptvt.is_multiple() {
                    continue;
                }
                let (up, vp) = ptvt.parameters();
                let toproj = Pnt2d::new(up, vp);
                for k in 0..nblines {
                    if self.slin[k].type_contour() != IType::Restriction {
                        continue;
                    }
                    let thearc = self.slin[k].arc()?.clone();
                    let Some((paramproj, proj)) = hcont_tool::project(&thearc, &toproj)? else { continue };
                    if proj.distance(&toproj) > preci {
                        continue;
                    }
                    let c = thearc.d1(paramproj)?;
                    let theli = &self.slin[j];
                    let paraml = ptvt.parameter_on_line() as usize;
                    let tgline = if paraml == theli.nb_pnts() {
                        Vec3::from_points(theli.point(paraml - 1)?.value(), &ptvt.value())
                    } else {
                        Vec3::from_points(&ptvt.value(), theli.point(paraml + 1)?.value())
                    };
                    let ptonsurf = arc_transition(surf, &c.p, &c.d1, &tgline, &mut tline, &mut tarc)?;
                    let v = &mut self.slin[j].svtx[iv1];
                    v.set_arc(thearc, paramproj, tline, tarc);
                    v.set_multiple();
                    let mut ptdeb = ContapPoint::from_pnt(ptonsurf, c.p.x(), c.p.y());
                    ptdeb.set_parameter(paramproj);
                    ptdeb.set_multiple();
                    self.slin[k].add_vertex(ptdeb);
                    break;
                }
            }
        }
        Ok(())
    }
}

/// ParametersOnS2 of a point of the line, 1-based.
fn on_s2(l: &LineOn2S, k: i32) -> Result<(f64, f64)> {
    let p = usize::try_from(k - 1).ok().and_then(|k| l.points().get(k));
    Ok(p.ok_or(Error::OutOfRange("IntSurf_LineOn2S::Value"))?.parameters_on_s2())
}

/// IntSurf::MakeTransition between the outline (`tgline`) and the arc at `p` with the derivative `d2d`; the point on
/// the surface.
fn arc_transition(
    surf: &Surface,
    p: &Pnt2d,
    d2d: &Vec2d,
    tgline: &Vec3,
    tline: &mut Transition,
    tarc: &mut Transition,
) -> Result<Pnt> {
    let (ptonsurf, d1u, d1v, normale) = surf_props::deriv_and_norm(surf, p.x(), p.y())?;
    let tgtrst = d1u.multiplied(d2d.x()).added(&d1v.multiplied(d2d.y()));
    make_transition(tgline, &tgtrst, &Dir::from_xyz(normale.xyz())?, tline, tarc);
    Ok(ptonsurf)
}

/// Recadre: the parameters of a round surface moved into its range.
fn recadre(surf: &Surface, u1: &mut f64, v1: &mut f64) -> Result<()> {
    let (up, vp) = match surf.get_type()? {
        SurfaceType::Cylinder | SurfaceType::Cone | SurfaceType::Sphere => (true, false),
        SurfaceType::Torus => (true, true),
        _ => (false, false),
    };
    let into = |x: &mut f64, f: f64, l: f64| -> Result<()> {
        if !x.is_finite() {
            return Err(Error::DomainError("Contap_Contour: Recadre"));
        }
        while *x < f {
            occt_parallel::tick();
            *x += PI + PI;
        }
        while *x > l {
            occt_parallel::tick();
            *x -= PI + PI;
        }
        Ok(())
    };
    if up {
        into(u1, surf.first_u_parameter(), surf.last_u_parameter())?;
    }
    if vp {
        into(v1, surf.first_v_parameter(), surf.last_v_parameter())?;
    }
    Ok(())
}

/// The parameters of `p` on a cylinder, cone or sphere.
fn parameters_on(surf: &Surface, p: &Pnt) -> Result<(f64, f64)> {
    Ok(match surf.get_type()? {
        SurfaceType::Cylinder => elslib::parameters_cylinder(&surf.cylinder()?, p),
        SurfaceType::Cone => elslib::parameters_cone(&surf.cone()?, p),
        SurfaceType::Sphere => elslib::parameters_sphere(&surf.sphere()?, p),
        _ => (0.0, 0.0),
    })
}

/// LineConstructor: the parts of `l` between two vertices that are not outside the face.
fn line_constructor(slin: &mut Vec<ContapLine>, domain: &mut TopolTool, l: ContapLine, surf: &Surface) -> Result<()> {
    let mut is_inside = |mut u: f64, mut v: f64| -> Result<bool> {
        recadre(surf, &mut u, &mut v)?;
        Ok(domain.classify_point(&Pnt2d::new(u, v), precision::p_confusion(), true)? != State::Out)
    };
    let nbvtx = l.nb_vertex();
    match l.type_contour() {
        IType::Walking => {
            for i in 1..nbvtx {
                let firstp = l.vertex(i).parameter_on_line() as i32;
                let lastp = l.vertex(i + 1).parameter_on_line() as i32;
                if firstp == lastp {
                    continue;
                }
                let (u2, v2) = l.point(((firstp + lastp) / 2) as usize)?.parameters_on_s2();
                if !is_inside(u2, v2)? {
                    continue;
                }
                let mut line_on_2s = LineOn2S::new();
                line_on_2s.add(l.point(firstp as usize)?);
                for j in firstp + 1..=lastp {
                    let p = l.point(j as usize)?;
                    if p.value().square_distance(l.point(j as usize - 1)?.value()) > gp::resolution() {
                        line_on_2s.add(p);
                    }
                }
                let nb = line_on_2s.nb_points();
                if nb < 2 {
                    continue;
                }
                let mut line = ContapLine::new();
                line.set_line_on_2s(line_on_2s);
                for (vtx, at) in [(l.vertex(i), 1), (l.vertex(i + 1), nb)] {
                    let mut pvtx = vtx.clone();
                    pvtx.set_parameter(at as f64);
                    line.add_vertex(pvtx);
                }
                line.set_transition_on_s(l.transition_on_s());
                slin.push(line);
            }
        }
        IType::Lin => {
            let lin = l.line()?;
            for i in 1..nbvtx {
                let firstp = l.vertex(i).parameter_on_line();
                let lastp = l.vertex(i + 1).parameter_on_line();
                if firstp == lastp {
                    continue;
                }
                let pmid = elclib::value_lin((firstp + lastp) * 0.5, &lin);
                let (u2, v2) = parameters_on(surf, &pmid)?;
                if is_inside(u2, v2)? {
                    let mut line = ContapLine::new();
                    line.set_line(&lin);
                    line.add_vertex(l.vertex(i).clone());
                    line.add_vertex(l.vertex(i + 1).clone());
                    line.set_transition_on_s(l.transition_on_s());
                    slin.push(line);
                }
            }
        }
        IType::Circle => {
            let circ = l.circle()?;
            let mut part = |firstp: f64, lastp: f64, ends: Vec<ContapPoint>| -> Result<()> {
                let pmid = elclib::value_circ((firstp + lastp) * 0.5, &circ);
                let (u2, v2) = parameters_on(surf, &pmid)?;
                if is_inside(u2, v2)? {
                    let mut line = ContapLine::new();
                    line.set_circle(&circ);
                    for v in ends {
                        line.add_vertex(v);
                    }
                    line.set_transition_on_s(l.transition_on_s());
                    slin.push(line);
                }
                Ok(())
            };
            if nbvtx == 0 {
                part(0.0, PI + PI, Vec::new())?;
            }
            for i in 1..nbvtx {
                let firstp = l.vertex(i).parameter_on_line();
                let lastp = l.vertex(i + 1).parameter_on_line();
                if (firstp - lastp).abs() > 0.000000001 {
                    part(firstp, lastp, vec![l.vertex(i).clone(), l.vertex(i + 1).clone()])?;
                }
            }
            if nbvtx != 0 {
                let firstp = l.vertex(nbvtx).parameter_on_line();
                let lastp = l.vertex(1).parameter_on_line() + PI + PI;
                if (firstp - lastp).abs() > 0.0000000001 {
                    let mut pvtx = l.vertex(1).clone();
                    pvtx.set_parameter(pvtx.parameter_on_line() + PI + PI);
                    part(firstp, lastp, vec![l.vertex(nbvtx).clone(), pvtx])?;
                }
            }
        }
        IType::Restriction => slin.push(l),
    }
    Ok(())
}

/// KeepInsidePoints: the interior points that do not lie on a restriction of the outline.
fn keep_inside_points(solins: &SearchInside, solrst: &Search, surf: &Surface, seqpins: &mut Vec<InteriorPoint>) -> Result<()> {
    for pti in solins.points() {
        let (u, v) = pti.parameters();
        if !on_solution_arc(solrst, surf, &Pnt2d::new(u, v), pti.value())? {
            seqpins.push(*pti);
        }
    }
    Ok(())
}

/// Does `p`, at `toproj` on the surface, lie on a restriction that is part of the outline?
fn on_solution_arc(solrst: &Search, surf: &Surface, toproj: &Pnt2d, p: &Pnt) -> Result<bool> {
    for seg in solrst.segments() {
        if let Some((_, proj)) = hcont_tool::project(seg.curve(), toproj)? {
            if p.distance(&surf.value(proj.x(), proj.y())?) <= precision::confusion() {
                return Ok(true);
            }
        }
    }
    Ok(false)
}

/// ComputeTangency: from the points on the edges the start points of the walk, points on one vertex as one, with the
/// direction that leads into the face.
fn compute_tangency(
    solrst: &Search,
    domain: &mut TopolTool,
    func: &mut SurfFunction,
    seqpdep: &mut Vec<PathPoint>,
    destination: &mut [i32],
) -> Result<()> {
    let nb_points = solrst.nb_points();
    let surf = func.surface();
    let mut x = Vector::new(1, 2);
    let mut f = Vector::new(1, 1);
    let mut d = Matrix::new(1, 1, 1, 2);
    let mut ppoint = PathPoint::default();
    let within = |o: Orientation| o == Orientation::Internal || o == Orientation::External;
    let bidnorm = Dir::new(1.0, 1.0, 1.0)?;
    // The transition of an arc at the vertex, and the arc's tangent as it leaves it.
    let transition = |test: f64, arcorien: Orientation, tg3drst: &mut Vec3, tobeverified: &mut bool| {
        if test.abs() <= TOLE {
            *tobeverified = true;
            return Orientation::External;
        }
        if arcorien == Orientation::Reversed {
            tg3drst.reverse();
        }
        if (test > 0.0 && arcorien == Orientation::Forward) || (test < 0.0 && arcorien == Orientation::Reversed) {
            Orientation::Forward
        } else {
            Orientation::Reversed
        }
    };
    for i in 1..=nb_points {
        if destination[i] != 0 {
            continue;
        }
        let pstart = solrst.point(i)?;
        let thearc = pstart.arc();
        let theparam = pstart.parameter();
        if on_solution_arc(solrst, surf, &thearc.value(theparam)?, pstart.value())? {
            continue;
        }
        let arcorien = domain.orientation_arc(thearc);
        let mut ispassing = within(arcorien);
        let c = thearc.d1(theparam)?;
        let mark = seqpdep.len() as i32 + 1;
        x[1] = c.p.x();
        x[2] = c.p.y();
        ppoint.set_value(*pstart.value(), x[1], x[2]);
        func.values(&x, &mut f, &mut d);
        func.check()?;
        // The other points on the same vertex.
        let mut same = Vec::new();
        if !pstart.is_new() {
            for k in i + 1..=nb_points {
                let p2 = solrst.point(k)?;
                if destination[k] == 0 && !p2.is_new() && domain.identical(pstart.vertex()?, p2.vertex()?) {
                    same.push(k);
                }
            }
        }
        if func.is_tangent()? {
            ppoint.set_tangency(true);
            destination[i] = mark;
            for k in same {
                let p2 = solrst.point(k)?;
                ispassing = ispassing && within(domain.orientation_arc(p2.arc()));
                let q = p2.arc().value(p2.parameter())?;
                ppoint.add_uv(q.x(), q.y());
                destination[k] = mark;
            }
            ppoint.set_passing(ispassing);
            seqpdep.push(ppoint.clone());
            continue;
        }
        let mut vectg = func.direction_3d()?;
        let mut dirtg = func.direction_2d()?;
        let (_, v1, v2, normale) = surf_props::deriv_and_norm(surf, x[1], x[2])?;
        let on_surface = |t: &Vec2d| v1.multiplied(t.x()).added(&v2.multiplied(t.y()));
        let mut tg3drst = on_surface(&c.d1);
        if normale.square_magnitude() < precision::REAL_EPSILON {
            continue;
        }
        let mut test = vectg.dot(&normale.crossed(&tg3drst));
        if pstart.is_new() {
            let tbis = vectg.normalized()?.dot(&tg3drst.normalized()?);
            if tbis.abs() < 1.0 - TOLE {
                if (test < 0.0 && arcorien == Orientation::Forward) || (test > 0.0 && arcorien == Orientation::Reversed) {
                    vectg.reverse();
                    dirtg.reverse();
                }
                ppoint.set_directions(vectg, dirtg);
            } else {
                // The point stays as one to stop at.
                ppoint.set_tangency(true);
            }
            ppoint.set_passing(ispassing);
            destination[i] = mark;
            seqpdep.push(ppoint.clone());
            continue;
        }
        let mut tobeverified = false;
        let mut comptrans = CurveTransition::default();
        comptrans.reset_full(Dir::from_xyz(vectg.xyz())?, bidnorm, 0.0);
        if !within(arcorien) {
            let vtxorien = domain.orientation_vertex(pstart.vertex()?);
            test /= vectg.magnitude();
            test /= normale.crossed(&tg3drst).magnitude();
            let loc = transition(test, arcorien, &mut tg3drst, &mut tobeverified);
            comptrans.compare(TOLE, &Dir::from_xyz(tg3drst.xyz())?, &bidnorm, 0.0, loc, vtxorien);
        }
        destination[i] = mark;
        for k in same {
            let p2 = solrst.point(k)?;
            let arcorien = domain.orientation_arc(p2.arc());
            let c2 = p2.arc().d1(p2.parameter())?;
            ppoint.add_uv(c2.p.x(), c2.p.y());
            if !within(arcorien) {
                ispassing = false;
                let mut tg3drst = on_surface(&c2.d1);
                let mut test = vectg.dot(&normale.crossed(&tg3drst));
                test /= vectg.magnitude();
                test /= normale.crossed(&tg3drst).magnitude();
                let vtxorien = domain.orientation_vertex(p2.vertex()?);
                let loc = transition(test, arcorien, &mut tg3drst, &mut tobeverified);
                comptrans.compare(TOLE, &Dir::from_xyz(tg3drst.xyz())?, &bidnorm, 0.0, loc, vtxorien);
            }
            destination[k] = mark;
        }
        let mut fairpt = true;
        if !ispassing {
            let before = comptrans.state_before();
            let after = comptrans.state_after();
            if before == State::Unknown || after == State::Unknown {
                fairpt = false;
            } else if before == State::In {
                if after == State::In {
                    ispassing = true;
                } else {
                    vectg.reverse();
                    dirtg.reverse();
                }
            } else if after != State::In {
                fairpt = false;
            }
        }
        // Not to start along an edge that is part of the outline.
        if fairpt && tobeverified {
            for k in (i..=nb_points).filter(|&k| destination[k] == mark) {
                let p2 = solrst.point(k)?;
                let arcorien = domain.orientation_arc(p2.arc());
                if within(arcorien) {
                    continue;
                }
                let c2 = p2.arc().d1(p2.parameter())?;
                let mut tg3drst = on_surface(&c2.d1);
                let vtxorien = domain.orientation_vertex(p2.vertex()?);
                if (arcorien == Orientation::Forward && vtxorien == Orientation::Reversed)
                    || (arcorien == Orientation::Reversed && vtxorien == Orientation::Forward)
                {
                    tg3drst.reverse();
                }
                if vectg.normalized()?.dot(&tg3drst.normalized()?) >= 1.0 - TOLE {
                    fairpt = false;
                    break;
                }
            }
        }
        if fairpt {
            ppoint.set_directions(vectg, dirtg);
            ppoint.set_passing(ispassing);
            seqpdep.push(ppoint.clone());
        } else {
            for dest in &mut destination[i..=nb_points] {
                if *dest == mark {
                    *dest = -mark;
                }
            }
        }
    }
    Ok(())
}

/// ComputeTransitionOnLine: on which side of the line the surface looks at the observer.
fn compute_transition_on_line(sfunc: &mut SurfFunction, u: f64, v: f64, tgline: &Vec3) -> Result<TypeTrans> {
    let sd = sfunc.surface().d1(u, v)?;
    let d1ut = sd.d1u.dot(tgline);
    let d1vt = sd.d1v.dot(tgline);
    let normu2 = sd.d1u.dot(&sd.d1u);
    let normv2 = sd.d1v.dot(&sd.d1v);
    let d1ud1v = sd.d1u.dot(&sd.d1v);
    let mut det = normu2 * normv2 - d1ud1v * d1ud1v;
    if det < precision::REAL_EPSILON {
        return Ok(TypeTrans::Undecided);
    }
    let alpha = (d1ut * normv2 - d1vt * d1ud1v) / det;
    let beta = (normu2 * d1vt - d1ud1v * d1ut) / det;
    let mut x = Vector::new(1, 2);
    let mut df = Matrix::new(1, 1, 1, 2);
    x[1] = u;
    x[2] = v;
    sfunc.derivatives(&x, &mut df);
    sfunc.check()?;
    det = -df[(1, 1)] * beta + df[(1, 2)] * alpha;
    if det < precision::REAL_EPSILON {
        return Ok(TypeTrans::Undecided);
    }
    Ok(if det > 0.0 { TypeTrans::Out } else { TypeTrans::In })
}

fn compute_transition_on_gp_line(sfunc: &mut SurfFunction, l: &Lin) -> Result<TypeTrans> {
    let (p, t) = elclib::d1_lin(0.0, l);
    let (u, v) = parameters_on(sfunc.surface(), &p)?;
    compute_transition_on_line(sfunc, u, v, &t)
}

fn compute_transition_on_gp_circle(sfunc: &mut SurfFunction, c: &Circ) -> Result<TypeTrans> {
    let (p, t) = elclib::d1_circ(0.0, c);
    let (u, v) = parameters_on(sfunc.surface(), &p)?;
    compute_transition_on_line(sfunc, u, v, &t)
}

/// PutPointsOnLine: the points found on the edges that lie on a line or circle become its vertices.
fn put_points_on_line(solrst: &Search, surf: &Surface, slin: &mut [ContapLine]) -> Result<()> {
    let mut tline = Transition::default();
    let mut tarc = Transition::default();
    for line in slin {
        for pstart in solrst.points() {
            let thearc = pstart.arc();
            let theparam = pstart.parameter();
            let c = thearc.d1(theparam)?;
            // FindLine
            let (ptonsurf, normale) = surf_props::normale(surf, c.p.x(), c.p.y())?;
            let (paramlin, pt, vectg) = if line.type_contour() == IType::Lin {
                let lin = line.line()?;
                let para = elclib::parameter_lin(&lin, &ptonsurf);
                let (pt, tg) = elclib::d1_lin(para, &lin);
                (para, pt, tg)
            } else {
                let cir = line.circle()?;
                let para = elclib::parameter_circ(&cir, &ptonsurf);
                let (pt, tg) = elclib::d1_circ(para, &cir);
                (para, pt, tg)
            };
            if pt.square_distance(&ptonsurf) > TOL_PETIT {
                continue;
            }
            let mut ppoint = ContapPoint::from_pnt(ptonsurf, c.p.x(), c.p.y());
            if normale.magnitude() < precision::REAL_EPSILON {
                tline.set_undecided();
                tarc.set_undecided();
            } else {
                let sd = surf.d1(c.p.x(), c.p.y())?;
                let d2d = c.d1;
                // The apex of a cone and the poles of a sphere: the edge there runs along U and has no length.
                let mut tgtrst;
                if d2d.y().abs() <= precision::confusion() {
                    tgtrst = sd.d1v.crossed(&normale);
                    if d2d.x() < 0.0 {
                        tgtrst.reverse();
                    }
                } else {
                    tgtrst = Vec3::default();
                    tgtrst.set_linear_form_a2(d2d.x(), &sd.d1u, d2d.y(), &sd.d1v);
                }
                make_transition(&vectg, &tgtrst, &Dir::from_xyz(normale.xyz())?, &mut tline, &mut tarc);
            }
            ppoint.set_arc(thearc.clone(), theparam, tline, tarc);
            ppoint.set_parameter(paramlin);
            if !pstart.is_new() {
                ppoint.set_vertex(pstart.vertex()?.clone());
            }
            line.add_vertex(ppoint);
        }
    }
    Ok(())
}

/// ProcessSegments: the edges, or parts of edges, that belong to the outline as lines of their own.
fn process_segments(
    solrst: &Search,
    slin: &mut Vec<ContapLine>,
    tol_arc: f64,
    sfunc: &mut SurfFunction,
    domain: &mut TopolTool,
) -> Result<()> {
    let surf = sfunc.surface();
    for seg in solrst.segments() {
        let mut theline = ContapLine::new();
        theline.set_arc(seg.curve().clone());
        // The ends that are not on another line yet.
        let mut open = [(seg.first.as_ref(), false), (seg.last.as_ref(), false)];
        let paramf = seg.first.as_ref().map(|p| p.parameter());
        let paraml = seg.last.as_ref().map(|p| p.parameter());
        let u = match (paramf, paraml) {
            (Some(f), Some(l)) => (f + l) / 2.0,
            (Some(f), None) => f + 1.0,
            (None, Some(l)) => l - 1.0,
            (None, None) => 0.0,
        };
        let c = seg.curve().d1(u)?;
        let sd = surf.d1(c.p.x(), c.p.y())?;
        let mut tgline = Vec3::default();
        tgline.set_linear_form_a2(c.d1.x(), &sd.d1u, c.d1.y(), &sd.d1v);
        theline.set_transition_on_s(compute_transition_on_line(sfunc, c.p.x(), c.p.y(), &tgline)?);
        for line in slin.iter_mut() {
            for vtx in &mut line.svtx {
                for (end, found) in &mut open {
                    if let Some(p) = end {
                        if vtx.value().distance(p.value()) <= tol_arc {
                            vtx.set_multiple();
                            let mut ptvtx = vtx.clone();
                            ptvtx.set_parameter(p.parameter());
                            theline.add_vertex(ptvtx);
                            *found = true;
                        }
                    }
                }
            }
            for (end, found) in &mut open {
                if *found {
                    *end = None;
                }
            }
        }
        for p in open.iter().filter_map(|(end, _)| *end) {
            let p2d = seg.curve().value(p.parameter())?;
            let mut ptvtx = ContapPoint::from_pnt(*p.value(), p2d.x(), p2d.y());
            ptvtx.set_parameter(p.parameter());
            if !p.is_new() {
                ptvtx.set_vertex(p.vertex()?.clone());
            }
            theline.add_vertex(ptvtx);
        }
        if let (Some(f), Some(l)) = (paramf, paraml) {
            compute_internal_points_on_rstr(&mut theline, f, l, sfunc)?;
        }
        line_constructor(slin, domain, theline, surf)?;
    }
    Ok(())
}

/// ComputeInternalPointsOnRstr: the points where the edge runs along the line of sight, by the change of sign of the
/// product of the two and bisection.
fn compute_internal_points_on_rstr(line: &mut ContapLine, paramf: f64, paraml: f64, sfunc: &SurfFunction) -> Result<()> {
    if line.type_contour() != IType::Restriction {
        return Ok(());
    }
    let thearc = line.arc()?.clone();
    let surf = sfunc.surface();
    let nbpnts = hcont_tool::nb_samples_on_arc(&thearc)?;
    let toler = thearc.resolution(precision::confusion());
    let at = |index: i32| {
        ((nbpnts - index) as f64 * paramf + (index - 1) as f64 * paraml) / (nbpnts - 1) as f64
    };
    // The product of the line of sight and the tangent, None where one of them vanishes, with the point.
    let test_at = |param: f64| -> Result<(Option<Vec3>, Pnt, Pnt2d)> {
        let c = thearc.d1(param)?;
        let sd = surf.d1(c.p.x(), c.p.y())?;
        let mut tgt = Vec3::default();
        tgt.set_linear_form_a2(c.d1.x(), &sd.d1u, c.d1.y(), &sd.d1v);
        let mut t = None;
        if tgt.magnitude() > gp::resolution() {
            t = Some(sfunc.regard(&sd.p).crossed(&tgt)).filter(|t| t.magnitude() > gp::resolution());
        }
        Ok((t, sd.p, c.p))
    };
    let mut indexinf = 1;
    let mut vecref = None;
    let mut paraminf = 0.0;
    while indexinf <= nbpnts && vecref.is_none() {
        occt_parallel::tick();
        paraminf = at(indexinf);
        vecref = test_at(paraminf)?.0;
        if vecref.is_none() {
            indexinf += 1;
        }
    }
    let Some(mut vecref) = vecref else { return Ok(()) };
    for indexsup in indexinf + 1..=nbpnts {
        let mut paramsup = at(indexsup);
        let Some(vectest) = test_at(paramsup)?.0 else { continue };
        if vectest.dot(&vecref) < 0.0 {
            let mut solution = None;
            for _ in 0..MAX_HALVINGS {
                let paramp = (paraminf + paramsup) / 2.0;
                let (t, p, uv) = test_at(paramp)?;
                match t {
                    Some(t) if (paramp - paraminf).abs() > toler && (paramp - paramsup).abs() > toler => {
                        if t.dot(&vecref) < 0.0 {
                            paramsup = paramp;
                        } else {
                            paraminf = paramp;
                        }
                    }
                    _ => {
                        solution = Some((paramp, p, uv));
                        break;
                    }
                }
            }
            let (paramp, p, uv) = solution.ok_or(Error::NotDone("Contap_Contour: ComputeInternalPointsOnRstr"))?;
            let mut known = false;
            for v in &mut line.svtx {
                if (v.parameter_on_line() - paramp).abs() <= toler {
                    v.set_internal();
                    known = true;
                }
            }
            if !known {
                let mut internalp = ContapPoint::from_pnt(p, uv.x(), uv.y());
                internalp.set_parameter(paramp);
                internalp.set_internal();
                line.add_vertex(internalp);
            }
            paramsup = at(indexsup);
        }
        vecref = vectest;
        paraminf = paramsup;
    }
    Ok(())
}

/// ComputeInternalPoints: the points where a walked line runs along the line of sight.
fn compute_internal_points(line: &mut ContapLine, sfunc: &mut SurfFunction, ureso: f64, vreso: f64) -> Result<()> {
    if line.type_contour() != IType::Walking {
        return Ok(());
    }
    let mut nbpnts = line.nb_pnts();
    let surf = sfunc.surface();
    let toler = Vector::from_xy([ureso, vreso]);
    let infb = Vector::from_xy([surf.first_u_parameter(), surf.first_v_parameter()]);
    let supb = Vector::from_xy([surf.last_u_parameter(), surf.last_v_parameter()]);
    let mut rsnld = FunctionSetRoot::with_tolerance(&*sfunc, &toler, 30);
    let mut f = Vector::new(1, 1);
    let mut df = Matrix::new(1, 1, 1, 2);
    // The product of the line of sight and the tangent where `values` was just called; None where one vanishes.
    let test_here = |sfunc: &mut SurfFunction, p: Option<&Pnt>| -> Result<Option<Vec3>> {
        if sfunc.is_tangent()? {
            return Ok(None);
        }
        let tgt = sfunc.direction_3d()?;
        let p = p.copied().unwrap_or(sfunc.point());
        Ok(Some(sfunc.regard(&p).crossed(&tgt)).filter(|t| t.magnitude() > gp::resolution()))
    };
    let mut test_at = |sfunc: &mut SurfFunction, line: &ContapLine, index: usize| -> Result<(Option<Vec3>, Vector)> {
        let p = line.point(index)?;
        let (u, v) = p.parameters_on_s2();
        let x = Vector::from_xy([u, v]);
        sfunc.values(&x, &mut f, &mut df);
        sfunc.check()?;
        Ok((test_here(sfunc, Some(p.value()))?, x))
    };
    let mut indexinf = 1;
    let mut start = None;
    while indexinf <= nbpnts && start.is_none() {
        occt_parallel::tick();
        let (t, x) = test_at(sfunc, line, indexinf)?;
        start = t.map(|t| (t, x));
        if start.is_none() {
            indexinf += 1;
        }
    }
    let Some((mut vecref, mut xinf)) = start else { return Ok(()) };
    let mut indexsup = indexinf + 1;
    let mut paramp = 0.0;
    while indexsup <= nbpnts {
        occt_parallel::tick();
        let (t, mut xsup) = test_at(sfunc, line, indexsup)?;
        let Some(vectest) = t else {
            indexsup += 1;
            continue;
        };
        if vectest.dot(&vecref) < 0.0 {
            let mut solution = None;
            for turn in 0.. {
                if turn == MAX_HALVINGS {
                    return Err(Error::NotDone("Contap_Contour: ComputeInternalPoints"));
                }
                // The middle can leave X where it was: two thirds.
                const COEF: f64 = 2.0 / 3.0;
                let mut x = Vector::from_xy([xinf[1] + COEF * (xsup[1] - xinf[1]), xinf[2] + COEF * (xsup[2] - xinf[2])]);
                rsnld.perform_bounded(sfunc, &x, &infb, &supb, false);
                sfunc.check()?;
                if !rsnld.is_done() {
                    break;
                }
                x = rsnld.root()?.clone();
                let (mut f, mut df) = (Vector::new(1, 1), Matrix::new(1, 1, 1, 2));
                sfunc.values(&x, &mut f, &mut df);
                sfunc.check()?;
                if f[1].abs() > sfunc.tolerance() {
                    break;
                }
                let near = |a: &Vector| (x[1] - a[1]).abs() <= toler[1] && (x[2] - a[2]).abs() <= toler[2];
                match test_here(sfunc, None)? {
                    Some(t) if !near(&xinf) && !near(&xsup) => {
                        if t.dot(&vecref) < 0.0 {
                            xsup = x;
                        } else {
                            xinf = x;
                        }
                    }
                    _ => {
                        solution = Some(x);
                        break;
                    }
                }
            }
            if let Some(x) = solution {
                let to = |p: &PntOn2S| {
                    let (u, v) = p.parameters_on_s2();
                    Vec2d::new(x[1] - u, x[2] - v)
                };
                let null = |v: &Vec2d| v.x().abs() <= toler[1] && v.y().abs() <= toler[2];
                let mut newpoint = false;
                let mut vinf = to(line.point(indexinf)?);
                if null(&vinf) {
                    paramp = indexinf as f64;
                } else {
                    let last = indexsup;
                    for index in indexinf + 1..=last {
                        let vsup = to(line.point(index)?);
                        if null(&vsup) {
                            paramp = index as f64;
                            break;
                        } else if vinf.dot(&vsup) < 0.0 {
                            // Between the two points: one more point, and the vertices behind it move on.
                            paramp = index as f64;
                            let mut pt2s = PntOn2S::new();
                            pt2s.set_value_on(&sfunc.point(), false, x[1], x[2]);
                            if let Some(c) = &mut line.curv {
                                c.insert_before(index as i32, &pt2s);
                            }
                            for v in &mut line.svtx {
                                if v.parameter_on_line() >= paramp {
                                    v.set_parameter(v.parameter_on_line() + 1.0);
                                }
                            }
                            nbpnts += 1;
                            indexsup += 1;
                            newpoint = true;
                            break;
                        }
                        vinf = vsup;
                    }
                }
                if !newpoint {
                    newpoint = true;
                    for v in &mut line.svtx {
                        if v.parameter_on_line() == paramp {
                            v.set_internal();
                            newpoint = false;
                        }
                    }
                }
                if newpoint && paramp > 1.0 && paramp < nbpnts as f64 {
                    let mut internalp = ContapPoint::from_pnt(sfunc.point(), x[1], x[2]);
                    internalp.set_parameter(paramp);
                    internalp.set_internal();
                    line.add_vertex(internalp);
                }
            }
            let (u, v) = line.point(indexsup)?.parameters_on_s2();
            xsup = Vector::from_xy([u, v]);
        }
        vecref = vectest;
        indexinf = indexsup;
        indexsup += 1;
        xinf = xsup;
    }
    Ok(())
}
