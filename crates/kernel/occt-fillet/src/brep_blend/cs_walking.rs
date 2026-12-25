// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_CSWalking`. The sections of a blend between a curve and a surface.

use occt_blend::blend::{raised, BlendCSFunction, BlendPoint, BlendStatus};
use occt_blend::error::{Error, Result, NULL};
use occt_blend::linear::{std_min, Unit};
use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_gp::{precision, Pnt, Pnt2d, Vec2d, Vec3};
use occt_intss::intsurf::transition::{Transition, TypeTrans};
use occt_math::{FunctionSetRoot, Vector};
use occt_topo::top_abs::State;

use super::walk_common::{arc_transition, guide_tolerance, NormalBy};
use super::{BlendTool, Extremity, HArc, HDomain, HVertex, Line};

/// Walks along the spine and computes the sections of a blend between a curve and a surface. It does not follow the
/// blend on a restriction of the surface: there it stops, as the C++ does.
pub struct CSWalking {
    done: bool,
    line: Line,
    surf: SurfaceAdaptor,
    curv: CurveAdaptor,
    domain: HDomain,
    tolpoint3d: f64,
    tolgui: f64,
    pasmax: f64,
    fleche: f64,
    param: f64,
    firstparam: f64,
    firstsol: Option<Vector>,
    previous_p: BlendPoint,
    rebrou: bool,
    iscomplete: bool,
    comptra: bool,
    sens: f64,
}

impl CSWalking {
    pub fn new(curv: CurveAdaptor, surf: SurfaceAdaptor, domain: HDomain) -> Self {
        Self {
            done: false,
            line: Line::default(),
            surf: surf.clone(),
            curv: curv.clone(),
            domain: domain.clone(),
            tolpoint3d: 0.0,
            tolgui: 0.0,
            pasmax: 0.0,
            fleche: 0.0,
            param: 0.0,
            firstparam: 0.0,
            firstsol: None,
            previous_p: BlendPoint::default(),
            rebrou: false,
            iscomplete: false,
            comptra: false,
            sens: 0.0,
        }
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    /// `Line`: the sections found so far.
    pub fn line(&self) -> Result<&Line> {
        if !self.done {
            return Err(Error::NotDone("BRepBlend_CSWalking::Line"));
        }
        Ok(&self.line)
    }

    pub fn perform(
        &mut self,
        func: &mut dyn BlendCSFunction,
        pdep: f64,
        pmax: f64,
        max_step: f64,
        tol3d: f64,
        tol_guide: f64,
        par_dep: &Vector,
        fleche: f64,
        appro: bool,
    ) -> Result<()> {
        self.done = false;
        self.iscomplete = false;
        self.comptra = false;
        self.line = Line::new();
        let nbvar = func.nb_variables();
        self.tolpoint3d = tol3d;
        self.tolgui = guide_tolerance(tol_guide);
        self.fleche = fleche.abs();
        self.rebrou = false;
        self.pasmax = max_step.abs();
        let mut sol;
        if pmax - pdep >= 0.0 {
            self.sens = 1.0;
        } else {
            self.sens = -1.0;
        }
        let _ptf1 = Extremity::default();
        let _ptf2 = Extremity::default();
        self.param = pdep;
        self.firstparam = pdep;
        func.set_param(self.param)?;
        if appro {
            let mut tolerance = Vector::new(1, nbvar);
            let mut infbound = Vector::new(1, nbvar);
            let mut supbound = Vector::new(1, nbvar);
            func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
            func.get_bounds(&mut infbound, &mut supbound)?;
            let mut rsnld = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
            rsnld.perform_bounded(func, par_dep, &infbound, &supbound, false);
            raised(func)?;
            if !rsnld.is_done() {
                return Ok(());
            }
            sol = rsnld.root()?.clone();
            let situ = self
                .domain
                .classify(func.pnt2d(), std_min(tolerance[1], tolerance[2]), true)?;
            if situ != State::In {
                return Ok(());
            }
        } else {
            sol = par_dep.clone();
        }
        self.firstsol = Some(sol.clone());
        let state = self.test_arret(func, &sol, false, BlendStatus::Ok)?;
        if state != BlendStatus::Ok {
            return Ok(());
        }
        // Update the line.
        self.line.append(self.previous_p);
        let (u, v) = self.previous_p.parameters_on_s()?;
        let w = self.previous_p.parameter_on_c()?;
        let p1 = Extremity::on_surface(
            self.previous_p.point_on_s(),
            u,
            v,
            self.previous_p.parameter(),
            self.tolpoint3d,
        );
        let p2 = Extremity::on_curve(
            self.previous_p.point_on_c(),
            w,
            self.previous_p.parameter(),
            self.tolpoint3d,
        );
        if self.sens > 0.0 {
            self.line.set_start_points(p1.clone(), p2.clone());
        } else {
            self.line.set_end_points(p1.clone(), p2.clone());
        }
        self.internal_perform(func, &mut sol, pmax)?;
        self.done = true;
        Ok(())
    }

    pub fn complete(&mut self, func: &mut dyn BlendCSFunction, pmin: f64) -> Result<bool> {
        if !self.done {
            return Err(Error::NotDone("BRepBlend_CSWalking::Complete"));
        }
        if self.iscomplete {
            return Ok(true);
        }
        self.sens = -self.sens;
        let mut sol = self.firstsol.clone().ok_or(NULL)?;
        self.param = self.firstparam;
        self.internal_perform(func, &mut sol, pmin)?;
        self.sens = -self.sens;
        self.iscomplete = true;
        Ok(true)
    }

    pub fn test_arret(
        &mut self,
        function: &mut dyn BlendCSFunction,
        sol: &Vector,
        test_defl: bool,
        state: BlendStatus,
    ) -> Result<BlendStatus> {
        let mut tras = TypeTrans::Undecided;
        if function.is_solution(sol, self.tolpoint3d)? {
            let pt1 = function.point_on_s();
            let _pt2 = function.point_on_c();
            let pt2d = function.pnt2d();
            let p_on_c = function.parameter_on_c();
            let v1 = function.tangent_on_s()?;
            let v2 = function.tangent_on_c()?;
            let v12d = function.tangent_2d()?;
            let mut state1: BlendStatus;
            let mut state2: BlendStatus;
            if test_defl {
                // The deflection is checked on each surface
                // and on the guide.
                state1 = self.check_deflection_on_surf(pt1, pt2d, v1, v12d)?;
                // The check on the curve is left out: walks between a point and a face
                // have trouble with it.
                state2 = BlendStatus::StepTooSmall;
            } else {
                state1 = BlendStatus::Ok;
                state2 = BlendStatus::Ok;
            }
            if state1 == BlendStatus::Backward {
                state1 = BlendStatus::StepTooLarge;
                self.rebrou = true;
            }
            if state2 == BlendStatus::Backward {
                state2 = BlendStatus::StepTooLarge;
                self.rebrou = true;
            }
            if state1 == BlendStatus::StepTooLarge || state2 == BlendStatus::StepTooLarge {
                return Ok(BlendStatus::StepTooLarge);
            }
            if !self.comptra {
                let (tgp1, nor1) = function.tangent(pt2d.x(), pt2d.y())?;
                let testra = tgp1.dot(&nor1.crossed(&v1));
                if testra.abs() > precision::confusion() {
                    if testra < 0.0 {
                        tras = TypeTrans::In;
                    } else if testra > 0.0 {
                        tras = TypeTrans::Out;
                    }
                    self.comptra = true;
                    self.line.set_transition(tras);
                }
            }
            if state1 == BlendStatus::Ok || state2 == BlendStatus::Ok {
                self.previous_p = BlendPoint::new_sc_with_tg(
                    function.point_on_s(),
                    function.point_on_c(),
                    self.param,
                    pt2d.x(),
                    pt2d.y(),
                    p_on_c,
                    v1,
                    v2,
                    v12d,
                );
                return Ok(state);
            }
            if state1 == BlendStatus::StepTooSmall && state2 == BlendStatus::StepTooSmall {
                self.previous_p = BlendPoint::new_sc_with_tg(
                    function.point_on_s(),
                    function.point_on_c(),
                    self.param,
                    pt2d.x(),
                    pt2d.y(),
                    p_on_c,
                    v1,
                    v2,
                    v12d,
                );
                if state == BlendStatus::Ok {
                    return Ok(BlendStatus::StepTooSmall);
                } else {
                    return Ok(state);
                }
            }
            if state == BlendStatus::Ok {
                return Ok(BlendStatus::SamePoints);
            } else {
                return Ok(state);
            }
        } else {
            return Ok(BlendStatus::StepTooLarge);
        }
    }

    pub fn check_deflection_on_surf(
        &mut self,
        psurf: Pnt,
        ponsurf: Pnt2d,
        tgsurf: Vec3,
        tgonsurf: Vec2d,
    ) -> Result<BlendStatus> {
        // 11.478 degrees
        let cos_ref3d = 0.98;
        // 25 degrees
        let cos_ref2d = 0.88;
        let prev_p = self.previous_p.point_on_s();
        let prev_tg = self.previous_p.tangent_on_s()?;
        let tolu = self.surf.u_resolution(self.tolpoint3d)?;
        let tolv = self.surf.v_resolution(self.tolpoint3d)?;
        let corde = Vec3::from_points(&prev_p, &psurf);
        let norme = corde.square_magnitude();
        let prev_norme = prev_tg.square_magnitude();
        let toler3d = self.tolpoint3d;
        if norme <= toler3d * toler3d || prev_norme <= toler3d * toler3d {
            return Ok(BlendStatus::SamePoints);
        }
        let mut cosi = (corde * self.sens).dot(&prev_tg);
        if cosi < 0.0 {
            // An angle above 90 degrees: the line goes back.
            return Ok(BlendStatus::Backward);
        }
        let mut cosi2 = cosi * cosi / prev_norme / norme;
        if cosi2 < cos_ref3d {
            return Ok(BlendStatus::StepTooLarge);
        }
        let (paramu, paramv) = self.previous_p.parameters_on_s()?;
        let previousd2d = self.previous_p.tangent_2d()?;
        let du = ponsurf.x() - paramu;
        let dv = ponsurf.y() - paramv;
        let duv = du * du + dv * dv;
        if (du.abs() < tolu && dv.abs() < tolv) || (previousd2d.x().abs() < tolu && previousd2d.y().abs() < tolv) {
            // The same point in 2D
            return Ok(BlendStatus::SamePoints);
        }
        cosi = self.sens * (du * previousd2d.x() + dv * previousd2d.y());
        if cosi < 0.0 {
            return Ok(BlendStatus::Backward);
        }
        cosi = (corde * self.sens).dot(&tgsurf);
        cosi2 = cosi * cosi / tgsurf.square_magnitude() / norme;
        if cosi2 < cos_ref3d || cosi < 0.0 {
            return Ok(BlendStatus::StepTooLarge);
        }
        cosi = self.sens * (du * tgonsurf.x() + dv * tgonsurf.y()) / tgonsurf.magnitude();
        cosi2 = cosi * cosi / duv;
        if cosi2 < cos_ref2d || cosi < 0.0 {
            return Ok(BlendStatus::StepTooLarge);
        }
        let fleche_courante = (prev_tg.unit().xyz() - tgsurf.unit().xyz()).square_modulus() * norme / 64.0;
        if fleche_courante <= 0.25 * self.fleche * self.fleche {
            return Ok(BlendStatus::StepTooSmall);
        }
        if fleche_courante > self.fleche * self.fleche {
            return Ok(BlendStatus::StepTooLarge);
        }
        Ok(BlendStatus::Ok)
    }

    pub fn check_deflection_on_curv(&mut self, pcurv: Pnt, param: f64, tgcurv: Vec3) -> Result<BlendStatus> {
        // 11.478 degrees
        let cos_ref3d = 0.98;
        let mut cosi: f64;
        let mut cosi2: f64;
        let prev_p = self.previous_p.point_on_c();
        let prev_tg = self.previous_p.tangent_on_c()?;
        let tolu = self.curv.resolution(self.tolpoint3d)?;
        let corde = Vec3::from_points(&prev_p, &pcurv);
        let norme = corde.square_magnitude();
        let prev_norme = prev_tg.square_magnitude();
        let toler3d = self.tolpoint3d;
        if norme <= toler3d * toler3d {
            return Ok(BlendStatus::SamePoints);
        } else if prev_norme > toler3d * toler3d {
            cosi = (corde * self.sens).dot(&prev_tg);
            if cosi < 0.0 {
                // An angle above 90 degrees: the line goes back.
                return Ok(BlendStatus::Backward);
            }
            cosi2 = cosi * cosi / prev_norme / norme;
            if cosi2 < cos_ref3d {
                return Ok(BlendStatus::StepTooLarge);
            }
        }
        let paramu = self.previous_p.parameter_on_c()?;
        let du = param - paramu;
        if du.abs() < tolu {
            // The same point in 2D
            return Ok(BlendStatus::SamePoints);
        }
        if tgcurv.magnitude() <= self.tolpoint3d {
            return Ok(BlendStatus::SamePoints);
        }
        cosi = (corde * self.sens).dot(&tgcurv);
        cosi2 = cosi * cosi / tgcurv.square_magnitude() / norme;
        if cosi2 < cos_ref3d || cosi < 0.0 {
            return Ok(BlendStatus::StepTooLarge);
        }
        if prev_norme > toler3d * toler3d {
            let fleche_courante = (prev_tg.unit().xyz() - tgcurv.unit().xyz()).square_modulus() * norme / 64.0;
            if fleche_courante <= 0.25 * self.fleche * self.fleche {
                return Ok(BlendStatus::StepTooSmall);
            }
            if fleche_courante > self.fleche * self.fleche {
                return Ok(BlendStatus::StepTooLarge);
            }
        }
        Ok(BlendStatus::Ok)
    }

    pub fn make_extremity(
        &mut self,
        extrem: &mut Extremity,
        index: i32,
        param: f64,
        is_vtx: bool,
        vtx: &Option<HVertex>,
    ) -> Result<()> {
        let mut tline = Transition::default();
        let mut tarc = Transition::default();
        let (u, v) = self.previous_p.parameters_on_s()?;
        extrem.set_value(
            self.previous_p.point_on_s(),
            u,
            v,
            self.previous_p.parameter(),
            self.tolpoint3d,
        );
        let iter = self.domain.clone();
        iter.init();
        let mut nbarc = 1;
        if !is_vtx {
            while nbarc < index {
                occt_parallel::tick();
                nbarc += 1;
                iter.next();
            }
            self.transition(&iter.value()?, param, &mut tline, &mut tarc)?;
            extrem.add_arc(iter.value()?, param, tline, tarc);
        } else {
            extrem.set_vertex(vtx.clone().ok_or(NULL)?);
            while iter.more() {
                occt_parallel::tick();
                let arc = iter.value()?;
                if nbarc != index {
                    iter.init_vertex_iterator(&arc)?;
                    while iter.more_vertex() {
                        occt_parallel::tick();
                        if iter.identical(vtx.as_ref().ok_or(NULL)?, &iter.vertex()?)? {
                            let prm = BlendTool::parameter(vtx.as_ref().ok_or(NULL)?, &arc)?;
                            self.transition(&arc, prm, &mut tline, &mut tarc)?;
                            extrem.add_arc(arc.clone(), prm, tline, tarc);
                        }
                        iter.next_vertex();
                    }
                } else {
                    self.transition(&arc, param, &mut tline, &mut tarc)?;
                    extrem.add_arc(arc.clone(), param, tline, tarc);
                }
                nbarc += 1;
                iter.next();
            }
        }
        Ok(())
    }

    pub fn internal_perform(&mut self, func: &mut dyn BlendCSFunction, sol: &mut Vector, bound: f64) -> Result<()> {
        let mut stepw = self.pasmax;
        let mut parprec = self.param;
        let index = 0;
        let mut isvtx = false;
        let nbvar = func.nb_variables();
        let mut tolerance = Vector::new(1, nbvar);
        let mut infbound = Vector::new(1, nbvar);
        let mut supbound = Vector::new(1, nbvar);
        let solrst = Vector::new(1, nbvar);
        let vtx: Option<HVertex> = None;
        let mut exts = Extremity::default();
        let mut extc = Extremity::default();
        func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
        func.get_bounds(&mut infbound, &mut supbound)?;
        let mut rsnld = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
        let mut parinit = sol.clone();
        self.param = parprec + self.sens * stepw;
        let mut arrive = self.sens * (self.param - bound) > 0.0;
        while !arrive {
            occt_parallel::tick();
            func.set_param(self.param)?;
            rsnld.perform_bounded(func, &parinit, &infbound, &supbound, false);
            raised(func)?;
            let mut state: BlendStatus;
            if !rsnld.is_done() {
                state = BlendStatus::StepTooLarge;
            } else {
                *sol = rsnld.root()?.clone();
                let situ = self
                    .domain
                    .classify(func.pnt2d(), std_min(tolerance[1], tolerance[2]), true)?;
                let mut w = bound;
                let recad = false;
                let mut echecrecad = false;
                if situ == State::Out || situ == State::On {
                    // The inverse problem on the surface
                    isvtx = false;
                    if recad {
                        w = solrst[2];
                    } else {
                        echecrecad = true;
                    }
                }
                if !echecrecad {
                    if recad {
                        // The solution lies on the surface.
                        state = BlendStatus::OnRst1;
                        self.param = w;
                        self.domain.init();
                        let mut nbarc = 1;
                        while nbarc < index {
                            occt_parallel::tick();
                            nbarc += 1;
                            self.domain.next();
                        }
                        let p2d = self.domain.value()?.curve().value(solrst[1])?;
                        sol[1] = p2d.x();
                        sol[2] = p2d.y();
                        sol[3] = solrst[3];
                        func.set_param(self.param)?;
                    } else {
                        state = BlendStatus::Ok;
                    }
                    state = self.test_arret(func, sol, true, state)?;
                } else {
                    // No solution on a restriction: the walk ends as if the points were the same.
                    state = BlendStatus::SamePoints;
                }
            }
            let u: f64;
            let v: f64;
            match state {
                BlendStatus::Ok => {
                    // Update the line.
                    if self.sens > 0.0 {
                        self.line.append(self.previous_p);
                    } else {
                        self.line.prepend(self.previous_p);
                    }
                    parinit = sol.clone();
                    parprec = self.param;
                    if self.param == bound {
                        arrive = true;
                        (u, v) = self.previous_p.parameters_on_s()?;
                        exts.set_value(
                            self.previous_p.point_on_s(),
                            u,
                            v,
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        extc.set_value_on_curve(
                            self.previous_p.point_on_c(),
                            self.previous_p.parameter_on_c()?,
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                    } else {
                        self.param = self.param + self.sens * stepw;
                        if self.sens * (self.param - bound) > -self.tolgui {
                            self.param = bound;
                        }
                    }
                }
                BlendStatus::StepTooLarge => {
                    stepw = stepw / 2.0;
                    if stepw.abs() < self.tolgui {
                        (u, v) = self.previous_p.parameters_on_s()?;
                        exts.set_value(
                            self.previous_p.point_on_s(),
                            u,
                            v,
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        extc.set_value_on_curve(
                            self.previous_p.point_on_c(),
                            self.previous_p.parameter_on_c()?,
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        arrive = true;
                        if (self.line.nb_points() as i32) >= 2 {}
                    } else {
                        // This cannot go beyond the bound.
                        self.param = parprec + self.sens * stepw;
                    }
                }
                BlendStatus::StepTooSmall => {
                    // Update the line.
                    if self.sens > 0.0 {
                        self.line.append(self.previous_p);
                    } else {
                        self.line.prepend(self.previous_p);
                    }
                    parinit = sol.clone();
                    parprec = self.param;
                    stepw = std_min(1.5 * stepw, self.pasmax);
                    if self.param == bound {
                        arrive = true;
                        (u, v) = self.previous_p.parameters_on_s()?;
                        exts.set_value(
                            self.previous_p.point_on_s(),
                            u,
                            v,
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        extc.set_value_on_curve(
                            self.previous_p.point_on_c(),
                            self.previous_p.parameter_on_c()?,
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                    } else {
                        self.param = self.param + self.sens * stepw;
                        if self.sens * (self.param - bound) > -self.tolgui {
                            self.param = bound;
                        }
                    }
                }
                BlendStatus::OnRst1 => {
                    if self.sens > 0.0 {
                        self.line.append(self.previous_p);
                    } else {
                        self.line.prepend(self.previous_p);
                    }
                    self.make_extremity(&mut exts, index, solrst[1], isvtx, &vtx)?;
                    extc.set_value_on_curve(
                        self.previous_p.point_on_c(),
                        self.previous_p.parameter_on_c()?,
                        self.previous_p.parameter(),
                        self.tolpoint3d,
                    );
                    arrive = true;
                }
                BlendStatus::SamePoints => {
                    // The walk ends.
                    (u, v) = self.previous_p.parameters_on_s()?;
                    exts.set_value(
                        self.previous_p.point_on_s(),
                        u,
                        v,
                        self.previous_p.parameter(),
                        self.tolpoint3d,
                    );
                    extc.set_value_on_curve(
                        self.previous_p.point_on_c(),
                        self.previous_p.parameter_on_c()?,
                        self.previous_p.parameter(),
                        self.tolpoint3d,
                    );
                    arrive = true;
                }
                _ => {}
            }
            if arrive {
                if self.sens > 0.0 {
                    self.line.set_end_points(exts.clone(), extc.clone());
                } else {
                    self.line.set_start_points(exts.clone(), extc.clone());
                }
            }
        }
        Ok(())
    }

    fn transition(&self, a: &HArc, param: f64, t_line: &mut Transition, t_arc: &mut Transition) -> Result<()> {
        let tgline = self.previous_p.tangent_on_s()?;
        arc_transition(&self.surf, a, param, tgline, NormalBy::Product, t_line, t_arc)
    }
}
