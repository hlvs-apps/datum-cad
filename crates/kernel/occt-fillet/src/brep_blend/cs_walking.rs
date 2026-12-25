// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_CSWalking`. The sections of a blend between a curve and a surface.

use occt_blend::blend::{raised, BlendCSFunction, BlendPoint, BlendStatus};
use occt_blend::error::{Error, Result, NULL};
use occt_blend::linear::std_min;
use occt_brepadaptor::{CurveAdaptor, SurfaceAdaptor};
use occt_gp::{precision, Pnt, Pnt2d, Vec2d, Vec3};
use occt_intss::intsurf::transition::{Transition, TypeTrans};
use occt_math::{FunctionSetRoot, Vector};
use occt_topo::top_abs::State;

use super::walk_common::{arc_transition, NormalBy};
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
        let mut nbvar = func.nb_variables();
        self.tolpoint3d = tol3d;
        self.tolgui = tol_guide.abs();
        self.fleche = fleche.abs();
        self.rebrou = false;
        self.pasmax = max_step.abs();
        let mut sol = Vector::new(1, nbvar);
        if pmax - pdep >= 0.0 {
            self.sens = 1.0;
        } else {
            self.sens = -1.0;
        }
        let mut ptf1 = Extremity::default();
        let mut ptf2 = Extremity::default();
        self.param = pdep;
        self.firstparam = pdep;
        func.set_param(self.param)?;
        if appro {
            //    math_Vector tolerance(1,3),infbound(1,3),supbound(1,3);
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
            //    situ1 = Adaptor3d_TopolTool::Classify(surf1,gp_Pnt2d(sol(1),sol(2)),
            //				   std::max(tolerance(1),tolerance(2)));
            //    situ2 = Adaptor3d_TopolTool::Classify(surf2,gp_Pnt2d(sol(3),sol(4)),
            //				   std::max(tolerance(3),tolerance(4)));
            let mut situ = self
                .domain
                .classify(func.pnt2d(), std_min(tolerance[1], tolerance[2]), true)?;
            if situ != State::In {
                return Ok(());
            }
        } else {
            sol = par_dep.clone();
        }
        for i in 1..=nbvar {}
        let mut state = self.test_arret(func, &sol, false, BlendStatus::Ok)?;
        if state != BlendStatus::Ok {
            return Ok(());
        }
        // Mettre a jour la ligne.
        self.line.append(self.previous_p);
        let (mut u, mut v) = self.previous_p.parameters_on_s()?;
        let mut w = self.previous_p.parameter_on_c()?;
        let mut p1 = Extremity::on_surface(
            self.previous_p.point_on_s(),
            u,
            v,
            self.previous_p.parameter(),
            self.tolpoint3d,
        );
        let mut p2 = Extremity::on_curve(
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
        //  InternalPerform(Func,FuncInv,Pmax);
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
        let mut nbvar = func.nb_variables();
        let mut sol = Vector::new(1, nbvar);
        for i in 1..=nbvar {}
        self.param = self.firstparam;
        //  InternalPerform(Func,FuncInv,Pmin);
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
            let mut pt1 = function.point_on_s();
            let mut pt2 = function.point_on_c();
            let mut pt2d = function.pnt2d();
            let mut p_on_c = function.parameter_on_c();
            let mut v1 = function.tangent_on_s()?;
            let mut v2 = function.tangent_on_c()?;
            let mut v12d = function.tangent_2d()?;
            let mut state1: BlendStatus;
            let mut state2: BlendStatus;
            if test_defl {
                // Verification du critere de fleche sur chaque surface
                // et sur la ligne guide
                state1 = self.check_deflection_on_surf(pt1, pt2d, v1, v12d)?;
                //				     gp_Pnt2d(sol(1),sol(2)),
                //      State2 = CheckDeflectionOnCurv(pt2,sol(3),V2);
                // Pour des pb dans les cheminements point/face on met
                // temporairement le test sur la courbe au placard.
                //      State2 = CheckDeflectionOnCurv(pt2,pOnC,V2);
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
                //      Function.Tangent(sol(1),sol(2),Tgp1,Nor1);
                let (mut tgp1, mut nor1) = function.tangent(pt2d.x(), pt2d.y())?;
                let mut testra = tgp1.dot(&nor1.crossed(&v1));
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
                //			 sol(1),sol(2),
                //			 sol(3),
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
                //			 sol(1),sol(2),
                //			 sol(3),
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
        // regle par tests dans U4 correspond a 11.478 d
        let mut cos_ref3d = 0.98;
        // correspond a 25 d
        let mut cos_ref2d = 0.88;
        // JAG MODIF 25.04.94
        //  NCollection_Array1<gp_Pnt> Poles(1,4);
        //  gp_Pnt POnCurv,Milieu;
        let mut prev_p = self.previous_p.point_on_s();
        let mut prev_tg = self.previous_p.tangent_on_s()?;
        let mut tolu = self.surf.u_resolution(self.tolpoint3d)?;
        let mut tolv = self.surf.v_resolution(self.tolpoint3d)?;
        let mut corde = Vec3::from_points(&prev_p, &psurf);
        let mut norme = corde.square_magnitude();
        // JAG MODIF 25.04.94
        let mut prev_norme = prev_tg.square_magnitude();
        let mut toler3d = self.tolpoint3d;
        if norme <= toler3d * toler3d || prev_norme <= toler3d * toler3d {
            // JAG MODIF 25.04.94
            // il faudra peut etre  forcer meme point  JAG MODIF 25.04.94
            return Ok(BlendStatus::SamePoints);
        }
        let mut cosi = (corde * self.sens).dot(&prev_tg);
        if cosi < 0.0 {
            // angle 3d>pi/2. --> retour arriere
            return Ok(BlendStatus::Backward);
        }
        let mut cosi2 = cosi * cosi / prev_norme / norme;
        if cosi2 < cos_ref3d {
            return Ok(BlendStatus::StepTooLarge);
        }
        let (mut paramu, mut paramv) = self.previous_p.parameters_on_s()?;
        let mut previousd2d = self.previous_p.tangent_2d()?;
        let mut du = ponsurf.x() - paramu;
        let mut dv = ponsurf.y() - paramv;
        let mut duv = du * du + dv * dv;
        // JAG MODIF 25.04.94
        if (du.abs() < tolu && dv.abs() < tolv) || (previousd2d.x().abs() < tolu && previousd2d.y().abs() < tolv) {
            // il faudra peut etre  forcer meme point   JAG MODIF 25.04.94
            // point confondu 2d
            return Ok(BlendStatus::SamePoints);
        }
        cosi = self.sens * (du * previousd2d.x() + dv * previousd2d.y());
        if cosi < 0.0 {
            return Ok(BlendStatus::Backward);
        }
        // Voir s il faut faire le controle sur le signe de prevtg*Tgsurf
        cosi = (corde * self.sens).dot(&tgsurf);
        cosi2 = cosi * cosi / tgsurf.square_magnitude() / norme;
        if cosi2 < cos_ref3d || cosi < 0.0 {
            return Ok(BlendStatus::StepTooLarge);
        }
        // Voir s il faut faire le controle sur le signe de Cosi
        cosi = self.sens * (du * tgonsurf.x() + dv * tgonsurf.y()) / tgonsurf.magnitude();
        cosi2 = cosi * cosi / duv;
        if cosi2 < cos_ref2d || cosi < 0.0 {
            return Ok(BlendStatus::StepTooLarge);
        }
        let mut fleche_courante =
            (prev_tg.normalized()?.xyz() - tgsurf.normalized()?.xyz()).square_modulus() * norme / 64.0;
        if fleche_courante <= 0.25 * self.fleche * self.fleche {
            return Ok(BlendStatus::StepTooSmall);
        }
        if fleche_courante > self.fleche * self.fleche {
            // pas trop grand : commentaire interessant
            return Ok(BlendStatus::StepTooLarge);
        }
        Ok(BlendStatus::Ok)
    }

    pub fn check_deflection_on_curv(&mut self, pcurv: Pnt, param: f64, tgcurv: Vec3) -> Result<BlendStatus> {
        // regle par tests dans U4 correspond a 11.478 d
        let mut cos_ref3d = 0.98;
        // JAG MODIF 25.04.94
        let mut cosi: f64;
        let mut cosi2: f64;
        //  NCollection_Array1<gp_Pnt> Poles(1,4);
        //  gp_Pnt POnCurv,Milieu;
        let mut prev_p = self.previous_p.point_on_c();
        let mut prev_tg = self.previous_p.tangent_on_c()?;
        let mut tolu = self.curv.resolution(self.tolpoint3d)?;
        let mut corde = Vec3::from_points(&prev_p, &pcurv);
        let mut norme = corde.square_magnitude();
        // JAG MODIF 25.04.94
        let mut prev_norme = prev_tg.square_magnitude();
        let mut toler3d = self.tolpoint3d;
        // if (Norme <= tolesp*tolesp || prevNorme <= tolesp*tolesp) { // JAG MODIF 25.04.94
        if norme <= toler3d * toler3d {
            // le 95.01.10
            // il faudra peut etre  forcer meme point  JAG MODIF 25.04.94
            return Ok(BlendStatus::SamePoints);
        } else if prev_norme > toler3d * toler3d {
            cosi = (corde * self.sens).dot(&prev_tg);
            if cosi < 0.0 {
                // angle 3d>pi/2. --> retour arriere
                return Ok(BlendStatus::Backward);
            }
            cosi2 = cosi * cosi / prev_norme / norme;
            if cosi2 < cos_ref3d {
                return Ok(BlendStatus::StepTooLarge);
            }
        }
        let mut paramu = self.previous_p.parameter_on_c()?;
        let mut du = param - paramu;
        if du.abs() < tolu {
            // il faudra peut etre  forcer meme point   JAG MODIF 25.04.94
            // point confondu 2d
            return Ok(BlendStatus::SamePoints);
        }
        // Voir s il faut faire le controle sur le signe de prevtg*Tgsurf
        if tgcurv.magnitude() <= self.tolpoint3d {
            // GROS BOBARD EN ATTENDANT
            return Ok(BlendStatus::SamePoints);
        }
        cosi = (corde * self.sens).dot(&tgcurv);
        cosi2 = cosi * cosi / tgcurv.square_magnitude() / norme;
        if cosi2 < cos_ref3d || cosi < 0.0 {
            return Ok(BlendStatus::StepTooLarge);
        }
        if prev_norme > toler3d * toler3d {
            let mut fleche_courante =
                (prev_tg.normalized()?.xyz() - tgcurv.normalized()?.xyz()).square_modulus() * norme / 64.0;
            if fleche_courante <= 0.25 * self.fleche * self.fleche {
                return Ok(BlendStatus::StepTooSmall);
            }
            if fleche_courante > self.fleche * self.fleche {
                // pas trop grand : commentaire interessant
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
        //  Extrem.SetValue(previousP.PointOnS(),sol(1),sol(2),tolesp);
        let (mut u, mut v) = self.previous_p.parameters_on_s()?;
        extrem.set_value(
            self.previous_p.point_on_s(),
            u,
            v,
            self.previous_p.parameter(),
            self.tolpoint3d,
        );
        let mut iter = self.domain.clone();
        iter.init();
        let mut nbarc = 1;
        if !is_vtx {
            while nbarc < index {
                nbarc += 1;
                iter.next();
            }
            self.transition(&iter.value()?, param, &mut tline, &mut tarc)?;
            extrem.add_arc(iter.value()?, param, tline, tarc);
        } else {
            extrem.set_vertex(vtx.clone().ok_or(NULL)?);
            while iter.more() {
                let mut arc = iter.value()?;
                if nbarc != index {
                    iter.init_vertex_iterator(&arc)?;
                    while iter.more_vertex() {
                        //	  if (Adaptor3d_TopolTool::Identical(Vtx,Iter.Vertex())) {
                        if iter.identical(vtx.as_ref().ok_or(NULL)?, &iter.vertex()?)? {
                            let mut prm = BlendTool::parameter(vtx.as_ref().ok_or(NULL)?, &arc)?;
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
        let mut index = 0;
        let mut isvtx = false;
        let mut nbvar = func.nb_variables();
        //  math_Vector tolerance(1,3),infbound(1,3),supbound(1,3),parinit(1,3);
        //  math_Vector solrst(1,3);
        let mut tolerance = Vector::new(1, nbvar);
        let mut infbound = Vector::new(1, nbvar);
        let mut supbound = Vector::new(1, nbvar);
        let mut solrst = Vector::new(1, nbvar);
        let mut vtx: Option<HVertex> = None;
        let mut exts = Extremity::default();
        let mut extc = Extremity::default();
        // IntSurf_Transition Tline,Tarc;
        func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
        func.get_bounds(&mut infbound, &mut supbound)?;
        let mut rsnld = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
        let mut parinit = sol.clone();
        self.param = parprec + self.sens * stepw;
        let mut arrive = self.sens * (self.param - bound) > 0.0;
        //  if (Arrive) {
        //    line->Clear();
        //  }
        while !arrive {
            func.set_param(self.param)?;
            rsnld.perform_bounded(func, &parinit, &infbound, &supbound, false);
            raised(func)?;
            let mut state: BlendStatus;
            if !rsnld.is_done() {
                state = BlendStatus::StepTooLarge;
            } else {
                *sol = rsnld.root()?.clone();
                //      situ1 = Adaptor3d_TopolTool::Classify(surf1,gp_Pnt2d(sol(1),sol(2)),
                //				     std::max(tolerance(1),tolerance(2)));
                //      situ2 = Adaptor3d_TopolTool::Classify(surf2,gp_Pnt2d(sol(3),sol(4)),
                //				     std::max(tolerance(3),tolerance(4)));
                let mut situ = self
                    .domain
                    .classify(func.pnt2d(), std_min(tolerance[1], tolerance[2]), true)?;
                let mut w = bound;
                let mut recad = false;
                let mut echecrecad = false;
                if situ == State::Out || situ == State::On {
                    // pb inverse sur surf
                    //	recad = Recadre(FuncInv,sol,solrst,Index,Isvtx,Vtx);
                    // en attendant Recadre
                    isvtx = false;
                    if recad {
                        w = solrst[2];
                    } else {
                        echecrecad = true;
                    }
                }
                if !echecrecad {
                    if recad {
                        // sol sur surf
                        state = BlendStatus::OnRst1;
                        self.param = w;
                        self.domain.init();
                        let mut nbarc = 1;
                        while nbarc < index {
                            nbarc += 1;
                            self.domain.next();
                        }
                        let mut p2d = self.domain.value()?.curve().value(solrst[1])?;
                        sol[1] = p2d.x();
                        sol[2] = p2d.y();
                        sol[3] = solrst[3];
                        func.set_param(self.param)?;
                    } else {
                        state = BlendStatus::Ok;
                    }
                    state = self.test_arret(func, sol, true, state)?;
                } else {
                    // Echec recadrage. On sort avec PointsConfondus
                    state = BlendStatus::SamePoints;
                }
            }
            let mut u: f64;
            let mut v: f64;
            match state {
                BlendStatus::Ok => {
                    // Mettre a jour la ligne.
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
                        // Indiquer que fin sur Bound.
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
                        // Indiquer qu on s arrete en cours de cheminement
                        //	  else {
                        //	    line->Clear();
                        //	  }
                        // on ne risque pas de depasser Bound.
                        self.param = parprec + self.sens * stepw;
                    }
                }
                BlendStatus::StepTooSmall => {
                    // Mettre a jour la ligne.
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
                        // Indiquer que fin sur Bound.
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
                    //	Extc.SetValue(previousP.PointOnC(),sol(3),tolesp);
                    extc.set_value_on_curve(
                        self.previous_p.point_on_c(),
                        self.previous_p.parameter_on_c()?,
                        self.previous_p.parameter(),
                        self.tolpoint3d,
                    );
                    arrive = true;
                }
                BlendStatus::SamePoints => {
                    // On arrete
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
