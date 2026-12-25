// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_SurfRstLineBuilder`. The sections of a blend between a surface and a restriction curve.

use std::sync::Arc;

use occt_blend::blend::{
    raised, BlendFuncInv, BlendPoint, BlendStatus, BlendSurfCurvFuncInv, BlendSurfPointFuncInv, BlendSurfRstFunction,
};
use occt_blend::error::{Error, Result, NULL};
use occt_blend::linear::{std_max, std_min};
use occt_brepadaptor::SurfaceAdaptor;
use occt_gp::{Pnt2d, Vec2d, Vec3};
use occt_intss::intsurf::transition::{Transition, TypeTrans};
use occt_math::{FunctionSetRoot, Vector};
use occt_topo::top_abs::{Orientation, State};

use super::walk_common::{arc_transition, inters_into, line_direction, NormalBy};
use super::{BlendTool, Extremity, HArc, HDomain, HVertex, Line};

/// Walks along the spine and computes the sections of a blend between a surface and a restriction curve of another one.
pub struct SurfRstLineBuilder {
    done: bool,
    line: Line,
    sol: Vector,
    surf1: SurfaceAdaptor,
    domain1: HDomain,
    surf2: SurfaceAdaptor,
    rst: HArc,
    domain2: HDomain,
    tolpoint3d: f64,
    tolpoint2d: f64,
    tolgui: f64,
    pasmax: f64,
    fleche: f64,
    param: f64,
    previous_p: BlendPoint,
    rebrou: bool,
    iscomplete: bool,
    comptra: bool,
    sens: f64,
    decrochdeb: bool,
    decrochfin: bool,
}

impl SurfRstLineBuilder {
    pub fn new(surf1: SurfaceAdaptor, domain1: HDomain, surf2: SurfaceAdaptor, rst: HArc, domain2: HDomain) -> Self {
        Self {
            done: false,
            line: Line::default(),
            sol: Vector::new(1, 3),
            surf1: surf1.clone(),
            domain1: domain1.clone(),
            surf2: surf2.clone(),
            rst: rst.clone(),
            domain2: domain2.clone(),
            tolpoint3d: 0.0,
            tolpoint2d: 0.0,
            tolgui: 0.0,
            pasmax: 0.0,
            fleche: 0.0,
            param: 0.0,
            previous_p: BlendPoint::default(),
            rebrou: false,
            iscomplete: false,
            comptra: false,
            sens: 0.0,
            decrochdeb: false,
            decrochfin: false,
        }
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    /// `Line`: the sections found so far.
    pub fn line(&self) -> Result<&Line> {
        if !self.done {
            return Err(Error::NotDone("BRepBlend_SurfRstLineBuilder::Line"));
        }
        Ok(&self.line)
    }

    /// The contact on the restriction is lost at the start of the line.
    pub fn decroch_start(&self) -> bool {
        self.decrochdeb
    }

    /// The contact on the restriction is lost at the end of the line.
    pub fn decroch_end(&self) -> bool {
        self.decrochfin
    }

    pub fn arc_to_recadre(
        &mut self,
        the_sol: &Vector,
        prev_index: i32,
        lastpt2d: &mut Pnt2d,
        pt2d: &mut Pnt2d,
        ponarc: &mut f64,
    ) -> Result<i32> {
        let mut index_sol = 0;
        let mut nbarc = 0;
        let mut ok = false;
        let mut byinter = (self.line.nb_points() as i32) != 0;
        let mut okinter = false;
        let mut distmin = f64::MAX;
        let mut uprev = 0.0;
        let mut vprev = 0.0;
        let mut prm = 0.0;
        let mut dist = 0.0;
        if byinter {
            (uprev, vprev) = self.previous_p.parameters_on_s()?;
        }
        (*pt2d).set_coord(the_sol[1], the_sol[2]);
        (*lastpt2d).set_coord(uprev, vprev);
        self.domain1.init();
        while self.domain1.more() {
            nbarc += 1;
            ok = false;
            if byinter {
                okinter = inters_into(*pt2d, *lastpt2d, &self.domain1.value()?, &mut prm, &mut dist)?;
                ok = okinter;
            }
            if !ok {
                (prm, dist) = BlendTool::project(*pt2d, &self.domain1.value()?)?;
                ok = true;
            }
            if ok && (nbarc != prev_index) {
                if dist < distmin || okinter {
                    distmin = dist;
                    *ponarc = prm;
                    index_sol = nbarc;
                    if okinter && (prev_index == 0) {
                        break;
                    }
                }
            }
            self.domain1.next();
        }
        Ok(index_sol)
    }

    pub fn perform(
        &mut self,
        func: &mut dyn BlendSurfRstFunction,
        finv: &mut dyn BlendFuncInv,
        finv_p: &mut dyn BlendSurfPointFuncInv,
        finv_c: &mut dyn BlendSurfCurvFuncInv,
        pdep: f64,
        pmax: f64,
        max_step: f64,
        tol3d: f64,
        tol2d: f64,
        tol_guide: f64,
        par_dep: &Vector,
        fleche: f64,
        appro: bool,
    ) -> Result<()> {
        self.done = false;
        self.iscomplete = false;
        self.comptra = false;
        self.line = Line::new();
        self.tolpoint3d = tol3d;
        self.tolpoint2d = tol2d;
        self.tolgui = tol_guide.abs();
        self.fleche = fleche.abs();
        self.rebrou = false;
        self.pasmax = max_step.abs();
        if pmax - pdep >= 0.0 {
            self.sens = 1.0;
        } else {
            self.sens = -1.0;
        }
        self.param = pdep;
        func.set_param(self.param)?;
        if appro {
            let mut tolerance = Vector::new(1, 3);
            let mut infbound = Vector::new(1, 3);
            let mut supbound = Vector::new(1, 3);
            func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
            func.get_bounds(&mut infbound, &mut supbound)?;
            let mut rsnld = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
            rsnld.perform_bounded(func, par_dep, &infbound, &supbound, false);
            raised(func)?;
            if !rsnld.is_done() {
                return Ok(());
            }
            self.sol = rsnld.root()?.clone();
            let mut siturst = State::Unknown;
            let mut situs = State::Unknown;
            let mut decroch = false;
            if !self.check_inside(func, &mut siturst, &mut situs, &mut decroch)? {
                return Ok(());
            }
        } else {
            self.sol = par_dep.clone();
        }
        let mut state = self.test_arret(func, false, BlendStatus::Ok)?;
        if state != BlendStatus::Ok {
            return Ok(());
        }
        // Update the line.
        self.line.append(self.previous_p);
        let (mut u, mut v) = self.previous_p.parameters_on_s()?;
        //  W = previousP.ParameterOnC();
        let mut ptf1 = Extremity::on_surface(
            self.previous_p.point_on_s(),
            u,
            v,
            self.previous_p.parameter(),
            self.tolpoint3d,
        );
        let mut ptf2 = Extremity::on_surface(
            self.previous_p.point_on_c(),
            u,
            v,
            self.previous_p.parameter(),
            self.tolpoint3d,
        );
        if !self.previous_p.is_tangency_point() {
            ptf1.set_tangent(self.previous_p.tangent_on_s()?);
            ptf2.set_tangent(self.previous_p.tangent_on_c()?);
        }
        if self.sens > 0.0 {
            self.line.set_start_points(ptf1.clone(), ptf2.clone());
        } else {
            self.line.set_end_points(ptf1.clone(), ptf2.clone());
        }
        self.internal_perform(func, finv, finv_p, finv_c, pmax)?;
        self.done = true;
        Ok(())
    }

    pub fn perform_first_section(
        &mut self,
        func: &mut dyn BlendSurfRstFunction,
        finv: &mut dyn BlendFuncInv,
        finv_p: &mut dyn BlendSurfPointFuncInv,
        finv_c: &mut dyn BlendSurfCurvFuncInv,
        pdep: f64,
        pmax: f64,
        par_dep: &Vector,
        tol3d: f64,
        tol2d: f64,
        tol_guide: f64,
        rec_rst: bool,
        rec_p: bool,
        rec_s: bool,
        psol: &mut f64,
        par_sol: &mut Vector,
    ) -> Result<bool> {
        self.done = false;
        self.iscomplete = false;
        self.comptra = false;
        self.line = Line::new();
        self.tolpoint3d = tol3d;
        self.tolpoint2d = tol2d;
        self.tolgui = tol_guide.abs();
        self.rebrou = false;
        if pmax - pdep >= 0.0 {
            self.sens = 1.0;
        } else {
            self.sens = -1.0;
        }
        let mut state = BlendStatus::OnRst12;
        let mut trst = 0.0;
        let mut u = 0.0;
        let mut v = 0.0;
        let mut infbound = Vector::new(1, 3);
        let mut supbound = Vector::new(1, 3);
        let mut tolerance = Vector::new(1, 3);
        let mut solinvp = Vector::new(1, 3);
        let mut solinvrst = Vector::new(1, 4);
        let mut solinvs = Vector::new(1, 3);
        let mut vtxp: Option<HVertex> = None;
        let mut vtxrst: Option<HVertex> = None;
        let mut vtxs: Option<HVertex> = None;
        let mut vtxc: Option<HVertex> = None;
        let mut is_vtxp = false;
        let mut is_vtxrst = false;
        let mut is_vtxs = false;
        let mut ws = pmax;
        let mut wrst = ws;
        let mut wp = wrst;
        self.param = pdep;
        func.set_param(self.param)?;
        func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
        func.get_bounds(&mut infbound, &mut supbound)?;
        let mut rsnld = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
        rsnld.perform_bounded(func, par_dep, &infbound, &supbound, false);
        raised(func)?;
        if !rsnld.is_done() {
            return Ok(false);
        }
        self.sol = rsnld.root()?.clone();
        let mut arc = self.rst.clone();
        let mut recads = rec_s && self.recadre_curve(finv_c, &mut solinvs, &mut arc, &mut is_vtxs, &mut vtxs)?;
        if recads {
            ws = solinvs[1];
        }
        let mut recadp = rec_p && self.recadre_point(finv_p, &mut solinvp, &mut is_vtxp, &mut vtxp)?;
        if recadp {
            wp = solinvp[1];
        }
        let mut recadrst = rec_rst && self.recadre_rst(func, finv, &mut solinvrst, &mut is_vtxrst, &mut vtxrst)?;
        if recadrst {
            wrst = solinvrst[2];
        }
        if !recads && !recadp && !recadrst {
            return Ok(false);
        }
        if recadp && recadrst {
            if self.sens * (wrst - wp) > self.tolgui {
                // first one leaves the domain
                wrst = wp;
                u = solinvp[2];
                v = solinvp[3];
                trst = BlendTool::parameter(vtxp.as_ref().ok_or(NULL)?, &self.rst)?;
                is_vtxrst = is_vtxp;
                vtxrst = vtxp.clone();
            } else {
                u = solinvrst[3];
                v = solinvrst[4];
                trst = solinvrst[1];
            }
        } else if recadp {
            wrst = wp;
            u = solinvp[2];
            v = solinvp[3];
            trst = BlendTool::parameter(vtxp.as_ref().ok_or(NULL)?, &self.rst)?;
            is_vtxrst = is_vtxp;
            vtxrst = vtxp.clone();
            recadrst = true;
        } else if recadrst {
            u = solinvrst[3];
            v = solinvrst[4];
            trst = solinvrst[1];
        }
        if recads && recadrst {
            if (ws - wrst).abs() < self.tolgui {
                state = BlendStatus::OnRst12;
                self.param = 0.5 * (ws + wrst);
                self.sol[1] = u;
                self.sol[2] = v;
                self.sol[3] = solinvs[2];
            } else if self.sens * (ws - wrst) < 0.0 {
                // ground on surf
                state = BlendStatus::OnRst1;
                self.param = ws;
                (u, v) = arc.curve().value(solinvs[3])?.coord();
                self.sol[1] = u;
                self.sol[2] = v;
                self.sol[3] = solinvs[2];
            } else {
                // ground on rst
                state = BlendStatus::OnRst2;
                self.param = wrst;
                self.sol[1] = u;
                self.sol[2] = v;
                self.sol[3] = trst;
            }
            func.set_param(self.param)?;
        } else if recads {
            // ground on surf
            state = BlendStatus::OnRst1;
            self.param = ws;
            (u, v) = arc.curve().value(solinvs[3])?.coord();
            self.sol[1] = u;
            self.sol[2] = v;
            self.sol[3] = solinvs[2];
            func.set_param(self.param)?;
        } else if recadrst {
            // ground on rst
            state = BlendStatus::OnRst2;
            self.param = wrst;
            self.sol[1] = u;
            self.sol[2] = v;
            self.sol[3] = trst;
            func.set_param(self.param)?;
        }
        state = self.test_arret(func, false, state)?;
        *psol = self.param;
        *par_sol = self.sol.clone();
        Ok(true)
    }

    pub fn complete(
        &mut self,
        func: &mut dyn BlendSurfRstFunction,
        finv: &mut dyn BlendFuncInv,
        finv_p: &mut dyn BlendSurfPointFuncInv,
        finv_c: &mut dyn BlendSurfCurvFuncInv,
        pmin: f64,
    ) -> Result<bool> {
        if !self.done {
            return Err(Error::NotDone("BRepBlend_SurfRstLineBuilder::Complete"));
        }
        if self.iscomplete {
            return Ok(true);
        }
        if self.sens > 0.0 {
            self.previous_p = *self.line.point(1)?;
        } else {
            self.previous_p = *self.line.point((self.line.nb_points() as i32) as usize)?;
        }
        self.sens = -self.sens;
        self.param = self.previous_p.parameter();
        (self.sol[1], self.sol[2]) = self.previous_p.parameters_on_s()?;
        self.sol[3] = self.previous_p.parameter_on_c()?;
        self.internal_perform(func, finv, finv_p, finv_c, pmin)?;
        self.iscomplete = true;
        Ok(true)
    }

    pub fn internal_perform(
        &mut self,
        func: &mut dyn BlendSurfRstFunction,
        finv: &mut dyn BlendFuncInv,
        finv_p: &mut dyn BlendSurfPointFuncInv,
        finv_c: &mut dyn BlendSurfCurvFuncInv,
        bound: f64,
    ) -> Result<()> {
        let mut stepw = self.pasmax;
        let mut nbp = self.line.nb_points() as i32;
        if nbp >= 2 {
            // The last step is reproduced if it is not too small.
            if self.sens < 0.0 {
                stepw = self.line.point(2)?.parameter() - self.line.point(1)?.parameter();
            } else {
                stepw = self.line.point(nbp as usize)?.parameter() - self.line.point((nbp - 1) as usize)?.parameter();
            }
            stepw = std_max(stepw, 100.0 * self.tolgui);
        }
        let mut parprec = self.param;
        if self.sens * (parprec - bound) >= -self.tolgui {
            return Ok(());
        }
        let mut state = BlendStatus::OnRst12;
        let mut situonc = State::Unknown;
        let mut situons = State::Unknown;
        let mut decroch = false;
        let mut u = 0.0;
        let mut v = 0.0;
        let mut trst = 0.0;
        let mut infbound = Vector::new(1, 3);
        let mut supbound = Vector::new(1, 3);
        let mut tolerance = Vector::new(1, 3);
        let mut solinvp = Vector::new(1, 3);
        let mut solinvrst = Vector::new(1, 4);
        let mut solinvs = Vector::new(1, 3);
        let mut vtxp: Option<HVertex> = None;
        let mut vtxrst: Option<HVertex> = None;
        let mut vtxs: Option<HVertex> = None;
        let mut vtxc: Option<HVertex> = None;
        let mut is_vtxp = false;
        let mut is_vtxrst = false;
        let mut is_vtxs = false;
        let mut extrst = Extremity::default();
        let mut exts = Extremity::default();
        // IntSurf_Transition Tline,Tarc;
        func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
        func.get_bounds(&mut infbound, &mut supbound)?;
        let mut rsnld = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
        let mut parinit = self.sol.clone();
        let mut arrive = false;
        self.param = parprec + self.sens * stepw;
        if self.sens * (self.param - bound) > 0.0 {
            stepw = self.sens * (bound - parprec) * 0.5;
            self.param = parprec + self.sens * stepw;
        }
        while !arrive {
            let mut bonpoint = true;
            // debdebdebdebdebdeb
            // debdebdebdebdebdeb
            func.set_param(self.param)?;
            rsnld.perform_bounded(func, &parinit, &infbound, &supbound, false);
            raised(func)?;
            if rsnld.is_done() {
                self.sol = rsnld.root()?.clone();
                if !self.check_inside(func, &mut situonc, &mut situons, &mut decroch)?
                    && (self.line.nb_points() as i32) == 1
                {
                    state = BlendStatus::StepTooLarge;
                    bonpoint = false;
                }
            } else {
                state = BlendStatus::StepTooLarge;
                bonpoint = false;
            }
            let mut arc = self.rst.clone();
            if bonpoint {
                let mut ws = bound;
                let mut wrst = ws;
                let mut wp = wrst;
                let mut recads = false;
                let mut recadrst = recads;
                let mut recadp = recadrst;
                let mut echecrecad = false;
                if situons == State::Out || situons == State::On {
                    // pb inverse rst/rst
                    recads = self.recadre_curve(finv_c, &mut solinvs, &mut arc, &mut is_vtxs, &mut vtxs)?;
                    if recads {
                        ws = solinvs[1];
                        // It is necessary to reevaluate the deviation (BUC60360)
                        func.set_param(ws)?;
                        (u, v) = arc.curve().value(solinvs[3])?.coord();
                        self.sol[1] = u;
                        self.sol[2] = v;
                        self.sol[3] = solinvs[2];
                        let contact = func.decroch(&self.sol)?;
                        let (mut t, mut n) = (contact.1, contact.2);
                        decroch = contact.0;
                    } else {
                        echecrecad = true;
                    }
                }
                if situonc == State::Out || situonc == State::On {
                    // pb inverse point/surf
                    recadp = self.recadre_point(finv_p, &mut solinvp, &mut is_vtxp, &mut vtxp)?;
                    if recadp {
                        wp = solinvp[1];
                    } else {
                        echecrecad = true;
                    }
                }
                if decroch {
                    // pb inverse rst/surf
                    recadrst = self.recadre_rst(func, finv, &mut solinvrst, &mut is_vtxrst, &mut vtxrst)?;
                    if recadrst {
                        wrst = solinvrst[2];
                    } else {
                        echecrecad = true;
                    }
                }
                decroch = false;
                if recadp || recads || recadrst {
                    echecrecad = false;
                }
                if !echecrecad {
                    if recadp && recadrst {
                        if self.sens * (wrst - wp) > self.tolgui {
                            // first one leaves the domain
                            wrst = wp;
                            u = solinvp[2];
                            v = solinvp[3];
                            trst = BlendTool::parameter(vtxp.as_ref().ok_or(NULL)?, &self.rst)?;
                            is_vtxrst = is_vtxp;
                            vtxrst = vtxp.clone();
                        } else {
                            decroch = true;
                            u = solinvrst[3];
                            v = solinvrst[4];
                            trst = solinvrst[1];
                        }
                    } else if recadp {
                        wrst = wp;
                        u = solinvp[2];
                        v = solinvp[3];
                        trst = BlendTool::parameter(vtxp.as_ref().ok_or(NULL)?, &self.rst)?;
                        is_vtxrst = is_vtxp;
                        vtxrst = vtxp.clone();
                        recadrst = true;
                    } else if recadrst {
                        decroch = true;
                        u = solinvrst[3];
                        v = solinvrst[4];
                        trst = solinvrst[1];
                    }
                    if recads && recadrst {
                        if (ws - wrst).abs() < self.tolgui {
                            state = BlendStatus::OnRst12;
                            self.param = 0.5 * (ws + wrst);
                            self.sol[1] = u;
                            self.sol[2] = v;
                            self.sol[3] = solinvs[3];
                        } else if self.sens * (ws - wrst) < 0.0 {
                            // ground on surf
                            decroch = false;
                            state = BlendStatus::OnRst1;
                            self.param = ws;
                            (u, v) = arc.curve().value(solinvs[3])?.coord();
                            self.sol[1] = u;
                            self.sol[2] = v;
                            self.sol[3] = solinvs[2];
                        } else {
                            // ground on rst
                            state = BlendStatus::OnRst2;
                            self.param = wrst;
                            self.sol[1] = u;
                            self.sol[2] = v;
                            self.sol[3] = trst;
                        }
                        func.set_param(self.param)?;
                    } else if recads {
                        // ground on surf
                        state = BlendStatus::OnRst1;
                        self.param = ws;
                        (u, v) = arc.curve().value(solinvs[3])?.coord();
                        self.sol[1] = u;
                        self.sol[2] = v;
                        self.sol[3] = solinvs[2];
                        func.set_param(self.param)?;
                    } else if recadrst {
                        // ground on rst
                        state = BlendStatus::OnRst2;
                        self.param = wrst;
                        self.sol[1] = u;
                        self.sol[2] = v;
                        self.sol[3] = trst;
                        func.set_param(self.param)?;
                    } else {
                        state = BlendStatus::Ok;
                    }
                    state = self.test_arret(func, true, state)?;
                } else {
                    // Failed reframing. Leave with PointsConfondus
                    state = BlendStatus::SamePoints;
                }
            }
            match state {
                BlendStatus::Ok => {
                    // Update the line.
                    if self.sens > 0.0 {
                        self.line.append(self.previous_p);
                    } else {
                        self.line.prepend(self.previous_p);
                    }
                    parinit = self.sol.clone();
                    parprec = self.param;
                    if self.param == bound {
                        arrive = true;
                        exts.set_value(
                            self.previous_p.point_on_s(),
                            self.sol[1],
                            self.sol[2],
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        self.make_extremity(&mut extrst, false, &self.rst.clone(), self.sol[3], is_vtxrst, &vtxrst)?;
                    } else {
                        // Indicate end on Bound.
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
                        extrst.set_value_on_curve(
                            self.previous_p.point_on_c(),
                            self.previous_p.parameter_on_c()?,
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        arrive = true;
                        if (self.line.nb_points() as i32) >= 2 {}
                    } else {
                        // Indicate that one stops during the processing
                        // no risk to exceed Bound.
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
                    parinit = self.sol.clone();
                    parprec = self.param;
                    stepw = std_min(1.5 * stepw, self.pasmax);
                    if self.param == bound {
                        arrive = true;
                        exts.set_value(
                            self.previous_p.point_on_s(),
                            self.sol[1],
                            self.sol[2],
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        self.make_extremity(&mut extrst, false, &self.rst.clone(), self.sol[3], is_vtxrst, &vtxrst)?;
                    } else {
                        // Indicate end on Bound.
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
                    self.make_extremity(&mut exts, true, &arc, solinvs[3], is_vtxs, &vtxs)?;
                    self.make_extremity(&mut extrst, false, &self.rst.clone(), self.sol[3], is_vtxrst, &vtxrst)?;
                    arrive = true;
                }
                BlendStatus::OnRst2 => {
                    if self.sens > 0.0 {
                        self.line.append(self.previous_p);
                    } else {
                        self.line.prepend(self.previous_p);
                    }
                    exts.set_value(
                        self.previous_p.point_on_s(),
                        self.sol[1],
                        self.sol[2],
                        self.previous_p.parameter(),
                        self.tolpoint3d,
                    );
                    self.make_extremity(&mut extrst, false, &self.rst.clone(), self.sol[3], is_vtxrst, &vtxrst)?;
                    arrive = true;
                }
                BlendStatus::OnRst12 => {
                    if self.sens > 0.0 {
                        self.line.append(self.previous_p);
                    } else {
                        self.line.prepend(self.previous_p);
                    }
                    self.make_extremity(&mut exts, true, &arc, solinvs[1], is_vtxs, &vtxs)?;
                    self.make_extremity(&mut extrst, false, &self.rst.clone(), self.sol[3], is_vtxrst, &vtxrst)?;
                    arrive = true;
                }
                BlendStatus::SamePoints => {
                    // Stop
                    (u, v) = self.previous_p.parameters_on_s()?;
                    exts.set_value(
                        self.previous_p.point_on_s(),
                        u,
                        v,
                        self.previous_p.parameter(),
                        self.tolpoint3d,
                    );
                    extrst.set_value_on_curve(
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
                    self.line.set_end_points(exts.clone(), extrst.clone());
                    self.decrochfin = decroch;
                } else {
                    self.line.set_start_points(exts.clone(), extrst.clone());
                    self.decrochdeb = decroch;
                }
            }
        }
        Ok(())
    }

    pub fn recadre_curve(
        &mut self,
        finv_c: &mut dyn BlendSurfCurvFuncInv,
        solinv: &mut Vector,
        arc: &mut HArc,
        is_vtx: &mut bool,
        vtx: &mut Option<HVertex>,
    ) -> Result<bool> {
        let mut recadre = false;
        let mut pt2d = Pnt2d::default();
        let mut lastpt2d = Pnt2d::default();
        let mut pmin = 0.0;
        let mut index_sol = self.arc_to_recadre(&self.sol.clone(), 0, &mut lastpt2d, &mut pt2d, &mut pmin)?;
        *is_vtx = false;
        if index_sol == 0 {
            return Ok(false);
        }
        self.domain1.init();
        let mut nbarc = 1;
        while nbarc < index_sol {
            nbarc += 1;
            self.domain1.next();
        }
        *arc = self.domain1.value()?;
        finv_c.set_curve(arc.curve())?;
        let mut toler = Vector::new(1, 3);
        let mut infb = Vector::new(1, 3);
        let mut supb = Vector::new(1, 3);
        // use reduced Tol argument value to pass testcase
        // blend complex A6 with scale factor of model 0.1 (base scale = 1000)
        // So, here we using 1.0e-5 rather than 1.0e-4 of tolerance of point in 3d
        finv_c.get_tolerance(&mut toler, 0.1 * self.tolpoint3d)?;
        finv_c.get_bounds(&mut infb, &mut supb)?;
        solinv[1] = self.param;
        solinv[2] = self.sol[3];
        solinv[3] = pmin;
        let mut rsnld = FunctionSetRoot::with_tolerance(finv_c, &toler, 30);
        rsnld.perform_bounded(finv_c, solinv, &infb, &supb, false);
        raised(finv_c)?;
        if !rsnld.is_done() {
        } else {
            // It is necessary to check the value of the function
            *solinv = rsnld.root()?.clone();
            recadre = finv_c.is_solution(solinv, self.tolpoint3d)?;
        }
        // In case of fail, it is checked if another arc
        // can be useful (case of output at the proximity of a vertex)
        if !recadre {
            index_sol = self.arc_to_recadre(&self.sol.clone(), index_sol, &mut lastpt2d, &mut pt2d, &mut pmin)?;
            if index_sol == 0 {
                // No other solution
                return Ok(false);
            }
            self.domain1.init();
            nbarc = 1;
            while nbarc < index_sol {
                nbarc += 1;
                self.domain1.next();
            }
            *arc = self.domain1.value()?;
            finv_c.set_curve(arc.curve())?;
            finv_c.get_tolerance(&mut toler, self.tolpoint3d)?;
            finv_c.get_bounds(&mut infb, &mut supb)?;
            solinv[3] = pmin;
            let mut a_rsnld = FunctionSetRoot::with_tolerance(finv_c, &toler, 30);
            a_rsnld.perform_bounded(finv_c, solinv, &infb, &supb, false);
            raised(finv_c)?;
            if !a_rsnld.is_done() {
            } else {
                // It is necessary to check the value of the function
                *solinv = a_rsnld.root()?.clone();
                recadre = finv_c.is_solution(solinv, self.tolpoint3d)?;
            }
        }
        if recadre {
            let mut w = solinv[2];
            if w < self.rst.curve().first_parameter() - toler[2] || w > self.rst.curve().last_parameter() + toler[2] {
                return Ok(false);
            }
            self.domain1.init_vertex_iterator(arc)?;
            *is_vtx = !self.domain1.more_vertex();
            while !*is_vtx {
                *vtx = Some(self.domain1.vertex()?);
                if (BlendTool::parameter(vtx.as_ref().ok_or(NULL)?, arc)? - solinv[3]).abs()
                    <= BlendTool::tolerance(vtx.as_ref().ok_or(NULL)?, arc)?
                {
                    *is_vtx = true;
                } else {
                    self.domain1.next_vertex();
                    *is_vtx = !self.domain1.more_vertex();
                }
            }
            if !self.domain1.more_vertex() {
                *is_vtx = false;
            }
            return Ok(true);
        }
        Ok(false)
    }

    pub fn recadre_rst(
        &mut self,
        func: &mut dyn BlendSurfRstFunction,
        finv: &mut dyn BlendFuncInv,
        solinv: &mut Vector,
        is_vtx: &mut bool,
        vtx: &mut Option<HVertex>,
    ) -> Result<bool> {
        let mut toler = Vector::new(1, 4);
        let mut infb = Vector::new(1, 4);
        let mut supb = Vector::new(1, 4);
        finv.get_tolerance(&mut toler, self.tolpoint3d)?;
        finv.get_bounds(&mut infb, &mut supb)?;
        solinv[1] = self.sol[3];
        solinv[2] = self.param;
        solinv[3] = self.sol[1];
        solinv[4] = self.sol[2];
        let mut rsnld = FunctionSetRoot::with_tolerance(finv, &toler, 30);
        rsnld.perform_bounded(finv, solinv, &infb, &supb, false);
        raised(finv)?;
        if !rsnld.is_done() {
            return Ok(false);
        }
        *solinv = rsnld.root()?.clone();
        if finv.is_solution(solinv, self.tolpoint3d)? {
            let mut p2d = Pnt2d::new(solinv[3], solinv[4]);
            let mut situ = self.domain1.classify(p2d, self.tolpoint2d, false)?;
            if (situ != State::In) && (situ != State::On) {
                return Ok(false);
            }
            self.domain2.init_vertex_iterator(&self.rst)?;
            *is_vtx = !self.domain2.more_vertex();
            while !*is_vtx {
                *vtx = Some(self.domain2.vertex()?);
                if (BlendTool::parameter(vtx.as_ref().ok_or(NULL)?, &self.rst)? - solinv[1]).abs()
                    <= BlendTool::tolerance(vtx.as_ref().ok_or(NULL)?, &self.rst)?
                {
                    *is_vtx = true;
                } else {
                    self.domain2.next_vertex();
                    *is_vtx = !self.domain2.more_vertex();
                }
            }
            if !self.domain2.more_vertex() {
                *is_vtx = false;
            }
            // The section is recalculated by direct resolution, otherwise
            // incoherences between the parameter and the ground caused by yawn are returned.
            let mut infbound = Vector::new(1, 3);
            let mut supbound = Vector::new(1, 3);
            let mut parinit = Vector::new(1, 3);
            let mut tolerance = Vector::new(1, 3);
            func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
            func.get_bounds(&mut infbound, &mut supbound)?;
            let mut rsnld2 = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
            parinit[1] = solinv[3];
            parinit[2] = solinv[4];
            parinit[3] = solinv[1];
            func.set_param(solinv[2])?;
            rsnld2.perform_bounded(func, &parinit, &infbound, &supbound, false);
            raised(func)?;
            if !rsnld2.is_done() {
                return Ok(false);
            }
            parinit = rsnld2.root()?.clone();
            solinv[3] = parinit[1];
            solinv[4] = parinit[2];
            solinv[1] = parinit[3];
            return Ok(true);
        }
        Ok(false)
    }

    pub fn recadre_point(
        &mut self,
        finv_p: &mut dyn BlendSurfPointFuncInv,
        solinv: &mut Vector,
        is_vtx: &mut bool,
        vtx: &mut Option<HVertex>,
    ) -> Result<bool> {
        // Le point.
        let mut firstrst = self.rst.curve().first_parameter();
        let mut lastrst = self.rst.curve().last_parameter();
        let mut wpoint = firstrst;
        if (self.sol[3] - firstrst) > (lastrst - self.sol[3]) {
            wpoint = lastrst;
        }
        let mut p2drst = self.rst.curve().value(wpoint)?;
        let mut thepoint = self.surf2.value(p2drst.x(), p2drst.y())?;
        finv_p.set_point(thepoint)?;
        let mut toler = Vector::new(1, 3);
        let mut infb = Vector::new(1, 3);
        let mut supb = Vector::new(1, 3);
        finv_p.get_tolerance(&mut toler, self.tolpoint3d)?;
        finv_p.get_bounds(&mut infb, &mut supb)?;
        solinv[1] = self.param;
        solinv[2] = self.sol[1];
        solinv[3] = self.sol[2];
        let mut rsnld = FunctionSetRoot::with_tolerance(finv_p, &toler, 30);
        rsnld.perform_bounded(finv_p, solinv, &infb, &supb, false);
        raised(finv_p)?;
        if !rsnld.is_done() {
            return Ok(false);
        }
        *solinv = rsnld.root()?.clone();
        if finv_p.is_solution(solinv, self.tolpoint3d)? {
            let mut p2d = Pnt2d::new(solinv[2], solinv[3]);
            let mut situ = self.domain1.classify(p2d, self.tolpoint2d, false)?;
            if (situ != State::In) && (situ != State::On) {
                return Ok(false);
            }
            self.domain2.init_vertex_iterator(&self.rst)?;
            *is_vtx = !self.domain2.more_vertex();
            while !*is_vtx {
                *vtx = Some(self.domain2.vertex()?);
                if (BlendTool::parameter(vtx.as_ref().ok_or(NULL)?, &self.rst)? - wpoint).abs()
                    <= BlendTool::tolerance(vtx.as_ref().ok_or(NULL)?, &self.rst)?
                {
                    *is_vtx = true;
                } else {
                    self.domain2.next_vertex();
                    *is_vtx = !self.domain2.more_vertex();
                }
            }
            if !self.domain2.more_vertex() {
                *is_vtx = false;
            }
            return Ok(true);
        }
        Ok(false)
    }

    pub fn make_extremity(
        &mut self,
        extrem: &mut Extremity,
        on_first: bool,
        arc: &HArc,
        param: f64,
        is_vtx: bool,
        vtx: &Option<HVertex>,
    ) -> Result<()> {
        let mut tline = Transition::default();
        let mut tarc = Transition::default();
        let mut iter: HDomain;
        if on_first {
            extrem.set_value(
                self.previous_p.point_on_s(),
                self.sol[1],
                self.sol[2],
                self.previous_p.parameter(),
                self.tolpoint3d,
            );
            if !self.previous_p.is_tangency_point() {
                extrem.set_tangent(self.previous_p.tangent_on_s()?);
            }
            iter = self.domain1.clone();
        } else {
            extrem.set_value_on_curve(
                self.previous_p.point_on_c(),
                self.sol[3],
                self.previous_p.parameter(),
                self.tolpoint3d,
            );
            if !self.previous_p.is_tangency_point() {
                extrem.set_tangent(self.previous_p.tangent_on_c()?);
            }
            iter = self.domain2.clone();
        }
        iter.init();
        if !is_vtx {
            self.transition(on_first, arc, param, &mut tline, &mut tarc)?;
            extrem.add_arc(arc.clone(), param, tline, tarc);
        } else {
            extrem.set_vertex(vtx.clone().ok_or(NULL)?);
            while iter.more() {
                let mut arc_b = iter.value()?;
                if !Arc::ptr_eq(&arc_b, &arc) {
                    iter.init_vertex_iterator(&arc_b)?;
                    while iter.more_vertex() {
                        if iter.identical(vtx.as_ref().ok_or(NULL)?, &iter.vertex()?)? {
                            let mut prm = BlendTool::parameter(vtx.as_ref().ok_or(NULL)?, &arc_b)?;
                            self.transition(on_first, &arc_b, prm, &mut tline, &mut tarc)?;
                            extrem.add_arc(arc_b.clone(), prm, tline, tarc);
                        }
                        iter.next_vertex();
                    }
                } else {
                    self.transition(on_first, &arc_b, param, &mut tline, &mut tarc)?;
                    extrem.add_arc(arc_b.clone(), param, tline, tarc);
                }
                iter.next();
            }
        }
        Ok(())
    }

    pub fn check_deflection_on_surf(&mut self, cur_point: BlendPoint) -> Result<BlendStatus> {
        // Controls 3d of Blend_CSWalking.
        // rule by tests in U4 corresponds to 11.478 d
        let mut cos_ref3d = 0.98;
        let mut cosi = 0.0;
        let mut cosi2 = 0.0;
        let mut curpointistangent = cur_point.is_tangency_point();
        let mut prevpointistangent = self.previous_p.is_tangency_point();
        let mut psurf = cur_point.point_on_s();
        let mut tgsurf = Vec3::default();
        if !curpointistangent {
            tgsurf = cur_point.tangent_on_s()?;
        }
        let mut prev_p = self.previous_p.point_on_s();
        let mut prev_tg = Vec3::default();
        if !prevpointistangent {
            prev_tg = self.previous_p.tangent_on_s()?;
        }
        let mut prev_norme = 0.0;
        let mut corde = Vec3::from_points(&prev_p, &psurf);
        let mut norme = corde.square_magnitude();
        //  if(!curpointistangent) curNorme = Tgsurf.SquareMagnitude();
        if !prevpointistangent {
            prev_norme = prev_tg.square_magnitude();
        }
        let mut toler3d = 0.01 * self.tolpoint3d;
        if norme <= toler3d * toler3d {
            // it can be necessary to force same point
            return Ok(BlendStatus::SamePoints);
        }
        if !prevpointistangent {
            if prev_norme <= toler3d * toler3d {
                return Ok(BlendStatus::SamePoints);
            }
            cosi = (corde * self.sens).dot(&prev_tg);
            if cosi < 0.0 {
                // angle 3d>pi/2. --> return back
                return Ok(BlendStatus::Backward);
            }
            cosi2 = cosi * cosi / prev_norme / norme;
            if cosi2 < cos_ref3d {
                return Ok(BlendStatus::StepTooLarge);
            }
        }
        if !curpointistangent {
            // Check if it is necessary to control the sign of prevtg*Tgsurf
            cosi = (corde * self.sens).dot(&tgsurf);
            cosi2 = cosi * cosi / tgsurf.square_magnitude() / norme;
            if cosi2 < cos_ref3d || cosi < 0.0 {
                return Ok(BlendStatus::StepTooLarge);
            }
        }
        if !curpointistangent && !prevpointistangent {
            // Estimation of the current arrow
            let mut fleche_courante =
                (prev_tg.normalized()?.xyz() - tgsurf.normalized()?.xyz()).square_modulus() * norme / 64.0;
            if fleche_courante <= 0.25 * self.fleche * self.fleche {
                return Ok(BlendStatus::StepTooSmall);
            }
            if fleche_courante > self.fleche * self.fleche {
                // not too great :
                return Ok(BlendStatus::StepTooLarge);
            }
        }
        Ok(BlendStatus::Ok)
    }

    pub fn check_deflection_on_rst(&mut self, cur_point: BlendPoint) -> Result<BlendStatus> {
        // Controls 3D of Blend_CSWalking.
        // rule by tests in U4 corresponds to 11.478 d
        let mut cos_ref3d = 0.98;
        let mut cosi: f64;
        let mut cosi2: f64;
        let mut curpointistangent = cur_point.is_tangency_point();
        let mut prevpointistangent = self.previous_p.is_tangency_point();
        let mut psurf = cur_point.point_on_c();
        let mut tgsurf = Vec3::default();
        if !curpointistangent {
            tgsurf = cur_point.tangent_on_c()?;
        }
        let mut prev_p = self.previous_p.point_on_c();
        let mut prev_tg = Vec3::default();
        if !prevpointistangent {
            prev_tg = self.previous_p.tangent_on_c()?;
        }
        let mut prev_norme = 0.0;
        let mut corde = Vec3::from_points(&prev_p, &psurf);
        let mut norme = corde.square_magnitude();
        //  if(!curpointistangent) curNorme = Tgsurf.SquareMagnitude();
        if !prevpointistangent {
            prev_norme = prev_tg.square_magnitude();
        }
        let mut toler3d = 0.01 * self.tolpoint3d;
        if norme <= toler3d * toler3d {
            // it can be necessary to force same point
            return Ok(BlendStatus::SamePoints);
        }
        if !prevpointistangent {
            if prev_norme <= toler3d * toler3d {
                return Ok(BlendStatus::SamePoints);
            }
            cosi = (corde * self.sens).dot(&prev_tg);
            if cosi < 0.0 {
                // angle 3d>pi/2. --> return back
                return Ok(BlendStatus::Backward);
            }
            cosi2 = cosi * cosi / prev_norme / norme;
            if cosi2 < cos_ref3d {
                return Ok(BlendStatus::StepTooLarge);
            }
        }
        if !curpointistangent {
            // Check if it is necessary to control the sign of prevtg*Tgsurf
            cosi = (corde * self.sens).dot(&tgsurf);
            cosi2 = cosi * cosi / tgsurf.square_magnitude() / norme;
            if cosi2 < cos_ref3d || cosi < 0.0 {
                return Ok(BlendStatus::StepTooLarge);
            }
        }
        if !curpointistangent && !prevpointistangent {
            // Estimation of the current arrow
            let mut fleche_courante =
                (prev_tg.normalized()?.xyz() - tgsurf.normalized()?.xyz()).square_modulus() * norme / 64.0;
            if fleche_courante <= 0.25 * self.fleche * self.fleche {
                return Ok(BlendStatus::StepTooSmall);
            }
            if fleche_courante > self.fleche * self.fleche {
                // not too great
                return Ok(BlendStatus::StepTooLarge);
            }
        }
        Ok(BlendStatus::Ok)
    }

    pub fn test_arret(
        &mut self,
        func: &mut dyn BlendSurfRstFunction,
        test_deflection: bool,
        state: BlendStatus,
    ) -> Result<BlendStatus> {
        let mut tras = TypeTrans::Undecided;
        let mut trarst = TypeTrans::Undecided;
        if func.is_solution(&self.sol, self.tolpoint3d)? {
            let mut curpointistangent = func.is_tangency_point();
            let mut pts = func.point_on_s();
            let mut ptrst = func.point_on_rst();
            let mut pt2drst = func.pnt2d_on_rst();
            let mut tgs = Vec3::default();
            let mut tg2drst = Vec2d::default();
            let mut curpoint: BlendPoint;
            if curpointistangent {
                curpoint = BlendPoint::new_scs(
                    pts,
                    ptrst,
                    self.param,
                    self.sol[1],
                    self.sol[2],
                    pt2drst.x(),
                    pt2drst.y(),
                    self.sol[3],
                );
            } else {
                tgs = func.tangent_on_s()?;
                let mut tgrst = func.tangent_on_rst()?;
                let mut tg2ds = func.tangent_2d_on_s()?;
                tg2drst = func.tangent_2d_on_rst()?;
                curpoint = BlendPoint::new_scs_with_tg(
                    pts,
                    ptrst,
                    self.param,
                    self.sol[1],
                    self.sol[2],
                    pt2drst.x(),
                    pt2drst.y(),
                    self.sol[3],
                    tgs,
                    tgrst,
                    tg2ds,
                    tg2drst,
                );
            }
            let mut state_s: BlendStatus;
            let mut state_rst: BlendStatus;
            if test_deflection {
                state_s = self.check_deflection_on_surf(curpoint)?;
                state_rst = self.check_deflection_on_rst(curpoint)?;
            } else {
                state_rst = BlendStatus::Ok;
                state_s = state_rst;
            }
            if state_s == BlendStatus::Backward {
                state_s = BlendStatus::StepTooLarge;
                self.rebrou = true;
            }
            if state_rst == BlendStatus::Backward {
                state_rst = BlendStatus::StepTooLarge;
                self.rebrou = true;
            }
            if state_s == BlendStatus::StepTooLarge || state_rst == BlendStatus::StepTooLarge {
                return Ok(BlendStatus::StepTooLarge);
            }
            if !self.comptra && !curpointistangent {
                let contact = func.decroch(&self.sol)?;
                let (mut nors, mut tgsecs) = (contact.1, contact.2);
                nors.normalize()?;
                let mut testra = tgsecs.dot(&nors.crossed(&tgs));
                if testra.abs() > self.tolpoint3d {
                    if testra < 0.0 {
                        tras = TypeTrans::In;
                    } else if testra > 0.0 {
                        tras = TypeTrans::Out;
                    }
                    let r = self.rst.curve().d1(self.sol[3])?;
                    let mut tg2drstref = r.d1;
                    testra = tg2drst.dot(&tg2drstref);
                    let mut or = self.domain2.orientation(&self.rst);
                    if testra.abs() > 1.0e-8 {
                        if testra < 0.0 {
                            trarst = conv_or_to_tra(or.reverse());
                        } else if testra > 0.0 {
                            trarst = conv_or_to_tra(or);
                        }
                        self.comptra = true;
                        self.line.set_transitions(tras, trarst);
                    }
                }
            }
            if state_s == BlendStatus::Ok || state_rst == BlendStatus::Ok {
                self.previous_p = curpoint;
                return Ok(state);
            }
            if state_s == BlendStatus::StepTooSmall && state_rst == BlendStatus::StepTooSmall {
                self.previous_p = curpoint;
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
        }
        Ok(BlendStatus::StepTooLarge)
    }

    pub fn check_inside(
        &mut self,
        func: &mut dyn BlendSurfRstFunction,
        situ_on_c: &mut State,
        situ_on_s: &mut State,
        decroch: &mut bool,
    ) -> Result<bool> {
        let mut tolerance = Vector::new(1, 3);
        func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
        // face pcurve.
        let mut w = self.sol[3];
        if w < self.rst.curve().first_parameter() - tolerance[3] || w > self.rst.curve().last_parameter() + tolerance[3]
        {
            *situ_on_c = State::Out;
        } else if w > self.rst.curve().first_parameter() && w < self.rst.curve().last_parameter() {
            *situ_on_c = State::In;
        } else {
            *situ_on_c = State::On;
        }
        // face surface
        let mut p2d = Pnt2d::new(self.sol[1], self.sol[2]);
        *situ_on_s = self.domain1.classify(p2d, self.tolpoint2d, false)?;
        // lost contact
        let contact = func.decroch(&self.sol)?;
        let (mut tgs, mut nors) = (contact.1, contact.2);
        *decroch = contact.0;
        Ok(*situ_on_c == State::In && *situ_on_s == State::In && !*decroch)
    }

    fn transition(
        &self,
        on_first: bool,
        arc: &HArc,
        param: f64,
        t_line: &mut Transition,
        t_arc: &mut Transition,
    ) -> Result<()> {
        let Some(tgline) = line_direction(&self.previous_p, &self.line, self.sens, on_first)? else {
            return Ok(());
        };
        let surf = if on_first { &self.surf1 } else { &self.surf2 };
        arc_transition(surf, arc, param, tgline, NormalBy::Product, t_line, t_arc)
    }
}

/// `ConvOrToTra`.
fn conv_or_to_tra(o: Orientation) -> TypeTrans {
    if o == Orientation::Forward {
        TypeTrans::In
    } else {
        TypeTrans::Out
    }
}
