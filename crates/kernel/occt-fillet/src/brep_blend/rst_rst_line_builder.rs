// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_RstRstLineBuilder`. The sections of a blend between two restriction curves.

use std::sync::Arc;

use occt_blend::blend::{
    raised, BlendCurvPointFuncInv, BlendDecrochStatus, BlendPoint, BlendRstRstFunction, BlendStatus,
    BlendSurfCurvFuncInv,
};
use occt_blend::error::{Error, Result, NULL};
use occt_blend::linear::{std_max, std_min};
use occt_brepadaptor::SurfaceAdaptor;
use occt_gp::{Vec2d, Vec3};
use occt_intss::intsurf::transition::{Transition, TypeTrans};
use occt_math::{FunctionSetRoot, Vector};
use occt_topo::top_abs::{Orientation, State};

use super::walk_common::{arc_transition, line_direction, NormalBy};
use super::{BlendTool, Extremity, HArc, HDomain, HVertex, Line};

/// Walks along the spine and computes the sections of a blend between two restriction curves.
pub struct RstRstLineBuilder {
    done: bool,
    line: Line,
    sol: Vector,
    surf1: SurfaceAdaptor,
    domain1: HDomain,
    surf2: SurfaceAdaptor,
    domain2: HDomain,
    rst1: HArc,
    rst2: HArc,
    tolpoint3d: f64,
    tolgui: f64,
    pasmax: f64,
    fleche: f64,
    param: f64,
    previous_p: BlendPoint,
    rebrou: bool,
    iscomplete: bool,
    comptra: bool,
    sens: f64,
    decrochdeb: BlendDecrochStatus,
    decrochfin: BlendDecrochStatus,
}

impl RstRstLineBuilder {
    pub fn new(
        surf1: SurfaceAdaptor,
        rst1: HArc,
        domain1: HDomain,
        surf2: SurfaceAdaptor,
        rst2: HArc,
        domain2: HDomain,
    ) -> Self {
        Self {
            done: false,
            line: Line::default(),
            sol: Vector::new(1, 2),
            surf1: surf1.clone(),
            domain1: domain1.clone(),
            surf2: surf2.clone(),
            domain2: domain2.clone(),
            rst1: rst1.clone(),
            rst2: rst2.clone(),
            tolpoint3d: 0.0,
            tolgui: 0.0,
            pasmax: 0.0,
            fleche: 0.0,
            param: 0.0,
            previous_p: BlendPoint::default(),
            rebrou: false,
            iscomplete: false,
            comptra: false,
            sens: 0.0,
            decrochdeb: BlendDecrochStatus::NoDecroch,
            decrochfin: BlendDecrochStatus::NoDecroch,
        }
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    /// `Line`: the sections found so far.
    pub fn line(&self) -> Result<&Line> {
        if !self.done {
            return Err(Error::NotDone("BRepBlend_RstRstLineBuilder::Line"));
        }
        Ok(&self.line)
    }

    /// The contact on the first restriction is lost at the start of the line.
    pub fn decroch1_start(&self) -> bool {
        matches!(self.decrochdeb, BlendDecrochStatus::DecrochRst1 | BlendDecrochStatus::DecrochBoth)
    }

    /// The contact on the first restriction is lost at the end of the line.
    pub fn decroch1_end(&self) -> bool {
        matches!(self.decrochfin, BlendDecrochStatus::DecrochRst1 | BlendDecrochStatus::DecrochBoth)
    }

    /// The contact on the second restriction is lost at the start of the line.
    pub fn decroch2_start(&self) -> bool {
        matches!(self.decrochdeb, BlendDecrochStatus::DecrochRst2 | BlendDecrochStatus::DecrochBoth)
    }

    /// The contact on the second restriction is lost at the end of the line.
    pub fn decroch2_end(&self) -> bool {
        matches!(self.decrochfin, BlendDecrochStatus::DecrochRst2 | BlendDecrochStatus::DecrochBoth)
    }

    pub fn perform(
        &mut self,
        func: &mut dyn BlendRstRstFunction,
        finv1: &mut dyn BlendSurfCurvFuncInv,
        finv_p1: &mut dyn BlendCurvPointFuncInv,
        finv2: &mut dyn BlendSurfCurvFuncInv,
        finv_p2: &mut dyn BlendCurvPointFuncInv,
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
        self.tolpoint3d = tol3d;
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
            let mut tolerance = Vector::new(1, 2);
            let mut infbound = Vector::new(1, 2);
            let mut supbound = Vector::new(1, 2);
            func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
            func.get_bounds(&mut infbound, &mut supbound)?;
            let mut rsnld = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
            rsnld.perform_bounded(func, par_dep, &infbound, &supbound, false);
            raised(func)?;
            if !rsnld.is_done() {
                return Ok(());
            }
            self.sol = rsnld.root()?.clone();
            let mut siturst1 = State::Unknown;
            let mut siturst2 = State::Unknown;
            let mut decroch = BlendDecrochStatus::NoDecroch;
            if !self.check_inside(func, &mut siturst1, &mut siturst2, &mut decroch)? {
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
        let mut u = self.previous_p.parameter_on_c1()?;
        let mut v = self.previous_p.parameter_on_c2()?;
        let mut ptf1 = Extremity::on_curve(
            self.previous_p.point_on_c1(),
            u,
            self.previous_p.parameter(),
            self.tolpoint3d,
        );
        let mut ptf2 = Extremity::on_curve(
            self.previous_p.point_on_c2(),
            v,
            self.previous_p.parameter(),
            self.tolpoint3d,
        );
        if !self.previous_p.is_tangency_point() {
            ptf1.set_tangent(self.previous_p.tangent_on_c1()?);
            ptf2.set_tangent(self.previous_p.tangent_on_c2()?);
        }
        if self.sens > 0.0 {
            self.line.set_start_points(ptf1.clone(), ptf2.clone());
        } else {
            self.line.set_end_points(ptf1.clone(), ptf2.clone());
        }
        self.internal_perform(func, finv1, finv_p1, finv2, finv_p2, pmax)?;
        self.done = true;
        Ok(())
    }

    pub fn perform_first_section(
        &mut self,
        func: &mut dyn BlendRstRstFunction,
        finv1: &mut dyn BlendSurfCurvFuncInv,
        finv_p1: &mut dyn BlendCurvPointFuncInv,
        finv2: &mut dyn BlendSurfCurvFuncInv,
        finv_p2: &mut dyn BlendCurvPointFuncInv,
        pdep: f64,
        pmax: f64,
        par_dep: &Vector,
        tol3d: f64,
        tol_guide: f64,
        rec_rst1: bool,
        rec_p1: bool,
        rec_rst2: bool,
        rec_p2: bool,
        psol: &mut f64,
        par_sol: &mut Vector,
    ) -> Result<bool> {
        self.done = false;
        self.iscomplete = false;
        self.comptra = false;
        self.line = Line::new();
        self.tolpoint3d = tol3d;
        self.tolgui = tol_guide.abs();
        self.rebrou = false;
        if pmax - pdep >= 0.0 {
            self.sens = 1.0;
        } else {
            self.sens = -1.0;
        }
        let mut state = BlendStatus::OnRst12;
        let mut trst11 = 0.0;
        let mut trst12 = 0.0;
        let mut trst21 = 0.0;
        let mut trst22 = 0.0;
        let mut infbound = Vector::new(1, 2);
        let mut supbound = Vector::new(1, 2);
        let mut tolerance = Vector::new(1, 2);
        let mut solinvp1 = Vector::new(1, 2);
        let mut solinvp2 = Vector::new(1, 2);
        let mut solinvrst1 = Vector::new(1, 3);
        let mut solinvrst2 = Vector::new(1, 3);
        let mut vtxp1: Option<HVertex> = None;
        let mut vtxp2: Option<HVertex> = None;
        let mut vtxrst1: Option<HVertex> = None;
        let mut vtxrst2: Option<HVertex> = None;
        let mut vtxc: Option<HVertex> = None;
        let mut is_vtxp1 = false;
        let mut is_vtxp2 = false;
        let mut is_vtxrst1 = false;
        let mut is_vtxrst2 = false;
        let mut wrst2 = pmax;
        let mut wrst1 = wrst2;
        let mut wp2 = wrst1;
        let mut wp1 = wp2;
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
        let mut recadrst1 =
            rec_rst1 && self.recadre1_rst(func, finv1, &mut solinvrst1, &mut is_vtxrst1, &mut vtxrst1)?;
        if recadrst1 {
            wrst1 = solinvrst1[1];
        }
        let mut recadp1 = rec_p1 && self.recadre1_point(finv_p1, &mut solinvp1, &mut is_vtxp1, &mut vtxp1)?;
        if recadp1 {
            wp1 = solinvp1[1];
        }
        let mut recadrst2 =
            rec_rst2 && self.recadre2_rst(func, finv2, &mut solinvrst2, &mut is_vtxrst2, &mut vtxrst2)?;
        if recadrst2 {
            wrst2 = solinvrst2[1];
        }
        let mut recadp2 = rec_p2 && self.recadre2_point(finv_p2, &mut solinvp2, &mut is_vtxp2, &mut vtxp2)?;
        if recadp2 {
            wp2 = solinvp2[1];
        }
        if !recadrst1 && !recadp1 && !recadrst2 && !recadp2 {
            return Ok(false);
        }
        // it is checked if the contact was lost or domain 1 was left
        if recadp1 && recadrst1 {
            if self.sens * (wrst1 - wp1) > self.tolgui {
                // at first one leaves the domain
                wrst1 = wp1;
                trst12 = solinvp1[2];
                trst11 = BlendTool::parameter(vtxp1.as_ref().ok_or(NULL)?, &self.rst1)?;
                is_vtxrst2 = is_vtxp1;
                vtxrst2 = vtxp1.clone();
                recadrst1 = false;
            } else {
                // the contact is lost
                trst11 = solinvrst1[3];
                trst12 = solinvrst1[2];
                recadp1 = false;
            }
        } else if recadp1 {
            wrst1 = wp1;
            trst12 = solinvp1[2];
            trst11 = BlendTool::parameter(vtxp1.as_ref().ok_or(NULL)?, &self.rst1)?;
            is_vtxrst1 = is_vtxp1;
            vtxrst1 = vtxp1.clone();
        } else if recadrst1 {
            trst11 = solinvrst1[3];
            trst12 = solinvrst1[2];
        }
        // it is checked if the contact was lost or domain 2 was left
        if recadp2 && recadrst2 {
            if self.sens * (wrst2 - wp2) > self.tolgui {
                // at first one leaves the domain
                wrst2 = wp2;
                trst21 = solinvp2[2];
                trst22 = BlendTool::parameter(vtxp2.as_ref().ok_or(NULL)?, &self.rst2)?;
                is_vtxrst2 = is_vtxp2;
                vtxrst2 = vtxp2.clone();
                recadrst2 = false;
            } else {
                trst22 = solinvrst2[3];
                trst21 = solinvrst2[2];
                recadp2 = false;
            }
        } else if recadp2 {
            wrst2 = wp2;
            trst21 = solinvp2[2];
            trst22 = BlendTool::parameter(vtxp2.as_ref().ok_or(NULL)?, &self.rst2)?;
            is_vtxrst2 = is_vtxp2;
            vtxrst2 = vtxp2.clone();
        } else if recadrst2 {
            trst22 = solinvrst2[3];
            trst21 = solinvrst2[2];
        }
        // it is checked on which curve the contact is lost earlier
        if recadrst1 && recadrst2 {
            if (wrst1 - wrst2).abs() < self.tolgui {
                state = BlendStatus::OnRst12;
                self.param = 0.5 * (wrst1 + wrst2);
                self.sol[1] = trst11;
                self.sol[2] = trst22;
            } else if self.sens * (wrst1 - wrst2) < 0.0 {
                // contact lost on Rst1
                state = BlendStatus::OnRst1;
                self.param = wrst1;
                self.sol[1] = trst11;
                self.sol[2] = trst12;
            } else {
                // contact lost on rst2
                state = BlendStatus::OnRst2;
                self.param = wrst2;
                self.sol[1] = trst21;
                self.sol[2] = trst22;
            }
            func.set_param(self.param)?;
        } else if recadrst1 {
            // ground on rst1
            state = BlendStatus::OnRst1;
            self.param = wrst1;
            self.sol[1] = trst11;
            self.sol[2] = trst12;
            func.set_param(self.param)?;
        } else if recadrst2 {
            // ground on rst2
            state = BlendStatus::OnRst2;
            self.param = wrst2;
            self.sol[1] = trst21;
            self.sol[2] = trst22;
            func.set_param(self.param)?;
        } else if recadp1 && recadp2 {
            // it is checked on which curves one leaves first
            if (wrst1 - wrst2).abs() < self.tolgui {
                state = BlendStatus::OnRst12;
                self.param = 0.5 * (wrst1 + wrst2);
                self.sol[1] = trst11;
                self.sol[2] = trst22;
            } else if self.sens * (wrst1 - wrst2) < 0.0 {
                // sol on Rst1
                state = BlendStatus::OnRst1;
                self.param = wrst1;
                self.sol[1] = trst11;
                self.sol[2] = trst12;
            } else {
                // ground on rst2
                state = BlendStatus::OnRst2;
                self.param = wrst2;
                self.sol[1] = trst21;
                self.sol[2] = trst22;
            }
            func.set_param(self.param)?;
        } else if recadp1 {
            // ground on rst1
            state = BlendStatus::OnRst1;
            self.param = wrst1;
            self.sol[1] = trst11;
            self.sol[2] = trst12;
            func.set_param(self.param)?;
        } else if recadp2 {
            // ground on rst2
            state = BlendStatus::OnRst2;
            self.param = wrst2;
            self.sol[1] = trst21;
            self.sol[2] = trst22;
            func.set_param(self.param)?;
        }
        state = self.test_arret(func, false, state)?;
        *psol = self.param;
        *par_sol = self.sol.clone();
        Ok(true)
    }

    pub fn complete(
        &mut self,
        func: &mut dyn BlendRstRstFunction,
        finv1: &mut dyn BlendSurfCurvFuncInv,
        finv_p1: &mut dyn BlendCurvPointFuncInv,
        finv2: &mut dyn BlendSurfCurvFuncInv,
        finv_p2: &mut dyn BlendCurvPointFuncInv,
        pmin: f64,
    ) -> Result<bool> {
        if !self.done {
            return Err(Error::NotDone("BRepBlend_RstRstLineBuilder::Complete"));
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
        self.sol[1] = self.previous_p.parameter_on_c1()?;
        self.sol[2] = self.previous_p.parameter_on_c2()?;
        self.internal_perform(func, finv1, finv_p1, finv2, finv_p2, pmin)?;
        self.iscomplete = true;
        Ok(true)
    }

    pub fn internal_perform(
        &mut self,
        func: &mut dyn BlendRstRstFunction,
        finv1: &mut dyn BlendSurfCurvFuncInv,
        finv_p1: &mut dyn BlendCurvPointFuncInv,
        finv2: &mut dyn BlendSurfCurvFuncInv,
        finv_p2: &mut dyn BlendCurvPointFuncInv,
        bound: f64,
    ) -> Result<()> {
        let mut stepw = self.pasmax;
        let mut nbp = self.line.nb_points() as i32;
        if nbp >= 2 {
            // The last step is redone if it is not too small.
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
        let mut trst11 = 0.0;
        let mut trst12 = 0.0;
        let mut trst21 = 0.0;
        let mut trst22 = 0.0;
        let mut situonc1 = State::Unknown;
        let mut situonc2 = State::Unknown;
        let mut decroch = BlendDecrochStatus::NoDecroch;
        let mut infbound = Vector::new(1, 2);
        let mut supbound = Vector::new(1, 2);
        let mut tolerance = Vector::new(1, 2);
        let mut solinvp1 = Vector::new(1, 2);
        let mut solinvp2 = Vector::new(1, 2);
        let mut solinvrst1 = Vector::new(1, 3);
        let mut solinvrst2 = Vector::new(1, 3);
        let mut vtxp1: Option<HVertex> = None;
        let mut vtxp2: Option<HVertex> = None;
        let mut vtxrst1: Option<HVertex> = None;
        let mut vtxrst2: Option<HVertex> = None;
        let mut is_vtxp1 = false;
        let mut is_vtxp2 = false;
        let mut is_vtxrst1 = false;
        let mut is_vtxrst2 = false;
        let mut extrst1 = Extremity::default();
        let mut extrst2 = Extremity::default();
        // IntSurf_Transition Tline, Tarc;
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
                if !self.check_inside(func, &mut situonc1, &mut situonc2, &mut decroch)?
                    && (self.line.nb_points() as i32) == 1
                {
                    state = BlendStatus::StepTooLarge;
                    bonpoint = false;
                }
            } else {
                state = BlendStatus::StepTooLarge;
                bonpoint = false;
            }
            if bonpoint {
                let mut wrst2 = bound;
                let mut wrst1 = wrst2;
                let mut wp2 = wrst1;
                let mut wp1 = wp2;
                let mut recadrst2 = false;
                let mut recadrst1 = recadrst2;
                let mut recadp2 = recadrst1;
                let mut recadp1 = recadp2;
                let mut echecrecad = false;
                if situonc1 != State::In {
                    // pb inversion rst/rst
                    recadp1 = self.recadre1_point(finv_p1, &mut solinvp1, &mut is_vtxp1, &mut vtxp1)?;
                    if recadp1 {
                        wp1 = solinvp1[1];
                    } else {
                        echecrecad = true;
                    }
                }
                if situonc2 != State::In {
                    // pb inversion point/surf
                    recadp2 = self.recadre2_point(finv_p2, &mut solinvp2, &mut is_vtxp2, &mut vtxp2)?;
                    if recadp2 {
                        wp2 = solinvp2[1];
                    } else {
                        echecrecad = true;
                    }
                }
                if decroch == BlendDecrochStatus::DecrochRst1 || decroch == BlendDecrochStatus::DecrochBoth {
                    // pb inversion rst1/surf1
                    recadrst1 = self.recadre1_rst(func, finv1, &mut solinvrst1, &mut is_vtxrst1, &mut vtxrst1)?;
                    if recadrst1 {
                        wrst1 = solinvrst1[1];
                    } else {
                        echecrecad = true;
                    }
                }
                if decroch == BlendDecrochStatus::DecrochRst2 || decroch == BlendDecrochStatus::DecrochBoth {
                    // pb inverse rst2/surf2
                    recadrst2 = self.recadre2_rst(func, finv2, &mut solinvrst2, &mut is_vtxrst2, &mut vtxrst2)?;
                    if recadrst2 {
                        wrst2 = solinvrst2[1];
                    } else {
                        echecrecad = true;
                    }
                }
                decroch = BlendDecrochStatus::NoDecroch;
                if recadp1 || recadp2 || recadrst1 || recadrst2 {
                    echecrecad = false;
                }
                if !echecrecad {
                    // it is checked if the contact was lost or domain 1 was left
                    if recadp1 && recadrst1 {
                        if self.sens * (wrst1 - wp1) > self.tolgui {
                            // first one leaves the domain
                            wrst1 = wp1;
                            trst12 = solinvp1[2];
                            trst11 = BlendTool::parameter(vtxp1.as_ref().ok_or(NULL)?, &self.rst1)?;
                            is_vtxrst2 = is_vtxp1;
                            vtxrst2 = vtxp1.clone();
                            recadrst1 = false;
                        } else {
                            // contact is lost
                            trst11 = solinvrst1[3];
                            trst12 = solinvrst1[2];
                            recadp1 = false;
                        }
                    } else if recadp1 {
                        wrst1 = wp1;
                        trst12 = solinvp1[2];
                        trst11 = BlendTool::parameter(vtxp1.as_ref().ok_or(NULL)?, &self.rst1)?;
                        is_vtxrst1 = is_vtxp1;
                        vtxrst1 = vtxp1.clone();
                    } else if recadrst1 {
                        trst11 = solinvrst1[3];
                        trst12 = solinvrst1[2];
                    }
                    // it is checked if the contact was lost or domain 2 was left
                    if recadp2 && recadrst2 {
                        if self.sens * (wrst2 - wp2) > self.tolgui {
                            // first one leaves the domain
                            wrst2 = wp2;
                            trst21 = solinvp2[2];
                            trst22 = BlendTool::parameter(vtxp2.as_ref().ok_or(NULL)?, &self.rst2)?;
                            is_vtxrst2 = is_vtxp2;
                            vtxrst2 = vtxp2.clone();
                            recadrst2 = false;
                        } else {
                            trst22 = solinvrst2[3];
                            trst21 = solinvrst2[2];
                            recadp2 = false;
                        }
                    } else if recadp2 {
                        wrst2 = wp2;
                        trst21 = solinvp2[2];
                        trst22 = BlendTool::parameter(vtxp2.as_ref().ok_or(NULL)?, &self.rst2)?;
                        is_vtxrst2 = is_vtxp2;
                        vtxrst2 = vtxp2.clone();
                    } else if recadrst2 {
                        trst22 = solinvrst2[3];
                        trst21 = solinvrst2[2];
                    }
                    // it is checked on which curve the contact is lost earlier
                    if recadrst1 && recadrst2 {
                        if (wrst1 - wrst2).abs() < self.tolgui {
                            state = BlendStatus::OnRst12;
                            decroch = BlendDecrochStatus::DecrochBoth;
                            self.param = 0.5 * (wrst1 + wrst2);
                            self.sol[1] = trst11;
                            self.sol[2] = trst22;
                        } else if self.sens * (wrst1 - wrst2) < 0.0 {
                            // contact is lost on Rst1
                            state = BlendStatus::OnRst1;
                            decroch = BlendDecrochStatus::DecrochRst1;
                            self.param = wrst1;
                            self.sol[1] = trst11;
                            self.sol[2] = trst12;
                        } else {
                            // contact is lost on rst2
                            state = BlendStatus::OnRst2;
                            decroch = BlendDecrochStatus::DecrochRst2;
                            self.param = wrst2;
                            self.sol[1] = trst21;
                            self.sol[2] = trst22;
                        }
                        func.set_param(self.param)?;
                    } else if recadrst1 {
                        // ground on rst1
                        state = BlendStatus::OnRst1;
                        decroch = BlendDecrochStatus::DecrochRst1;
                        self.param = wrst1;
                        self.sol[1] = trst11;
                        self.sol[2] = trst12;
                        func.set_param(self.param)?;
                    } else if recadrst2 {
                        // ground on rst2
                        state = BlendStatus::OnRst2;
                        decroch = BlendDecrochStatus::DecrochRst2;
                        self.param = wrst2;
                        self.sol[1] = trst21;
                        self.sol[2] = trst22;
                        func.set_param(self.param)?;
                    } else if recadp1 && recadp2 {
                        //  it is checked on which curve the contact is lost earlier
                        if (wrst1 - wrst2).abs() < self.tolgui {
                            state = BlendStatus::OnRst12;
                            self.param = 0.5 * (wrst1 + wrst2);
                            self.sol[1] = trst11;
                            self.sol[2] = trst22;
                        } else if self.sens * (wrst1 - wrst2) < 0.0 {
                            // ground on Rst1
                            state = BlendStatus::OnRst1;
                            self.param = wrst1;
                            self.sol[1] = trst11;
                            self.sol[2] = trst12;
                        } else {
                            // ground on rst2
                            state = BlendStatus::OnRst2;
                            self.param = wrst2;
                            self.sol[1] = trst21;
                            self.sol[2] = trst22;
                        }
                        func.set_param(self.param)?;
                    } else if recadp1 {
                        // ground on rst1
                        state = BlendStatus::OnRst1;
                        self.param = wrst1;
                        self.sol[1] = trst11;
                        self.sol[2] = trst12;
                        func.set_param(self.param)?;
                    } else if recadp2 {
                        // ground on rst2
                        state = BlendStatus::OnRst2;
                        self.param = wrst2;
                        self.sol[1] = trst21;
                        self.sol[2] = trst22;
                        func.set_param(self.param)?;
                    } else {
                        state = BlendStatus::Ok;
                    }
                    state = self.test_arret(func, true, state)?;
                } else {
                    // reframing failed. Leave with PointsConfondus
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
                        extrst1.set_value_on_curve(
                            self.previous_p.point_on_c1(),
                            self.previous_p.parameter_on_c1()?,
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        self.make_extremity(
                            &mut extrst2,
                            false,
                            &self.rst2.clone(),
                            self.sol[2],
                            is_vtxrst2,
                            &vtxrst2,
                        )?;
                    } else {
                        // Show that end is on Bound.
                        self.param = self.param + self.sens * stepw;
                        if self.sens * (self.param - bound) > -self.tolgui {
                            self.param = bound;
                        }
                    }
                }
                BlendStatus::StepTooLarge => {
                    stepw = stepw / 2.0;
                    if stepw.abs() < self.tolgui {
                        extrst1.set_value_on_curve(
                            self.previous_p.point_on_c1(),
                            self.previous_p.parameter_on_c1()?,
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        extrst2.set_value_on_curve(
                            self.previous_p.point_on_c2(),
                            self.previous_p.parameter_on_c2()?,
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        arrive = true;
                    } else {
                        // Show that there is a stop during processing
                        // there is no risk to exceed Bound.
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
                        extrst1.set_value_on_curve(
                            self.previous_p.point_on_c1(),
                            self.previous_p.parameter_on_c1()?,
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        self.make_extremity(
                            &mut extrst2,
                            false,
                            &self.rst2.clone(),
                            self.sol[2],
                            is_vtxrst2,
                            &vtxrst2,
                        )?;
                    } else {
                        // Indicate that end is on Bound.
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
                    self.make_extremity(
                        &mut extrst1,
                        true,
                        &self.rst1.clone(),
                        self.sol[1],
                        is_vtxrst1,
                        &vtxrst1,
                    )?;
                    self.make_extremity(
                        &mut extrst2,
                        false,
                        &self.rst2.clone(),
                        self.sol[2],
                        is_vtxrst2,
                        &vtxrst2,
                    )?;
                    arrive = true;
                }
                BlendStatus::OnRst2 => {
                    if self.sens > 0.0 {
                        self.line.append(self.previous_p);
                    } else {
                        self.line.prepend(self.previous_p);
                    }
                    self.make_extremity(
                        &mut extrst1,
                        true,
                        &self.rst1.clone(),
                        self.sol[1],
                        is_vtxrst1,
                        &vtxrst1,
                    )?;
                    self.make_extremity(
                        &mut extrst2,
                        false,
                        &self.rst2.clone(),
                        self.sol[2],
                        is_vtxrst2,
                        &vtxrst2,
                    )?;
                    arrive = true;
                }
                BlendStatus::OnRst12 => {
                    if self.sens > 0.0 {
                        self.line.append(self.previous_p);
                    } else {
                        self.line.prepend(self.previous_p);
                    }
                    self.make_extremity(
                        &mut extrst1,
                        true,
                        &self.rst1.clone(),
                        self.sol[1],
                        is_vtxrst1,
                        &vtxrst1,
                    )?;
                    self.make_extremity(
                        &mut extrst2,
                        false,
                        &self.rst2.clone(),
                        self.sol[2],
                        is_vtxrst2,
                        &vtxrst2,
                    )?;
                    arrive = true;
                }
                BlendStatus::SamePoints => {
                    // Stop
                    extrst1.set_value_on_curve(
                        self.previous_p.point_on_c1(),
                        self.previous_p.parameter_on_c1()?,
                        self.previous_p.parameter(),
                        self.tolpoint3d,
                    );
                    extrst2.set_value_on_curve(
                        self.previous_p.point_on_c2(),
                        self.previous_p.parameter_on_c2()?,
                        self.previous_p.parameter(),
                        self.tolpoint3d,
                    );
                    arrive = true;
                }
                _ => {}
            }
            if arrive {
                if self.sens > 0.0 {
                    self.line.set_end_points(extrst1.clone(), extrst2.clone());
                    self.decrochfin = decroch;
                } else {
                    self.line.set_start_points(extrst1.clone(), extrst2.clone());
                    self.decrochdeb = decroch;
                }
            }
        }
        Ok(())
    }

    pub fn recadre1_rst(
        &mut self,
        func: &mut dyn BlendRstRstFunction,
        finv: &mut dyn BlendSurfCurvFuncInv,
        solinv: &mut Vector,
        is_vtx: &mut bool,
        vtx: &mut Option<HVertex>,
    ) -> Result<bool> {
        let mut toler = Vector::new(1, 3);
        let mut infb = Vector::new(1, 3);
        let mut supb = Vector::new(1, 3);
        finv.get_tolerance(&mut toler, self.tolpoint3d)?;
        finv.get_bounds(&mut infb, &mut supb)?;
        solinv[1] = self.param;
        solinv[2] = self.sol[2];
        solinv[3] = self.sol[1];
        // The point where contact is not lost is found
        let mut rsnld = FunctionSetRoot::with_tolerance(finv, &toler, 30);
        rsnld.perform_bounded(finv, solinv, &infb, &supb, false);
        raised(finv)?;
        if !rsnld.is_done() {
            return Ok(false);
        }
        *solinv = rsnld.root()?.clone();
        // It is necessary to check if the function value meets the
        // second restriction
        if finv.is_solution(solinv, self.tolpoint3d)? {
            let mut w = solinv[2];
            if w < self.rst2.curve().first_parameter() - toler[2] || w > self.rst2.curve().last_parameter() + toler[2] {
                return Ok(false);
            }
            // it is checked if it is on a Vertex
            self.domain1.init_vertex_iterator(&self.rst1)?;
            *is_vtx = !self.domain1.more_vertex();
            while !*is_vtx {
                *vtx = Some(self.domain1.vertex()?);
                if (BlendTool::parameter(vtx.as_ref().ok_or(NULL)?, &self.rst1)? - solinv[3]).abs()
                    <= BlendTool::tolerance(vtx.as_ref().ok_or(NULL)?, &self.rst1)?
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
            // The section is recalculated by direct solution, otherwise return
            // incoherences between the parameter and the ground caused by yawn.
            let mut infbound = Vector::new(1, 2);
            let mut supbound = Vector::new(1, 2);
            let mut parinit = Vector::new(1, 2);
            let mut tolerance = Vector::new(1, 2);
            func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
            func.get_bounds(&mut infbound, &mut supbound)?;
            let mut rsnld2 = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
            parinit[1] = solinv[3];
            parinit[2] = solinv[2];
            func.set_param(solinv[1])?;
            rsnld2.perform_bounded(func, &parinit, &infbound, &supbound, false);
            raised(func)?;
            if !rsnld2.is_done() {
                return Ok(false);
            }
            parinit = rsnld2.root()?.clone();
            solinv[2] = parinit[2];
            solinv[3] = parinit[1];
            return Ok(true);
        }
        Ok(false)
    }

    pub fn recadre2_rst(
        &mut self,
        func: &mut dyn BlendRstRstFunction,
        finv: &mut dyn BlendSurfCurvFuncInv,
        solinv: &mut Vector,
        is_vtx: &mut bool,
        vtx: &mut Option<HVertex>,
    ) -> Result<bool> {
        let mut toler = Vector::new(1, 3);
        let mut infb = Vector::new(1, 3);
        let mut supb = Vector::new(1, 3);
        finv.get_tolerance(&mut toler, self.tolpoint3d)?;
        finv.get_bounds(&mut infb, &mut supb)?;
        solinv[1] = self.param;
        solinv[2] = self.sol[1];
        solinv[3] = self.sol[2];
        let mut rsnld = FunctionSetRoot::with_tolerance(finv, &toler, 30);
        rsnld.perform_bounded(finv, solinv, &infb, &supb, false);
        raised(finv)?;
        if !rsnld.is_done() {
            return Ok(false);
        }
        *solinv = rsnld.root()?.clone();
        // It is necessary to check the value of the function
        if finv.is_solution(solinv, self.tolpoint3d)? {
            let mut w = solinv[2];
            if w < self.rst1.curve().first_parameter() - toler[2] || w > self.rst1.curve().last_parameter() + toler[2] {
                return Ok(false);
            }
            self.domain2.init_vertex_iterator(&self.rst2)?;
            *is_vtx = !self.domain2.more_vertex();
            while !*is_vtx {
                *vtx = Some(self.domain2.vertex()?);
                if (BlendTool::parameter(vtx.as_ref().ok_or(NULL)?, &self.rst2)? - solinv[3]).abs()
                    <= BlendTool::tolerance(vtx.as_ref().ok_or(NULL)?, &self.rst2)?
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
            // The section is recalculated by direct solution, otherwise return
            // incoherences between the parameter and the ground caused by yawn.
            let mut infbound = Vector::new(1, 2);
            let mut supbound = Vector::new(1, 2);
            let mut parinit = Vector::new(1, 2);
            let mut tolerance = Vector::new(1, 2);
            func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
            func.get_bounds(&mut infbound, &mut supbound)?;
            let mut rsnld2 = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
            parinit[1] = solinv[2];
            parinit[2] = solinv[3];
            func.set_param(solinv[1])?;
            rsnld2.perform_bounded(func, &parinit, &infbound, &supbound, false);
            raised(func)?;
            if !rsnld2.is_done() {
                return Ok(false);
            }
            parinit = rsnld2.root()?.clone();
            solinv[2] = parinit[1];
            solinv[3] = parinit[2];
            return Ok(true);
        }
        Ok(false)
    }

    pub fn recadre1_point(
        &mut self,
        finv_p: &mut dyn BlendCurvPointFuncInv,
        solinv: &mut Vector,
        is_vtx: &mut bool,
        vtx: &mut Option<HVertex>,
    ) -> Result<bool> {
        // One is located on the last or the first point, following the
        // direction of processing.
        let mut firstrst1 = self.rst1.curve().first_parameter();
        let mut lastrst1 = self.rst1.curve().last_parameter();
        let mut upoint = firstrst1;
        if (self.sol[1] - firstrst1) > (lastrst1 - self.sol[1]) {
            upoint = lastrst1;
        }
        let mut p2drst1 = self.rst1.curve().value(upoint)?;
        let mut thepoint = self.surf1.value(p2drst1.x(), p2drst1.y())?;
        finv_p.set_point(thepoint)?;
        let mut toler = Vector::new(1, 2);
        let mut infb = Vector::new(1, 2);
        let mut supb = Vector::new(1, 2);
        finv_p.get_tolerance(&mut toler, self.tolpoint3d)?;
        finv_p.get_bounds(&mut infb, &mut supb)?;
        solinv[1] = self.param;
        solinv[2] = self.sol[2];
        let mut rsnld = FunctionSetRoot::with_tolerance(finv_p, &toler, 30);
        rsnld.perform_bounded(finv_p, solinv, &infb, &supb, false);
        raised(finv_p)?;
        if !rsnld.is_done() {
            return Ok(false);
        }
        *solinv = rsnld.root()?.clone();
        if finv_p.is_solution(solinv, self.tolpoint3d)? {
            let mut p2drst2 = self.rst2.curve().value(solinv[2])?;
            let mut situ = self.domain2.classify(p2drst2, toler[2], false)?;
            if (situ != State::In) && (situ != State::On) {
                return Ok(false);
            }
            self.domain1.init_vertex_iterator(&self.rst1)?;
            *is_vtx = !self.domain1.more_vertex();
            while !*is_vtx {
                *vtx = Some(self.domain1.vertex()?);
                if (BlendTool::parameter(vtx.as_ref().ok_or(NULL)?, &self.rst1)? - upoint).abs()
                    <= BlendTool::tolerance(vtx.as_ref().ok_or(NULL)?, &self.rst1)?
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

    pub fn recadre2_point(
        &mut self,
        finv_p: &mut dyn BlendCurvPointFuncInv,
        solinv: &mut Vector,
        is_vtx: &mut bool,
        vtx: &mut Option<HVertex>,
    ) -> Result<bool> {
        // One is located on the last or the first point, following the
        // direction of processing.
        let mut firstrst2 = self.rst2.curve().first_parameter();
        let mut lastrst2 = self.rst2.curve().last_parameter();
        let mut vpoint = firstrst2;
        if (self.sol[2] - firstrst2) > (lastrst2 - self.sol[2]) {
            vpoint = lastrst2;
        }
        let mut p2drst2 = self.rst2.curve().value(vpoint)?;
        let mut thepoint = self.surf2.value(p2drst2.x(), p2drst2.y())?;
        finv_p.set_point(thepoint)?;
        let mut toler = Vector::new(1, 2);
        let mut infb = Vector::new(1, 2);
        let mut supb = Vector::new(1, 2);
        finv_p.get_tolerance(&mut toler, self.tolpoint3d)?;
        finv_p.get_bounds(&mut infb, &mut supb)?;
        solinv[1] = self.param;
        solinv[2] = self.sol[1];
        let mut rsnld = FunctionSetRoot::with_tolerance(finv_p, &toler, 30);
        rsnld.perform_bounded(finv_p, solinv, &infb, &supb, false);
        raised(finv_p)?;
        if !rsnld.is_done() {
            return Ok(false);
        }
        *solinv = rsnld.root()?.clone();
        if finv_p.is_solution(solinv, self.tolpoint3d)? {
            let mut p2drst1 = self.rst1.curve().value(solinv[2])?;
            let mut situ = self.domain1.classify(p2drst1, toler[2], false)?;
            if (situ != State::In) && (situ != State::On) {
                return Ok(false);
            }
            self.domain2.init_vertex_iterator(&self.rst2)?;
            *is_vtx = !self.domain2.more_vertex();
            while !*is_vtx {
                *vtx = Some(self.domain2.vertex()?);
                if (BlendTool::parameter(vtx.as_ref().ok_or(NULL)?, &self.rst2)? - vpoint).abs()
                    <= BlendTool::tolerance(vtx.as_ref().ok_or(NULL)?, &self.rst2)?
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
            extrem.set_value_on_curve(
                self.previous_p.point_on_c1(),
                self.sol[1],
                self.previous_p.parameter(),
                self.tolpoint3d,
            );
            if !self.previous_p.is_tangency_point() {
                extrem.set_tangent(self.previous_p.tangent_on_c1()?);
            }
            iter = self.domain1.clone();
        } else {
            extrem.set_value_on_curve(
                self.previous_p.point_on_c2(),
                self.sol[2],
                self.previous_p.parameter(),
                self.tolpoint3d,
            );
            if !self.previous_p.is_tangency_point() {
                extrem.set_tangent(self.previous_p.tangent_on_c1()?);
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

    pub fn check_deflection_on_rst1(&mut self, cur_point: BlendPoint) -> Result<BlendStatus> {
        // Controls 3d of Blend_CSWalking.
        // rule by tests in U4 corresponds to 11.478
        let mut cos_ref3d = 0.98;
        let mut cosi: f64;
        let mut cosi2: f64;
        let mut curpointistangent = cur_point.is_tangency_point();
        let mut prevpointistangent = self.previous_p.is_tangency_point();
        let mut psurf = cur_point.point_on_c1();
        let mut tgsurf = Vec3::default();
        if !curpointistangent {
            tgsurf = cur_point.tangent_on_c1()?;
        }
        let mut prev_p = self.previous_p.point_on_c1();
        let mut prev_tg = Vec3::default();
        if !prevpointistangent {
            prev_tg = self.previous_p.tangent_on_c1()?;
        }
        let mut prev_norme = 0.0;
        let mut corde = Vec3::from_points(&prev_p, &psurf);
        let mut norme = corde.square_magnitude();
        if !prevpointistangent {
            prev_norme = prev_tg.square_magnitude();
        }
        let mut toler3d = 0.01 * self.tolpoint3d;
        if norme <= toler3d * toler3d {
            // it can be necessary to force the same point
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

    pub fn check_deflection_on_rst2(&mut self, cur_point: BlendPoint) -> Result<BlendStatus> {
        // 3D Controls of Blend_CSWalking.
        // rule by tests in U4 corresponding to 11.478 d
        let mut cos_ref3d = 0.98;
        let mut cosi: f64;
        let mut cosi2: f64;
        let mut curpointistangent = cur_point.is_tangency_point();
        let mut prevpointistangent = self.previous_p.is_tangency_point();
        let mut psurf = cur_point.point_on_c2();
        let mut tgsurf = Vec3::default();
        if !curpointistangent {
            tgsurf = cur_point.tangent_on_c2()?;
        }
        let mut prev_p = self.previous_p.point_on_c2();
        let mut prev_tg = Vec3::default();
        if !prevpointistangent {
            prev_tg = self.previous_p.tangent_on_c2()?;
        }
        let mut prev_norme = 0.0;
        let mut corde = Vec3::from_points(&prev_p, &psurf);
        let mut norme = corde.square_magnitude();
        if !prevpointistangent {
            prev_norme = prev_tg.square_magnitude();
        }
        let mut toler3d = 0.01 * self.tolpoint3d;
        if norme <= toler3d * toler3d {
            // it can be necessary to force the same point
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
        func: &mut dyn BlendRstRstFunction,
        test_deflection: bool,
        state: BlendStatus,
    ) -> Result<BlendStatus> {
        let mut trarst1 = TypeTrans::Undecided;
        let mut trarst2 = TypeTrans::Undecided;
        if func.is_solution(&self.sol, self.tolpoint3d)? {
            let mut curpointistangent = func.is_tangency_point();
            let mut ptrst1 = func.point_on_rst1();
            let mut ptrst2 = func.point_on_rst2();
            let mut pt2drst1 = func.pnt2d_on_rst1();
            let mut pt2drst2 = func.pnt2d_on_rst2();
            let mut tg2drst1 = Vec2d::default();
            let mut tg2drst2 = Vec2d::default();
            let mut curpoint: BlendPoint;
            if curpointistangent {
                curpoint = BlendPoint::new_rst_rst(
                    ptrst1,
                    ptrst2,
                    self.param,
                    pt2drst1.x(),
                    pt2drst1.y(),
                    pt2drst2.x(),
                    pt2drst2.y(),
                    self.sol[1],
                    self.sol[2],
                );
            } else {
                let mut tgrst1 = func.tangent_on_rst1()?;
                let mut tgrst2 = func.tangent_on_rst2()?;
                tg2drst1 = func.tangent_2d_on_rst1()?;
                tg2drst2 = func.tangent_2d_on_rst2()?;
                curpoint = BlendPoint::new_rst_rst_with_tg(
                    ptrst1,
                    ptrst2,
                    self.param,
                    pt2drst1.x(),
                    pt2drst1.y(),
                    pt2drst2.x(),
                    pt2drst2.y(),
                    self.sol[1],
                    self.sol[2],
                    tgrst1,
                    tgrst2,
                    tg2drst1,
                    tg2drst2,
                );
            }
            let mut state_rst1: BlendStatus;
            let mut state_rst2: BlendStatus;
            if test_deflection {
                state_rst1 = self.check_deflection_on_rst1(curpoint)?;
                state_rst2 = self.check_deflection_on_rst2(curpoint)?;
            } else {
                state_rst2 = BlendStatus::Ok;
                state_rst1 = state_rst2;
            }
            if state_rst1 == BlendStatus::Backward {
                state_rst1 = BlendStatus::StepTooLarge;
                self.rebrou = true;
            }
            if state_rst2 == BlendStatus::Backward {
                state_rst2 = BlendStatus::StepTooLarge;
                self.rebrou = true;
            }
            if state_rst1 == BlendStatus::StepTooLarge || state_rst2 == BlendStatus::StepTooLarge {
                return Ok(BlendStatus::StepTooLarge);
            }
            if !self.comptra && !curpointistangent {
                let r = self.rst1.curve().d1(self.sol[1])?;
                let mut tg2drstref = r.d1;
                let mut testra = tg2drst1.dot(&tg2drstref);
                let mut or = self.domain1.orientation(&self.rst1);
                if testra.abs() > self.tolpoint3d {
                    if testra < 0.0 {
                        trarst1 = conv_or_to_tra(or.reverse());
                    } else if testra > 0.0 {
                        trarst1 = conv_or_to_tra(or);
                    }
                    let r = self.rst2.curve().d1(self.sol[2])?;
                    tg2drstref = r.d1;
                    testra = tg2drst2.dot(&tg2drstref);
                    or = self.domain2.orientation(&self.rst2);
                    if testra.abs() > self.tolpoint3d {
                        if testra < 0.0 {
                            trarst2 = conv_or_to_tra(or.reverse());
                        } else if testra > 0.0 {
                            trarst2 = conv_or_to_tra(or);
                        }
                        self.comptra = true;
                        self.line.set_transitions(trarst1, trarst2);
                    }
                }
            }
            if state_rst1 == BlendStatus::Ok || state_rst2 == BlendStatus::Ok {
                self.previous_p = curpoint;
                return Ok(state);
            }
            if state_rst1 == BlendStatus::StepTooSmall && state_rst2 == BlendStatus::StepTooSmall {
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
        func: &mut dyn BlendRstRstFunction,
        situ_on_c1: &mut State,
        situ_on_c2: &mut State,
        decroch: &mut BlendDecrochStatus,
    ) -> Result<bool> {
        //  bool inside = true;
        let mut tolerance = Vector::new(1, 2);
        func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
        // face pcurve 1.
        let mut v = self.sol[1];
        if v < self.rst1.curve().first_parameter() - tolerance[2]
            || v > self.rst1.curve().last_parameter() + tolerance[2]
        {
            *situ_on_c1 = State::Out;
        } else if v > self.rst1.curve().first_parameter() && v < self.rst1.curve().last_parameter() {
            *situ_on_c1 = State::In;
        } else {
            *situ_on_c1 = State::On;
        }
        // face pcurve 2.
        v = self.sol[2];
        if v < self.rst2.curve().first_parameter() - tolerance[2]
            || v > self.rst2.curve().last_parameter() + tolerance[2]
        {
            *situ_on_c2 = State::Out;
        } else if v > self.rst2.curve().first_parameter() && v < self.rst2.curve().last_parameter() {
            *situ_on_c2 = State::In;
        } else {
            *situ_on_c2 = State::On;
        }
        // lost contact
        let contact = func.decroch(&self.sol)?;
        let (mut tgrst1, mut norst1, mut tgrst2, mut norst2) = (contact.1, contact.2, contact.3, contact.4);
        *decroch = contact.0;
        Ok(*situ_on_c1 == State::In && *situ_on_c2 == State::In && *decroch == BlendDecrochStatus::NoDecroch)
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
