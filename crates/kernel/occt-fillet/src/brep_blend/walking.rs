// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of `BRepBlend_Walking`. The sections of a blend between two surfaces.

use std::f64::consts::{FRAC_PI_2, PI};
use std::sync::Arc;

use occt_blend::blend::{raised, BlendFuncInv, BlendFunction, BlendPoint, BlendStatus};
use occt_blend::chfids::ChFiDSElSpine;
use occt_blend::error::{Error, Result, NULL};
use occt_blend::linear::{std_max, std_min};
use occt_brepadaptor::SurfaceAdaptor;
use occt_extrema::ExtPC;
use occt_extrema2::ext_ps::ExtPS;
use occt_extrema2::gen_ext_ps::{ExtAlgo, ExtFlag};
use occt_gp::{gp, precision, Ax1, Pnt, Pnt2d, Vec2d, Vec3};
use occt_intss::intsurf::transition::{Transition, TypeTrans};
use occt_math::{FunctionSetRoot, Vector};
use occt_topo::top_abs::State;

use super::walk_common::{arc_transition, inters_into, line_direction, plane_normal, NormalBy};
use super::{ext, BlendTool, Extremity, HArc, HDomain, HVertex, Line};

/// `CosRef3D` of `InternalPerform`: the guide may turn by 20 degrees in a step.
const COS_REF3D: f64 = 0.88;

/// Walks along the spine and computes the sections of a blend between two surfaces.
pub struct Walking {
    previous_p: BlendPoint,
    line: Line,
    /// `line` is not null.
    has_line: bool,
    sol: Vector,
    jalons: Vec<BlendPoint>,
    surf1: SurfaceAdaptor,
    surf2: SurfaceAdaptor,
    domain1: HDomain,
    domain2: HDomain,
    recdomain1: HDomain,
    recdomain2: HDomain,
    hguide: Arc<ChFiDSElSpine>,
    to_correct_on_rst1: bool,
    to_correct_on_rst2: bool,
    corrected_param: f64,
    tolpoint3d: f64,
    tolgui: f64,
    pasmax: f64,
    fleche: f64,
    param: f64,
    sens: f64,
    done: bool,
    rebrou: bool,
    iscomplete: bool,
    comptra: bool,
    clason_s1: bool,
    clason_s2: bool,
    check2d: bool,
    check: bool,
    twistflag1: bool,
    twistflag2: bool,
}

impl Walking {
    pub fn new(
        surf1: SurfaceAdaptor,
        surf2: SurfaceAdaptor,
        domain1: HDomain,
        domain2: HDomain,
        h_guide: Arc<ChFiDSElSpine>,
    ) -> Self {
        Self {
            previous_p: BlendPoint::default(),
            line: Line::default(),
            has_line: false,
            sol: Vector::new(1, 4),
            jalons: Vec::new(),
            surf1: surf1.clone(),
            surf2: surf2.clone(),
            domain1: domain1.clone(),
            domain2: domain2.clone(),
            recdomain1: domain1.clone(),
            recdomain2: domain2.clone(),
            hguide: h_guide.clone(),
            to_correct_on_rst1: false,
            to_correct_on_rst2: false,
            corrected_param: 0.0,
            tolpoint3d: 0.0,
            tolgui: 0.0,
            pasmax: 0.0,
            fleche: 0.0,
            param: 0.0,
            sens: 0.0,
            done: false,
            rebrou: false,
            iscomplete: false,
            comptra: false,
            clason_s1: true,
            clason_s2: true,
            check2d: true,
            check: true,
            twistflag1: false,
            twistflag2: false,
        }
    }

    pub fn is_done(&self) -> bool {
        self.done
    }

    /// `Line`: the sections found so far.
    pub fn line(&self) -> Result<&Line> {
        if !self.done {
            return Err(Error::NotDone("BRepBlend_Walking::Line"));
        }
        Ok(&self.line)
    }

    /// The surface turns over on the first contact line.
    pub fn twist_on_s1(&self) -> bool {
        self.twistflag1
    }

    /// The surface turns over on the second contact line.
    pub fn twist_on_s2(&self) -> bool {
        self.twistflag2
    }

    pub fn set_domains_to_recadre(&mut self, domain1: &HDomain, domain2: &HDomain) -> Result<()> {
        self.recdomain1 = domain1.clone();
        self.recdomain2 = domain2.clone();
        Ok(())
    }

    pub fn perform(
        &mut self,
        func: &mut dyn BlendFunction,
        func_inv: &mut dyn BlendFuncInv,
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
        let mut doextremities = true;
        if !self.has_line {
            self.line = Line::new();
            self.has_line = true;
        } else {
            self.line.clear();
            doextremities = false;
        }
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
            let mut situ1: State;
            let mut situ2: State;
            let mut tolerance = Vector::new(1, 4);
            let mut infbound = Vector::new(1, 4);
            let mut supbound = Vector::new(1, 4);
            func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
            func.get_bounds(&mut infbound, &mut supbound)?;
            let mut rsnld = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
            rsnld.perform_bounded(func, par_dep, &infbound, &supbound, false);
            raised(func)?;
            if !rsnld.is_done() {
                return Ok(());
            }
            self.sol = rsnld.root()?.clone();
            if self.clason_s1 {
                situ1 = self.domain1.classify(
                    Pnt2d::new(self.sol[1], self.sol[2]),
                    std_min(tolerance[1], tolerance[2]),
                    false,
                )?;
            } else {
                situ1 = State::In;
            }
            if self.clason_s2 {
                situ2 = self.domain2.classify(
                    Pnt2d::new(self.sol[3], self.sol[4]),
                    std_min(tolerance[3], tolerance[4]),
                    false,
                )?;
            } else {
                situ2 = State::In;
            }
            if situ1 != State::In || situ2 != State::In {
                return Ok(());
            }
        } else {
            self.sol = par_dep.clone();
        }
        let mut state = self.test_arret(func, BlendStatus::Ok, false, true, false)?;
        if state != BlendStatus::Ok {
            return Ok(());
        }
        // Mettre a jour la ligne.
        // Correct first parameter if needed
        if self.to_correct_on_rst1 || self.to_correct_on_rst2 {
            self.previous_p.set_parameter(self.corrected_param);
        }
        self.line.append(self.previous_p);
        if doextremities {
            let mut ptf1 =
                Extremity::on_curve(self.previous_p.point_on_s1(), self.sol[1], self.sol[2], self.tolpoint3d);
            let mut ptf2 =
                Extremity::on_curve(self.previous_p.point_on_s2(), self.sol[3], self.sol[4], self.tolpoint3d);
            if !self.previous_p.is_tangency_point() {
                ptf1.set_tangent(self.previous_p.tangent_on_s1()?);
                ptf2.set_tangent(self.previous_p.tangent_on_s2()?);
            }
            if self.sens > 0.0 {
                self.line.set_start_points(ptf1.clone(), ptf2.clone());
            } else {
                self.line.set_end_points(ptf1.clone(), ptf2.clone());
            }
        }
        self.internal_perform(func, func_inv, pmax)?;
        self.done = true;
        Ok(())
    }

    pub fn perform_first_section(
        &mut self,
        func: &mut dyn BlendFunction,
        pdep: f64,
        par_dep: &mut Vector,
        tol3d: f64,
        tol_guide: f64,
        pos1: &mut State,
        pos2: &mut State,
    ) -> Result<bool> {
        self.iscomplete = false;
        self.comptra = false;
        self.line = Line::new();
        self.has_line = true;
        self.tolpoint3d = tol3d;
        self.tolgui = tol_guide.abs();
        *pos2 = State::Unknown;
        *pos1 = *pos2;
        self.param = pdep;
        func.set_param(self.param)?;
        let mut tolerance = Vector::new(1, 4);
        let mut infbound = Vector::new(1, 4);
        let mut supbound = Vector::new(1, 4);
        func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
        func.get_bounds(&mut infbound, &mut supbound)?;
        let mut rsnld = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
        rsnld.perform_bounded(func, par_dep, &infbound, &supbound, false);
        raised(func)?;
        if !rsnld.is_done() {
            return Ok(false);
        }
        self.sol = rsnld.root()?.clone();
        *par_dep = self.sol.clone();
        *pos1 = self.domain1.classify(
            Pnt2d::new(self.sol[1], self.sol[2]),
            std_min(tolerance[1], tolerance[2]),
            false,
        )?;
        *pos2 = self.domain2.classify(
            Pnt2d::new(self.sol[3], self.sol[4]),
            std_min(tolerance[3], tolerance[4]),
            false,
        )?;
        if *pos1 != State::In || *pos2 != State::In {
            return Ok(false);
        }
        self.test_arret(func, BlendStatus::Ok, false, true, false)?;
        Ok(true)
    }

    pub fn perform_first_section_on_rst(
        &mut self,
        func: &mut dyn BlendFunction,
        func_inv: &mut dyn BlendFuncInv,
        pdep: f64,
        pmax: f64,
        par_dep: &Vector,
        tol3d: f64,
        tol_guide: f64,
        rec_on_s1: bool,
        rec_on_s2: bool,
        psol: &mut f64,
        par_sol: &mut Vector,
    ) -> Result<bool> {
        self.iscomplete = false;
        self.comptra = false;
        self.line = Line::new();
        self.has_line = true;
        self.tolpoint3d = tol3d;
        self.tolgui = tol_guide.abs();
        if pmax - pdep >= 0.0 {
            self.sens = 1.0;
        } else {
            self.sens = -1.0;
        }
        // 2%
        let mut extrapol = (pmax - pdep).abs() / 50.0;
        let mut state: BlendStatus;
        self.param = pdep;
        func.set_param(self.param)?;
        let mut tolerance = Vector::new(1, 4);
        let mut infbound = Vector::new(1, 4);
        let mut supbound = Vector::new(1, 4);
        let mut solrst1 = Vector::new(1, 4);
        let mut solrst2 = Vector::new(1, 4);
        let mut ext1 = Extremity::default();
        let mut ext2 = Extremity::default();
        let mut index1 = 0;
        let mut index2 = 0;
        let mut nbarc: i32;
        let mut isvtx1 = false;
        let mut isvtx2 = false;
        let mut vtx1: Option<HVertex> = None;
        let mut vtx2: Option<HVertex> = None;
        let mut p2d: Pnt2d;
        let mut corrected_u = 0.0;
        let mut corrected_v = 0.0;
        func.get_tolerance(&mut tolerance, self.tolpoint3d)?;
        func.get_bounds(&mut infbound, &mut supbound)?;
        let mut rsnld = FunctionSetRoot::with_tolerance(func, &tolerance, 30);
        rsnld.perform_bounded(func, par_dep, &infbound, &supbound, false);
        raised(func)?;
        if !rsnld.is_done() {
            return Ok(false);
        }
        self.sol = rsnld.root()?.clone();
        let mut w2 = pmax;
        let mut w1 = w2;
        let mut recad1 = rec_on_s1
            && self.recadre(
                func_inv,
                true,
                &self.sol.clone(),
                &mut solrst1,
                &mut index1,
                &mut isvtx1,
                &mut vtx1,
                extrapol,
            )?;
        if recad1 {
            w1 = solrst1[2];
        }
        let mut recad2 = rec_on_s2
            && self.recadre(
                func_inv,
                false,
                &self.sol.clone(),
                &mut solrst2,
                &mut index2,
                &mut isvtx2,
                &mut vtx2,
                extrapol,
            )?;
        if recad2 {
            w2 = solrst2[2];
        }
        if !recad1 && !recad2 {
            return Ok(false);
        }
        let mut corrected_pnt = Pnt::default();
        if recad1 && recad2 {
            if (w1 - w2).abs() <= self.tolgui {
                // sol sur 1 et 2 a la fois
                state = BlendStatus::OnRst12;
                self.param = w1;
                par_sol[1] = solrst2[3];
                par_sol[2] = solrst2[4];
                par_sol[3] = solrst1[3];
                par_sol[4] = solrst1[4];
            } else if self.sens * (w2 - w1) < 0.0 {
                // on garde le plus grand
                // sol sur 1
                state = BlendStatus::OnRst1;
                self.param = w1;
                self.recdomain1.init();
                nbarc = 1;
                while nbarc < index1 {
                    nbarc += 1;
                    self.recdomain1.next();
                }
                p2d = self.recdomain1.value()?.curve().value(solrst1[1])?;
                par_sol[1] = p2d.x();
                par_sol[2] = p2d.y();
                par_sol[3] = solrst1[3];
                par_sol[4] = solrst1[4];
            } else {
                // sol sur 2
                state = BlendStatus::OnRst2;
                self.param = w2;
                self.recdomain2.init();
                nbarc = 1;
                while nbarc < index2 {
                    nbarc += 1;
                    self.recdomain2.next();
                }
                p2d = self.recdomain2.value()?.curve().value(solrst2[1])?;
                par_sol[1] = solrst2[3];
                par_sol[2] = solrst2[4];
                par_sol[3] = p2d.x();
                par_sol[4] = p2d.y();
            }
        } else if recad1 {
            // sol sur 1
            state = BlendStatus::OnRst1;
            self.param = w1;
            self.recdomain1.init();
            nbarc = 1;
            while nbarc < index1 {
                nbarc += 1;
                self.recdomain1.next();
            }
            p2d = self.recdomain1.value()?.curve().value(solrst1[1])?;
            par_sol[1] = p2d.x();
            par_sol[2] = p2d.y();
            par_sol[3] = solrst1[3];
            par_sol[4] = solrst1[4];
            let mut the_pnt_on_rst = self.surf1.value(par_sol[1], par_sol[2])?;
            if let Some((u, v, p, w)) =
                self.correct_extremity_on_one_rst(1, par_sol[3], par_sol[4], self.param, &the_pnt_on_rst)?
            {
                (corrected_u, corrected_v, corrected_pnt, self.corrected_param) = (u, v, p, w);
                self.to_correct_on_rst1 = true;
            }
        } else {
            // if (recad2) {
            // sol sur 2
            state = BlendStatus::OnRst2;
            self.param = w2;
            self.recdomain2.init();
            nbarc = 1;
            while nbarc < index2 {
                nbarc += 1;
                self.recdomain2.next();
            }
            p2d = self.recdomain2.value()?.curve().value(solrst2[1])?;
            par_sol[1] = solrst2[3];
            par_sol[2] = solrst2[4];
            par_sol[3] = p2d.x();
            par_sol[4] = p2d.y();
            let mut the_pnt_on_rst = self.surf2.value(par_sol[3], par_sol[4])?;
            if let Some((u, v, p, w)) =
                self.correct_extremity_on_one_rst(2, par_sol[1], par_sol[2], self.param, &the_pnt_on_rst)?
            {
                (corrected_u, corrected_v, corrected_pnt, self.corrected_param) = (u, v, p, w);
                self.to_correct_on_rst2 = true;
            }
        }
        *psol = self.param;
        self.sol = par_sol.clone();
        func.set_param(self.param)?;
        state = self.test_arret(func, state, false, true, false)?;
        match state {
            BlendStatus::OnRst1 => {
                self.make_extremity(&mut ext1, true, index1, solrst1[1], isvtx1, &vtx1)?;
                if self.to_correct_on_rst1 {
                    ext2.set_value_on_curve(corrected_pnt, corrected_u, corrected_v, self.tolpoint3d);
                } else {
                    ext2.set_value_on_curve(self.previous_p.point_on_s2(), self.sol[3], self.sol[4], self.tolpoint3d);
                }
            }
            BlendStatus::OnRst2 => {
                if self.to_correct_on_rst2 {
                    ext1.set_value_on_curve(corrected_pnt, corrected_u, corrected_v, self.tolpoint3d);
                } else {
                    ext1.set_value_on_curve(self.previous_p.point_on_s1(), self.sol[1], self.sol[2], self.tolpoint3d);
                }
                self.make_extremity(&mut ext2, false, index2, solrst2[1], isvtx2, &vtx2)?;
            }
            BlendStatus::OnRst12 => {
                self.make_extremity(&mut ext1, true, index1, solrst1[1], isvtx1, &vtx1)?;
                self.make_extremity(&mut ext2, false, index2, solrst2[1], isvtx2, &vtx2)?;
            }
            _ => {
                return Err(Error::Failure("BRepBlend_Walking::PerformFirstSection"));
            }
        }
        if self.sens < 0.0 {
            self.line.set_end_points(ext1.clone(), ext2.clone());
        } else {
            self.line.set_start_points(ext1.clone(), ext2.clone());
        }
        Ok(true)
    }

    pub fn continu(&mut self, func: &mut dyn BlendFunction, func_inv: &mut dyn BlendFuncInv, p: f64) -> Result<bool> {
        if !self.done {
            return Err(Error::NotDone("BRepBlend_Walking::Continu"));
        }
        let mut first_bp = *self.line.point(1)?;
        let mut last_bp = *self.line.point((self.line.nb_points() as i32) as usize)?;
        if p < first_bp.parameter() {
            self.sens = -1.0;
            self.previous_p = first_bp;
        } else if p > last_bp.parameter() {
            self.sens = 1.0;
            self.previous_p = last_bp;
        }
        self.param = self.previous_p.parameter();
        (self.sol[1], self.sol[2]) = self.previous_p.parameters_on_s1()?;
        (self.sol[3], self.sol[4]) = self.previous_p.parameters_on_s2()?;
        self.internal_perform(func, func_inv, p)?;
        Ok(true)
    }

    pub fn continu_on(
        &mut self,
        func: &mut dyn BlendFunction,
        func_inv: &mut dyn BlendFuncInv,
        p: f64,
        on_s1: bool,
    ) -> Result<bool> {
        if !self.done {
            return Err(Error::NotDone("BRepBlend_Walking::Continu"));
        }
        let mut ext1 = Extremity::default();
        let mut ext2 = Extremity::default();
        if self.sens < 0.0 {
            ext1 = self.line.start_point_on_first().clone();
            ext2 = self.line.start_point_on_second().clone();
            if (on_s1 && ext1.nb_point_on_rst() == 0) || (!on_s1 && ext2.nb_point_on_rst() == 0) {
                return Ok(false);
            }
            self.previous_p = *self.line.point(1)?;
        } else {
            ext1 = self.line.end_point_on_first().clone();
            ext2 = self.line.end_point_on_second().clone();
            if (on_s1 && ext1.nb_point_on_rst() == 0) || (!on_s1 && ext2.nb_point_on_rst() == 0) {
                return Ok(false);
            }
            self.previous_p = *self.line.point((self.line.nb_points() as i32) as usize)?;
        }
        let mut length = self.line.nb_points() as i32;
        self.param = self.previous_p.parameter();
        (self.sol[1], self.sol[2]) = self.previous_p.parameters_on_s1()?;
        (self.sol[3], self.sol[4]) = self.previous_p.parameters_on_s2()?;
        if on_s1 {
            self.clason_s1 = false;
        } else {
            self.clason_s2 = false;
        }
        self.internal_perform(func, func_inv, p)?;
        self.clason_s1 = true;
        self.clason_s2 = true;
        let mut newlength = self.line.nb_points() as i32;
        if self.sens < 0.0 {
            if (on_s1 && self.line.start_point_on_second().nb_point_on_rst() == 0)
                || (!on_s1 && self.line.start_point_on_first().nb_point_on_rst() == 0)
            {
                self.line.remove(1 as usize, (newlength - length) as usize)?;
                self.line.set_start_points(ext1.clone(), ext2.clone());
                return Ok(false);
            }
        } else {
            if (on_s1 && self.line.end_point_on_second().nb_point_on_rst() == 0)
                || (!on_s1 && self.line.end_point_on_first().nb_point_on_rst() == 0)
            {
                self.line.remove(length as usize, newlength as usize)?;
                self.line.set_end_points(ext1.clone(), ext2.clone());
                return Ok(false);
            }
        }
        Ok(true)
    }

    pub fn complete(
        &mut self,
        func: &mut dyn BlendFunction,
        func_inv: &mut dyn BlendFuncInv,
        pmin: f64,
    ) -> Result<bool> {
        if !self.done {
            return Err(Error::NotDone("BRepBlend_Walking::Complete"));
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
        (self.sol[1], self.sol[2]) = self.previous_p.parameters_on_s1()?;
        (self.sol[3], self.sol[4]) = self.previous_p.parameters_on_s2()?;
        self.internal_perform(func, func_inv, pmin)?;
        self.iscomplete = true;
        Ok(true)
    }

    pub fn classification_on_s1(&mut self, c: bool) {
        self.clason_s1 = c;
    }

    pub fn classification_on_s2(&mut self, c: bool) {
        self.clason_s2 = c;
    }

    pub fn check2d(&mut self, c: bool) {
        self.check2d = c;
    }

    pub fn check(&mut self, c: bool) {
        self.check = c;
    }

    pub fn test_arret(
        &mut self,
        function: &mut dyn BlendFunction,
        state: BlendStatus,
        test_defl: bool,
        test_solu: bool,
        test_length_step: bool,
    ) -> Result<BlendStatus> {
        let mut loctwist1 = false;
        let mut loctwist2 = false;
        let mut tolsolu = self.tolpoint3d;
        if !test_solu {
            // Ca doit toujours etre bon
            tolsolu *= 1000.0;
        }
        if function.is_solution(&self.sol, tolsolu)? {
            let mut curpointistangent = function.is_tangency_point();
            let mut pt1 = function.point_on_s1();
            let mut pt2 = function.point_on_s2();
            let mut v1 = Vec3::default();
            let mut v2 = Vec3::default();
            let mut curpoint: BlendPoint;
            if curpointistangent {
                curpoint = BlendPoint::new_ss(pt1, pt2, self.param, self.sol[1], self.sol[2], self.sol[3], self.sol[4]);
            } else {
                v1 = function.tangent_on_s1()?;
                v2 = function.tangent_on_s2()?;
                let mut v12d = function.tangent_2d_on_s1()?;
                let mut v22d = function.tangent_2d_on_s2()?;
                curpoint = BlendPoint::new_ss_with_tg(
                    pt1,
                    pt2,
                    self.param,
                    self.sol[1],
                    self.sol[2],
                    self.sol[3],
                    self.sol[4],
                    v1,
                    v2,
                    v12d,
                    v22d,
                );
                if function.twist_on_s1()? {
                    loctwist1 = true;
                }
                if function.twist_on_s2()? {
                    loctwist2 = true;
                }
            }
            let mut state1: BlendStatus;
            let mut state2: BlendStatus;
            if test_defl && self.check {
                // Verification du critere de fleche sur chaque surface
                // et sur la ligne guide
                state1 = self.check_deflection(true, curpoint)?;
                state2 = self.check_deflection(false, curpoint)?;
            } else {
                state1 = BlendStatus::Ok;
                state2 = BlendStatus::Ok;
                if test_length_step {
                    // On verifie juste que le pas n'est pas trop grand
                    // (Cas des prolongements foireux)
                    let mut inf = Vector::new(1, 4);
                    let mut sup = Vector::new(1, 4);
                    function.get_bounds(&mut inf, &mut sup)?;
                    sup -= &inf;
                    // Pas max : 5% du domaine
                    sup *= 0.05;
                    let (mut curparamu, mut curparamv) = curpoint.parameters_on_s1()?;
                    let (mut prevparamu, mut prevparamv) = self.previous_p.parameters_on_s1()?;
                    if (curparamu - prevparamu).abs() > sup[1] {
                        state1 = BlendStatus::StepTooLarge;
                    }
                    if (curparamv - prevparamv).abs() > sup[2] {
                        state1 = BlendStatus::StepTooLarge;
                    }
                    (curparamu, curparamv) = curpoint.parameters_on_s2()?;
                    (prevparamu, prevparamv) = self.previous_p.parameters_on_s2()?;
                    if (curparamu - prevparamu).abs() > sup[3] {
                        state2 = BlendStatus::StepTooLarge;
                    }
                    if (curparamv - prevparamv).abs() > sup[4] {
                        state2 = BlendStatus::StepTooLarge;
                    }
                }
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
            // Ici seulement on peut statuer sur le twist
            // Car les rejet ont ete effectue (BUC60322)
            if loctwist1 {
                self.twistflag1 = true;
            }
            if loctwist2 {
                self.twistflag2 = true;
            }
            if !self.comptra && !curpointistangent {
                let (mut tgp1, mut tgp2, mut nor1, mut nor2) =
                    function.tangent(self.sol[1], self.sol[2], self.sol[3], self.sol[4])?;
                nor1.normalize()?;
                nor2.normalize()?;
                let mut testra = tgp1.dot(&nor1.crossed(&v1));
                if testra.abs() > precision::confusion() {
                    let mut tras1 = TypeTrans::In;
                    if (testra > 0.0 && !loctwist1) || (testra < 0.0 && loctwist1) {
                        tras1 = TypeTrans::Out;
                    }
                    testra = tgp2.dot(&nor2.crossed(&v2));
                    if testra.abs() > precision::confusion() {
                        let mut tras2 = TypeTrans::Out;
                        if (testra > 0.0 && !loctwist2) || (testra < 0.0 && loctwist2) {
                            tras2 = TypeTrans::In;
                        }
                        self.comptra = true;
                        self.line.set_transitions(tras1, tras2);
                    }
                }
            }
            if state1 == BlendStatus::Ok || state2 == BlendStatus::Ok {
                self.previous_p = curpoint;
                return Ok(state);
            }
            if state1 == BlendStatus::StepTooSmall && state2 == BlendStatus::StepTooSmall {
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
        } else {
            return Ok(BlendStatus::StepTooLarge);
        }
    }

    pub fn check_deflection(&mut self, on_first: bool, cur_point: BlendPoint) -> Result<BlendStatus> {
        // regle par tests dans U4 correspond a 11.478 d
        let mut cos_ref3d = 0.98;
        // correspond a 25 d
        let mut cos_ref2d = 0.88;
        let mut cosi: f64;
        let mut cosi2: f64;
        let mut prev_norme = 0.0;
        let mut tolu: f64;
        let mut tolv: f64;
        let mut psurf: Pnt;
        let mut tgsurf = Vec3::default();
        let mut curpointistangent = cur_point.is_tangency_point();
        let mut prev_p: Pnt;
        let mut prev_tg = Vec3::default();
        let mut prevpointistangent = self.previous_p.is_tangency_point();
        if on_first {
            psurf = cur_point.point_on_s1();
            if !curpointistangent {
                tgsurf = cur_point.tangent_on_s1()?;
            }
            prev_p = self.previous_p.point_on_s1();
            if !prevpointistangent {
                prev_tg = self.previous_p.tangent_on_s1()?;
            }
            tolu = self.surf1.u_resolution(self.tolpoint3d)?;
            tolv = self.surf1.v_resolution(self.tolpoint3d)?;
        } else {
            psurf = cur_point.point_on_s2();
            if !curpointistangent {
                tgsurf = cur_point.tangent_on_s2()?;
            }
            prev_p = self.previous_p.point_on_s2();
            if !prevpointistangent {
                prev_tg = self.previous_p.tangent_on_s2()?;
            }
            tolu = self.surf2.u_resolution(self.tolpoint3d)?;
            tolv = self.surf2.v_resolution(self.tolpoint3d)?;
        }
        let mut corde = Vec3::from_points(&prev_p, &psurf);
        let mut norme = corde.square_magnitude();
        //  if(!curpointistangent) curNorme = Tgsurf.SquareMagnitude();
        if !prevpointistangent {
            prev_norme = prev_tg.square_magnitude();
        }
        let mut toler3d = 0.01 * self.tolpoint3d;
        if norme <= toler3d * toler3d {
            // il faudra peut etre  forcer meme point
            return Ok(BlendStatus::SamePoints);
        }
        if !prevpointistangent {
            if prev_norme <= toler3d * toler3d {
                return Ok(BlendStatus::SamePoints);
            }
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
        if !curpointistangent {
            // Voir s il faut faire le controle sur le signe de prevtg*Tgsurf
            cosi = (corde * self.sens).dot(&tgsurf);
            cosi2 = cosi * cosi / tgsurf.square_magnitude() / norme;
            if cosi2 < cos_ref3d || cosi < 0.0 {
                return Ok(BlendStatus::StepTooLarge);
            }
        }
        if self.check2d {
            let mut tgonsurf = Vec2d::default();
            let mut curparamu: f64;
            let mut curparamv: f64;
            let mut previousd2d = Vec2d::default();
            let mut prevparamu: f64;
            let mut prevparamv: f64;
            if on_first {
                (curparamu, curparamv) = cur_point.parameters_on_s1()?;
                if !curpointistangent {
                    tgonsurf = cur_point.tangent_2d_on_s1()?;
                }
                (prevparamu, prevparamv) = self.previous_p.parameters_on_s1()?;
                if !prevpointistangent {
                    previousd2d = self.previous_p.tangent_2d_on_s1()?;
                }
            } else {
                (curparamu, curparamv) = cur_point.parameters_on_s2()?;
                if !curpointistangent {
                    tgonsurf = cur_point.tangent_2d_on_s2()?;
                }
                (prevparamu, prevparamv) = self.previous_p.parameters_on_s2()?;
                if !prevpointistangent {
                    previousd2d = self.previous_p.tangent_2d_on_s2()?;
                }
            }
            let mut du = curparamu - prevparamu;
            let mut dv = curparamv - prevparamv;
            let mut duv = du * du + dv * dv;
            if du.abs() < tolu && dv.abs() < tolv {
                // il faudra peut etre  forcer meme point
                // point confondu 2d
                return Ok(BlendStatus::SamePoints);
            }
            if !prevpointistangent {
                if previousd2d.x().abs() < tolu && previousd2d.y().abs() < tolv {
                    // il faudra peut etre  forcer meme point
                    // point confondu 2d
                    return Ok(BlendStatus::SamePoints);
                }
                cosi = self.sens * (du * previousd2d.x() + dv * previousd2d.y());
                if cosi < 0.0 {
                    return Ok(BlendStatus::Backward);
                }
            }
            if !curpointistangent {
                // Voir s il faut faire le controle sur le signe de Cosi
                cosi = self.sens * (du * tgonsurf.x() + dv * tgonsurf.y()) / tgonsurf.magnitude();
                cosi2 = cosi * cosi / duv;
                if cosi2 < cos_ref2d || cosi < 0.0 {
                    return Ok(BlendStatus::StepTooLarge);
                }
            }
        }
        if !curpointistangent && !prevpointistangent {
            // Estimation de la fleche courante
            let mut fleche_courante =
                (prev_tg.normalized()?.xyz() - tgsurf.normalized()?.xyz()).square_modulus() * norme / 64.0;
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

    pub fn arc_to_recadre(
        &mut self,
        on_first: bool,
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
        let mut iter: HDomain;
        if on_first {
            if byinter {
                (uprev, vprev) = self.previous_p.parameters_on_s1()?;
            }
            (*pt2d).set_coord(the_sol[1], the_sol[2]);
            iter = self.recdomain1.clone();
        } else {
            if byinter {
                (uprev, vprev) = self.previous_p.parameters_on_s2()?;
            }
            (*pt2d).set_coord(the_sol[3], the_sol[4]);
            iter = self.recdomain2.clone();
        }
        (*lastpt2d).set_coord(uprev, vprev);
        iter.init();
        while iter.more() {
            nbarc += 1;
            ok = false;
            if on_first {
                if byinter {
                    okinter = inters_into(*pt2d, *lastpt2d, &iter.value()?, &mut prm, &mut dist)?;
                    ok = okinter;
                }
                if !ok {
                    (prm, dist) = BlendTool::project(*pt2d, &iter.value()?)?;
                    ok = true;
                }
            } else {
                if byinter {
                    okinter = inters_into(*pt2d, *lastpt2d, &iter.value()?, &mut prm, &mut dist)?;
                    ok = okinter;
                }
                if !ok {
                    (prm, dist) = BlendTool::project(*pt2d, &iter.value()?)?;
                    ok = true;
                }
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
            iter.next();
        }
        Ok(index_sol)
    }

    pub fn recadre(
        &mut self,
        func_inv: &mut dyn BlendFuncInv,
        on_first: bool,
        the_sol: &Vector,
        solrst: &mut Vector,
        indexsol: &mut i32,
        is_vtx: &mut bool,
        vtx: &mut Option<HVertex>,
        extrap: f64,
    ) -> Result<bool> {
        let mut jalons_trouve = false;
        let mut recadre = true;
        let mut byinter = (self.line.nb_points() as i32) != 0;
        let mut le_jalon = 0;
        let mut dist: f64;
        let mut toler = Vector::new(1, 4);
        let mut infb = Vector::new(1, 4);
        let mut supb = Vector::new(1, 4);
        let mut valsol = Vector::new(1, 4);
        let mut thecur: HArc;
        let mut iter: HDomain;
        if on_first {
            iter = self.recdomain1.clone();
        } else {
            iter = self.recdomain2.clone();
        }
        let mut pmin = 0.0;
        let mut pt2d = Pnt2d::default();
        let mut lastpt2d = Pnt2d::default();
        *indexsol = self.arc_to_recadre(on_first, the_sol, 0, &mut lastpt2d, &mut pt2d, &mut pmin)?;
        *is_vtx = false;
        if *indexsol == 0 {
            return Ok(false);
        }
        iter.init();
        let mut nbarc = 1;
        while nbarc < *indexsol {
            nbarc += 1;
            iter.next();
        }
        let mut thearc = iter.value()?;
        if on_first {
            thecur = thearc.clone();
        } else {
            thecur = thearc.clone();
        }
        // Le probleme a resoudre
        func_inv.set_curve(on_first, thecur.curve())?;
        func_inv.get_bounds(&mut infb, &mut supb)?;
        infb[2] -= extrap;
        supb[2] += extrap;
        // Il vaut mieux garder un peu de marge
        func_inv.get_tolerance(&mut toler, 0.1 * self.tolpoint3d)?;
        let mut rsnld = FunctionSetRoot::with_tolerance(func_inv, &toler, 35);
        // Mais on fait les tests correctements
        toler *= 10.0;
        // Calcul d'un point d'init
        let (mut ufirst, mut ulast) = BlendTool::bounds(&thecur);
        // Pour aider a trouver les coins singuliers on recadre eventuelement le paramtere
        if (pmin - ufirst).abs() < (ulast - ufirst).abs() / 1000.0 {
            pmin = ufirst;
        }
        if (pmin - ulast).abs() < (ulast - ufirst).abs() / 1000.0 {
            pmin = ulast;
        }
        if byinter {
            let mut last_param = self.previous_p.parameter();
            // Verifie que le recadrage n'est pas un jalons
            if (self.jalons.len() as i32) != 0 {
                let mut t1: f64;
                let mut t2: f64;
                let mut cherche = true;
                if last_param < self.param {
                    t1 = last_param;
                    t2 = self.param;
                } else {
                    t1 = self.param;
                    t2 = last_param;
                }
                let mut ii = 1;
                while ii <= (self.jalons.len() as i32) && cherche {
                    let mut t = (self.jalons[(ii - 1) as usize]).parameter();
                    if ((t1 < t) && (t2 > t)) || (t == self.param) {
                        jalons_trouve = true;
                        le_jalon = ii;
                        // Ne marche que si l'on sort simultanement
                        cherche = false;
                    } else {
                        // On s'arrete si t>=t2;
                        cherche = t < t2;
                    }
                    ii += 1;
                }
            }
            if !jalons_trouve {
                // Initialisation par Interpolation
                let mut u: f64;
                let mut v: f64;
                //,  POnC;
                let mut pnt = thecur.curve().value(pmin)?;
                let mut pnt1 = Pnt2d::default();
                let mut pnt2 = Pnt2d::default();
                if on_first {
                    (u, v) = self.previous_p.parameters_on_s2()?;
                    pnt1.set_coord(u, v);
                    pnt2.set_coord(the_sol[3], the_sol[4]);
                } else {
                    (u, v) = self.previous_p.parameters_on_s1()?;
                    pnt1.set_coord(u, v);
                    pnt2.set_coord(the_sol[1], the_sol[2]);
                }
                let mut lambda = pnt.distance(&lastpt2d);
                if lambda > 1.0e-12 {
                    lambda /= pnt.distance(&lastpt2d) + pnt.distance(&pt2d);
                } else {
                    lambda = 0.0;
                }
                solrst[1] = pmin;
                solrst[2] = (1.0 - lambda) * last_param + lambda * self.param;
                solrst[3] = (1.0 - lambda) * pnt1.x() + lambda * pnt2.x();
                solrst[4] = (1.0 - lambda) * pnt1.y() + lambda * pnt2.y();
            }
        } else {
            // sinon on initialise par le dernier point calcule
            solrst[1] = pmin;
            solrst[2] = self.param;
            if on_first {
                solrst[3] = the_sol[3];
                solrst[4] = the_sol[4];
            } else {
                solrst[3] = the_sol[1];
                solrst[4] = the_sol[2];
            }
        }
        if jalons_trouve {
            // On recupere le jalon
            let mut periodic: bool;
            let mut uperiod = 0.0;
            let mut vperiod = 0.0;
            let mut mon_jalon = self.jalons[(le_jalon - 1) as usize];
            solrst[2] = mon_jalon.parameter();
            if on_first {
                (solrst[3], solrst[4]) = mon_jalon.parameters_on_s2()?;
                periodic = self.surf2.is_u_periodic()? || self.surf2.is_v_periodic()?;
            } else {
                (solrst[3], solrst[4]) = mon_jalon.parameters_on_s1()?;
                periodic = self.surf1.is_u_periodic()? || self.surf1.is_v_periodic()?;
            }
            // Recadrage eventuelle pour le cas periodique
            if periodic {
                let mut surf: SurfaceAdaptor;
                if on_first {
                    surf = self.surf2.clone();
                } else {
                    surf = self.surf1.clone();
                }
                lastpt2d = thecur.curve().value(pmin)?;
                if surf.is_u_periodic()? {
                    uperiod = surf.u_period()?;
                    if solrst[3] - lastpt2d.x() > uperiod * 0.6 {
                        solrst[3] -= uperiod;
                    }
                    if solrst[3] - lastpt2d.x() < -uperiod * 0.6 {
                        solrst[3] += uperiod;
                    }
                }
                if surf.is_v_periodic()? {
                    vperiod = surf.v_period()?;
                    if solrst[4] - lastpt2d.y() > vperiod * 0.6 {
                        solrst[4] -= vperiod;
                    }
                    if solrst[4] - lastpt2d.y() < -vperiod * 0.6 {
                        solrst[4] += vperiod;
                    }
                }
            }
            // Pour le parametre sur arc il faut projeter...
            pt2d.set_coord(solrst[3], solrst[4]);
            let mut pnt = thecur.curve().value(ufirst)?;
            dist = pt2d.distance(&pnt);
            solrst[1] = ufirst;
            pnt = thecur.curve().value(ulast)?;
            let mut distaux = pt2d.distance(&pnt);
            if distaux < dist {
                solrst[1] = ulast;
                dist = distaux;
            }
            if dist > precision::p_confusion() {
                let mut prm = pmin;
                let mut ok: bool;
                if on_first {
                    (prm, distaux) = BlendTool::project(pt2d, &thearc)?;
                    ok = true;
                } else {
                    (prm, distaux) = BlendTool::project(pt2d, &thearc)?;
                    ok = true;
                }
                if ok && (pt2d.distance(&thecur.curve().value(prm)?) < dist) {
                    solrst[1] = prm;
                } else {
                    solrst[1] = pmin;
                }
            }
            // On verifie le jalon
            jalons_trouve = func_inv.is_solution(solrst, self.tolpoint3d)?;
        }
        if !jalons_trouve {
            // Resolution...
            rsnld.perform_bounded(func_inv, solrst, &infb, &supb, false);
            raised(func_inv)?;
            if !rsnld.is_done() {
                recadre = false;
            } else {
                *solrst = rsnld.root()?.clone();
                recadre = func_inv.is_solution(solrst, self.tolpoint3d)?;
            }
        }
        // En cas d'echecs, on regarde si un autre arc
        // peut faire l'affaire (cas des sorties a proximite d'un vertex)
        dist = (ulast - ufirst) / 100.0;
        if (!recadre) && (((pmin - ulast).abs() < dist) || ((pmin - ufirst).abs() < dist)) {
            *indexsol = self.arc_to_recadre(on_first, the_sol, *indexsol, &mut lastpt2d, &mut pt2d, &mut pmin)?;
            if *indexsol == 0 {
                return Ok(false);
            }
            iter.init();
            nbarc = 1;
            while nbarc < *indexsol {
                nbarc += 1;
                iter.next();
            }
            thearc = iter.value()?;
            if on_first {
                thecur = thearc.clone();
            } else {
                thecur = thearc.clone();
            }
            solrst[1] = pmin;
            // Le probleme a resoudre
            func_inv.set_curve(on_first, thecur.curve())?;
            func_inv.get_bounds(&mut infb, &mut supb)?;
            // Il vaut mieux garder un peu de marge
            func_inv.get_tolerance(&mut toler, 0.1 * self.tolpoint3d)?;
            let mut a_rsnld = FunctionSetRoot::with_tolerance(func_inv, &toler, 35);
            // Mais on fait les tests correctements
            toler *= 10.0;
            // Resolution...
            a_rsnld.perform_bounded(func_inv, solrst, &infb, &supb, false);
            raised(func_inv)?;
            if !a_rsnld.is_done() {
                recadre = false;
            } else {
                *solrst = a_rsnld.root()?.clone();
                recadre = func_inv.is_solution(solrst, self.tolpoint3d)?;
            }
        }
        if recadre {
            // Classification topologique
            if on_first {
                thecur = thearc.clone();
            } else {
                thecur = thearc.clone();
            }
            (ufirst, ulast) = BlendTool::bounds(&thecur);
            iter.init_vertex_iterator(&thearc)?;
            *is_vtx = !iter.more_vertex();
            while !*is_vtx {
                *vtx = Some(iter.vertex()?);
                // Un majorant de la tolerance
                let mut vtol = 0.4 * (ulast - ufirst).abs();
                if vtol > std_max(BlendTool::tolerance(vtx.as_ref().ok_or(NULL)?, &thearc)?, toler[1]) {
                    vtol = std_max(BlendTool::tolerance(vtx.as_ref().ok_or(NULL)?, &thearc)?, toler[1]);
                }
                if (BlendTool::parameter(vtx.as_ref().ok_or(NULL)?, &thearc)? - solrst[1]).abs() <= vtol {
                    // On est dans la boule du vertex ou
                    *is_vtx = true;
                } else {
                    // le vertex est dans la "boule" du recadrage
                    iter.next_vertex();
                    *is_vtx = !iter.more_vertex();
                }
            }
            if !iter.more_vertex() {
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
        index: i32,
        param: f64,
        is_vtx: bool,
        vtx: &Option<HVertex>,
    ) -> Result<()> {
        let mut tline = Transition::default();
        let mut tarc = Transition::default();
        let mut iter: HDomain;
        if on_first {
            extrem.set_value(
                self.previous_p.point_on_s1(),
                self.sol[1],
                self.sol[2],
                self.previous_p.parameter(),
                self.tolpoint3d,
            );
            if !self.previous_p.is_tangency_point() {
                extrem.set_tangent(self.previous_p.tangent_on_s1()?);
            }
            iter = self.recdomain1.clone();
        } else {
            extrem.set_value(
                self.previous_p.point_on_s2(),
                self.sol[3],
                self.sol[4],
                self.previous_p.parameter(),
                self.tolpoint3d,
            );
            if !self.previous_p.is_tangency_point() {
                extrem.set_tangent(self.previous_p.tangent_on_s2()?);
            }
            iter = self.recdomain2.clone();
        }
        iter.init();
        let mut nbarc = 1;
        while nbarc < index {
            nbarc += 1;
            iter.next();
        }
        self.transition(on_first, &iter.value()?, param, &mut tline, &mut tarc)?;
        extrem.add_arc(iter.value()?, param, tline, tarc);
        if is_vtx {
            extrem.set_vertex(vtx.clone().ok_or(NULL)?);
        }
        Ok(())
    }

    pub fn make_singular_extremity(
        &mut self,
        extrem: &mut Extremity,
        on_first: bool,
        vtx: &Option<HVertex>,
    ) -> Result<()> {
        let mut tline = Transition::default();
        let mut tarc = Transition::default();
        let mut iter: HDomain;
        if on_first {
            iter = self.recdomain1.clone();
            if !self.previous_p.is_tangency_point() {
                extrem.set_tangent(self.previous_p.tangent_on_s1()?);
            }
        } else {
            if !self.previous_p.is_tangency_point() {
                extrem.set_tangent(self.previous_p.tangent_on_s2()?);
            }
            iter = self.recdomain2.clone();
        }
        iter.init();
        extrem.set_vertex(vtx.clone().ok_or(NULL)?);
        while iter.more() {
            let mut arc = iter.value()?;
            iter.init_vertex_iterator(&arc)?;
            while iter.more_vertex() {
                if iter.identical(vtx.as_ref().ok_or(NULL)?, &iter.vertex()?)? {
                    let mut prm = BlendTool::parameter(vtx.as_ref().ok_or(NULL)?, &arc)?;
                    self.transition(on_first, &arc, prm, &mut tline, &mut tarc)?;
                    extrem.add_arc(arc.clone(), prm, tline, tarc);
                }
                iter.next_vertex();
            }
            iter.next();
        }
        Ok(())
    }

    pub fn internal_perform(
        &mut self,
        func: &mut dyn BlendFunction,
        func_inv: &mut dyn BlendFuncInv,
        bound: f64,
    ) -> Result<()> {
        let mut cosi = 0.0;
        let mut cosi2 = 0.0;
        let mut stepw = self.pasmax;
        let mut nbp = self.line.nb_points() as i32;
        if nbp >= 2 {
            // On reprend le dernier step s'il n est pas trop petit.
            if self.sens < 0.0 {
                stepw = self.line.point(2)?.parameter() - self.line.point(1)?.parameter();
            } else {
                stepw = self.line.point(nbp as usize)?.parameter() - self.line.point((nbp - 1) as usize)?.parameter();
            }
            stepw = std_max(stepw, 100.0 * self.tolgui);
        }
        let mut parprec = self.param;
        let r = self.hguide.d1(parprec)?;
        let mut tg_on_guide = r.d1;
        let mut prev_tg_on_guide = tg_on_guide;
        if self.sens * (parprec - bound) >= -self.tolgui {
            return Ok(());
        }
        let mut state = BlendStatus::OnRst12;
        let mut situ1 = State::In;
        let mut situ2 = State::In;
        let mut index1 = 0;
        let mut index2 = 0;
        let mut isvtx1 = false;
        let mut isvtx2 = false;
        let mut tolerance = Vector::new(1, 4);
        let mut infbound = Vector::new(1, 4);
        let mut supbound = Vector::new(1, 4);
        let mut solrst1 = Vector::new(1, 4);
        let mut solrst2 = Vector::new(1, 4);
        let mut vtx1: Option<HVertex> = None;
        let mut vtx2: Option<HVertex> = None;
        let mut ext1 = Extremity::default();
        let mut ext2 = Extremity::default();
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
        evalpinit(
            &mut parinit,
            self.previous_p,
            parprec,
            self.param,
            &infbound,
            &supbound,
            self.clason_s1,
            self.clason_s2,
        )?;
        while !arrive {
            let r = self.hguide.d1(self.param)?;
            tg_on_guide = r.d1;
            // Check deflection on guide
            cosi = prev_tg_on_guide.dot(&tg_on_guide);
            if cosi < gp::resolution() {
                // angle>=pi/2 or null magnitude
                cosi2 = 0.0;
            } else {
                cosi2 = cosi * cosi / prev_tg_on_guide.square_magnitude() / tg_on_guide.square_magnitude();
            }
            // angle 3d too great
            if cosi2 < COS_REF3D {
                state = BlendStatus::StepTooLarge;
                stepw = stepw / 2.0;
                // on ne risque pas de depasser Bound.
                self.param = parprec + self.sens * stepw;
                if stepw.abs() < self.tolgui {
                    ext1.set_value(
                        self.previous_p.point_on_s1(),
                        self.sol[1],
                        self.sol[2],
                        self.previous_p.parameter(),
                        self.tolpoint3d,
                    );
                    ext2.set_value(
                        self.previous_p.point_on_s2(),
                        self.sol[3],
                        self.sol[4],
                        self.previous_p.parameter(),
                        self.tolpoint3d,
                    );
                    if !self.previous_p.is_tangency_point() {
                        ext1.set_tangent(self.previous_p.tangent_on_s1()?);
                        ext2.set_tangent(self.previous_p.tangent_on_s2()?);
                    }
                    arrive = true;
                }
                continue;
            }
            prev_tg_on_guide = tg_on_guide;
            //
            let mut bonpoint = true;
            func.set_param(self.param)?;
            rsnld.perform_bounded(func, &parinit, &infbound, &supbound, false);
            raised(func)?;
            if !rsnld.is_done() {
                state = BlendStatus::StepTooLarge;
                bonpoint = false;
            } else {
                self.sol = rsnld.root()?.clone();
                if self.clason_s1 {
                    situ1 = self.domain1.classify(
                        Pnt2d::new(self.sol[1], self.sol[2]),
                        std_min(tolerance[1], tolerance[2]),
                        false,
                    )?;
                } else {
                    situ1 = State::In;
                }
                if self.clason_s2 {
                    situ2 = self.domain2.classify(
                        Pnt2d::new(self.sol[3], self.sol[4]),
                        std_min(tolerance[3], tolerance[4]),
                        false,
                    )?;
                } else {
                    situ2 = State::In;
                }
            }
            if bonpoint && (self.line.nb_points() as i32) == 1 && (situ1 != State::In || situ2 != State::In) {
                state = BlendStatus::StepTooLarge;
                bonpoint = false;
            }
            if bonpoint {
                let mut w2 = bound;
                let mut w1 = w2;
                let mut recad1 = false;
                let mut recad2 = false;
                let mut echecrecad = false;
                let mut control = false;
                if situ1 == State::Out || situ1 == State::On {
                    // pb inverse sur surf1
                    // Si le recadrage s'effectue dans le sens de la progression a une tolerance pres,
                    // on a pris la mauvaise solution.
                    recad1 = self.recadre(
                        func_inv,
                        true,
                        &self.sol.clone(),
                        &mut solrst1,
                        &mut index1,
                        &mut isvtx1,
                        &mut vtx1,
                        0.0,
                    )?;
                    if recad1 {
                        let mut wtemp = solrst1[2];
                        if (self.param - wtemp) / self.sens >= -10.0 * self.tolgui {
                            w1 = solrst1[2];
                            control = true;
                        } else {
                            echecrecad = true;
                            recad1 = false;
                            state = BlendStatus::StepTooLarge;
                            bonpoint = false;
                            stepw = stepw / 2.0;
                        }
                    } else {
                        echecrecad = true;
                    }
                }
                if situ2 == State::Out || situ2 == State::On {
                    // pb inverse sur surf2
                    // Si le recadrage s'effectue dans le sens de la progression a une tolerance pres,
                    // on a pris la mauvaise solution.
                    recad2 = self.recadre(
                        func_inv,
                        false,
                        &self.sol.clone(),
                        &mut solrst2,
                        &mut index2,
                        &mut isvtx2,
                        &mut vtx2,
                        0.0,
                    )?;
                    if recad2 {
                        let mut wtemp = solrst2[2];
                        if (self.param - wtemp) / self.sens >= -10.0 * self.tolgui {
                            w2 = solrst2[2];
                            control = true;
                        } else {
                            echecrecad = true;
                            recad2 = false;
                            state = BlendStatus::StepTooLarge;
                            bonpoint = false;
                            stepw = stepw / 2.0;
                        }
                    } else {
                        echecrecad = true;
                    }
                }
                // Que faut il controler
                if recad1 && recad2 {
                    if (w1 - w2).abs() <= 10.0 * self.tolgui {
                        // pas besoin de controler les recadrage
                        // Le control pouvant se planter (cf model blend10)
                        // La tolerance est choisie grossse afin, de permetre au
                        // cheminement suivant, de poser quelques sections ...
                        control = false;
                    } else if self.sens * (w1 - w2) < 0.0 {
                        // sol sur 1 ?
                        recad2 = false;
                    } else {
                        // sol sur 2 ?
                        recad1 = false;
                    }
                }
                // Controle effectif des recadrage
                if control {
                    let mut situ: State;
                    if recad1 && self.clason_s2 {
                        situ = self.recdomain2.classify(
                            Pnt2d::new(solrst1[3], solrst1[4]),
                            std_min(tolerance[3], tolerance[4]),
                            true,
                        )?;
                        if situ == State::Out {
                            recad1 = false;
                            echecrecad = true;
                        }
                    } else if recad2 && self.clason_s1 {
                        situ = self.recdomain1.classify(
                            Pnt2d::new(solrst2[3], solrst2[4]),
                            std_min(tolerance[1], tolerance[1]),
                            true,
                        )?;
                        if situ == State::Out {
                            recad2 = false;
                            echecrecad = true;
                        }
                    }
                }
                if recad1 || recad2 {
                    echecrecad = false;
                }
                if !echecrecad {
                    let mut nbarc: i32;
                    let mut p2d: Pnt2d;
                    if recad1 && recad2 {
                        // sol sur 1 et 2 a la fois
                        //  On passe par les arcs , pour ne pas avoir de probleme
                        //  avec les surfaces periodiques.
                        state = BlendStatus::OnRst12;
                        self.param = (w1 + w2) / 2.0;
                        p2d = self.recdomain1.value()?.curve().value(solrst1[1])?;
                        self.sol[1] = p2d.x();
                        self.sol[2] = p2d.y();
                        let mut pnt1 = self.surf1.value(self.sol[1], self.sol[2])?;
                        p2d = self.recdomain2.value()?.curve().value(solrst2[1])?;
                        self.sol[3] = p2d.x();
                        self.sol[4] = p2d.y();
                        let mut pnt2 = self.surf2.value(self.sol[3], self.sol[4])?;
                        let mut tol_prod = 1.0e-5;
                        let mut saved_params = [0.0; 2];
                        let mut same_dirs = [false, false];
                        let mut the_el_spine = self.hguide.clone();
                        saved_params[0] = the_el_spine.get_saved_first_parameter();
                        saved_params[1] = the_el_spine.get_saved_last_parameter();
                        for ind in 0..2 {
                            if !precision::is_infinite(saved_params[ind as usize]) {
                                // Check the original first and last parameters of guide curve
                                // for equality to found parameter <param>:
                                // check equality of tangent to guide curve and
                                // normal to plane built on 3 points:
                                // point on guide curve and points on restrictions of adjacent
                                // surfaces.
                                let r = self.hguide.d1(saved_params[ind as usize])?;
                                let mut pnt0 = r.p;
                                let mut dir0 = r.d1;
                                let mut length = dir0.magnitude();
                                if length <= gp::resolution() {
                                    continue;
                                }
                                dir0.divide(length);
                                let Some(dir_plane) = plane_normal(&pnt0, &pnt1, &pnt2)? else {
                                    continue;
                                };
                                let mut the_prod = dir0.crossed(&Vec3::from_dir(&dir_plane));
                                let mut prod_mod = the_prod.magnitude();
                                if prod_mod <= tol_prod {
                                    same_dirs[ind as usize] = true;
                                }
                            }
                        }
                        let mut the_param = precision::infinite();
                        // Choose the closest parameter
                        if same_dirs[0] && same_dirs[1] {
                            the_param = if (self.param - saved_params[0]).abs() < (self.param - saved_params[1]).abs() {
                                saved_params[0]
                            } else {
                                saved_params[1]
                            };
                        } else if same_dirs[0] {
                            the_param = saved_params[0];
                        } else if same_dirs[1] {
                            the_param = saved_params[1];
                        }
                        if let Some((new_u, new_v, _, new_param)) =
                            self.correct_extremity_on_one_rst(1, self.sol[3], self.sol[4], self.param, &pnt1)?
                        {
                            if (self.param - new_param).abs() < (self.param - the_param).abs() {
                                the_param = new_param;
                            }
                        }
                        if !precision::is_infinite(the_param) {
                            self.param = the_param;
                        }
                    } else if recad1 {
                        // sol sur 1
                        state = BlendStatus::OnRst1;
                        self.param = w1;
                        self.recdomain1.init();
                        nbarc = 1;
                        while nbarc < index1 {
                            nbarc += 1;
                            self.recdomain1.next();
                        }
                        p2d = self.recdomain1.value()?.curve().value(solrst1[1])?;
                        self.sol[1] = p2d.x();
                        self.sol[2] = p2d.y();
                        self.sol[3] = solrst1[3];
                        self.sol[4] = solrst1[4];
                        let mut the_pnt_on_rst = self.surf1.value(self.sol[1], self.sol[2])?;
                        if let Some((new_u, new_v, _, new_param)) =
                            self.correct_extremity_on_one_rst(1, self.sol[3], self.sol[4], self.param, &the_pnt_on_rst)?
                        {
                            self.param = new_param;
                            self.sol[3] = new_u;
                            self.sol[4] = new_v;
                        }
                    } else if recad2 {
                        // sol sur 2
                        state = BlendStatus::OnRst2;
                        self.param = w2;
                        self.recdomain2.init();
                        nbarc = 1;
                        while nbarc < index2 {
                            nbarc += 1;
                            self.recdomain2.next();
                        }
                        p2d = self.recdomain2.value()?.curve().value(solrst2[1])?;
                        self.sol[1] = solrst2[3];
                        self.sol[2] = solrst2[4];
                        self.sol[3] = p2d.x();
                        self.sol[4] = p2d.y();
                        let mut the_pnt_on_rst = self.surf2.value(self.sol[3], self.sol[4])?;
                        if let Some((new_u, new_v, _, new_param)) =
                            self.correct_extremity_on_one_rst(2, self.sol[1], self.sol[2], self.param, &the_pnt_on_rst)?
                        {
                            self.param = new_param;
                            self.sol[1] = new_u;
                            self.sol[2] = new_v;
                        }
                    } else {
                        state = BlendStatus::Ok;
                    }
                    let mut testdefl = true;
                    if recad1 || recad2 {
                        func.set_param(self.param)?;
                        // Il vaut mieux un pas non orthodoxe que pas de recadrage!! PMN
                        state =
                            self.test_arret(func, state, testdefl && (stepw.abs() > 3.0 * self.tolgui), false, true)?;
                    } else {
                        state = self.test_arret(func, state, testdefl, true, false)?;
                    }
                } else {
                    // Ou bien le pas max est mal regle. On divise.
                    //	if(line->NbPoints() == 1) State = Blend_StepTooLarge;
                    if stepw > 2.0 * self.tolgui {
                        state = BlendStatus::StepTooLarge;
                    } else {
                        // Sinon echec recadrage. On sort avec PointsConfondus
                        state = BlendStatus::SamePoints;
                    }
                }
            }
            match state {
                BlendStatus::Ok => {
                    // Mettre a jour la ligne.
                    if self.sens > 0.0 {
                        self.line.append(self.previous_p);
                    } else {
                        self.line.prepend(self.previous_p);
                    }
                    parprec = self.param;
                    if self.param == bound {
                        arrive = true;
                        ext1.set_value(
                            self.previous_p.point_on_s1(),
                            self.sol[1],
                            self.sol[2],
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        ext2.set_value(
                            self.previous_p.point_on_s2(),
                            self.sol[3],
                            self.sol[4],
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        if !self.previous_p.is_tangency_point() {
                            ext1.set_tangent(self.previous_p.tangent_on_s1()?);
                            ext2.set_tangent(self.previous_p.tangent_on_s2()?);
                        }
                    } else {
                        // Indiquer que fin sur Bound.
                        self.param = self.param + self.sens * stepw;
                        if self.sens * (self.param - bound) > -self.tolgui {
                            self.param = bound;
                        }
                    }
                    evalpinit(
                        &mut parinit,
                        self.previous_p,
                        parprec,
                        self.param,
                        &infbound,
                        &supbound,
                        self.clason_s1,
                        self.clason_s2,
                    )?;
                }
                BlendStatus::StepTooLarge => {
                    stepw = stepw / 2.0;
                    if stepw.abs() < self.tolgui {
                        ext1.set_value(
                            self.previous_p.point_on_s1(),
                            self.sol[1],
                            self.sol[2],
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        ext2.set_value(
                            self.previous_p.point_on_s2(),
                            self.sol[3],
                            self.sol[4],
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        if !self.previous_p.is_tangency_point() {
                            ext1.set_tangent(self.previous_p.tangent_on_s1()?);
                            ext2.set_tangent(self.previous_p.tangent_on_s2()?);
                        }
                        arrive = true;
                        if (self.line.nb_points() as i32) >= 2 {}
                    } else {
                        // Indiquer qu on s arrete en cours de cheminement
                        //	  else {
                        //	    line->Clear();
                        //	  }
                        // on ne risque pas de depasser Bound.
                        self.param = parprec + self.sens * stepw;
                        evalpinit(
                            &mut parinit,
                            self.previous_p,
                            parprec,
                            self.param,
                            &infbound,
                            &supbound,
                            self.clason_s1,
                            self.clason_s2,
                        )?;
                    }
                }
                BlendStatus::StepTooSmall => {
                    // Mettre a jour la ligne.
                    if self.sens > 0.0 {
                        self.line.append(self.previous_p);
                    } else {
                        self.line.prepend(self.previous_p);
                    }
                    parprec = self.param;
                    stepw = std_min(1.5 * stepw, self.pasmax);
                    if self.param == bound {
                        arrive = true;
                        ext1.set_value(
                            self.previous_p.point_on_s1(),
                            self.sol[1],
                            self.sol[2],
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        ext2.set_value(
                            self.previous_p.point_on_s2(),
                            self.sol[3],
                            self.sol[4],
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                        if !self.previous_p.is_tangency_point() {
                            ext1.set_tangent(self.previous_p.tangent_on_s1()?);
                            ext2.set_tangent(self.previous_p.tangent_on_s2()?);
                        }
                    } else {
                        // Indiquer que fin sur Bound.
                        self.param = self.param + self.sens * stepw;
                        if self.sens * (self.param - bound) > -self.tolgui {
                            self.param = bound;
                        }
                    }
                    evalpinit(
                        &mut parinit,
                        self.previous_p,
                        parprec,
                        self.param,
                        &infbound,
                        &supbound,
                        self.clason_s1,
                        self.clason_s2,
                    )?;
                }
                BlendStatus::OnRst1 => {
                    if self.sens > 0.0 {
                        self.line.append(self.previous_p);
                    } else {
                        self.line.prepend(self.previous_p);
                    }
                    self.make_extremity(&mut ext1, true, index1, solrst1[1], isvtx1, &vtx1)?;
                    // On blinde le cas singulier ou un des recadrage a planter
                    if self
                        .previous_p
                        .point_on_s1()
                        .is_equal(&self.previous_p.point_on_s2(), 2.0 * self.tolpoint3d)
                    {
                        ext2.set_value_on_curve(
                            self.previous_p.point_on_s1(),
                            self.sol[3],
                            self.sol[4],
                            self.tolpoint3d,
                        );
                        if isvtx1 {
                            self.make_singular_extremity(&mut ext2, false, &vtx1)?;
                        }
                    } else {
                        ext2.set_value(
                            self.previous_p.point_on_s2(),
                            self.sol[3],
                            self.sol[4],
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                    }
                    arrive = true;
                }
                BlendStatus::OnRst2 => {
                    if self.sens > 0.0 {
                        self.line.append(self.previous_p);
                    } else {
                        self.line.prepend(self.previous_p);
                    }
                    // On blinde le cas singulier ou un des recadrage a plante
                    if self
                        .previous_p
                        .point_on_s1()
                        .is_equal(&self.previous_p.point_on_s2(), 2.0 * self.tolpoint3d)
                    {
                        ext1.set_value_on_curve(
                            self.previous_p.point_on_s2(),
                            self.sol[1],
                            self.sol[2],
                            self.tolpoint3d,
                        );
                        if isvtx2 {
                            self.make_singular_extremity(&mut ext1, true, &vtx2)?;
                        }
                    } else {
                        ext1.set_value(
                            self.previous_p.point_on_s1(),
                            self.sol[1],
                            self.sol[2],
                            self.previous_p.parameter(),
                            self.tolpoint3d,
                        );
                    }
                    self.make_extremity(&mut ext2, false, index2, solrst2[1], isvtx2, &vtx2)?;
                    arrive = true;
                }
                BlendStatus::OnRst12 => {
                    if self.sens > 0.0 {
                        self.line.append(self.previous_p);
                    } else {
                        self.line.prepend(self.previous_p);
                    }
                    if (isvtx1 != isvtx2)
                        && (self
                            .previous_p
                            .point_on_s1()
                            .is_equal(&self.previous_p.point_on_s2(), 2.0 * self.tolpoint3d))
                    {
                        // On blinde le cas singulier ou un seul recadrage
                        // est reconnu comme vertex.
                        if isvtx1 {
                            isvtx2 = true;
                            vtx2 = vtx1.clone();
                        } else {
                            isvtx1 = true;
                            vtx1 = vtx2.clone();
                        }
                    }
                    self.make_extremity(&mut ext1, true, index1, solrst1[1], isvtx1, &vtx1)?;
                    self.make_extremity(&mut ext2, false, index2, solrst2[1], isvtx2, &vtx2)?;
                    arrive = true;
                }
                BlendStatus::SamePoints => {
                    // On arrete
                    ext1.set_value(
                        self.previous_p.point_on_s1(),
                        self.sol[1],
                        self.sol[2],
                        self.previous_p.parameter(),
                        self.tolpoint3d,
                    );
                    ext2.set_value(
                        self.previous_p.point_on_s2(),
                        self.sol[3],
                        self.sol[4],
                        self.previous_p.parameter(),
                        self.tolpoint3d,
                    );
                    if !self.previous_p.is_tangency_point() {
                        ext1.set_tangent(self.previous_p.tangent_on_s1()?);
                        ext2.set_tangent(self.previous_p.tangent_on_s2()?);
                    }
                    arrive = true;
                }
                _ => {}
            }
            if arrive {
                if self.sens > 0.0 {
                    self.line.set_end_points(ext1.clone(), ext2.clone());
                } else {
                    self.line.set_start_points(ext1.clone(), ext2.clone());
                }
            }
        }
        Ok(())
    }

    /// `AddSingularPoint`: a section that is known, for instance at a singular vertex. The list is sorted by parameter.
    pub fn add_singular_point(&mut self, p: BlendPoint) {
        if self.jalons.is_empty() {
            self.jalons.push(p);
            return;
        }
        let tp = p.parameter();
        let mut ti = self.jalons[0].parameter();
        let (mut ii, mut jj) = (1, 1);
        while ii <= self.jalons.len() && tp > ti {
            jj = ii;
            ti = self.jalons[jj - 1].parameter();
            ii += 1;
        }
        self.jalons.insert(if tp > ti { jj } else { jj - 1 }, p);
    }

    fn transition(
        &self,
        on_first: bool,
        a: &HArc,
        param: f64,
        t_line: &mut Transition,
        t_arc: &mut Transition,
    ) -> Result<()> {
        let Some(tgline) = line_direction(&self.previous_p, &self.line, self.sens, on_first)? else {
            return Ok(());
        };
        let surf = if on_first { &self.surf1 } else { &self.surf2 };
        arc_transition(surf, a, param, tgline, NormalBy::CSLib, t_line, t_arc)
    }

    /// `CorrectExtremityOnOneRst`: the end of the blend line lies at the vertex between two edges of the spine. The
    /// section is moved into the plane that is normal to the spine there: `(NewU, NewV, NewPoint, NewParam)`, or `None`
    /// when the section is not at such a vertex.
    fn correct_extremity_on_one_rst(
        &self,
        index_of_rst: i32,
        the_u: f64,
        the_v: f64,
        the_param: f64,
        the_pnt_on_rst: &Pnt,
    ) -> Result<Option<(f64, f64, Pnt, f64)>> {
        const TOL_ANG: f64 = 0.001;

        let guide = &*self.hguide;
        if guide.nb_vertices() == 0 {
            return Ok(None);
        }
        let (domain_of_rst, surf_of_rst, another_surf) = if index_of_rst == 1 {
            (&self.recdomain1, &self.surf1, &self.surf2)
        } else {
            (&self.recdomain2, &self.surf2, &self.surf1)
        };

        // The parameter of the guide next to an end of the restriction.
        let arc = domain_of_rst.value()?;
        let ends = [arc.curve().first_parameter(), arc.curve().last_parameter()];
        let mut global_min_sq_dist = precision::infinite();
        let mut param_on_guide = 0.0;
        let mut point_on_guide = Pnt::default();
        for end in ends {
            let p2d_on_end = arc.curve().value(end)?;
            let pnt_on_end = surf_of_rst.value(p2d_on_end.x(), p2d_on_end.y())?;
            let projoncurv = ExtPC::new(&pnt_on_end, guide, 1.0e-10).map_err(ext)?;
            if !projoncurv.is_done() {
                continue;
            }
            let mut min_sq_dist = precision::infinite();
            let mut imin = 0;
            for ind in 1..=projoncurv.nb_ext().map_err(ext)? {
                let sq_dist = projoncurv.square_distance(ind).map_err(ext)?;
                if sq_dist < min_sq_dist {
                    min_sq_dist = sq_dist;
                    imin = ind;
                }
            }
            if min_sq_dist < global_min_sq_dist {
                global_min_sq_dist = min_sq_dist;
                let nearest = projoncurv.point(imin).map_err(ext)?;
                param_on_guide = nearest.parameter();
                point_on_guide = nearest.value();
            }
        }
        let mut new_param = param_on_guide;
        if guide.is_periodic() {
            let period = guide.period()?;
            let sign = if new_param < the_param { 1.0 } else { -1.0 };
            while (new_param - the_param).abs() > period / 2.0 {
                new_param += sign * period;
            }
        }

        // The vertex of the guide next to that point.
        global_min_sq_dist = precision::infinite();
        let mut the_ax1 = Ax1::default();
        for ind in 1..=guide.nb_vertices() {
            let ax1 = guide.vertex_with_tangent(ind);
            let sq_dist = point_on_guide.square_distance(ax1.location());
            if sq_dist < global_min_sq_dist {
                global_min_sq_dist = sq_dist;
                the_ax1 = *ax1;
            }
        }
        let pnt0 = *the_ax1.location();
        let dir0 = *the_ax1.direction();

        // The old section has to lie in a plane that is nearly normal to the guide at the vertex.
        let old_p_on_guide = guide.value(the_param)?;
        let pnt_on_surf2 = another_surf.value(the_u, the_v)?;
        let Some(old_dir) = plane_normal(the_pnt_on_rst, &old_p_on_guide, &pnt_on_surf2)? else {
            return Ok(None);
        };
        let mut angle = old_dir.angle(&dir0);
        if angle > FRAC_PI_2 {
            angle = PI - angle;
        }
        if angle > TOL_ANG {
            return Ok(None);
        }

        // The point is projected on the plane, which has to hold the point on the restriction too.
        let a_vec = Vec3::from_points(&pnt0, &pnt_on_surf2);
        let a_translation = Vec3::from_xyz(dir0.xyz() * a_vec.xyz().dot(dir0.xyz()));
        let pnt_on_plane = pnt_on_surf2.translated(&-a_translation);
        let Some(dir_of_new_plane) = plane_normal(the_pnt_on_rst, &pnt0, &pnt_on_plane)? else {
            return Ok(None);
        };
        angle = dir0.angle(&dir_of_new_plane);
        if angle > FRAC_PI_2 {
            angle = PI - angle;
        }
        if angle > TOL_ANG {
            return Ok(None);
        }

        // And from the plane on the other surface.
        let projonsurf = ExtPS::new(
            &pnt_on_plane,
            another_surf,
            precision::p_confusion(),
            precision::p_confusion(),
            ExtFlag::Min,
            ExtAlgo::Grad,
        )
        .map_err(ext)?;
        if !projonsurf.is_done() {
            return Ok(None);
        }
        let mut min_sq_dist = precision::infinite();
        let mut imin = 0;
        for ind in 1..=projonsurf.nb_ext().map_err(ext)? {
            let sq_dist = projonsurf.square_distance(ind).map_err(ext)?;
            if sq_dist < min_sq_dist {
                min_sq_dist = sq_dist;
                imin = ind;
            }
        }
        if imin == 0 {
            return Ok(None);
        }
        let new_p_on_surf2 = projonsurf.point(imin).map_err(ext)?;
        let (mut new_u, mut new_v) = new_p_on_surf2.parameter();
        let uperiod = if another_surf.is_u_periodic()? {
            another_surf.u_period()?
        } else {
            0.0
        };
        let vperiod = if another_surf.is_v_periodic()? {
            another_surf.v_period()?
        } else {
            0.0
        };
        recadre_if_periodic(&mut new_u, the_u, uperiod);
        recadre_if_periodic(&mut new_v, the_v, vperiod);
        Ok(Some((new_u, new_v, new_p_on_surf2.value(), new_param)))
    }
}

/// `RecadreIfPeriodic` for one parameter: moves it by whole periods next to the old one. A period of 0 means none.
fn recadre_if_periodic(new: &mut f64, old: f64, period: f64) {
    if period > 0.0 {
        let sign = if *new < old { 1.0 } else { -1.0 };
        while (*new - old).abs() > period / 2.0 {
            *new += sign * period;
        }
    }
}

fn evalpinit(
    parinit: &mut Vector,
    previous_p: BlendPoint,
    parprec: f64,
    param: f64,
    infbound: &Vector,
    supbound: &Vector,
    classon_s1: bool,
    classon_s2: bool,
) -> Result<()> {
    if previous_p.is_tangency_point() {
        (parinit[1], parinit[2]) = previous_p.parameters_on_s1()?;
        (parinit[3], parinit[4]) = previous_p.parameters_on_s2()?;
    } else {
        let mut inside = true;
        let (mut u1, mut v1) = previous_p.parameters_on_s1()?;
        let (mut u2, mut v2) = previous_p.parameters_on_s2()?;
        let (mut du1, mut dv1) = previous_p.tangent_2d_on_s1()?.coord();
        let (mut du2, mut dv2) = previous_p.tangent_2d_on_s2()?.coord();
        let mut step = param - parprec;
        u1 += step * du1;
        v1 += step * dv1;
        if classon_s1 {
            if (u1 < infbound[1]) || (u1 > supbound[1]) {
                inside = false;
            }
            if (v1 < infbound[2]) || (v1 > supbound[2]) {
                inside = false;
            }
        }
        u2 += step * du2;
        v2 += step * dv2;
        if classon_s2 {
            if (u2 < infbound[3]) || (u2 > supbound[3]) {
                inside = false;
            }
            if (v2 < infbound[4]) || (v2 > supbound[4]) {
                inside = false;
            }
        }
        if inside {
            parinit[1] = u1;
            parinit[2] = v1;
            parinit[3] = u2;
            parinit[4] = v2;
        } else {
            // on ne joue pas au plus malin
            (parinit[1], parinit[2]) = previous_p.parameters_on_s1()?;
            (parinit[3], parinit[4]) = previous_p.parameters_on_s2()?;
        }
    }
    Ok(())
}
