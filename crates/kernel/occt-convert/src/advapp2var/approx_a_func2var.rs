// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! AdvApp2Var_ApproxAFunc2Var.cxx: the approximation as a whole. The result is one B-spline surface per subspace of
//! dimension 3; as in OCCT only one such subspace works.

use super::context::Context;
use super::framework::{Framework, Iso, IsoType, Node};
use super::network::{Criterion, CriterionRepartition, CriterionType, Network, Patch};
use super::EvaluatorFunc2Var;
use crate::adv_approx::Cutting;
use crate::{Error, Result};
use crate::grid_polynomial::GridPolynomialToPoles;
use occt_geom::{BSplineSurface, Shape};

/// The iso lines on which the function is evaluated (GeomAbs_IsoType; NoneIso counts as `IsoV`).
pub type FavorIso = IsoType;

/// Num1DSS, Num2DSS, Num3DSS and the tolerances of the subspaces: inside, and on the borders v0, v1, u0, u1.
#[derive(Clone, Copy, Debug)]
pub struct Tolerances<'a> {
    pub nb_sub_spaces: [usize; 3],
    pub inside: [&'a [f64]; 3],
    pub on_front: [&'a [[f64; 4]]; 3],
}

/// AdvApp2Var_ApproxAFunc2Var.
#[derive(Clone, Debug)]
pub struct ApproxAFunc2Var {
    nb_sub_spaces: [usize; 3],
    tolerances_3d: Vec<f64>,
    tol_on_front_3d: Vec<[f64; 4]>,
    first: [f64; 2],
    last: [f64; 2],
    max_deg: [usize; 2],
    max_patches: usize,
    conditions: Context,
    result: Network,
    constraints: Framework,
    done: bool,
    has_result: bool,
    surfaces: Vec<BSplineSurface>,
    degree: [usize; 2],
    max_error: Vec<f64>,
    average_error: Vec<f64>,
    u_front_error: Vec<f64>,
    v_front_error: Vec<f64>,
    criterion_error: f64,
}

/// The orders of C0, C1, C2.
fn order(continuity: Shape, message: &'static str) -> Result<usize> {
    match continuity {
        Shape::C0 => Ok(0),
        Shape::C1 => Ok(1),
        Shape::C2 => Ok(2),
        _ => Err(Error::Construction(message)),
    }
}

/// Which cuts are allowed (NumDec): 0 none, 1 or 3 in u, 2 or 4 in v, 5 in both. `single` are the values for a cut that
/// is only possible in one direction although both have room.
fn allowed_cuts(nb_u: usize, nb_v: usize, max_patches: usize, u_more: bool, v_more: bool, single: [i32; 2]) -> i32 {
    let nb_patch = nb_u * nb_v;
    let mut num_dec = 0;
    if nb_patch + nb_v <= max_patches && nb_patch + nb_u > max_patches && u_more {
        num_dec = 1;
    }
    if nb_patch + nb_v > max_patches && nb_patch + nb_u <= max_patches && v_more {
        num_dec = 2;
    }
    if nb_patch + nb_v <= max_patches && nb_patch + nb_u <= max_patches {
        if u_more {
            num_dec = 3;
        }
        if nb_v > nb_u && v_more {
            num_dec = 4;
        }
    }
    if (nb_u + 1) * (nb_v + 1) <= max_patches {
        num_dec = match (u_more, v_more) {
            (false, false) => 0,
            (true, false) => single[0],
            (false, true) => single[1],
            (true, true) => 5,
        };
    }
    num_dec
}

impl ApproxAFunc2Var {
    /// AdvApp2Var_ApproxAFunc2Var(..), with or without a criterion. `first` and `last` are the bounds in u and v,
    /// `cont` the continuities between the patches, `max_deg` the largest degrees.
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        tolerances: &Tolerances,
        first: [f64; 2],
        last: [f64; 2],
        favor_iso: FavorIso,
        cont: [Shape; 2],
        precis_code: i32,
        max_deg: [usize; 2],
        max_patch: usize,
        func: &dyn EvaluatorFunc2Var,
        crit: Option<&dyn Criterion>,
        u_choice: &dyn Cutting,
        v_choice: &dyn Cutting,
    ) -> Result<ApproxAFunc2Var> {
        // Init
        let iu = order(cont[0], "AdvApp2Var_ApproxAFunc2Var : UContinuity Error")?;
        let iv = order(cont[1], "AdvApp2Var_ApproxAFunc2Var : VContinuity Error")?;
        let limits = [(max_deg[0] + 1).max(2 * iu + 2), (max_deg[1] + 1).max(2 * iv + 2)];
        let favor = if favor_iso == IsoType::IsoU { 1 } else { 2 };
        let conditions = Context::new(favor, [iu, iv], limits, precis_code.clamp(0, 3), tolerances.nb_sub_spaces, tolerances.inside, tolerances.on_front)?;
        let nb_3d = tolerances.nb_sub_spaces[2];
        let mut approx = ApproxAFunc2Var {
            nb_sub_spaces: tolerances.nb_sub_spaces,
            tolerances_3d: tolerances.inside[2][..nb_3d].to_vec(),
            tol_on_front_3d: tolerances.on_front[2][..nb_3d].to_vec(),
            first,
            last,
            max_deg,
            max_patches: max_patch,
            conditions,
            result: Network::default(),
            constraints: Framework::default(),
            done: false,
            has_result: false,
            surfaces: vec![],
            degree: [0, 0],
            max_error: vec![],
            average_error: vec![],
            u_front_error: vec![],
            v_front_error: vec![],
            criterion_error: 0.0,
        };
        approx.init_grid(1)?;
        // Perform
        match crit {
            None => approx.compute_patches(u_choice, v_choice, func)?,
            Some(crit) => approx.compute_patches_with(u_choice, v_choice, func, crit)?,
        }
        approx.has_result = true;
        approx.done = true;
        approx.compute_3d_errors();
        if crit.is_some() {
            approx.compute_crit_error();
        }
        approx.convert_bs()?;
        Ok(approx)
    }

    /// InitGrid(NbInt): a grid of NbInt x NbInt patches.
    fn init_grid(&mut self, nb_int: usize) -> Result<()> {
        let (iu, iv) = (self.conditions.u_order(), self.conditions.v_order());
        let ([u0, v0], [u1, v1]) = (self.first, self.last);
        let mut result = Network::new(vec![Patch::new([u0, u1], [v0, v1], iu, iv)], vec![u0, u1], vec![v0, v1]);
        let bag = [[u0, v0], [u1, v0], [u0, v1], [u1, v1]].map(|uv| Node::new(uv, iu, iv)).to_vec();
        let iso = |kind, cte, pos| Iso::new(kind, cte, [u0, u1], [v0, v1], pos, iu, iv);
        let mut constraints = Framework::new(
            bag,
            vec![vec![iso(IsoType::IsoV, v0, 1), iso(IsoType::IsoV, v1, 2)]],
            vec![vec![iso(IsoType::IsoU, u0, 3), iso(IsoType::IsoU, u1, 4)]],
        );
        let delta_u = (u1 - u0) / nb_int as f64;
        let delta_v = (v1 - v0) / nb_int as f64;
        for iint in 1..nb_int {
            let (cut_u, cut_v) = (u0 + iint as f64 * delta_u, v0 + iint as f64 * delta_v);
            result.update_in_u(cut_u)?;
            constraints.update_in_u(cut_u)?;
            result.update_in_v(cut_v)?;
            constraints.update_in_v(cut_v)?;
        }
        self.result = result;
        self.constraints = constraints;
        Ok(())
    }

    fn cut_in_u(&mut self, cut: f64) -> Result<()> {
        self.result.update_in_u(cut)?;
        self.constraints.update_in_u(cut)
    }
    fn cut_in_v(&mut self, cut: f64) -> Result<()> {
        self.result.update_in_v(cut)?;
        self.constraints.update_in_v(cut)
    }

    /// Discretises the patch `index` and returns the allowed cuts and the parameters where they would lie.
    fn prepare_patch(&mut self, index: usize, u_choice: &dyn Cutting, v_choice: &dyn Cutting, func: &dyn EvaluatorFunc2Var, single: [i32; 2]) -> Result<(i32, f64, f64)> {
        let patch = self.result.change_patch(index);
        patch.discretise(&self.conditions, &self.constraints, func)?;
        if !patch.is_discretised() {
            return Err(Error::Construction("AdvApp2Var_ApproxAFunc2Var : Surface Discretisation Error"));
        }
        let ([u0, u1], [v0, v1]) = (patch.u_range(), patch.v_range());
        let (u_more, u_dec) = u_choice.value(u0, u1);
        let (v_more, v_dec) = v_choice.value(v0, v1);
        let num_dec = allowed_cuts(self.result.nb_patch_in_u(), self.result.nb_patch_in_v(), self.max_patches, u_more, v_more, single);
        Ok((num_dec, u_dec, v_dec))
    }

    /// Cuts the grid through the patch `index`, or keeps the patch as it is when `sense` is 0.
    fn cut_or_keep(&mut self, index: usize, sense: i32, u_dec: f64, v_dec: f64) -> Result<()> {
        let failed = Error::Construction("AdvApp2Var_ApproxAFunc2Var : Surface Approximation Error");
        match sense {
            0 => {
                let patch = self.result.change_patch(index);
                if !patch.has_result() {
                    return Err(failed);
                }
                patch.overwrite_approx();
                Ok(())
            }
            1 => self.cut_in_u(u_dec),
            2 => self.cut_in_v(v_dec),
            3 => {
                self.cut_in_u(u_dec)?;
                self.cut_in_v(v_dec)
            }
            _ => Err(failed),
        }
    }

    /// ComputePatches without a criterion.
    fn compute_patches(&mut self, u_choice: &dyn Cutting, v_choice: &dyn Cutting, func: &dyn EvaluatorFunc2Var) -> Result<()> {
        // The constraints may cut the grid in front of the patch; the index stays, as in OCCT.
        while let Some(first_na) = self.result.first_not_approx() {
            occt_parallel::tick();
            self.compute_constraints(u_choice, v_choice, func, true)?;
            let (num_dec, u_dec, v_dec) = self.prepare_patch(first_na, u_choice, v_choice, func, [3, 4])?;
            let patch = self.result.change_patch(first_na);
            patch.make_approx(&self.conditions, &self.constraints, num_dec)?;
            if !patch.is_approximated() {
                let sense = patch.cut_sense();
                self.cut_or_keep(first_na, sense, u_dec, v_dec)?;
            }
        }
        Ok(())
    }

    /// ComputePatches with a criterion.
    fn compute_patches_with(&mut self, u_choice: &dyn Cutting, v_choice: &dyn Cutting, func: &dyn EvaluatorFunc2Var, crit: &dyn Criterion) -> Result<()> {
        let crit_abs = crit.kind() == CriterionType::Absolute;
        while let Some(first_na) = self.result.first_not_approx() {
            occt_parallel::tick();
            self.compute_constraints(u_choice, v_choice, func, !crit_abs)?;
            let (mut num_dec, u_dec, v_dec) = self.prepare_patch(first_na, u_choice, v_choice, func, [1, 2])?;
            let nb_int = self.result.nb_patch_in_u();
            let patch = self.result.change_patch(first_na);
            patch.make_approx(&self.conditions, &self.constraints, if crit_abs { 0 } else { num_dec })?;
            if num_dec >= 3 {
                num_dec -= 2;
            }
            if patch.has_result() {
                crit.value(patch, &self.conditions)?;
            }
            let decision = patch.cut_sense_with(crit, num_dec);
            if crit.repartition() == CriterionRepartition::Regular && decision > 0 {
                self.init_grid(nb_int + 1)?;
            } else {
                self.cut_or_keep(first_na, decision, u_dec, v_dec)?;
            }
        }
        Ok(())
    }

    /// ComputeConstraints: approximates the isos that have no approximation yet. `may_cut` is false with an absolute
    /// criterion: then an iso stays as it is.
    fn compute_constraints(&mut self, u_choice: &dyn Cutting, v_choice: &dyn Cutting, func: &dyn EvaluatorFunc2Var, may_cut: bool) -> Result<()> {
        while let Some((kind, index_iso, index_strip)) = self.constraints.first_not_approx() {
            occt_parallel::tick();
            let ind_n1 = self.constraints.first_node(kind, index_iso, index_strip);
            let ind_n2 = self.constraints.last_node(kind, index_iso, index_strip);
            let mut n1 = self.constraints.node(ind_n1)?.clone();
            let mut n2 = self.constraints.node(ind_n2)?.clone();
            let (u, v) = ([self.first[0], self.last[0]], [self.first[1], self.last[1]]);
            let iso = self.constraints.iso_mut(kind, index_iso, index_strip);
            iso.make_approx(&self.conditions, u, v, func, &mut n1, &mut n2)?;
            if !iso.is_approximated() {
                let (nb_u, nb_v) = (self.result.nb_patch_in_u(), self.result.nb_patch_in_v());
                let (nb_patch, choice) = if kind == IsoType::IsoV { ((nb_u + 1) * nb_v, u_choice) } else { ((nb_v + 1) * nb_u, v_choice) };
                let (more, dec) = choice.value(iso.t0(), iso.t1());
                if nb_patch <= self.max_patches && more && may_cut {
                    match kind {
                        IsoType::IsoV => self.cut_in_u(dec)?,
                        IsoType::IsoU => self.cut_in_v(dec)?,
                    }
                    continue;
                }
                if !iso.has_result() {
                    return Err(Error::Construction("AdvApp2Var_ApproxAFunc2Var : Curve Approximation Error"));
                }
                iso.overwrite_approx();
            }
            self.constraints.set_node(ind_n1, n1);
            self.constraints.set_node(ind_n2, n2);
        }
        Ok(())
    }

    /// Compute3DErrors.
    fn compute_3d_errors(&mut self) {
        let std_max = |a: f64, b: f64| if a < b { b } else { a };
        for iesp in 0..self.nb_sub_spaces[2] {
            let (mut error_max, mut error_moy) = (0.0, 0.0);
            // On v0, v1, u0, u1.
            let mut front = [0.0; 4];
            for p in self.result.patches() {
                error_max = std_max(p.max_errors()[iesp], error_max);
                for (f, e) in front.iter_mut().zip(p.iso_errors()[iesp]) {
                    *f = std_max(e, *f);
                }
                error_moy += p.average_errors()[iesp];
            }
            self.max_error.push(error_max);
            self.u_front_error.push(std_max(front[2], front[3]));
            self.v_front_error.push(std_max(front[0], front[1]));
            error_moy /= self.result.nb_patch() as f64;
            self.average_error.push(error_moy);
            let on_front = self.tol_on_front_3d[iesp];
            if error_max > self.tolerances_3d[iesp] || front.iter().zip(on_front).any(|(e, t)| *e > t) {
                self.done = false;
            }
        }
    }

    /// ComputeCritError.
    fn compute_crit_error(&mut self) {
        if self.nb_sub_spaces[2] > 0 {
            self.criterion_error = self.result.patches().iter().fold(0.0, |m, p| if p.crit_value() < m { m } else { p.crit_value() });
        }
    }

    /// ConvertBS: the patches as one B-spline surface.
    fn convert_bs(&mut self) -> Result<()> {
        let (iu, iv) = (self.conditions.u_order(), self.conditions.v_order());
        let (ncfu, ncfv) = self.result.same_degree(iu, iv);
        self.degree = [ncfu - 1, ncfv - 1];
        let (nb_u, nb_v) = (self.result.nb_patch_in_u(), self.result.nb_patch_in_v());
        for ssp in 1..=self.nb_sub_spaces[2] {
            let mut nb_coeff = Vec::with_capacity(nb_u * nb_v);
            let mut poly = Vec::new();
            for p in self.result.patches() {
                nb_coeff.push([p.nb_coeff_in_u() as i32, p.nb_coeff_in_v() as i32]);
                poly.extend_from_slice(p.coefficients(ssp, &self.conditions)?);
            }
            let cvp = GridPolynomialToPoles::new(
                nb_u as i32,
                nb_v as i32,
                iu as i32,
                iv as i32,
                self.max_deg[0] as i32,
                self.max_deg[1] as i32,
                &nb_coeff,
                &poly,
                [-1., 1.],
                [-1., 1.],
                self.result.u_parameters(),
                self.result.v_parameters(),
            )?;
            self.surfaces.push(BSplineSurface::new(
                &cvp.poles,
                cvp.nb_v_poles,
                &cvp.u_knots,
                &cvp.v_knots,
                &cvp.u_mults,
                &cvp.v_mults,
                cvp.u_degree,
                cvp.v_degree,
                false,
                false,
            )?);
        }
        Ok(())
    }

    /// IsDone: the tolerances are held.
    pub fn is_done(&self) -> bool {
        self.done
    }
    pub fn has_result(&self) -> bool {
        self.has_result
    }
    /// Surface(SSPIndex), counted from 1.
    pub fn surface(&self, ssp_index: usize) -> Result<&BSplineSurface> {
        self.surfaces.get(ssp_index.wrapping_sub(1)).ok_or(Error::OutOfRange("AdvApp2Var_ApproxAFunc2Var::Surface"))
    }
    pub fn u_degree(&self) -> usize {
        self.degree[0]
    }
    pub fn v_degree(&self) -> usize {
        self.degree[1]
    }
    pub fn num_sub_spaces(&self, dimension: usize) -> usize {
        self.nb_sub_spaces[dimension - 1]
    }

    /// The errors exist for the only surface in 3D.
    fn only_3d(errors: &[f64], dimension: usize, ssp_index: usize) -> Result<f64> {
        match (dimension, ssp_index, errors.first()) {
            (3, 1, Some(e)) => Ok(*e),
            _ => Err(Error::OutOfRange("AdvApp2Var_ApproxAFunc2Var: ONE Surface 3D only !")),
        }
    }
    /// MaxError(Dimension, SSPIndex).
    pub fn max_error(&self, dimension: usize, ssp_index: usize) -> Result<f64> {
        Self::only_3d(&self.max_error, dimension, ssp_index)
    }
    pub fn average_error(&self, dimension: usize, ssp_index: usize) -> Result<f64> {
        Self::only_3d(&self.average_error, dimension, ssp_index)
    }
    pub fn u_front_error(&self, dimension: usize, ssp_index: usize) -> Result<f64> {
        Self::only_3d(&self.u_front_error, dimension, ssp_index)
    }
    pub fn v_front_error(&self, dimension: usize, ssp_index: usize) -> Result<f64> {
        Self::only_3d(&self.v_front_error, dimension, ssp_index)
    }
    /// CritError(Dimension, SSPIndex).
    pub fn crit_error(&self, dimension: usize, ssp_index: usize) -> Result<f64> {
        Self::only_3d(&[self.criterion_error], dimension, ssp_index)
    }
}
