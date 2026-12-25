// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! AdvApp2Var_Patch.cxx, AdvApp2Var_Network.cxx, AdvApp2Var_Criterion.cxx: the patches of an approximation.

use super::approx_f2var::{
    mma1her, mma2ac1, mma2ac2, mma2ac3, mma2can, mma2cdi, mma2ce1, mma2ds1, mma2fx6, SideTables, SquareSizes, SquareTables,
};
use super::context::Context;
use super::framework::{Framework, Iso};
use super::math_base::{mmdrc11, mmfmca9};
use super::EvaluatorFunc2Var;
use crate::error::{Error, Result};
use occt_convert::grid_polynomial::GridPolynomialToPoles;

/// AdvApp2Var_CriterionType.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CriterionType {
    Absolute,
    Relative,
}

/// AdvApp2Var_CriterionRepartition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CriterionRepartition {
    Regular,
    Incremental,
}

/// AdvApp2Var_Criterion: a further condition on the patches, beside the tolerance.
pub trait Criterion {
    /// Value(P, C): computes the criterion on a patch and stores it there.
    fn value(&self, p: &mut Patch, c: &Context) -> Result<()>;
    fn is_satisfied(&self, p: &Patch) -> bool;
    fn max_value(&self) -> f64;
    fn kind(&self) -> CriterionType;
    fn repartition(&self) -> CriterionRepartition;
}

/// AdvApp2Var_Patch.
#[derive(Clone, Debug)]
pub struct Patch {
    u: [f64; 2],
    v: [f64; 2],
    ord: [usize; 2],
    nb_coeff: [usize; 2],
    appr_is_done: bool,
    has_result: bool,
    equation: Vec<f64>,
    max_errors: Vec<f64>,
    moy_errors: Vec<f64>,
    /// For each subspace the errors on v0, v1, u0, u1.
    iso_errors: Vec<[f64; 4]>,
    cut_sense: i32,
    disc_is_done: bool,
    tables: SquareTables,
    crit_value: f64,
}

/// The place of a corner's value in tables `(ndimen, iordru+2, iordrv+2)`.
fn corner_index(ndimen: usize, iordru: usize, iu: usize, iv: usize) -> usize {
    ndimen * iu + ndimen * (iordru + 2) * iv
}

/// Multiplies the tables of the derivative of order `k` by `d^k`. `size` is the size of one order.
fn normalize(table: &mut [f64], size: usize, d: f64) {
    for (k, order) in table.chunks_mut(size).enumerate().skip(1) {
        let rho = d.powf(k as f64);
        for x in order {
            *x *= rho;
        }
    }
}

impl Patch {
    /// AdvApp2Var_Patch(U0, U1, V0, V1, iu, iv).
    pub fn new(u: [f64; 2], v: [f64; 2], iu: usize, iv: usize) -> Patch {
        Patch {
            u,
            v,
            ord: [iu, iv],
            nb_coeff: [0, 0],
            appr_is_done: false,
            has_result: false,
            equation: vec![],
            max_errors: vec![],
            moy_errors: vec![],
            iso_errors: vec![],
            cut_sense: 0,
            disc_is_done: false,
            tables: SquareTables::default(),
            crit_value: 0.0,
        }
    }

    pub fn is_discretised(&self) -> bool {
        self.disc_is_done
    }

    /// The four borders: u0, u1, v0, v1.
    fn borders<'a>(&self, constraints: &'a Framework) -> Result<[&'a Iso; 4]> {
        let ([u0, u1], [v0, v1]) = (self.u, self.v);
        Ok([constraints.iso_u(u0, v0, v1)?, constraints.iso_u(u1, v0, v1)?, constraints.iso_v(u0, u1, v0)?, constraints.iso_v(u0, u1, v1)?])
    }

    /// The function and its derivatives at the corners (u0, v0), (u1, v0), (u0, v1), (u1, v1), as derivatives on (-1, 1)
    /// and times `sign`.
    fn corners(&self, constraints: &Framework, ndimen: usize, sign: f64) -> Result<[Vec<f64>; 4]> {
        let [iordru, iordrv] = self.ord;
        let size = ndimen * (iordru + 2) * (iordrv + 2);
        let mut contr = [vec![0.0; size], vec![0.0; size], vec![0.0; size], vec![0.0; size]];
        let (du, dv) = ((self.u[1] - self.u[0]) / 2., (self.v[1] - self.v[0]) / 2.);
        let ([u0, u1], [v0, v1]) = (self.u, self.v);
        for (c, (u, v)) in contr.iter_mut().zip([(u0, v0), (u1, v0), (u0, v1), (u1, v1)]) {
            let node = constraints.node_at(u, v)?;
            for iu in 0..=iordru {
                for iv in 0..=iordrv {
                    let rho = sign * (du.powf(iu as f64) * dv.powf(iv as f64));
                    let p = node.point(iu, iv);
                    let k = corner_index(ndimen, iordru, iu, iv);
                    c[k] = rho * p.x();
                    c[k + 1] = rho * p.y();
                    c[k + 2] = rho * p.z();
                }
            }
        }
        Ok(contr)
    }

    /// Discretise: the values of the function at the roots of the patch, without the polynomials of the constraints.
    pub fn discretise(&mut self, conditions: &Context, constraints: &Framework, func: &dyn EvaluatorFunc2Var) -> Result<()> {
        let ndimen = conditions.total_dimension();
        let [iordru, iordrv] = self.ord;
        let (urootl, vrootl) = (conditions.u_roots(), conditions.v_roots());
        let contr = self.corners(constraints, ndimen, 1.0)?;
        let [iso_u0, iso_u1, iso_v0, iso_v1] = self.borders(constraints)?;
        let (du, dv) = ((self.u[1] - self.u[0]) / 2., (self.v[1] - self.v[0]) / 2.);
        let tables = |iso: &Iso, nb_roots: usize, d: f64| {
            let size = (1 + nb_roots / 2) * ndimen;
            let (mut som, mut dif) = (iso.som_tab().to_vec(), iso.dif_tab().to_vec());
            normalize(&mut som, size, d);
            normalize(&mut dif, size, d);
            (som, dif)
        };
        let (su0, du0) = tables(iso_u0, vrootl.len(), du);
        let (su1, du1) = tables(iso_u1, vrootl.len(), du);
        let (sv0, dv0) = tables(iso_v0, urootl.len(), dv);
        let (sv1, dv1) = tables(iso_v1, urootl.len(), dv);
        // OCCT does not look at the error code of mma2cdi_: the constraint orders are fine here.
        let mut tab = mma2cdi(
            ndimen,
            urootl,
            vrootl,
            iordru,
            iordrv,
            [&contr[0], &contr[1], &contr[2], &contr[3]],
            &SideTables { so1: &su0, so2: &su1, di1: &du0, di2: &du1 },
            &SideTables { so1: &sv0, so2: &sv1, di1: &dv0, di2: &dv1 },
        )
        .map_err(|_| Error::Construction("AdvApp2Var_Patch::Discretise"))?;
        let done = mma2ds1(ndimen, &self.u, &self.v, func, urootl, vrootl, conditions.favor_iso(), &mut tab)?;
        self.disc_is_done = done.is_ok();
        if self.disc_is_done {
            self.tables = tab;
        }
        Ok(())
    }

    pub fn has_result(&self) -> bool {
        self.has_result
    }
    pub fn is_approximated(&self) -> bool {
        self.appr_is_done
    }

    /// AddConstraints: adds the polynomials of the constraints to the equation `(limit u, limit v, dimension)`.
    fn add_constraints(&mut self, conditions: &Context, constraints: &Framework) -> Result<()> {
        let ndimen = conditions.total_dimension();
        let (ncflmu, ncflmv) = (conditions.u_limit(), conditions.v_limit());
        let (ndegu, ndegv) = (ncflmu - 1, ncflmv - 1);
        let [iordru, iordrv] = self.ord;
        let failed = |_| Error::Construction("AdvApp2Var_Patch::AddConstraints : Error in FORTRAN");
        let [iso_u0, iso_u1, iso_v0, iso_v1] = self.borders(constraints)?;
        let (du, dv) = ((self.u[1] - self.u[0]) / 2., (self.v[1] - self.v[0]) / 2.);
        let curves = |iso: &Iso, ncflm: usize, d: f64| {
            let mut c = iso.polynom().to_vec();
            normalize(&mut c, ncflm * ndimen, d);
            c
        };
        let (cu0, cu1) = (curves(iso_u0, ncflmv, du), curves(iso_u1, ncflmv, du));
        let (cv0, cv1) = (curves(iso_v0, ncflmu, dv), curves(iso_v1, ncflmu, dv));
        let (ncfu0, ncfu1, ncfv0, ncfv1) = (iso_u0.nb_coeff(), iso_u1.nb_coeff(), iso_v0.nb_coeff(), iso_v1.nb_coeff());

        let herm_v = mma1her(iordrv).map_err(failed)?;
        mma2ac2(ndimen, ndegu, ndegv, iordrv, ncflmu, ncfv0, &cv0, ncfv1, &cv1, herm_v, &mut self.equation);
        let herm_u = mma1her(iordru).map_err(failed)?;
        mma2ac3(ndimen, ndegu, ndegv, iordru, ncflmv, ncfu0, &cu0, ncfu1, &cu1, herm_u, &mut self.equation);

        // The corners, less the ends of the isos of constant u and of constant v.
        let mut coins = self.corners(constraints, ndimen, -1.0)?;
        let mut extr = vec![0.0; 2 * (iordru.max(iordrv) + 1)];
        for iu in 0..=iordru {
            for idim in 0..ndimen {
                let is = ncflmv * idim + ncflmv * ndimen * iu;
                for (curve, ncf, at_v0, at_v1) in [(&cu0, ncfu0, 0, 2), (&cu1, ncfu1, 1, 3)] {
                    mmdrc11(iordrv, 1, ncf, &curve[is..is + ncf], &mut extr);
                    for iv in 0..=iordrv {
                        let k = idim + corner_index(ndimen, iordru, iu, iv);
                        coins[at_v0][k] += extr[2 * iv];
                        coins[at_v1][k] += extr[1 + 2 * iv];
                    }
                }
            }
        }
        for iv in 0..=iordrv {
            for idim in 0..ndimen {
                let is = ncflmu * idim + ncflmu * ndimen * iv;
                for (curve, ncf, at_u0, at_u1) in [(&cv0, ncfv0, 0, 1), (&cv1, ncfv1, 2, 3)] {
                    mmdrc11(iordru, 1, ncf, &curve[is..is + ncf], &mut extr);
                    for iu in 0..=iordru {
                        let k = idim + corner_index(ndimen, iordru, iu, iv);
                        coins[at_u0][k] += extr[2 * iu];
                        coins[at_u1][k] += extr[1 + 2 * iu];
                    }
                }
            }
        }
        mma2ac1(ndimen, ndegu, ndegv, iordru, iordrv, [&coins[0], &coins[1], &coins[2], &coins[3]], herm_u, herm_v, &mut self.equation);
        Ok(())
    }

    /// AddErrors: adds the errors of the constraints.
    fn add_errors(&mut self, constraints: &Framework) -> Result<()> {
        const HMAX: [f64; 4] = [0., 1., 1.5, 1.75];
        let [ord_u, ord_v] = self.ord;
        let (hu, hv) = (HMAX[ord_u + 1], HMAX[ord_v + 1]);
        let [iso_u0, iso_u1, iso_v0, iso_v1] = self.borders(constraints)?;
        let iesp = 0;
        let largest = |isos: [&Iso; 2], order: usize, error: &dyn Fn(&Iso, usize) -> f64| {
            let mut err: f64 = 0.;
            for k in 0..=order {
                for iso in isos {
                    let e = error(iso, k);
                    err = if err < e { e } else { err };
                }
            }
            err
        };
        let max_error = |iso: &Iso, k: usize| iso.max_error(iesp, k);
        let moy_error = |iso: &Iso, k: usize| iso.moy_error(iesp, k);
        let err_u = largest([iso_v0, iso_v1], ord_v, &max_error);
        let err_v = largest([iso_u0, iso_u1], ord_u, &max_error);
        self.max_errors[iesp] += err_u * hv + err_v * hu;
        let err_u = largest([iso_v0, iso_v1], ord_v, &moy_error);
        let err_v = largest([iso_u0, iso_u1], ord_u, &moy_error);
        let mut error = self.moy_errors[iesp];
        error *= error;
        error += err_u * hv * err_u * hv + err_v * hu * err_v * hu;
        self.moy_errors[iesp] = error.sqrt();

        // The borders, with the errors at the corners where they are cuts.
        let ([u0, u1], [v0, v1]) = (self.u, self.v);
        let corner = |u: f64, v: f64| -> Result<f64> {
            let node = constraints.node_at(u, v)?;
            let mut emax: f64 = 0.;
            for iu in 0..=ord_u {
                for iv in 0..=ord_v {
                    emax = emax.max(node.error(iu, iv));
                }
            }
            Ok(emax)
        };
        let (emax1, emax2) = (corner(u0, v0)?, corner(u1, v0)?);
        let (emax3, emax4) = (corner(u0, v1)?, corner(u1, v1)?);
        let mut heriso = [0.0; 4];
        let sides = [(iso_v0, emax1.max(emax2), hu), (iso_v1, emax3.max(emax4), hu), (iso_u0, emax1.max(emax3), hv), (iso_u1, emax2.max(emax4), hv)];
        for (out, (iso, err, h)) in heriso.iter_mut().zip(sides) {
            *out = iso.max_error(iesp, 0);
            if iso.position() == 0 {
                *out += err * h;
            }
        }
        self.iso_errors = vec![heriso];
        Ok(())
    }

    /// MakeApprox. `num_dec` tells which cuts are allowed; [`Patch::cut_sense`] says which one is needed.
    pub fn make_approx(&mut self, conditions: &Context, constraints: &Framework, num_dec: i32) -> Result<()> {
        let ndimen = conditions.total_dimension();
        let nbsesp = conditions.total_number_ssp();
        let ndimse = vec![3; nbsesp];
        let (ncflmu, ncflmv) = (conditions.u_limit(), conditions.v_limit());
        let (ndjacu, ndjacv) = (conditions.u_jac_deg(), conditions.v_jac_deg());
        let [iordru, iordrv] = self.ord;
        let [iso_u0, iso_u1, iso_v0, iso_v1] = self.borders(constraints)?;
        // The least degrees follow from the neighbouring isos and the continuity.
        let least = |ord: usize, isos: [&Iso; 2]| isos.iter().fold((2 * ord + 1).max(1), |m, iso| m.max(iso.nb_coeff().saturating_sub(1)));
        let sizes = SquareSizes {
            nbpnt: [conditions.u_roots().len(), conditions.v_roots().len()],
            ndjac: [ndjacu, ndjacv],
            ndmin: [least(iordru, [iso_v0, iso_v1]), least(iordrv, [iso_u0, iso_u1])],
            ndgli: [ncflmu - 1, ncflmv - 1],
            iordr: [iordru, iordrv],
        };
        let epsapr = conditions.i_toler();
        let mut epsfro = Vec::with_capacity(8 * nbsesp);
        for tol in [conditions.f_toler(), conditions.c_toler()] {
            for k in 0..4 {
                epsfro.extend(tol.iter().map(|t| t[k]));
            }
        }
        let res = mma2ce1(num_dec, ndimen, &ndimse, &sizes, epsapr, &self.tables);
        self.cut_sense = res.as_ref().map_or(0, |r| r.itydec);
        let mut res = match res {
            Ok(res) if res.itydec == 0 => res,
            _ => {
                self.appr_is_done = false;
                self.has_result = false;
                return Ok(());
            }
        };
        self.has_result = true;
        self.appr_is_done = res.precise;
        self.nb_coeff = [res.ndegpu + 1, res.ndegpv + 1];
        self.max_errors = res.errmax;
        self.moy_errors = res.errmoy;
        // To the canonical base on (-1, 1).
        let [nu, nv] = self.nb_coeff;
        mmfmca9(ndjacu + 1, ndjacv + 1, nu, nv, ndimen, &mut res.patjac);
        self.equation = vec![0.0; ncflmu * ncflmv * ndimen];
        mma2can(ncflmu, ncflmv, ndimen, iordru, iordrv, nu, nv, &res.patjac, &mut self.equation)
            .map_err(|_| Error::Construction("AdvApp2Var_Patch::MakeApprox : Error in FORTRAN"))?;
        self.add_constraints(conditions, constraints)?;
        self.add_errors(constraints)?;
        let (nu, nv) = mma2fx6(ncflmu, ncflmv, &ndimse, iordru, iordrv, epsapr, &epsfro, &self.equation, &self.max_errors, (nu, nv));
        self.nb_coeff = [nu, nv];
        // From Fortran's order (u, v, dimension) to (dimension, v, u).
        let mut equation = vec![0.0; self.equation.len()];
        for dim in 0..ndimen {
            for ii in 0..ncflmu {
                for jj in 0..ncflmv {
                    equation[dim + ndimen * (jj + ii * ncflmv)] = self.equation[ii + ncflmu * (jj + dim * ncflmv)];
                }
            }
        }
        self.equation = equation;
        Ok(())
    }

    pub fn change_domain(&mut self, u: [f64; 2], v: [f64; 2]) {
        self.u = u;
        self.v = v;
    }
    pub fn reset_approx(&mut self) {
        self.appr_is_done = false;
        self.has_result = false;
    }
    pub fn overwrite_approx(&mut self) {
        if self.has_result {
            self.appr_is_done = true;
        }
    }
    pub fn u_range(&self) -> [f64; 2] {
        self.u
    }
    pub fn v_range(&self) -> [f64; 2] {
        self.v
    }
    pub fn u_order(&self) -> usize {
        self.ord[0]
    }
    pub fn v_order(&self) -> usize {
        self.ord[1]
    }
    pub fn cut_sense(&self) -> i32 {
        self.cut_sense
    }
    /// CutSense(Crit, NumDec).
    pub fn cut_sense_with(&self, crit: &dyn Criterion, num_dec: i32) -> i32 {
        if crit.kind() == CriterionType::Relative && !self.is_approximated() {
            self.cut_sense
        } else if crit.is_satisfied(self) {
            0
        } else {
            num_dec
        }
    }
    pub fn nb_coeff_in_u(&self) -> usize {
        self.nb_coeff[0]
    }
    pub fn nb_coeff_in_v(&self) -> usize {
        self.nb_coeff[1]
    }
    /// ChangeNbCoeff: raises the numbers of coefficients.
    pub fn change_nb_coeff(&mut self, u: usize, v: usize) {
        self.nb_coeff = [self.nb_coeff[0].max(u), self.nb_coeff[1].max(v)];
    }
    pub fn max_errors(&self) -> &[f64] {
        &self.max_errors
    }
    pub fn average_errors(&self) -> &[f64] {
        &self.moy_errors
    }
    pub fn iso_errors(&self) -> &[[f64; 4]] {
        &self.iso_errors
    }
    /// Poles(SSPIndex, Cond): the patch as a Bezier surface on (-1, 1).
    pub fn poles(&self, ssp_index: usize, cond: &Context) -> Result<GridPolynomialToPoles> {
        let equation = self.coefficients(ssp_index, cond)?;
        let nb_coeff = [self.nb_coeff[0] as i32, self.nb_coeff[1] as i32];
        Ok(GridPolynomialToPoles::single(cond.u_limit() as i32 - 1, cond.v_limit() as i32 - 1, nb_coeff, equation, [-1., 1.], [-1., 1.])?)
    }
    /// Coefficients(SSPIndex, Cond): `(dimension, limit v, limit u)` on (-1, 1).
    pub fn coefficients(&self, ssp_index: usize, cond: &Context) -> Result<&[f64]> {
        if cond.total_number_ssp() == 1 && ssp_index == 1 {
            Ok(&self.equation)
        } else {
            Err(Error::Construction("AdvApp2Var_Patch::Poles :  SSPIndex out of range"))
        }
    }
    pub fn crit_value(&self) -> f64 {
        self.crit_value
    }
    pub fn set_crit_value(&mut self, dist: f64) {
        self.crit_value = dist;
    }
}

/// AdvApp2Var_Network: the grid of patches, row by row in v. Indices count from 0 here.
#[derive(Clone, Debug, Default)]
pub struct Network {
    net: Vec<Patch>,
    u_parameters: Vec<f64>,
    v_parameters: Vec<f64>,
}

impl Network {
    pub fn new(net: Vec<Patch>, u: Vec<f64>, v: Vec<f64>) -> Network {
        Network { net, u_parameters: u, v_parameters: v }
    }
    /// FirstNotApprox.
    pub fn first_not_approx(&self) -> Option<usize> {
        self.net.iter().position(|p| !p.is_approximated())
    }
    pub fn patches(&self) -> &[Patch] {
        &self.net
    }
    /// ChangePatch(Index).
    pub fn change_patch(&mut self, index: usize) -> &mut Patch {
        &mut self.net[index]
    }

    /// Puts the cut among the parameters and returns the place of the interval that it cuts.
    fn insert_parameter(parameters: &mut Vec<f64>, cut: f64) -> Result<usize> {
        let i = parameters.iter().position(|p| !(*p < cut)).filter(|i| *i > 0).ok_or(Error::OutOfRange("AdvApp2Var_Network"))?;
        parameters.insert(i, cut);
        Ok(i - 1)
    }

    pub fn update_in_u(&mut self, cut: f64) -> Result<()> {
        let i = Self::insert_parameter(&mut self.u_parameters, cut)?;
        let nb_in_u = self.nb_patch_in_u();
        for j in 0..self.nb_patch_in_v() {
            let index = nb_in_u * j + i;
            let pat = &mut self.net[index];
            pat.change_domain([pat.u[0], cut], pat.v);
            pat.reset_approx();
            let new_pat = Patch::new([cut, self.u_parameters[i + 2]], [self.v_parameters[j], self.v_parameters[j + 1]], pat.ord[0], pat.ord[1]);
            self.net.insert(index + 1, new_pat);
        }
        Ok(())
    }

    pub fn update_in_v(&mut self, cut: f64) -> Result<()> {
        let j = Self::insert_parameter(&mut self.v_parameters, cut)?;
        let nb_in_u = self.nb_patch_in_u();
        for i in 0..nb_in_u {
            let pat = &mut self.net[nb_in_u * j + i];
            pat.change_domain(pat.u, [pat.v[0], cut]);
            pat.reset_approx();
        }
        for i in 0..nb_in_u {
            let ord = self.net[nb_in_u * j + i].ord;
            let new_pat = Patch::new([self.u_parameters[i], self.u_parameters[i + 1]], [cut, self.v_parameters[j + 2]], ord[0], ord[1]);
            self.net.insert(nb_in_u * (j + 1) + i, new_pat);
        }
        Ok(())
    }

    /// SameDegree(iu, iv, ncfu, ncfv): the largest numbers of coefficients, given to all patches.
    pub fn same_degree(&mut self, iu: usize, iv: usize) -> (usize, usize) {
        let ncfu = self.net.iter().fold(2 * iu + 2, |m, p| m.max(p.nb_coeff[0]));
        let ncfv = self.net.iter().fold(2 * iv + 2, |m, p| m.max(p.nb_coeff[1]));
        for p in &mut self.net {
            p.change_nb_coeff(ncfu, ncfv);
        }
        (ncfu, ncfv)
    }

    pub fn nb_patch(&self) -> usize {
        self.net.len()
    }
    pub fn nb_patch_in_u(&self) -> usize {
        self.u_parameters.len() - 1
    }
    pub fn nb_patch_in_v(&self) -> usize {
        self.v_parameters.len() - 1
    }
    pub fn u_parameters(&self) -> &[f64] {
        &self.u_parameters
    }
    pub fn v_parameters(&self) -> &[f64] {
        &self.v_parameters
    }
}
