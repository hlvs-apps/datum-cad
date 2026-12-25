// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! AdvApp2Var_Context.cxx: the conditions of an approximation (constraint orders, degrees, roots, tolerances).

use super::math_base::legendre_roots;
use crate::error::{Error, Result};

/// lesparam: the number of roots and the degree in Jacobi's base for a constraint order, a limit of coefficients and a
/// precision code. OCCT adds 2 to the number of roots and takes them off again.
fn lesparam(iordre: usize, ncflim: usize, icodeo: i32) -> Option<(usize, usize)> {
    if icodeo < 0 {
        return None;
    }
    let mut ndgjac = ncflim;
    if icodeo > 0 {
        ndgjac += 9 - (iordre + 1);
        ndgjac += (icodeo as usize - 1) * 10;
    }
    let nbpnts = [8, 10, 20, 30, 40].into_iter().find(|n| ndgjac < *n).unwrap_or(50);
    Some((nbpnts, ndgjac))
}

/// hMaxFactor for the orders 0, 1, 2.
fn h_max_factor(order: usize) -> f64 {
    match order {
        0 => 1.0,
        1 => 1.5,
        _ => 1.75,
    }
}

/// AdvApp2Var_Context.
#[derive(Clone, Debug)]
pub struct Context {
    fav: i32,
    ord: [usize; 2],
    lim: [usize; 2],
    nb_dss: [usize; 3],
    j_deg: [usize; 2],
    u_roots: Vec<f64>,
    v_roots: Vec<f64>,
    internal_tol: Vec<f64>,
    frontier_tol: Vec<[f64; 4]>,
    cutting_tol: Vec<[f64; 4]>,
}

impl Context {
    /// AdvApp2Var_Context(ifav, iu, iv, nlimu, nlimv, iprecis, nb1Dss, nb2Dss, nb3Dss, tolerances). `ord` are the
    /// constraint orders in u and v, `lim` the numbers of coefficients. `tol` holds the tolerances of the subspaces of
    /// dimension 1, 2 and 3, `tof` those of their borders (v0, v1, u0, u1).
    pub fn new(fav: i32, ord: [usize; 2], lim: [usize; 2], precis: i32, nb_dss: [usize; 3], tol: [&[f64]; 3], tof: [&[[f64; 4]]; 3]) -> Result<Context> {
        let failed = Error::Construction("AdvApp2Var_Context");
        let direction = |k: usize| lesparam(ord[k], lim[k].max(2 * ord[k] + 2), precis);
        let (nb_pnt_u, j_deg_u) = direction(0).ok_or(failed)?;
        let (nb_pnt_v, j_deg_v) = direction(1).ok_or(failed)?;
        // mmapptt_ refuses a degree that the number of roots does not hold.
        for (nb, deg, k) in [(nb_pnt_u, j_deg_u, 0), (nb_pnt_v, j_deg_v, 1)] {
            super::approx_f2var::mmapptt(deg, nb, ord[k]).map_err(|_| Error::Construction("AdvApp2Var_Context : Error in FORTRAN"))?;
        }

        let nb_ssp: usize = nb_dss.iter().sum();
        let mut internal_tol = Vec::with_capacity(nb_ssp);
        let mut frontier_tol = Vec::with_capacity(nb_ssp);
        for d in 0..3 {
            let (t, f) = (tol[d].get(..nb_dss[d]), tof[d].get(..nb_dss[d]));
            internal_tol.extend_from_slice(t.ok_or(Error::OutOfRange("AdvApp2Var_Context: tolerances"))?);
            frontier_tol.extend_from_slice(f.ok_or(Error::OutOfRange("AdvApp2Var_Context: tolerances"))?);
        }
        for t in &mut internal_tol {
            *t /= 2.;
        }
        let h_max_u = h_max_factor(ord[0]);
        let h_max_v = h_max_factor(ord[1]);
        let weight = h_max_u * h_max_v + h_max_u + h_max_v;
        let mut cutting_tol = vec![[0.0; 4]; nb_ssp];
        for ssp in 0..nb_ssp {
            for k in 0..4 {
                let tol_min = internal_tol[ssp] / weight;
                if tol_min < frontier_tol[ssp][k] {
                    frontier_tol[ssp][k] = tol_min;
                }
                cutting_tol[ssp][k] = tol_min;
            }
        }
        Ok(Context {
            fav,
            ord,
            lim,
            nb_dss,
            j_deg: [j_deg_u, j_deg_v],
            u_roots: legendre_roots(nb_pnt_u),
            v_roots: legendre_roots(nb_pnt_v),
            internal_tol,
            frontier_tol,
            cutting_tol,
        })
    }

    pub fn total_dimension(&self) -> usize {
        self.nb_dss[0] + 2 * self.nb_dss[1] + 3 * self.nb_dss[2]
    }
    pub fn total_number_ssp(&self) -> usize {
        self.nb_dss.iter().sum()
    }
    pub fn favor_iso(&self) -> i32 {
        self.fav
    }
    pub fn u_order(&self) -> usize {
        self.ord[0]
    }
    pub fn v_order(&self) -> usize {
        self.ord[1]
    }
    pub fn u_limit(&self) -> usize {
        self.lim[0]
    }
    pub fn v_limit(&self) -> usize {
        self.lim[1]
    }
    pub fn u_jac_deg(&self) -> usize {
        self.j_deg[0]
    }
    pub fn v_jac_deg(&self) -> usize {
        self.j_deg[1]
    }
    /// The roots on (-1, 1), without the two empty places that OCCT keeps behind them.
    pub fn u_roots(&self) -> &[f64] {
        &self.u_roots
    }
    pub fn v_roots(&self) -> &[f64] {
        &self.v_roots
    }
    /// IToler: the tolerance inside a patch, for each subspace.
    pub fn i_toler(&self) -> &[f64] {
        &self.internal_tol
    }
    /// FToler: the tolerances on the borders (v0, v1, u0, u1).
    pub fn f_toler(&self) -> &[[f64; 4]] {
        &self.frontier_tol
    }
    /// CToler: the tolerances on the cuts.
    pub fn c_toler(&self) -> &[[f64; 4]] {
        &self.cutting_tol
    }
}
