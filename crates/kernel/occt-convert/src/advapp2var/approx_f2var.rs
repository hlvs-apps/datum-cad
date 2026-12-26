// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! AdvApp2Var_ApproxF2var.cxx: discretisation of a function on a line and on a square, its coefficients in Jacobi's
//! base, their errors, and the constraints of the borders.
//!
//! Names of the tables: `SO`/`DI` are sums and differences of the values at opposite roots, first in u, then in v.
//! `sosotb` and `diditb` are `(0:nbpntu/2, 0:nbpntv/2, ndimen)`, `soditb` and `disotb` `(1:nbpntu/2, 1:nbpntv/2, ndimen)`.
//! Row 0 belongs to the root 0 of an odd number of roots and stays unused. The numbers of roots are even.
//!
//! An error is OCCT's IERCOD above 0.

use super::math_base::{
    jacobi_maxima, mmapcmp, mmaperx, mmfmca8, mmfmtb1, mmjacan, mmjaccv, mmmpocur, mmtrpjj, mzsnorm, pow_di, EPS3,
};
use super::{EvalRequest, EvaluatorFunc2Var};
use crate::Result;
use crate::plib_jacobi_data as data;

/// The outcome of a Fortran routine: `Ok(Err(code))` is IERCOD > 0, the outer `Err` an exception of the function.
type Coded<T> = Result<std::result::Result<T, i32>>;

macro_rules! coded {
    ($e:expr) => {
        match $e {
            Ok(v) => v,
            Err(code) => return Ok(Err(code)),
        }
    };
}

/// mma1her_: the coefficients of the 2*(iordre+1) Hermite polynomials for a constraint order. Column `2*k` belongs to the
/// derivative of order `k` at -1, column `2*k+1` to the one at 1.
pub(super) fn mma1her(iordre: usize) -> std::result::Result<&'static [f64], i32> {
    static ORDER0: [f64; 4] = [0.5, -0.5, 0.5, 0.5];
    static ORDER1: [f64; 16] = [
        0.5, -0.75, 0., 0.25, //
        0.5, 0.75, 0., -0.25, //
        0.25, -0.25, -0.25, 0.25, //
        -0.25, -0.25, 0.25, 0.25,
    ];
    static ORDER2: [f64; 36] = [
        0.5, -0.9375, 0., 0.625, 0., -0.1875, //
        0.5, 0.9375, 0., -0.625, 0., 0.1875, //
        0.3125, -0.4375, -0.375, 0.625, 0.0625, -0.1875, //
        -0.3125, -0.4375, 0.375, 0.625, -0.0625, -0.1875, //
        0.0625, -0.0625, -0.125, 0.125, 0.0625, -0.0625, //
        0.0625, 0.0625, -0.125, -0.125, 0.0625, 0.0625,
    ];
    match iordre {
        0 => Ok(&ORDER0),
        1 => Ok(&ORDER1),
        2 => Ok(&ORDER2),
        _ => Err(1),
    }
}

/// The Hermite polynomials of a constraint order at the roots: `fpntab(nbroot, 2*(iordre+1))`.
fn hermite_at_roots(hermit: &[f64], iordre: usize, rootlg: &[f64]) -> Vec<f64> {
    let nb = 2 * (iordre + 1);
    let mut fpntab = Vec::with_capacity(nb * rootlg.len());
    for curve in hermit.chunks_exact(nb) {
        fpntab.extend(rootlg.iter().map(|t| mmmpocur(curve, *t)));
    }
    fpntab
}

/// mma1cdi_: takes the polynomials of the constraints out of the sums and differences of an iso.
/// `contr1`, `contr2` are `(ndimen, iordre+1)`, `somtab`, `diftab` `(0:nbroot/2, ndimen)`.
fn mma1cdi(ndimen: usize, rootlg: &[f64], iordre: usize, contr1: &[f64], contr2: &[f64], somtab: &mut [f64], diftab: &mut [f64]) -> std::result::Result<(), i32> {
    let nbroot = rootlg.len();
    let hermit = mma1her(iordre)?;
    let fpntab = hermite_at_roots(hermit, iordre, rootlg);
    let nroo2 = nbroot / 2;
    let sd = nroo2 + 1;
    for nd in 0..ndimen {
        for ii in 0..=iordre {
            let bid1 = contr1[nd + ii * ndimen];
            let bid2 = contr2[nd + ii * ndimen];
            let (f1, f2) = (&fpntab[2 * ii * nbroot..], &fpntab[(2 * ii + 1) * nbroot..]);
            for kk in 1..=nroo2 {
                let kkm = nroo2 - kk;
                let bid3 = bid1 * f1[kkm] + bid2 * f2[kkm];
                somtab[kk + nd * sd] -= bid3;
                diftab[kk + nd * sd] += bid3;
            }
            for kk in 1..=nroo2 {
                let kkp = nroo2 + kk - 1;
                let bid3 = bid1 * f1[kkp] + bid2 * f2[kkp];
                somtab[kk + nd * sd] -= bid3;
                diftab[kk + nd * sd] -= bid3;
            }
        }
    }
    Ok(())
}

/// mma1cnt_: puts the polynomials of the constraints of an iso into `crvjac(0:ndgjac, ndimen)`.
fn mma1cnt(ndimen: usize, iordre: usize, contr1: &[f64], contr2: &[f64], hermit: &[f64], ndgjac: usize, crvjac: &mut [f64]) {
    let hd = 2 * iordre + 2;
    for nd in 0..ndimen {
        for ii in 0..hd {
            let mut bid = 0.0;
            for jj in 0..=iordre {
                bid = bid + contr1[nd + jj * ndimen] * hermit[ii + 2 * jj * hd] + contr2[nd + jj * ndimen] * hermit[ii + (2 * jj + 1) * hd];
            }
            crvjac[ii + nd * (ndgjac + 1)] = bid;
        }
    }
}

/// mma1fdi_: the function on an iso at the roots (sums and differences) and at the two ends with its derivatives up to
/// `iordre`, all as derivatives on (-1, 1). `ttable(0:nbroot+1)` holds the parameters.
#[allow(clippy::too_many_arguments)]
fn mma1fdi(
    ndimen: usize,
    uvfonc: &[f64; 4],
    foncnp: &dyn EvaluatorFunc2Var,
    isofav: i32,
    tconst: f64,
    nbroot: usize,
    ttable: &[f64],
    iordre: usize,
    ideriv: usize,
    somtab: &mut [f64],
    diftab: &mut [f64],
    contr1: &mut [f64],
    contr2: &mut [f64],
) -> Coded<()> {
    let nbp = nbroot + 2;
    let nroo2 = nbroot / 2;
    let sd = nroo2 + 1;
    let (ideru, iderv, renor) = if isofav == 1 {
        (ideriv, 0, pow_di((uvfonc[1] - uvfonc[0]) / 2., ideriv))
    } else {
        (0, ideriv, pow_di((uvfonc[3] - uvfonc[2]) / 2., ideriv))
    };
    let mut fpntab = vec![0.0; nbp * ndimen];
    let mut request = EvalRequest {
        dimension: ndimen,
        u_start_end: [uvfonc[0], uvfonc[1]],
        v_start_end: [uvfonc[2], uvfonc[3]],
        favor_iso: isofav,
        const_param: tconst,
        parameters: &ttable[..nbp],
        u_order: ideru,
        v_order: iderv,
    };
    let code = foncnp.evaluate(&request, &mut fpntab)?;
    if code > 0 {
        return Ok(Err(code + 100));
    }
    for nd in 0..ndimen {
        for ii in 1..=nroo2 {
            let bid1 = fpntab[nd + (nroo2 - ii + 1) * ndimen];
            let bid2 = fpntab[nd + (nroo2 + ii) * ndimen];
            somtab[ii + nd * sd] = renor * (bid2 + bid1);
            diftab[ii + nd * sd] = renor * (bid2 - bid1);
        }
    }
    for nd in 0..ndimen {
        somtab[nd * sd] = 0.;
        diftab[nd * sd] = 0.;
    }
    // The two ends.
    for nd in 0..ndimen {
        contr1[nd] = renor * fpntab[nd];
        contr2[nd] = renor * fpntab[nd + (nbroot + 1) * ndimen];
    }
    let bid1 = if isofav == 1 { (uvfonc[3] - uvfonc[2]) / 2. } else { (uvfonc[1] - uvfonc[0]) / 2. };
    for (contr, end) in [(&mut *contr1, 0), (&mut *contr2, nbroot + 1)] {
        request.parameters = &ttable[end..=end];
        for ider in 1..=iordre {
            if isofav == 1 {
                request.v_order = ider;
            } else {
                request.u_order = ider;
            }
            let code = foncnp.evaluate(&request, &mut contr[ider * ndimen..(ider + 1) * ndimen])?;
            if code > 0 {
                return Ok(Err(code + 100));
            }
        }
    }
    let mut bid2 = renor;
    for ii in 1..=iordre {
        bid2 = bid1 * bid2;
        for nd in 0..ndimen {
            contr1[nd + ii * ndimen] *= bid2;
            contr2[nd + ii * ndimen] *= bid2;
        }
    }
    Ok(Ok(()))
}

/// What mma1fer_ and mma2fnc_ give back.
pub(super) struct IsoApprox {
    /// False: IERCOD is -1, the curve does not hold the tolerance.
    pub precise: bool,
    pub ncoeff: usize,
    pub errmax: Vec<f64>,
    pub errmoy: Vec<f64>,
}

/// mma1fer_: how many coefficients the curve needs, and its errors. The others become 0.
fn mma1fer(ndimse: &[usize], iordre: usize, ndgjac: usize, crvjac: &mut [f64], ncflim: usize, epsapr: &[f64]) -> IsoApprox {
    let ncfja = ndgjac + 1;
    let mut res = IsoApprox { precise: true, ncoeff: 0, errmax: vec![0.0; ndimse.len()], errmoy: vec![0.0; ndimse.len()] };
    let mut idim = 0;
    for (ii, &ndses) in ndimse.iter().enumerate() {
        let curve = &mut crvjac[idim * ncfja..(idim + ndses) * ncfja];
        let (errmax, ncfnw) = mmtrpjj(ncfja, ndses, ncfja, epsapr[ii], iordre, curve);
        res.errmax[ii] = errmax;
        if ncfnw <= ncflim {
            res.errmoy[ii] = mmaperm(ncfja, ndses, ncfja, iordre, curve, ncfnw);
            res.ncoeff = ncfnw.max(res.ncoeff);
            for kk in 0..ndses {
                curve[ncfnw + kk * ncfja..ncflim + kk * ncfja].fill(0.0);
            }
        } else {
            res.precise = false;
            res.errmax[ii] = mmaperx(ncfja, ndses, ncfja, iordre, curve, ncflim);
            res.ncoeff = ncflim;
            res.errmoy[ii] = mmaperm(ncfja, ndses, ncfja, iordre, curve, ncflim);
        }
        idim += ndses;
    }
    res
}

/// mma1jak_: the coefficients of an iso in Jacobi's base from its sums and differences.
fn mma1jak(ndimen: usize, nbroot: usize, iordre: usize, ndgjac: usize, somtab: &[f64], diftab: &[f64], crvjac: &mut [f64]) -> std::result::Result<(), i32> {
    let cgauss = mmapptt(ndgjac, nbroot, iordre).map_err(|_| 33)?;
    mmmapcoe(ndimen, ndgjac, iordre, nbroot, somtab, diftab, &cgauss, crvjac);
    Ok(())
}

/// mma1noc_: derivatives of order `iordre` along the iso and `ideriv` across it, taken from the rectangle `dfuvin` to
/// `duvout`. In place.
fn mma1noc(dfuvin: &[f64; 4], iordre: usize, duvout: &[f64; 4], isofav: i32, ideriv: usize, cnt: &mut [f64]) {
    let ratio_u = (dfuvin[1] - dfuvin[0]) / (duvout[1] - duvout[0]);
    let ratio_v = (dfuvin[3] - dfuvin[2]) / (duvout[3] - duvout[2]);
    let (rider, riord) = if isofav == 1 {
        (pow_di(ratio_u, ideriv), pow_di(ratio_v, iordre))
    } else {
        (pow_di(ratio_v, ideriv), pow_di(ratio_u, iordre))
    };
    let bid = rider * riord;
    for c in cnt {
        *c *= bid;
    }
}

/// mma1nop_: the parameters of the roots on the iso, with its two ends in front and behind.
fn mma1nop(rootlg: &[f64], uvfonc: &[f64; 4], isofav: i32) -> Vec<f64> {
    let (a, b) = if isofav == 1 { (uvfonc[2], uvfonc[3]) } else { (uvfonc[0], uvfonc[1]) };
    let alin = (b - a) / 2.;
    let blin = (b + a) / 2.;
    let mut ttable = Vec::with_capacity(rootlg.len() + 2);
    ttable.push(a);
    ttable.extend(rootlg.iter().map(|r| alin * r + blin));
    ttable.push(b);
    ttable
}

/// mma2ac1_: takes the polynomials of the corners out of the patch `patjac(0:mxujac, 0:mxvjac, ndimen)`.
/// `contr1` to `contr4` are `(ndimen, iordru+2, iordrv+2)`.
#[allow(clippy::too_many_arguments)]
pub(super) fn mma2ac1(ndimen: usize, mxujac: usize, mxvjac: usize, iordru: usize, iordrv: usize, contr: [&[f64]; 4], uhermt: &[f64], vhermt: &[f64], patjac: &mut [f64]) {
    let (d1, d2) = (mxujac + 1, mxvjac + 1);
    let (uh, vh) = (2 * iordru + 2, 2 * iordrv + 2);
    for jj in 0..=iordrv {
        for ii in 0..=iordru {
            for nd in 0..ndimen {
                let k = nd + (ii + jj * (iordru + 2)) * ndimen;
                let [cnt1, cnt2, cnt3, cnt4] = contr.map(|c| c[k]);
                for kv in 0..vh {
                    let bidv1 = vhermt[kv + 2 * jj * vh];
                    let bidv2 = vhermt[kv + (2 * jj + 1) * vh];
                    for ku in 0..uh {
                        let bidu1 = uhermt[ku + 2 * ii * uh];
                        let bidu2 = uhermt[ku + (2 * ii + 1) * uh];
                        let p = &mut patjac[ku + (kv + nd * d2) * d1];
                        *p = *p - bidu1 * bidv1 * cnt1 - bidu2 * bidv1 * cnt2 - bidu1 * bidv2 * cnt3 - bidu2 * bidv2 * cnt4;
                    }
                }
            }
        }
    }
}

/// mma2ac2_: adds the polynomials of the two isos of constant v to the patch. `crbiv1`, `crbiv2` are
/// `(0:nclimu-1, ndimen, iordrv+1)`, their curves have `ncfiv1` and `ncfiv2` coefficients.
#[allow(clippy::too_many_arguments)]
pub(super) fn mma2ac2(ndimen: usize, mxujac: usize, mxvjac: usize, iordrv: usize, nclimu: usize, ncfiv1: usize, crbiv1: &[f64], ncfiv2: usize, crbiv2: &[f64], vhermt: &[f64], patjac: &mut [f64]) {
    let (d1, d2) = (mxujac + 1, mxvjac + 1);
    let vh = 2 * iordrv + 2;
    for ii in 0..=iordrv {
        for nd in 0..ndimen {
            let iso = (nd + ii * ndimen) * nclimu;
            for jj in 0..vh {
                let row = (jj + nd * d2) * d1;
                let bid1 = vhermt[jj + 2 * ii * vh];
                for kk in 0..ncfiv1 {
                    patjac[kk + row] += bid1 * crbiv1[kk + iso];
                }
                let bid2 = vhermt[jj + (2 * ii + 1) * vh];
                for kk in 0..ncfiv2 {
                    patjac[kk + row] += bid2 * crbiv2[kk + iso];
                }
            }
        }
    }
}

/// mma2ac3_: adds the polynomials of the two isos of constant u to the patch. `crbiu1`, `crbiu2` are
/// `(0:nclimv-1, ndimen, iordru+1)`.
#[allow(clippy::too_many_arguments)]
pub(super) fn mma2ac3(ndimen: usize, mxujac: usize, mxvjac: usize, iordru: usize, nclimv: usize, ncfiu1: usize, crbiu1: &[f64], ncfiu2: usize, crbiu2: &[f64], uhermt: &[f64], patjac: &mut [f64]) {
    let (d1, d2) = (mxujac + 1, mxvjac + 1);
    let uh = 2 * iordru + 2;
    for ii in 0..=iordru {
        for nd in 0..ndimen {
            let iso = (nd + ii * ndimen) * nclimv;
            for (curve, ncf, col) in [(crbiu1, ncfiu1, 2 * ii), (crbiu2, ncfiu2, 2 * ii + 1)] {
                for jj in 0..ncf {
                    let bid = curve[jj + iso];
                    for kk in 0..uh {
                        patjac[kk + (jj + nd * d2) * d1] += bid * uhermt[kk + col * uh];
                    }
                }
            }
        }
    }
}

/// mma2can_: a patch from Jacobi's base (dense `(ncoefu, ncoefv, ndimen)`) to the canonical base on (-1, 1), in
/// `(ncfmxu, ncfmxv, ndimen)`.
#[allow(clippy::too_many_arguments)]
pub(super) fn mma2can(ncfmxu: usize, ncfmxv: usize, ndimen: usize, iordru: usize, iordrv: usize, ncoefu: usize, ncoefv: usize, patjac: &[f64], patcan: &mut [f64]) -> std::result::Result<(), i32> {
    if iordru > 2 || iordrv > 2 || ncoefu > ncfmxu || ncoefv > ncfmxv {
        return Err(1);
    }
    let dense = mmjacpt(ndimen, ncoefu, ncoefv, iordru, iordrv, patjac);
    patcan[..ncfmxu * ncfmxv * ndimen].fill(0.0);
    mmfmca8(ncoefu, ncoefv, ndimen, ncfmxu, ncfmxv, &dense, patcan);
    Ok(())
}

/// The sums and differences of a square at opposite roots.
#[derive(Clone, Debug, Default)]
pub(super) struct SquareTables {
    pub soso: Vec<f64>,
    pub diso: Vec<f64>,
    pub sodi: Vec<f64>,
    pub didi: Vec<f64>,
}

impl SquareTables {
    pub fn new(ndimen: usize, nbpntu: usize, nbpntv: usize) -> Self {
        let outer = (1 + nbpntu / 2) * (1 + nbpntv / 2) * ndimen;
        let inner = (nbpntu / 2) * (nbpntv / 2) * ndimen;
        SquareTables { soso: vec![0.0; outer], diso: vec![0.0; inner], sodi: vec![0.0; inner], didi: vec![0.0; outer] }
    }
}

/// The place of the roots `(ll, kk)`, both counted from 1, in the tables of [`SquareTables`].
struct SquareIndex {
    nuroo: usize,
    nvroo: usize,
}

impl SquareIndex {
    /// In `soso` and `didi`.
    #[inline(always)]
    fn outer(&self, ll: usize, kk: usize, nd: usize) -> usize {
        ll + (kk + nd * (self.nvroo + 1)) * (self.nuroo + 1)
    }
    /// In `sodi` and `diso`.
    #[inline(always)]
    fn inner(&self, ll: usize, kk: usize, nd: usize) -> usize {
        ll - 1 + (kk - 1 + nd * self.nvroo) * self.nuroo
    }
}

/// The sums and differences of the isos on two opposite sides of a square: `(0:nbroot/2, ndimen, iordre+1)`.
pub(super) struct SideTables<'a> {
    pub so1: &'a [f64],
    pub so2: &'a [f64],
    pub di1: &'a [f64],
    pub di2: &'a [f64],
}

/// mma2cd1_: puts the polynomials of the corners into the tables of the square.
fn mma2cd1(ndimen: usize, urootl: &[f64], vrootl: &[f64], iordru: usize, iordrv: usize, contr: [&[f64]; 4], uhermt: &[f64], vhermt: &[f64], tab: &mut SquareTables) {
    let (nbpntu, nbpntv) = (urootl.len(), vrootl.len());
    let fpntbu = hermite_at_roots(uhermt, iordru, urootl);
    let fpntbv = hermite_at_roots(vhermt, iordrv, vrootl);
    let (nuroo, nvroo) = (nbpntu / 2, nbpntv / 2);
    let ix = SquareIndex { nuroo, nvroo };
    for nd in 0..ndimen {
        for jj in 0..=iordrv {
            for ii in 0..=iordru {
                let k = nd + (ii + jj * (iordru + 2)) * ndimen;
                let [bid1, bid2, bid3, bid4] = contr.map(|c| c[k]);
                let (fv1, fv2) = (&fpntbv[2 * jj * nbpntv..], &fpntbv[(2 * jj + 1) * nbpntv..]);
                let (fu1, fu2) = (&fpntbu[2 * ii * nbpntu..], &fpntbu[(2 * ii + 1) * nbpntu..]);
                for kk in 1..=nvroo {
                    let (kkp, kkm) = (nvroo + kk - 1, nvroo - kk);
                    let sov1 = fv1[kkp] + fv1[kkm];
                    let div1 = fv1[kkp] - fv1[kkm];
                    let sov2 = fv2[kkp] + fv2[kkm];
                    let div2 = fv2[kkp] - fv2[kkm];
                    for ll in 1..=nuroo {
                        let (llp, llm) = (nuroo + ll - 1, nuroo - ll);
                        let sou1 = fu1[llp] + fu1[llm];
                        let diu1 = fu1[llp] - fu1[llm];
                        let sou2 = fu2[llp] + fu2[llm];
                        let diu2 = fu2[llp] - fu2[llm];
                        let (o, i) = (ix.outer(ll, kk, nd), ix.inner(ll, kk, nd));
                        let t = &mut tab.soso[o];
                        *t = *t - bid1 * sou1 * sov1 - bid2 * sou2 * sov1 - bid3 * sou1 * sov2 - bid4 * sou2 * sov2;
                        let t = &mut tab.sodi[i];
                        *t = *t - bid1 * sou1 * div1 - bid2 * sou2 * div1 - bid3 * sou1 * div2 - bid4 * sou2 * div2;
                        let t = &mut tab.diso[i];
                        *t = *t - bid1 * diu1 * sov1 - bid2 * diu2 * sov1 - bid3 * diu1 * sov2 - bid4 * diu2 * sov2;
                        let t = &mut tab.didi[o];
                        *t = *t - bid1 * diu1 * div1 - bid2 * diu2 * div1 - bid3 * diu1 * div2 - bid4 * diu2 * div2;
                    }
                }
            }
        }
    }
}

/// mma2cd2_: puts the polynomials of the two isos of constant v into the tables of the square.
fn mma2cd2(ndimen: usize, nbpntu: usize, vrootl: &[f64], iordrv: usize, side: &SideTables, vhermt: &[f64], tab: &mut SquareTables) {
    let nbpntv = vrootl.len();
    let fpntab = hermite_at_roots(vhermt, iordrv, vrootl);
    let (nuroo, nvroo) = (nbpntu / 2, nbpntv / 2);
    let ix = SquareIndex { nuroo, nvroo };
    for nd in 0..ndimen {
        for ii in 0..=iordrv {
            let (f1, f2) = (&fpntab[2 * ii * nbpntv..], &fpntab[(2 * ii + 1) * nbpntv..]);
            for kk in 1..=nuroo {
                let s = kk + (nd + ii * ndimen) * (nuroo + 1);
                let (bid1, bid2, bid3, bid4) = (side.so1[s], side.so2[s], side.di1[s], side.di2[s]);
                for jj in 1..=nvroo {
                    let (jjp, jjm) = (nvroo + jj - 1, nvroo - jj);
                    let (o, i) = (ix.outer(kk, jj, nd), ix.inner(kk, jj, nd));
                    let t = &mut tab.soso[o];
                    *t = *t - bid1 * (f1[jjp] + f1[jjm]) - bid2 * (f2[jjp] + f2[jjm]);
                    let t = &mut tab.diso[i];
                    *t = *t - bid3 * (f1[jjp] + f1[jjm]) - bid4 * (f2[jjp] + f2[jjm]);
                    let t = &mut tab.sodi[i];
                    *t = *t - bid1 * (f1[jjp] - f1[jjm]) - bid2 * (f2[jjp] - f2[jjm]);
                    let t = &mut tab.didi[o];
                    *t = *t - bid3 * (f1[jjp] - f1[jjm]) - bid4 * (f2[jjp] - f2[jjm]);
                }
            }
        }
    }
}

/// mma2cd3_: puts the polynomials of the two isos of constant u into the tables of the square.
fn mma2cd3(ndimen: usize, urootl: &[f64], nbpntv: usize, iordru: usize, side: &SideTables, uhermt: &[f64], tab: &mut SquareTables) {
    let nbpntu = urootl.len();
    let fpntab = hermite_at_roots(uhermt, iordru, urootl);
    let (nuroo, nvroo) = (nbpntu / 2, nbpntv / 2);
    let ix = SquareIndex { nuroo, nvroo };
    for nd in 0..ndimen {
        for ii in 0..=iordru {
            let (f1, f2) = (&fpntab[2 * ii * nbpntu..], &fpntab[(2 * ii + 1) * nbpntu..]);
            for jj in 1..=nvroo {
                let s = jj + (nd + ii * ndimen) * (nvroo + 1);
                let (bid1, bid2, bid3, bid4) = (side.so1[s], side.so2[s], side.di1[s], side.di2[s]);
                for kk in 1..=nuroo {
                    let (kkp, kkm) = (nuroo + kk - 1, nuroo - kk);
                    let (o, i) = (ix.outer(kk, jj, nd), ix.inner(kk, jj, nd));
                    let t = &mut tab.soso[o];
                    *t = *t - bid1 * (f1[kkp] + f1[kkm]) - bid2 * (f2[kkp] + f2[kkm]);
                    let t = &mut tab.diso[i];
                    *t = *t - bid1 * (f1[kkp] - f1[kkm]) - bid2 * (f2[kkp] - f2[kkm]);
                    let t = &mut tab.sodi[i];
                    *t = *t - bid3 * (f1[kkp] + f1[kkm]) - bid4 * (f2[kkp] + f2[kkm]);
                    let t = &mut tab.didi[o];
                    *t = *t - bid3 * (f1[kkp] - f1[kkm]) - bid4 * (f2[kkp] - f2[kkm]);
                }
            }
        }
    }
}

/// mma2cdi_: the tables of the square with the polynomials of all constraints taken out. `contr` are the corners
/// `(ndimen, iordru+2, iordrv+2)`.
#[allow(clippy::too_many_arguments)]
pub(super) fn mma2cdi(ndimen: usize, urootl: &[f64], vrootl: &[f64], iordru: usize, iordrv: usize, contr: [&[f64]; 4], sides_u: &SideTables, sides_v: &SideTables) -> std::result::Result<SquareTables, i32> {
    let mut tab = SquareTables::new(ndimen, urootl.len(), vrootl.len());
    let uhermt = mma1her(iordru)?;
    let vhermt = mma1her(iordrv)?;
    mma2cd3(ndimen, urootl, vrootl.len(), iordru, sides_u, uhermt, &mut tab);
    mma2cd2(ndimen, urootl.len(), vrootl, iordrv, sides_v, vhermt, &mut tab);
    mma2cd1(ndimen, urootl, vrootl, iordru, iordrv, contr, uhermt, vhermt, &mut tab);
    Ok(tab)
}

/// What mma2ce1_ gives back.
pub(super) struct SquareApprox {
    /// `(0:ndjacu, 0:ndjacv, ndimen)`.
    pub patjac: Vec<f64>,
    pub errmax: Vec<f64>,
    pub errmoy: Vec<f64>,
    pub ndegpu: usize,
    pub ndegpv: usize,
    /// ITYDEC: 0 no cut, 1 cut in u, 2 in v, 3 in both.
    pub itydec: i32,
    /// False: IERCOD is -1, the patch does not hold the tolerance.
    pub precise: bool,
}

/// The sizes of a square for mma2ce1_: the number of roots, the degrees in Jacobi's base, the least and the largest degree
/// of the result, and the constraint order, each in u and v.
#[derive(Clone, Copy)]
pub(super) struct SquareSizes {
    pub nbpnt: [usize; 2],
    pub ndjac: [usize; 2],
    pub ndmin: [usize; 2],
    pub ndgli: [usize; 2],
    pub iordr: [usize; 2],
}

/// mma2ce1_ and mma2ce2_: the coefficients of a square in Jacobi's base, their degree, their errors, and where to cut when
/// the tolerance is not held. `numdec` tells which cuts are allowed.
pub(super) fn mma2ce1(numdec: i32, ndimen: usize, ndimse: &[usize], sz: &SquareSizes, epsapr: &[f64], tab: &SquareTables) -> std::result::Result<SquareApprox, i32> {
    let [nbpntu, nbpntv] = sz.nbpnt;
    let [ndjacu, ndjacv] = sz.ndjac;
    let [ndminu, ndminv] = sz.ndmin;
    let [ndguli, ndgvli] = sz.ndgli;
    let [iordru, iordrv] = sz.iordr;
    let gssutb = mmapptt(ndjacu, nbpntu, iordru)?;
    let gssvtb = mmapptt(ndjacv, nbpntv, iordrv)?;
    let xmaxju = jacobi_maxima(iordru);
    let xmaxjv = jacobi_maxima(iordrv);

    if !(0..=5).contains(&numdec)
        || 2 * iordru + 1 > ndminu
        || ndminu > ndguli
        || ndguli >= ndjacu
        || 2 * iordrv + 1 > ndminv
        || ndminv > ndgvli
        || ndgvli >= ndjacv
    {
        return Err(1);
    }
    let nbsesp = ndimse.len();
    let (d1, d2) = (ndjacu + 1, ndjacv + 1);
    let mut res = SquareApprox {
        patjac: vec![0.0; d1 * d2 * ndimen],
        errmax: vec![0.0; nbsesp],
        errmoy: vec![0.0; nbsesp],
        ndegpu: ndminu,
        ndegpv: ndminv,
        itydec: 0,
        precise: true,
    };
    let (i2rdu, i2rdv) = ((iordru + 1) << 1, (iordrv + 1) << 1);
    // CHPAIR(0:nbpntv/2, 0:.., ndimen) and CHIMPR(1:nbpntv/2, ..): the coefficients in u of the sums and the differences in v.
    let nvroo = nbpntv / 2;
    let nbcols = ndjacu + 1 - i2rdu;
    let mut chpair = vec![0.0; (nvroo + 1) * nbcols * ndimen];
    let mut chimpr = vec![0.0; nvroo * nbcols * ndimen];
    let fill_u = |minu: usize, maxu: usize, nd: usize, chpair: &mut [f64], chimpr: &mut [f64]| {
        for kk in minu..=maxu {
            let col = kk - i2rdu + nd * nbcols;
            mma2cfu(
                kk,
                nbpntu,
                nbpntv,
                tab,
                nd,
                &gssutb[(kk - i2rdu) * (nbpntu / 2 + 1)..],
                &mut chpair[col * (nvroo + 1)..(col + 1) * (nvroo + 1)],
                &mut chimpr[col * nvroo..(col + 1) * nvroo],
            );
        }
    };
    let fill_v = |jj: usize, minu: usize, maxu: usize, nd: usize, chpair: &[f64], chimpr: &[f64], patjac: &mut [f64]| {
        let col = minu - i2rdu + nd * nbcols;
        let row = (jj + nd * d2) * d1;
        mma2cfv(
            jj,
            nvroo,
            &gssvtb[(jj - i2rdv) * (nvroo + 1)..],
            &chpair[col * (nvroo + 1)..],
            &chimpr[col * nvroo..],
            &mut patjac[row + minu..=row + maxu],
        );
    };
    let er1 = |patjac: &[f64], idim: usize, ndses: usize, u: (usize, usize), v: (usize, usize), erreur: &mut f64| {
        mma2er1(d1, d2, ndses, u, v, i2rdu, i2rdv, xmaxju, xmaxjv, &patjac[idim * d2 * d1..], erreur);
    };
    let zero_above = |patjac: &mut [f64], idim: usize, ndses: usize, nu1: usize, nv1: usize| {
        for ii in idim..idim + ndses {
            for jj in nv1..=ndjacv {
                let row = (jj + ii * d2) * d1;
                patjac[row + nu1.min(d1)..row + d1].fill(0.0);
            }
        }
    };
    let cut_both = |itydec: &mut i32| *itydec = [0, 1, 2, 1, 2, 3][numdec as usize];

    if numdec > 0 {
        // The errors that lie in the corner of high degrees in u and v, in the high degrees of v and of u.
        let (mut err_uv, mut err_v, mut err_u) = (vec![0.0; nbsesp], vec![0.0; nbsesp], vec![0.0; nbsesp]);
        let (minu, maxu) = (ndguli + 1, ndjacu);
        for nd in 0..ndimen {
            fill_u(minu, maxu, nd, &mut chpair, &mut chimpr);
        }
        for jj in ndgvli + 1..=ndjacv {
            for nd in 0..ndimen {
                fill_v(jj, minu, maxu, nd, &chpair, &chimpr, &mut res.patjac);
            }
            let mut idim = 0;
            for (nd, &ndses) in ndimse.iter().enumerate() {
                er1(&res.patjac, idim, ndses, (minu, maxu), (jj, jj), &mut err_uv[nd]);
                if err_uv[nd] > epsapr[nd] {
                    cut_both(&mut res.itydec);
                    return Ok(res);
                }
                idim += ndses;
            }
        }
        let (minu, maxu) = (i2rdu, ndguli);
        let (minv, maxv) = (ndgvli + 1, ndjacv);
        if minu <= maxu {
            for nd in 0..ndimen {
                fill_u(minu, maxu, nd, &mut chpair, &mut chimpr);
            }
            for jj in minv..=maxv {
                for nd in 0..ndimen {
                    fill_v(jj, minu, maxu, nd, &chpair, &chimpr, &mut res.patjac);
                }
            }
            let mut idim = 0;
            for (nd, &ndses) in ndimse.iter().enumerate() {
                er1(&res.patjac, idim, ndses, (minu, maxu), (minv, maxv), &mut err_v[nd]);
                idim += ndses;
            }
        }
        let (minu, maxu) = (ndguli + 1, ndjacu);
        let (minv, maxv) = (i2rdv, ndgvli);
        if minv <= maxv {
            for jj in minv..=maxv {
                for nd in 0..ndimen {
                    fill_v(jj, minu, maxu, nd, &chpair, &chimpr, &mut res.patjac);
                }
            }
            let mut idim = 0;
            for (nd, &ndses) in ndimse.iter().enumerate() {
                er1(&res.patjac, idim, ndses, (minu, maxu), (minv, maxv), &mut err_u[nd]);
                idim += ndses;
            }
        }
        for nd in 0..nbsesp {
            let vaux = [err_v[nd], err_uv[nd], err_u[nd]];
            res.errmax[nd] = mzsnorm(&vaux);
            if res.errmax[nd] > epsapr[nd] {
                let zv = mzsnorm(&vaux[..2]);
                let zu = mzsnorm(&vaux[1..]);
                if zu > epsapr[nd] && zv > epsapr[nd] {
                    cut_both(&mut res.itydec);
                } else if zu > zv {
                    res.itydec = if numdec != 2 { 1 } else { 2 };
                } else {
                    res.itydec = if numdec != 1 { 2 } else { 1 };
                }
                return Ok(res);
            }
        }
        let (minu, maxu) = (i2rdu, ndguli);
        let (minv, maxv) = (i2rdv, ndgvli);
        if minu <= maxu {
            for jj in minv..=maxv {
                for nd in 0..ndimen {
                    fill_v(jj, minu, maxu, nd, &chpair, &chimpr, &mut res.patjac);
                }
            }
        }
    } else {
        for nd in 0..ndimen {
            fill_u(i2rdu, ndjacu, nd, &mut chpair, &mut chimpr);
            for jj in i2rdv..=ndjacv {
                fill_v(jj, i2rdu, ndjacu, nd, &chpair, &chimpr, &mut res.patjac);
            }
        }
    }

    // The least degrees that hold the tolerance.
    let minu = (2 * iordru + 1).max(1).max(ndminu);
    let minv = (2 * iordrv + 1).max(1).max(ndminv);
    let mut idim = 0;
    for (nd, &ndses) in ndimse.iter().enumerate() {
        let (mut nu, mut nv) = (ndguli, ndgvli);
        let mut within = true;
        if numdec == 0 {
            er1(&res.patjac, idim, ndses, (i2rdu, ndjacu), (ndgvli + 1, ndjacv), &mut res.errmax[nd]);
            if i2rdv <= ndgvli {
                er1(&res.patjac, idim, ndses, (ndguli + 1, ndjacu), (i2rdv, ndgvli), &mut res.errmax[nd]);
            }
            if res.errmax[nd] > epsapr[nd] {
                res.precise = false;
                within = false;
            }
        }
        let patch = &res.patjac[idim * d2 * d1..];
        if within && ndguli >= i2rdu && ndgvli >= i2rdv {
            (nu, nv) = mma2er2(d1, d2, ndses, (minu, ndguli), (minv, ndgvli), i2rdu, i2rdv, xmaxju, xmaxjv, patch, epsapr[nd], &mut res.errmax[nd]);
        }
        res.errmoy[nd] = mma2moy(d1, d2, ndses, (nu + 1, ndjacu), (nv + 1, ndjacv), i2rdu, i2rdv, patch);
        zero_above(&mut res.patjac, idim, ndses, nu + 1, nv + 1);
        res.ndegpu = res.ndegpu.max(nu);
        res.ndegpv = res.ndegpv.max(nv);
        idim += ndses;
    }
    Ok(res)
}

/// mma2cfu_: the coefficient of degree `ndujac` in u of the dimension `nd`, for each pair of roots in v.
#[allow(clippy::too_many_arguments)]
fn mma2cfu(ndujac: usize, nbpntu: usize, nbpntv: usize, tab: &SquareTables, nd: usize, gssutb: &[f64], chpair: &mut [f64], chimpr: &mut [f64]) {
    let (nptu2, nptv2) = (nbpntu / 2, nbpntv / 2);
    let ix = SquareIndex { nuroo: nptu2, nvroo: nptv2 };
    let even = ndujac % 2 == 0;
    for jj in 1..=nptv2 {
        let (o, i) = (ix.outer(1, jj, nd), ix.inner(1, jj, nd));
        let (pair, impr) = if even {
            (&tab.soso[o..o + nptu2], &tab.sodi[i..i + nptu2])
        } else {
            (&tab.diso[i..i + nptu2], &tab.didi[o..o + nptu2])
        };
        let (mut bid1, mut bid2) = (0.0, 0.0);
        for ((p, q), bid0) in pair.iter().zip(impr).zip(&gssutb[1..=nptu2]) {
            bid1 += p * bid0;
            bid2 += q * bid0;
        }
        chpair[jj] = bid1;
        chimpr[jj - 1] = bid2;
    }
}

/// mma2cfv_: the coefficients of degree `ndvjac` in v and of the degrees of `chpair`'s columns in u.
fn mma2cfv(ndvjac: usize, nptv2: usize, gssvtb: &[f64], chpair: &[f64], chimpr: &[f64], patjac: &mut [f64]) {
    let gauss = &gssvtb[1..=nptv2];
    for (ii, out) in patjac.iter_mut().enumerate() {
        let col = if ndvjac % 2 == 0 {
            &chpair[ii * (nptv2 + 1) + 1..(ii + 1) * (nptv2 + 1)]
        } else {
            &chimpr[ii * nptv2..(ii + 1) * nptv2]
        };
        let mut bid1 = 0.0;
        for (c, g) in col.iter().zip(gauss) {
            bid1 += c * g;
        }
        *out = bid1;
    }
}

/// mma2ds1_: adds the values of the function at the roots of the square to its tables. `isofav` tells on which lines the
/// function is evaluated.
#[allow(clippy::too_many_arguments)]
pub(super) fn mma2ds1(ndimen: usize, uintfn: &[f64; 2], vintfn: &[f64; 2], foncnp: &dyn EvaluatorFunc2Var, urootb: &[f64], vrootb: &[f64], isofav: i32, tab: &mut SquareTables) -> Coded<()> {
    if isofav != 1 {
        return mma2ds2(ndimen, uintfn, vintfn, foncnp, urootb, vrootb, 2, tab);
    }
    let (nu2, nv2) = (urootb.len() / 2, vrootb.len() / 2);
    let transpose = |tab: &mut SquareTables, a: usize, b: usize| {
        for nd in 0..ndimen {
            let (outer, inner) = ((a + 1) * (b + 1), a * b);
            mmfmtb1(a + 1, b + 1, &mut tab.soso[nd * outer..(nd + 1) * outer]);
            mmfmtb1(a + 1, b + 1, &mut tab.didi[nd * outer..(nd + 1) * outer]);
            mmfmtb1(a, b, &mut tab.sodi[nd * inner..(nd + 1) * inner]);
            mmfmtb1(a, b, &mut tab.diso[nd * inner..(nd + 1) * inner]);
        }
    };
    transpose(tab, nu2, nv2);
    std::mem::swap(&mut tab.sodi, &mut tab.diso);
    coded!(mma2ds2(ndimen, vintfn, uintfn, foncnp, vrootb, urootb, 1, tab)?);
    std::mem::swap(&mut tab.sodi, &mut tab.diso);
    transpose(tab, nv2, nu2);
    Ok(Ok(()))
}

/// mma2ds2_: the same with the lines of constant v (`iiuouv` 2), or with u and v exchanged (1).
#[allow(clippy::too_many_arguments)]
fn mma2ds2(ndimen: usize, uintfn: &[f64; 2], vintfn: &[f64; 2], foncnp: &dyn EvaluatorFunc2Var, urootb: &[f64], vrootb: &[f64], iiuouv: i32, tab: &mut SquareTables) -> Coded<()> {
    let alinu = (uintfn[1] - uintfn[0]) / 2.;
    let blinu = (uintfn[1] + uintfn[0]) / 2.;
    let alinv = (vintfn[1] - vintfn[0]) / 2.;
    let blinv = (vintfn[1] + vintfn[0]) / 2.;
    let (dbfn1, dbfn2) = if iiuouv == 1 { (*vintfn, *uintfn) } else { (*uintfn, *vintfn) };
    let (nuroo, nvroo) = (urootb.len() / 2, vrootb.len() / 2);
    let ix = SquareIndex { nuroo, nvroo };
    let ttable: Vec<f64> = urootb.iter().map(|r| blinu + alinu * r).collect();
    let mut fpntab = vec![0.0; urootb.len() * ndimen];
    let line = |tcons: f64, fpntab: &mut [f64]| {
        foncnp.evaluate(
            &EvalRequest {
                dimension: ndimen,
                u_start_end: dbfn1,
                v_start_end: dbfn2,
                favor_iso: iiuouv,
                const_param: tcons,
                parameters: &ttable,
                u_order: 0,
                v_order: 0,
            },
            fpntab,
        )
    };
    // The negative roots in v, from the lowest.
    for iv in 1..=nvroo {
        let code = line(blinv + alinv * vrootb[iv - 1], &mut fpntab)?;
        if code > 0 {
            return Ok(Err(code + 100));
        }
        for id in 0..ndimen {
            for iu in 1..=nuroo {
                let up = fpntab[id + (iu + nuroo - 1) * ndimen];
                let um = fpntab[id + (nuroo - iu) * ndimen];
                let (o, i) = (ix.outer(iu, nvroo - iv + 1, id), ix.inner(iu, nvroo - iv + 1, id));
                tab.soso[o] = tab.soso[o] + up + um;
                tab.diso[i] = tab.diso[i] + up - um;
                tab.sodi[i] = tab.sodi[i] - up - um;
                tab.didi[o] = tab.didi[o] - up + um;
            }
        }
    }
    // The positive roots.
    for iv in 1..=nvroo {
        let code = line(alinv * vrootb[nvroo + iv - 1] + blinv, &mut fpntab)?;
        if code > 0 {
            return Ok(Err(code + 100));
        }
        for id in 0..ndimen {
            for iu in 1..=nuroo {
                let up = fpntab[id + (iu + nuroo - 1) * ndimen];
                let um = fpntab[id + (nuroo - iu) * ndimen];
                let (o, i) = (ix.outer(iu, iv, id), ix.inner(iu, iv, id));
                tab.soso[o] = tab.soso[o] + up + um;
                tab.diso[i] = tab.diso[i] + up - um;
                tab.sodi[i] = tab.sodi[i] + up + um;
                tab.didi[o] = tab.didi[o] + up - um;
            }
        }
    }
    Ok(Ok(()))
}

/// mma2er1_: the largest error when the coefficients of the degrees `u` x `v` are left out, joined with `erreur`.
#[allow(clippy::too_many_arguments)]
fn mma2er1(d1: usize, d2: usize, ndimen: usize, u: (usize, usize), v: (usize, usize), minu: usize, minv: usize, xmaxju: &[f64], xmaxjv: &[f64], patjac: &[f64], erreur: &mut f64) {
    let mut vecerr = vec![0.0; ndimen];
    for nd in 0..ndimen {
        let mut bid1 = 0.0;
        for jj in v.0..=v.1 {
            let mut bid0 = 0.0;
            for ii in u.0..=u.1 {
                bid0 += patjac[ii + (jj + nd * d2) * d1].abs() * xmaxju[ii - minu];
            }
            bid1 = bid0 * xmaxjv[jj - minv] + bid1;
        }
        vecerr[nd] = bid1;
    }
    *erreur = mzsnorm(&[*erreur, mzsnorm(&vecerr)]);
}

/// mma2er2_: lowers the degrees of the square one by one, in u or v, wherever the error grows less, while it stays below
/// `epmscut`.
#[allow(clippy::too_many_arguments)]
fn mma2er2(
    d1: usize,
    d2: usize,
    ndimen: usize,
    u: (usize, usize),
    v: (usize, usize),
    i2rdu: usize,
    i2rdv: usize,
    xmaxju: &[f64],
    xmaxjv: &[f64],
    patjac: &[f64],
    epmscut: f64,
    erreur: &mut f64,
) -> (usize, usize) {
    let mut vecerr = vec![0.0; ndimen];
    let (mut nu, mut nv) = (u.1, v.1);
    loop {
        occt_parallel::tick();
        if nv > v.0 {
            let bid0 = xmaxjv[nv - i2rdv];
            for nd in 0..ndimen {
                let mut bid1 = 0.0;
                for ii in i2rdu..=nu {
                    bid1 += patjac[ii + (nv + nd * d2) * d1].abs() * xmaxju[ii - i2rdu] * bid0;
                }
                vecerr[nd] = bid1;
            }
        } else {
            vecerr[0] = epmscut * 2.;
        }
        let errnv = mzsnorm(&vecerr);
        if nu > u.0 {
            let bid0 = xmaxju[nu - i2rdu];
            for nd in 0..ndimen {
                let mut bid1 = 0.0;
                for jj in i2rdv..=nv {
                    bid1 += patjac[nu + (jj + nd * d2) * d1].abs() * xmaxjv[jj - i2rdv] * bid0;
                }
                vecerr[nd] = bid1;
            }
        } else {
            vecerr[0] = epmscut * 2.;
        }
        let errnu = mzsnorm(&vecerr);
        let errnu = mzsnorm(&[*erreur, errnu]);
        let errnv = mzsnorm(&[*erreur, errnv]);
        if errnu > errnv {
            if errnv < epmscut {
                *erreur = errnv;
                nv -= 1;
            } else {
                break;
            }
        } else if errnu < epmscut {
            *erreur = errnu;
            nu -= 1;
        } else {
            break;
        }
    }
    (nu.max(1), nv.max(1))
}

/// mma2moy_: the mean error when only the degrees below `mindgu` x `mindgv` stay.
#[allow(clippy::too_many_arguments)]
fn mma2moy(d1: usize, d2: usize, ndimen: usize, u: (usize, usize), v: (usize, usize), idebu: usize, idebv: usize, patjac: &[f64]) -> f64 {
    let minu = idebu.max(u.0);
    let minv = idebv.max(v.0);
    let mut bid0 = 0.0;
    for nd in 0..ndimen {
        for jj in minv..=v.1 {
            for ii in idebu..=u.1 {
                let bid1 = patjac[ii + (jj + nd * d2) * d1];
                bid0 += bid1 * bid1;
            }
        }
    }
    for nd in 0..ndimen {
        for jj in idebv..minv {
            for ii in minu..=u.1 {
                let bid1 = patjac[ii + (jj + nd * d2) * d1];
                bid0 += bid1 * bid1;
            }
        }
    }
    bid0 /= 4.;
    f64::sqrt(bid0)
}

/// The tables that mma2fnc_ fills for one iso and one derivative across it.
pub(super) struct IsoTables<'a> {
    /// `(ncflim, ndimen)`, the canonical coefficients.
    pub courbe: &'a mut [f64],
    /// `(0:nbroot/2, ndimen)`.
    pub somtab: &'a mut [f64],
    pub diftab: &'a mut [f64],
    /// `(ndimen, iordre+2)`, the values and derivatives at the two ends.
    pub contr1: &'a mut [f64],
    pub contr2: &'a mut [f64],
}

/// mma2fnc_ for one curve (NBCRMX = 1): approximates the derivative of order `ideriv` across an iso.
#[allow(clippy::too_many_arguments)]
pub(super) fn mma2fnc(
    ndimen: usize,
    ndimse: &[usize],
    uvfonc: &[f64; 4],
    foncnp: &dyn EvaluatorFunc2Var,
    tconst: f64,
    isofav: i32,
    rootlg: &[f64],
    iordre: usize,
    ideriv: usize,
    ndgjac: usize,
    ncflim: usize,
    epsapr: &[f64],
    out: &mut IsoTables,
) -> Coded<IsoApprox> {
    out.courbe.fill(0.0);
    if (uvfonc[1] - uvfonc[0]).abs() < EPS3 || (uvfonc[3] - uvfonc[2]).abs() < EPS3 {
        return Ok(Err(1));
    }
    let uv11 = [-1., 1., -1., 1.];
    let nbroot = rootlg.len();
    let ttable = mma1nop(rootlg, uvfonc, isofav);
    coded!(mma1fdi(ndimen, uvfonc, foncnp, isofav, tconst, nbroot, &ttable, iordre, ideriv, out.somtab, out.diftab, out.contr1, out.contr2)?);
    coded!(mma1cdi(ndimen, rootlg, iordre, out.contr1, out.contr2, out.somtab, out.diftab).map_err(|_| 1));
    let ncfja = ndgjac + 1;
    let mut crvjac = vec![0.0; ncfja * ndimen];
    coded!(mma1jak(ndimen, nbroot, iordre, ndgjac, out.somtab, out.diftab, &mut crvjac).map_err(|_| 1));
    mma1cnt(ndimen, iordre, out.contr1, out.contr2, coded!(mma1her(iordre)), ndgjac, &mut crvjac);
    let res = mma1fer(ndimse, iordre, ndgjac, &mut crvjac, ncflim, epsapr);

    // From Jacobi's to the canonical base.
    let ndgre = res.ncoeff - 1;
    let half = ndgre / 2 + 1;
    let mut split = vec![0.0; 2 * half * ndimen];
    mmapcmp(ndimen, ncfja, res.ncoeff, &crvjac, &mut split);
    for nd in 0..ndimen {
        mmjacan(iordre, ndgre, &split[nd * 2 * half..], &mut out.courbe[nd * ncflim..nd * ncflim + res.ncoeff]);
    }
    // From (-1, 1) to the true domain.
    for ii in 0..=iordre {
        mma1noc(&uv11, ii, uvfonc, isofav, ideriv, &mut out.contr1[ii * ndimen..(ii + 1) * ndimen]);
        mma1noc(&uv11, ii, uvfonc, isofav, ideriv, &mut out.contr2[ii * ndimen..(ii + 1) * ndimen]);
    }
    mma1noc(&uv11, 0, uvfonc, isofav, ideriv, out.somtab);
    mma1noc(&uv11, 0, uvfonc, isofav, ideriv, out.diftab);
    for nd in 0..ndimen {
        mma1noc(&uv11, 0, uvfonc, isofav, ideriv, &mut out.courbe[nd * ncflim..nd * ncflim + res.ncoeff]);
    }
    Ok(Ok(res))
}

/// mma2fx6_ for one patch: lowers the number of coefficients while the ones that go are far below the tolerance.
/// `patcan(ncfmxu, ncfmxv, ndimen)`; `epsfro` are the tolerances of the borders and of the cuts, `(nbsesp, 8)`.
#[allow(clippy::too_many_arguments)]
pub(super) fn mma2fx6(ncfmxu: usize, ncfmxv: usize, ndimse: &[usize], iordru: usize, iordrv: usize, epsapr: &[f64], epsfro: &[f64], patcan: &[f64], errmax: &[f64], ncoef: (usize, usize)) -> (usize, usize) {
    let nbsesp = ndimse.len();
    let tol = |ns: usize| {
        let mut tol = epsapr[ns];
        // A single patch touches all borders.
        for k in [4, 5, 6, 7, 0, 1, 2, 3] {
            // std::min(tol, x)
            let x = epsfro[ns + k * nbsesp];
            tol = if x < tol { x } else { tol };
        }
        tol
    };
    // Whether the coefficients that `value` gives may go, in all subspaces.
    let may_go = |value: &dyn Fn(usize, usize) -> f64, count: usize| {
        let mut idim = 0;
        for (ns, &ndses) in ndimse.iter().enumerate() {
            let mut bid = 0.0;
            for id in idim..idim + ndses {
                for k in 0..count {
                    bid += value(id, k).abs();
                }
            }
            if bid > tol(ns) * 1e-6 || bid > errmax[ns] {
                return false;
            }
            idim += ndses;
        }
        true
    };
    let (mut ncfu, mut ncfv) = ncoef;
    while ncfu <= 2 * (iordru + 1) && ncfu > 2 && may_go(&|id, kv| patcan[ncfu - 1 + (kv + id * ncfmxv) * ncfmxu], ncfv) {
        occt_parallel::tick();
        ncfu -= 1;
    }
    while ncfv <= 2 * (iordrv + 1) && ncfv > 2 && may_go(&|id, ku| patcan[ku + (ncfv - 1 + id * ncfmxv) * ncfmxu], ncfu) {
        occt_parallel::tick();
        ncfv -= 1;
    }
    (ncfu.max(2), ncfv.max(2))
}

/// mmmapcoe_: the coefficients of a curve in Jacobi's base, `crvjac(0:ndgjac, ndim)`.
#[allow(clippy::too_many_arguments)]
fn mmmapcoe(ndim: usize, ndgjac: usize, iordre: usize, nbpnts: usize, somtab: &[f64], diftab: &[f64], gsstab: &[f64], crvjac: &mut [f64]) {
    let nbroot = nbpnts / 2;
    let d = nbroot + 1;
    let ikdeb = 2 * (iordre + 1);
    for nd in 0..ndim {
        for ik in ikdeb..=ndgjac {
            let igss = ik - ikdeb;
            let table = if igss % 2 == 0 { somtab } else { diftab };
            let mut bidon = 0.0;
            for ir in 1..=nbroot {
                bidon += table[ir + nd * d] * gsstab[ir + igss * d];
            }
            crvjac[ik + nd * (ndgjac + 1)] = bidon;
        }
    }
}

/// mmaperm_: the mean error when a curve in Jacobi's base keeps `ncfnew` coefficients.
fn mmaperm(ncofmx: usize, ndim: usize, ncoeff: usize, iordre: usize, crvjac: &[f64], ncfnew: usize) -> f64 {
    let ncfcut = (2 * (iordre + 1) + 1).max(ncfnew + 1);
    let mut bid = 0.0;
    for nd in 0..ndim {
        for i in ncfcut..=ncoeff {
            let bidj = crvjac[i - 1 + nd * ncofmx];
            bid += bidj * bidj;
        }
    }
    bid /= 2.;
    f64::sqrt(bid)
}

/// mmapptt_: the weights of the integration by Gauss, times the Jacobi polynomials at the roots:
/// `cgauss(0:nbpnts/2, 0:ndgjac-2*(jordre+1))`.
pub(super) fn mmapptt(ndgjac: usize, nbpnts: usize, jordre: usize) -> std::result::Result<Vec<f64>, i32> {
    let infdg = 2 * (jordre + 1);
    if ![8, 10, 20, 30, 40, 50].contains(&nbpnts) {
        return Err(11);
    }
    if jordre > 2 {
        return Err(21);
    }
    if ndgjac >= nbpnts || ndgjac < infdg {
        return Err(31);
    }
    let weights: &[f64] = match jordre {
        0 => &data::WEIGHTS_D_B_C0,
        1 => &data::WEIGHTS_D_B_C1,
        _ => &data::WEIGHTS_D_B_C2,
    };
    let half = nbpnts / 2;
    // The table holds the numbers of roots 8, 10, 15, 20, 25, 30, 40, 50, 61 one after the other.
    let start: usize = [8, 10, 15, 20, 25, 30, 40].iter().filter(|n| **n < nbpnts).map(|n| (n - infdg) * (n / 2)).sum();
    let mut cgauss = vec![0.0; (half + 1) * (ndgjac - infdg + 1)];
    for (kjac, row) in cgauss.chunks_exact_mut(half + 1).enumerate() {
        let from = start + kjac * half;
        row[1..].copy_from_slice(&weights[from..from + half]);
    }
    Ok(cgauss)
}

/// mmjacpt_: a patch `(ncoefu, ncoefv, ndimen)` from Jacobi's to the canonical base.
fn mmjacpt(ndimen: usize, ncoefu: usize, ncoefv: usize, iordru: usize, iordrv: usize, ptclgd: &[f64]) -> Vec<f64> {
    let size = ncoefu * ncoefv * ndimen;
    let mut ptccan = vec![0.0; size];
    mmjaccv(ncoefu, ndimen * ncoefv, iordru, ptclgd, &mut ptccan);
    let mut ptcaux = vec![0.0; size];
    for nd in 0..ndimen {
        for jj in 0..ncoefv {
            for ii in 0..ncoefu {
                ptcaux[jj + (ii + nd * ncoefu) * ncoefv] = ptccan[ii + (jj + nd * ncoefv) * ncoefu];
            }
        }
    }
    let mut out = vec![0.0; size];
    mmjaccv(ncoefv, ndimen * ncoefu, iordrv, &ptcaux, &mut out);
    for nd in 0..ndimen {
        for jj in 0..ncoefv {
            for ii in 0..ncoefu {
                ptccan[ii + (jj + nd * ncoefv) * ncoefu] = out[jj + (ii + nd * ncoefu) * ncoefv];
            }
        }
    }
    ptccan
}
