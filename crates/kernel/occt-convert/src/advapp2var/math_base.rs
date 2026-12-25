// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! AdvApp2Var_MathBase.cxx, the functions that AdvApp2Var_ApproxF2var and the classes of the package call.

use crate::plib_jacobi_data as data;
use occt_math::Vector;

/// The thresholds that initMathBasePrecision sets: EPS1 and EPS3.
const EPS1: f64 = 1.0e-9;
pub(super) const EPS3: f64 = 1.0e-9;

/// mmapcmp_: the coefficients of even degree of each curve first, then those of odd degree.
/// `crvold(0:ncofmx-1, ndim)`, `crvnew(0:(ncoeff-1)/2, 2, ndim)`.
pub(super) fn mmapcmp(ndim: usize, ncofmx: usize, ncoeff: usize, crvold: &[f64], crvnew: &mut [f64]) {
    let new_dim = (ncoeff - 1) / 2 + 1;
    let ndegre = ncoeff - 1;
    for nd in 0..ndim {
        let old = &crvold[nd * ncofmx..];
        for idg in 0..=ndegre / 2 {
            crvnew[idg + 2 * nd * new_dim] = old[2 * idg];
        }
        if ndegre < 1 {
            continue;
        }
        for idg in 0..=(ndegre - 1) / 2 {
            crvnew[idg + (2 * nd + 1) * new_dim] = old[2 * idg + 1];
        }
    }
}

/// The maxima of the Jacobi polynomials on (-1, 1) for a constraint order.
pub(super) fn jacobi_maxima(iordre: usize) -> &'static [f64] {
    match iordre {
        0 => &data::MAX_VALUES_D_B_C0,
        1 => &data::MAX_VALUES_D_B_C1,
        _ => &data::MAX_VALUES_D_B_C2,
    }
}

/// mmaperx_ (mmaper2_, mmaper4_, mmaper6_): the largest error when a curve in Jacobi's base keeps `ncfnew`
/// coefficients. `crvjac(ncofmx, ndimen)`.
pub(super) fn mmaperx(ncofmx: usize, ndimen: usize, ncoeff: usize, iordre: usize, crvjac: &[f64], ncfnew: usize) -> f64 {
    let xmaxj = jacobi_maxima(iordre);
    let mut ycvmax = vec![0.0; ndimen];
    let idec = 2 * (iordre + 1) + 1;
    for ii in idec.max(ncfnew + 1)..=ncoeff {
        let bidon = xmaxj[ii - idec];
        for nd in 0..ndimen {
            ycvmax[nd] += crvjac[ii - 1 + nd * ncofmx].abs() * bidon;
        }
    }
    mzsnorm(&ycvmax)
}

/// mmdrc11_: the derivatives of order 0 to `iordre` of a polynomial curve at -1 and 1.
/// `courbe(0:ncoeff-1, ndimen)`, `points(2, 0:iordre, ndimen)`.
pub(super) fn mmdrc11(iordre: usize, ndimen: usize, ncoeff: usize, courbe: &[f64], points: &mut [f64]) {
    if ncoeff < 1 {
        return;
    }
    let dim2 = iordre + 1;
    let at = |i: usize, nd: usize| 2 * (i + nd * dim2);
    let ndgcb = ncoeff - 1;
    for nd in 0..ndimen {
        points[at(0, nd)] = courbe[ndgcb + nd * ncoeff];
        points[at(0, nd) + 1] = courbe[ndgcb + nd * ncoeff];
    }
    for nd in 0..ndimen {
        for j in 1..=iordre {
            points[at(j, nd)] = 0.0;
            points[at(j, nd) + 1] = 0.0;
        }
    }
    for nd in 0..ndimen {
        for ndeg in 1..=ndgcb {
            for i in (1..=iordre).rev() {
                points[at(i, nd)] = -points[at(i, nd)] + points[at(i - 1, nd)];
                points[at(i, nd) + 1] += points[at(i - 1, nd) + 1];
            }
            points[at(0, nd)] = -points[at(0, nd)] + courbe[ndgcb - ndeg + nd * ncoeff];
            points[at(0, nd) + 1] += courbe[ndgcb - ndeg + nd * ncoeff];
        }
    }
    if iordre > 1 {
        // mfac_: factorials.
        let mut fact = 1.0;
        for i in 2..=iordre {
            fact *= i as f64;
            for nd in 0..ndimen {
                points[at(i, nd)] *= fact;
                points[at(i, nd) + 1] *= fact;
            }
        }
    }
}

/// mmfmca8_: spreads a dense table `(ndimen, ncoefu, ncoefv)` into `(ndimax, ncfumx, ..)`.
pub(super) fn mmfmca8(ndimen: usize, ncoefu: usize, ncoefv: usize, ndimax: usize, ncfumx: usize, tabini: &[f64], tabres: &mut [f64]) {
    for k in 0..ncoefv {
        for j in 0..ncoefu {
            let (from, to) = ((j + k * ncoefu) * ndimen, (j + k * ncfumx) * ndimax);
            tabres[to..to + ndimen].copy_from_slice(&tabini[from..from + ndimen]);
        }
    }
}

/// mmfmca9_ on one table: packs `(ndimax, ncfumx, ..)` into the dense `(ndimen, ncoefu, ncoefv)`.
pub(super) fn mmfmca9(ndimax: usize, ncfumx: usize, ndimen: usize, ncoefu: usize, ncoefv: usize, table: &mut [f64]) {
    for k in 0..ncoefv {
        for j in 0..ncoefu {
            let from = (j + k * ncfumx) * ndimax;
            table.copy_within(from..from + ndimen, (j + k * ncoefu) * ndimen);
        }
    }
}

/// mmfmtb1_ on one table: transposes `(isize1, jsize1)` in place.
pub(super) fn mmfmtb1(isize1: usize, jsize1: usize, table: &mut [f64]) {
    let mut work = vec![0.0; isize1 * jsize1];
    for ii in 0..isize1 {
        for jj in 0..jsize1 {
            work[ii * jsize1 + jj] = table[ii + jj * isize1];
        }
    }
    table[..work.len()].copy_from_slice(&work);
}

/// The matrix from Jacobi's to the canonical base for a constraint order (`plgcan` of the common block MMJCOBI). The table
/// of PLib_JacobiPolynomial holds the same numbers up to the degree 49, the largest one that comes up here.
fn plgcan(ideriv: usize) -> &'static [f64] {
    match ideriv {
        0 => &data::TRANS_MATRIX_C0,
        1 => &data::TRANS_MATRIX_C1,
        _ => &data::TRANS_MATRIX_C2,
    }
}

/// mmjacan_: a polynomial from Jacobi's to the canonical base. `poljac(0:ndeg/2, 0:1)` holds the even and the odd terms,
/// `polcan(0:ndeg)`.
pub(super) fn mmjacan(ideriv: usize, ndeg: usize, poljac: &[f64], polcan: &mut [f64]) {
    let dim = ndeg / 2 + 1;
    let matrix = plgcan(ideriv);
    let row = |i: usize| i * 31 - (i + 1) * i / 2;
    for i in 0..=ndeg / 2 {
        let mut bid = 0.0;
        for j in i..=ndeg / 2 {
            bid += matrix[row(i) + j] * poljac[j];
        }
        polcan[i * 2] = bid;
    }
    if ndeg == 0 {
        return;
    }
    for i in 0..=(ndeg - 1) / 2 {
        let mut bid = 0.0;
        for j in i..=(ndeg - 1) / 2 {
            bid += matrix[496 + row(i) + j] * poljac[j + dim];
        }
        polcan[i * 2 + 1] = bid;
    }
}

/// mmjaccv_: `ndim` curves from Jacobi's to the canonical base. `crvlgd` and `crvcan` are `(0:ncoef-1, ndim)`.
pub(super) fn mmjaccv(ncoef: usize, ndim: usize, ider: usize, crvlgd: &[f64], crvcan: &mut [f64]) {
    let ndeg = ncoef - 1;
    let dim = ndeg / 2 + 1;
    let mut polaux = vec![0.0; 2 * dim];
    for nd in 0..ndim {
        let curve = &crvlgd[nd * ncoef..(nd + 1) * ncoef];
        for i in 0..=ndeg / 2 {
            polaux[i] = curve[2 * i];
        }
        if ndeg >= 1 {
            for i in 0..=(ndeg - 1) / 2 {
                polaux[i + dim] = curve[2 * i + 1];
            }
        }
        mmjacan(ider, ndeg, &polaux, &mut crvcan[nd * ncoef..(nd + 1) * ncoef]);
    }
}

/// mmmpocur_ for one dimension: the value of a polynomial with the coefficients `courbe` (Horner).
pub(super) fn mmmpocur(courbe: &[f64], tparam: f64) -> f64 {
    let Some((last, rest)) = courbe.split_last() else { return 0.0 };
    rest.iter().rev().fold(*last, |fu, c| fu * tparam + c)
}

/// mmrtptt_ and mma2roo_: the roots of Legendre's polynomial of an even degree, ascending.
pub(super) fn legendre_roots(degree: usize) -> Vec<f64> {
    let mut points = Vector::new(1, degree as i32);
    occt_math::gauss_points(degree as i32, &mut points);
    let half = degree / 2;
    let mut roots = vec![0.0; degree];
    for i in 0..half {
        // The table holds the positive roots from the largest to the smallest.
        let positive = points[(half - i) as i32];
        roots[half + i] = positive;
        roots[half - 1 - i] = -positive;
    }
    roots
}

/// mmtrpjj_ (mmtrpj2_, mmtrpj4_, mmtrpj6_): how many coefficients keep a curve in Jacobi's base within `epsi3d`, and the
/// error that the others make. `crvlgd(ncofmx, ndimen)`.
pub(super) fn mmtrpjj(ncofmx: usize, ndimen: usize, ncoeff: usize, epsi3d: f64, iordre: usize, crvlgd: &[f64]) -> (f64, usize) {
    let xmaxj = jacobi_maxima(iordre);
    let ia = 2 * (iordre + 1);
    let mut ncfnew = ia;
    let mut ycvmax = vec![0.0; ndimen];
    let mut epstrc = 0.0;
    let ncut = ia + 1;
    for i in (ncut..=ncoeff).rev() {
        let bidon = xmaxj[i - ncut];
        for nd in 0..ndimen {
            ycvmax[nd] += crvlgd[i - 1 + nd * ncofmx].abs() * bidon;
        }
        let error = mzsnorm(&ycvmax);
        if error > epsi3d {
            ncfnew = i;
            break;
        }
        epstrc = error;
    }
    if ncfnew == ia {
        for i in (2..=ia).rev() {
            let mut bid = 0.0;
            for nd in 0..ndimen {
                bid += crvlgd[i - 1 + nd * ncofmx].abs();
            }
            if bid > EPS1 {
                return (epstrc, i);
            }
        }
        ncfnew = 1;
    }
    (epstrc, ncfnew)
}

/// pow__di: `x` to an integer power by repeated multiplication.
pub(super) fn pow_di(x: f64, n: usize) -> f64 {
    let mut result = 1.0;
    for _ in 0..n {
        result *= x;
    }
    result
}

/// mzsnorm_: the length of a vector, scaled by its largest coordinate when that is not below 1.
pub(super) fn mzsnorm(vecteu: &[f64]) -> f64 {
    let mut irmax = 0;
    for i in 1..vecteu.len() {
        if vecteu[irmax].abs() < vecteu[i].abs() {
            irmax = i;
        }
    }
    let mut xsom = 0.0;
    if vecteu[irmax].abs() < 1.0 {
        for v in vecteu {
            xsom += v * v;
        }
        return xsom.sqrt();
    }
    for (i, v) in vecteu.iter().enumerate() {
        if i == irmax {
            xsom += 1.0;
        } else {
            let d = v / vecteu[irmax];
            xsom += d * d;
        }
    }
    vecteu[irmax].abs() * xsom.sqrt()
}
