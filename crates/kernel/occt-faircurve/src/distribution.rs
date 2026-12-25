// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1996-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `FairCurve_DistributionOfEnergy` and its classes for a batten: the energy at one parameter of the curve, with its
//! first and second derivatives by the poles.
//!
//! The C++ shares the poles with the energy through a handle. Here they come with each call.

use occt_bspl::bsplclib::eval_bspline_basis;
use occt_gp::{Pnt2d, XY};
use occt_math::function::FunctionSet;
use occt_math::Vector;

/// `FairCurve_BattenLaw`: the height of the batten along it.
#[derive(Clone, Copy)]
pub(crate) struct BattenLaw {
    middle_heigth: f64,
    geometric_slope: f64,
    length_sliding: f64,
}

impl BattenLaw {
    pub fn new(heigth: f64, slope: f64, sliding: f64) -> Self {
        Self { middle_heigth: heigth, geometric_slope: slope, length_sliding: sliding }
    }

    /// `Value(T, THeigth)`: the height, and whether there is any.
    pub fn value(&self, t: f64) -> (f64, bool) {
        let heigth = self.middle_heigth + (t - 0.5) * self.geometric_slope * self.length_sliding;
        (heigth, heigth > 0.0)
    }
}

/// `FairCurve_DistributionOfEnergy`: what the energies have in common.
#[derive(Clone)]
pub(crate) struct Distribution {
    bspl_order: i32,
    flat_knots: Vec<f64>,
    nb_poles: i32,
    derivative_order: i32,
    nb_equa: i32,
    nb_val_aux: i32,
}

impl Distribution {
    pub fn new(bspl_order: i32, flat_knots: &[f64], nb_poles: i32, derivative_order: i32, nb_val_aux: i32) -> Self {
        let mut d =
            Self { bspl_order, flat_knots: flat_knots.to_vec(), nb_poles, derivative_order, nb_equa: 1, nb_val_aux };
        d.set_derivative_order(derivative_order);
        d
    }

    /// `SetDerivativeOrder(DerivativeOrder)`.
    pub fn set_derivative_order(&mut self, derivative_order: i32) {
        self.nb_equa = 1;
        if derivative_order >= 1 {
            self.nb_equa += 2 * self.nb_poles + self.nb_val_aux;
        }
        if derivative_order >= 2 {
            self.nb_equa += (self.nb_equa - 1) * self.nb_equa / 2;
        }
        self.derivative_order = derivative_order;
    }

    /// The derivatives of the functions that are not zero at `t` up to `order`, and the index of the pole before the
    /// first of them.
    fn basis(&self, order: i32, t: f64) -> Option<(Basis, i32)> {
        let cols = self.bspl_order as usize;
        let mut base = vec![0.0; (order as usize + 2) * cols];
        let first_non_zero = eval_bspline_basis(order, self.bspl_order, &self.flat_knots, t, false, &mut base, cols).ok()?;
        Some((Basis { base, cols }, first_non_zero - 1))
    }
}

/// `Base(Row, Col)`, from 1.
struct Basis {
    base: Vec<f64>,
    cols: usize,
}

impl Basis {
    fn at(&self, row: usize, col: i32) -> f64 {
        self.base[(row - 1) * self.cols + col as usize - 1]
    }

    /// The derivative of the curve that is in this row.
    fn derivative(&self, row: usize, poles: &[Pnt2d], last_zero: i32) -> XY {
        let mut c = XY::new(0.0, 0.0);
        for ii in 1..=self.cols as i32 {
            c += self.at(row, ii) * poles[(ii + last_zero - 1) as usize].xy();
        }
        c
    }
}

/// An energy at one parameter.
pub(crate) trait Density {
    fn distribution(&self) -> &Distribution;
    fn density(&self, t: f64, poles: &[Pnt2d], out: &mut Vector) -> bool;
}

/// An energy on the poles as they are now.
pub(crate) struct OnPoles<'a, D>(pub &'a D, pub &'a [Pnt2d]);

impl<D: Density> FunctionSet for OnPoles<'_, D> {
    fn nb_variables(&self) -> i32 {
        1
    }
    fn nb_equations(&self) -> i32 {
        self.0.distribution().nb_equa
    }
    fn value(&mut self, x: &Vector, f: &mut Vector) -> bool {
        self.0.density(x[x.lower()], self.1, f)
    }
}

/// `FairCurve_DistributionOfTension`: the energy of the batten that is pulled long.
pub(crate) struct Tension {
    pub base: Distribution,
    length_sliding: f64,
    law: BattenLaw,
}

impl Tension {
    /// The `Uniform` of the C++ is for `FairCurve_EnergyOfMVC` alone.
    pub fn new(base: Distribution, length_sliding: f64, law: BattenLaw) -> Self {
        Self { base, length_sliding, law }
    }

    /// `SetLengthSliding(LengthSliding)`.
    pub fn set_length_sliding(&mut self, length_sliding: f64) {
        self.length_sliding = length_sliding;
    }
}

impl Density for Tension {
    fn distribution(&self) -> &Distribution {
        &self.base
    }

    fn density(&self, t: f64, poles: &[Pnt2d], f_tension: &mut Vector) -> bool {
        f_tension.init(0.0);
        let d = &self.base;
        let Some((base, last_zero)) = d.basis(1, t) else { return false };
        let first_non_zero = 2 * last_zero + 1;

        // (0.1) evaluation of CPrim
        let c_prim = base.derivative(2, poles, last_zero);

        // (1) evaluation of the local tension
        let norme_c_prim = c_prim.modulus();
        let (hauteur, ok) = self.law.value(t);
        if !ok {
            return false;
        }
        let length = self.length_sliding;
        let difference = norme_c_prim - length;
        let low = f_tension.lower();
        f_tension[low] = hauteur * (difference * difference) / length;

        if d.derivative_order < 1 {
            return true;
        }
        // (2) evaluation of the gradient of the local tension
        let order = d.bspl_order;
        let mut grad_difference = Vector::new(1, 2 * order + d.nb_val_aux);
        let xaux = c_prim.x() / norme_c_prim;
        let yaux = c_prim.y() / norme_c_prim;
        let facteur = 2.0 * hauteur * difference / length;

        let mut kk = low + first_non_zero;
        let mut jj = 1;
        for ii in 1..=order {
            grad_difference[jj] = base.at(2, ii) * xaux;
            f_tension[kk] = facteur * grad_difference[jj];
            jj += 1;
            grad_difference[jj] = base.at(2, ii) * yaux;
            f_tension[kk + 1] = facteur * grad_difference[jj];
            jj += 1;
            kk += 2;
        }
        let mut last_gradient_index = low + 2 * d.nb_poles;
        if d.nb_val_aux == 1 {
            last_gradient_index += 1;
            let upper = grad_difference.upper();
            let ratio = norme_c_prim / length;
            grad_difference[upper] = 1.0 - ratio * ratio;
            f_tension[last_gradient_index] = hauteur * grad_difference[upper];
        }

        if d.derivative_order < 2 {
            return true;
        }
        // (3) evaluation of the Hessian of the local tension
        let facteur_x = difference * (1.0 - xaux * xaux) / norme_c_prim;
        let facteur_y = difference * (1.0 - yaux * yaux) / norme_c_prim;
        let facteur_xy = -difference * xaux * yaux / norme_c_prim;
        let facteur = 2.0 * hauteur / length;
        let grad = &grad_difference;

        let mut kk = first_non_zero;
        let mut k2 = last_gradient_index + (kk - 1) * kk / 2;
        for ii in (2..=2 * order).step_by(2) {
            let mut k1 = k2 + first_non_zero;
            k2 = k1 + kk;
            kk += 2;
            for jj in (2..ii).step_by(2) {
                let produit = base.at(2, ii / 2) * base.at(2, jj / 2);
                // derivation by XiXj
                f_tension[k1] = facteur * (grad[ii - 1] * grad[jj - 1] + facteur_x * produit);
                k1 += 1;
                // derivation by YiXj
                f_tension[k1] = facteur * (grad[ii] * grad[jj - 1] + facteur_xy * produit);
                k1 += 1;
                // derivation by XiYj
                f_tension[k2] = facteur * (grad[ii - 1] * grad[jj] + facteur_xy * produit);
                k2 += 1;
                // derivation by YiYj
                f_tension[k2] = facteur * (grad[ii] * grad[jj] + facteur_y * produit);
                k2 += 1;
            }
            // case where jj = ii: triangular fill
            let b = base.at(2, ii / 2);
            let produit = b * b;
            f_tension[k1] = facteur * (grad[ii - 1] * grad[ii - 1] + facteur_x * produit);
            f_tension[k2] = facteur * (grad[ii] * grad[ii - 1] + facteur_xy * produit);
            k2 += 1;
            f_tension[k2] = facteur * (grad[ii] * grad[ii] + facteur_y * produit);
        }
        if d.nb_val_aux == 1 {
            let facteur_x = -2.0 * c_prim.x() * hauteur / (length * length);
            let facteur_y = -2.0 * c_prim.y() * hauteur / (length * length);
            let ii = last_gradient_index - low;
            let mut kk = last_gradient_index + (ii - 1) * ii / 2 + first_non_zero;
            for ii in 1..=order {
                f_tension[kk] = facteur_x * base.at(2, ii);
                kk += 1;
                f_tension[kk] = facteur_y * base.at(2, ii);
                kk += 1;
            }
            let upper = f_tension.upper();
            let ratio = norme_c_prim / length;
            f_tension[upper] = 2.0 * hauteur * (ratio * ratio) / length;
        }
        true
    }
}

/// `FairCurve_DistributionOfSagging`: the energy of the batten that is bent.
pub(crate) struct Sagging {
    pub base: Distribution,
    law: BattenLaw,
}

impl Sagging {
    pub fn new(base: Distribution, law: BattenLaw) -> Self {
        Self { base, law }
    }
}

impl Density for Sagging {
    fn distribution(&self) -> &Distribution {
        &self.base
    }

    fn density(&self, t: f64, poles: &[Pnt2d], flexion: &mut Vector) -> bool {
        flexion.init(0.0);
        let d = &self.base;
        let Some((base, last_zero)) = d.basis(2, t) else { return false };
        let first_non_zero = 2 * last_zero + 1;

        // (0.1) evaluation of CPrim and CSecn
        let c_prim = base.derivative(2, poles, last_zero);
        let c_secn = base.derivative(3, poles, last_zero);

        // (1) evaluation of the local sagging = W*W
        let norme_c_prim = c_prim.modulus();
        let inv_norme_c_prim = 1.0 / norme_c_prim;
        let numerateur = c_prim.crossed(c_secn);
        let denominateur = norme_c_prim.powf(2.5);
        let (hauteur, ok) = self.law.value(t);
        if !ok {
            return false;
        }
        let mesure = hauteur.powf(3.0) / 12.0;
        let w_val = numerateur / denominateur;
        let low = flexion.lower();
        flexion[low] = mesure * (w_val * w_val);

        if d.derivative_order < 1 {
            return true;
        }
        // (2) evaluation of the gradient of the local sagging
        let order = d.bspl_order;
        let nb = 2 * order + d.nb_val_aux;
        let mut w_grad = Vector::with_value(1, nb, 0.0);
        let mut num_grad = Vector::with_value(1, nb, 0.0);
        let mut grad_norme = Vector::with_value(1, nb, 0.0);
        let mut numdu_grad = Vector::with_value(1, nb, 0.0);
        let (x_prim, y_prim) = c_prim.coord();
        let (x_secn, y_secn) = c_secn.coord();
        let inv_denominateur = 1.0 / denominateur;
        let facteur = 2.0 * mesure * w_val;
        let aux = 2.5 * numerateur * inv_norme_c_prim;
        let mut kk = low + first_non_zero;
        let mut jj = 1;
        for ii in 1..=order {
            // (2.1) derivation by X
            num_grad[jj] = y_secn * base.at(2, ii) - y_prim * base.at(3, ii);
            grad_norme[jj] = x_prim * base.at(2, ii) * inv_norme_c_prim;
            numdu_grad[jj] = num_grad[jj] - aux * grad_norme[jj];
            w_grad[jj] = inv_denominateur * numdu_grad[jj];
            flexion[kk] = facteur * w_grad[jj];
            jj += 1;

            // (2.2) derivation by Y
            num_grad[jj] = -x_secn * base.at(2, ii) + x_prim * base.at(3, ii);
            grad_norme[jj] = y_prim * base.at(2, ii) * inv_norme_c_prim;
            numdu_grad[jj] = num_grad[jj] - aux * grad_norme[jj];
            w_grad[jj] = inv_denominateur * numdu_grad[jj];
            flexion[kk + 1] = facteur * w_grad[jj];
            jj += 1;
            kk += 2;
        }
        // (2.3) the sliding has no part in it
        let last_gradient_index = low + 2 * d.nb_poles + i32::from(d.nb_val_aux == 1);

        if d.derivative_order < 2 {
            return true;
        }
        // (3) evaluation of the Hessian of the local sagging
        let (xn, yn) = (x_prim * inv_norme_c_prim, y_prim * inv_norme_c_prim);
        let facteur_x = (1.0 - xn * xn) * inv_norme_c_prim;
        let facteur_y = (1.0 - yn * yn) * inv_norme_c_prim;
        let facteur_xy = -xn * yn * inv_norme_c_prim;
        let facteur_w = w_val * inv_norme_c_prim;
        let facteur = 2.0 * mesure;

        let mut kk = first_non_zero;
        let mut k2 = last_gradient_index + (kk - 1) * kk / 2;
        for ii in (2..=2 * order).step_by(2) {
            let i2 = ii / 2;
            let mut k1 = k2 + first_non_zero;
            k2 = k1 + kk;
            kk += 2;
            for jj in (2..ii).step_by(2) {
                let j2 = jj / 2;
                let produit = base.at(2, i2) * base.at(2, j2);
                let n_seconde = base.at(2, i2) * base.at(3, j2) - base.at(3, i2) * base.at(2, j2);

                // derivation by XiXj
                let d_seconde = facteur_x * produit;
                let aux = num_grad[ii - 1] * grad_norme[jj - 1]
                    - 2.5 * (num_grad[jj - 1] * grad_norme[ii - 1] + d_seconde * numerateur);
                let v_intermed = inv_denominateur * (aux - 3.5 * grad_norme[jj - 1] * numdu_grad[ii - 1]);
                flexion[k1] = facteur * (w_grad[ii - 1] * w_grad[jj - 1] + facteur_w * v_intermed);
                k1 += 1;

                // derivation by XiYj
                let d_seconde = facteur_xy * produit;
                let aux = norme_c_prim * n_seconde + num_grad[ii - 1] * grad_norme[jj]
                    - 2.5 * (num_grad[jj] * grad_norme[ii - 1] + d_seconde * numerateur);
                let v_intermed = inv_denominateur * (aux - 3.5 * grad_norme[jj] * numdu_grad[ii - 1]);
                flexion[k1] = facteur * (w_grad[ii - 1] * w_grad[jj] + facteur_w * v_intermed);
                k1 += 1;

                // derivation by YiXj
                let aux = -norme_c_prim * n_seconde + num_grad[ii] * grad_norme[jj - 1]
                    - 2.5 * (num_grad[jj - 1] * grad_norme[ii] + d_seconde * numerateur);
                let v_intermed = inv_denominateur * (aux - 3.5 * grad_norme[jj - 1] * numdu_grad[ii]);
                flexion[k2] = facteur * (w_grad[ii] * w_grad[jj - 1] + facteur_w * v_intermed);
                k2 += 1;

                // derivation by YiYj
                let d_seconde = facteur_y * produit;
                let aux = num_grad[ii] * grad_norme[jj]
                    - 2.5 * (num_grad[jj] * grad_norme[ii] + d_seconde * numerateur);
                let v_intermed = inv_denominateur * (aux - 3.5 * grad_norme[jj] * numdu_grad[ii]);
                flexion[k2] = facteur * (w_grad[ii] * w_grad[jj] + facteur_w * v_intermed);
                k2 += 1;
            }

            // case where jj = ii: triangular fill
            let b = base.at(2, i2);
            let produit = b * b;

            // derivation by XiXi
            let d_seconde = facteur_x * produit;
            let aux = -1.5 * num_grad[ii - 1] * grad_norme[ii - 1] - 2.5 * d_seconde * numerateur;
            let v_intermed = inv_denominateur * (aux - 3.5 * grad_norme[ii - 1] * numdu_grad[ii - 1]);
            flexion[k1] = facteur * (w_grad[ii - 1] * w_grad[ii - 1] + facteur_w * v_intermed);
            // derivation by XiYi
            let d_seconde = facteur_xy * produit;
            let aux = num_grad[ii - 1] * grad_norme[ii]
                - 2.5 * (num_grad[ii] * grad_norme[ii - 1] + d_seconde * numerateur);
            let v_intermed = inv_denominateur * (aux - 3.5 * grad_norme[ii] * numdu_grad[ii - 1]);
            flexion[k2] = facteur * (w_grad[ii] * w_grad[ii - 1] + facteur_w * v_intermed);
            k2 += 1;

            // derivation by YiYi
            let d_seconde = facteur_y * produit;
            let aux = -1.5 * num_grad[ii] * grad_norme[ii] - 2.5 * d_seconde * numerateur;
            let v_intermed = inv_denominateur * (aux - 3.5 * grad_norme[ii] * numdu_grad[ii]);
            flexion[k2] = facteur * (w_grad[ii] * w_grad[ii] + facteur_w * v_intermed);
        }
        true
    }
}
