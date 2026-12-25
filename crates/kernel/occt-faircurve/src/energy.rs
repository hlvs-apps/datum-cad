// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1996-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `FairCurve_Energy` and `FairCurve_EnergyOfBatten`: what a batten minimises, as a function of the poles that are free.

use occt_gp::{sin_cos, Pnt2d, Vec2d, XY};
use occt_math::function::{MultipleVarFunction, MultipleVarFunctionWithGradient, MultipleVarFunctionWithHessian};
use occt_math::integration::GaussSetIntegration;
use occt_math::{IntegerVector, Matrix, Vector};

use crate::batten::AnalysisCode;
use crate::distribution::{BattenLaw, Distribution, OnPoles, Sagging, Tension};

fn pow2(x: f64) -> f64 {
    x * x
}

/// `FairCurve_Energy`: the variables of the energy. The first and the last pole stay; with a given direction the next
/// pole moves on a line, with a given curvature the one after it depends on that pole. With `with_aux_value` the last
/// variable is the length of the batten.
pub(crate) struct Energy {
    /// `Poles(I)` with `I` from 1 is `poles[I - 1]`.
    pub poles: Vec<Pnt2d>,
    contr_order1: i32,
    contr_order2: i32,
    with_aux_value: i32,
    nb_var: i32,
    nb_values: i32,
    linear_form: [XY; 2],
    quad_form: [XY; 2],
}

impl Energy {
    pub fn new(
        poles: Vec<Pnt2d>,
        contr_order1: i32,
        contr_order2: i32,
        with_aux_value: bool,
        angle1: f64,
        angle2: f64,
        degree: i32,
        curvature1: f64,
        curvature2: f64,
    ) -> Self {
        let nb = poles.len() as i32;
        let aux = i32::from(with_aux_value);
        let (s1, c1) = sin_cos(angle1);
        let (s2, c2) = sin_cos(angle2);
        let k = f64::from(degree) / f64::from(degree - 1);
        Self {
            poles,
            contr_order1,
            contr_order2,
            with_aux_value: aux,
            nb_var: 2 * (nb - 2) - contr_order2 - contr_order1 + aux,
            nb_values: 2 * nb + aux,
            linear_form: [XY::new(c1, s1), XY::new(-c2, s2)],
            quad_form: [k * curvature1 * XY::new(-s1, c1), k * curvature2 * XY::new(s2, c2)],
        }
    }

    fn nb_poles(&self) -> i32 {
        self.poles.len() as i32
    }

    /// `Indice(i, j)`: where the second derivative by the values `i` and `j` is.
    fn indice(&self, i: i32, j: i32) -> i32 {
        self.nb_values + j + i * (i - 1) / 2
    }

    /// The distance of the first two poles.
    fn lambda0(&self) -> f64 {
        self.poles[0].distance(&self.poles[1])
    }

    /// The distance of the last two poles.
    fn lambda1(&self) -> f64 {
        let n = self.poles.len();
        self.poles[n - 1].distance(&self.poles[n - 2])
    }

    /// `Gradient1(Vect, Grad)`: from the derivatives by the coordinates of all poles to those by the variables.
    fn gradient1(&self, vect: &Vector, grad: &mut Vector) {
        let (l0, l1, q0, q1) = (self.linear_form[0], self.linear_form[1], self.quad_form[0], self.quad_form[1]);
        let (mut deb_g, mut fin_g) = (grad.lower(), grad.upper());
        let mut vdeb = 3;
        let vfin = 2 * self.nb_poles() - 2;

        // .... by calculation
        if self.contr_order1 >= 1 {
            grad[deb_g] = l0.dot(XY::new(vect[vdeb], vect[vdeb + 1]));
            vdeb += 2;
            deb_g += 1;
        }
        if self.contr_order1 == 2 {
            let d_pole = XY::new(vect[vdeb], vect[vdeb + 1]);
            grad[deb_g - 1] += (l0 + 2.0 * self.lambda0() * q0).dot(d_pole);
            grad[deb_g] = l0.dot(d_pole);
            vdeb += 2;
            deb_g += 1;
        }
        if self.with_aux_value == 1 {
            grad[fin_g] = vect[2 * self.nb_poles() + 1];
            fin_g -= 1;
        }
        if self.contr_order2 >= 1 {
            grad[fin_g] = l1.dot(XY::new(vect[vfin - 1], vect[vfin]));
            fin_g -= 1;
        }
        if self.contr_order2 == 2 {
            let d_pole = XY::new(vect[vfin - 3], vect[vfin - 2]);
            grad[fin_g] = grad[fin_g + 1] + (l1 + 2.0 * self.lambda1() * q1).dot(d_pole);
            grad[fin_g + 1] = l1.dot(d_pole);
            fin_g -= 1;
        }
        // ... by recopy
        for ii in deb_g..=fin_g {
            grad[ii] = vect[vdeb];
            vdeb += 1;
        }
    }

    /// `Hessian1(Vect, H)`: the same for the second derivatives.
    fn hessian1(&self, vect: &Vector, h: &mut Matrix) {
        let (l0, l1, q0, q1) = (self.linear_form[0], self.linear_form[1], self.quad_form[0], self.quad_form[1]);
        let (order1, order2, aux, nb_var) = (self.contr_order1, self.contr_order2, self.with_aux_value, self.nb_var);
        let indice = |i, j| self.indice(i, j);
        let vdeb = 3 + 2 * order1;
        let vfin = 2 * self.nb_poles() - 2 * (order2 + 1);
        let vup = 2 * self.nb_poles() + aux;
        let deb_h = 1 + order1;
        let fin_h = nb_var - aux - order2;
        let (cos0, sin0, cos_sin0) = (pow2(l0.x()), pow2(l0.y()), 2.0 * l0.x() * l0.y());
        let (cos1, sin1, cos_sin1) = (pow2(l1.x()), pow2(l1.y()), 2.0 * l1.x() * l1.y());
        let lambda0 = if order1 >= 1 { self.lambda0() } else { 0.0 };
        let lambda1 = if order2 >= 1 { self.lambda1() } else { 0.0 };

        if order1 >= 1 {
            // calculate the left lambda column
            let jj = vdeb - 2 * order1;
            let kk = indice(jj, jj); // X2X2
            let ii = indice(jj + 1, jj); // X2Y2
            h[(1, 1)] = cos0 * vect[kk] + cos_sin0 * vect[ii] + sin0 * vect[ii + 1];

            if order1 >= 2 {
                let laux = l0 + 2.0 * lambda0 * q0;
                let jj = vdeb - 2 * (order1 - 1);
                let kk = indice(jj, jj - 2); // X1X2
                let ii = indice(jj + 1, jj - 2); // X1Y2
                let a = XY::new(vect[kk + 2], vect[ii + 3]);

                h[(1, 1)] += 2.0
                    * ((q0.x() * vect[5] + q0.y() * vect[6])
                        + (laux.x() * (l0.x() * vect[kk] + l0.y() * vect[kk + 1])
                            + laux.y() * (l0.x() * vect[ii] + l0.y() * vect[ii + 1]))
                        + laux.x() * laux.y() * vect[ii + 2])
                    + (pow2(laux.x()) * vect[kk + 2] + pow2(laux.y()) * vect[ii + 3]);

                h[(2, 1)] = (cos0 * vect[kk] + cos_sin0 * (vect[ii] + vect[kk + 1]) / 2.0 + sin0 * vect[ii + 1])
                    + laux.dot(l0.multiplied_xy(a))
                    + (laux.x() * l0.y() + laux.y() * l0.x()) * vect[ii + 2];
            }

            if aux == 1 {
                let kk = indice(vup, vdeb - 2 * order1);
                h[(nb_var, 1)] = l0.x() * vect[kk] + l0.y() * vect[kk + 1];
            }

            if order2 >= 1 {
                h[(nb_var - aux, 1)] = 0.0; // correct if there are less than 3 nodes
                if order2 == 2 {
                    h[(nb_var - aux - 1, 1)] = 0.0;
                }
            }

            let mut vk = vdeb;
            let mut kk = indice(vk, vdeb - 2 * order1);
            for ii in deb_h..=fin_h {
                h[(ii, 1)] = l0.x() * vect[kk] + l0.y() * vect[kk + 1];
                kk += vk;
                vk += 1;
            }
        }

        // calculate the left line mu
        if order1 >= 2 {
            let jj = vdeb - 2 * (order1 - 1);
            let kk = indice(jj, jj); // X3X3
            let ii = indice(jj + 1, jj); // X3Y3
            h[(2, 2)] = cos0 * vect[kk] + cos_sin0 * vect[ii] + sin0 * vect[ii + 1];

            if aux == 1 {
                let kk = indice(vup, vdeb - 2 * (order1 - 1));
                let pole = XY::new(vect[kk], vect[kk + 1]);
                h[(nb_var, 1)] += (l0 + 2.0 * lambda0 * q0).dot(pole);
                h[(nb_var, 2)] = l0.x() * vect[kk] + l0.y() * vect[kk + 1];
            }

            if order2 >= 1 {
                h[(nb_var - aux, 2)] = 0.0; // correct if there are less than 3 nodes
                if order2 == 2 {
                    h[(nb_var - aux - 1, 2)] = 0.0;
                }
            }
            let mut vk = vdeb;
            let (xaux, yaux) = (l0 + 2.0 * lambda0 * q0).coord();
            let mut kk = indice(vk, vdeb - 2 * order1 + 2);
            for ii in deb_h..=fin_h {
                h[(ii, 2)] = l0.x() * vect[kk] + l0.y() * vect[kk + 1];
                h[(ii, 1)] += xaux * vect[kk] + yaux * vect[kk + 1];
                kk += vk;
                vk += 1;
            }
        }

        // calculate the right lambda line
        if order2 >= 1 {
            let jj = fin_h + 1;
            let vk = vfin + 2 * order2 - 1;
            let mut kk = indice(vk, vdeb);
            for ii in deb_h..=fin_h {
                h[(jj, ii)] = l1.x() * vect[kk] + l1.y() * vect[kk + vk];
                kk += 1;
            }

            let kk = indice(vk, vk);
            h[(jj, jj)] = cos1 * vect[kk] + cos_sin1 * vect[kk + vk] + sin1 * vect[kk + vk + 1];

            if order2 >= 2 {
                let laux = l1 + 2.0 * lambda1 * q1;
                let jj = vfin + 2 * order2 - 3;
                let kk = indice(jj + 2, jj); // Xn-1Xn-2
                let ii = indice(jj + 3, jj); // Yn-1Xn-2
                let ll = indice(jj, jj);

                h[(fin_h + 1, fin_h + 1)] += 2.0
                    * ((q1.x() * vect[jj] + q1.y() * vect[jj + 1])
                        + (laux.x() * (l1.x() * vect[kk] + l1.y() * vect[ii])
                            + laux.y() * (l1.x() * vect[kk + 1] + l1.y() * vect[ii + 1]))
                        + laux.x() * laux.y() * vect[ll + jj])
                    + (pow2(laux.x()) * vect[ll] + pow2(laux.y()) * vect[ll + jj + 1]);

                h[(fin_h + 2, fin_h + 1)] =
                    cos1 * vect[kk] + cos_sin1 * (vect[ii] + vect[kk + 1]) / 2.0 + sin1 * vect[ii + 1];
                let a = XY::new(vect[ll], vect[ll + jj + 1]);
                h[(fin_h + 2, fin_h + 1)] += laux.dot(l1.multiplied_xy(a))
                    + (laux.x() * l1.y() + laux.y() * l1.x()) * vect[ll + jj];
            }
        }

        // calculate the right line mu
        if order2 >= 2 {
            let jj = fin_h + 2;
            let vk = vfin + 2 * order2 - 3;
            let mut kk = indice(vk, vdeb);
            let (xaux, yaux) = (l1 + 2.0 * lambda1 * q1).coord();
            for ii in deb_h..=fin_h {
                h[(jj, ii)] = l1.x() * vect[kk] + l1.y() * vect[kk + vk];
                // update the right line Lambda
                h[(jj - 1, ii)] += xaux * vect[kk] + yaux * vect[kk + vk];
                kk += 1;
            }
            let kk = indice(vk, vk);
            let ii = indice(vk + 1, vk);
            h[(jj, jj)] = cos1 * vect[kk] + cos_sin1 * vect[ii] + sin1 * vect[ii + 1];
        }

        // calculate the Auxiliary Variable line
        if aux == 1 {
            let mut kk = indice(vup, vdeb);
            for ii in deb_h..=fin_h {
                h[(nb_var, ii)] = vect[kk];
                kk += 1;
            }

            if order2 >= 1 {
                let kk = indice(vup, vfin + 2 * order2 - 1);
                h[(nb_var, fin_h + 1)] = l1.x() * vect[kk] + l1.y() * vect[kk + 1];
            }
            if order2 >= 2 {
                let kk = indice(vup, vfin + 2 * order2 - 3);
                let pole = XY::new(vect[kk], vect[kk + 1]);
                h[(nb_var, fin_h + 1)] += (l1 + 2.0 * lambda1 * q1).dot(pole);
                h[(nb_var, fin_h + 2)] = l1.dot(pole);
            }
            let up = h.upper_row();
            h[(up, up)] = vect[indice(vup, vup)];
        }

        // recopy the internal block
        let mut kk = indice(vdeb, vdeb);
        for ii in deb_h..=fin_h {
            for jj in deb_h..=ii {
                h[(ii, jj)] = vect[kk];
                kk += 1;
            }
            kk += vdeb - 1;
        }
        // symmetry
        for ii in h.lower_row()..=h.upper_row() {
            for jj in ii + 1..=h.upper_row() {
                h[(ii, jj)] = h[(jj, ii)];
            }
        }
    }

    /// `Variable(X)`: the variables from the poles. The length is not set here.
    fn variable(&self, x: &mut Vector) {
        let n = self.poles.len();
        let mut index_deb1 = 1;
        let mut index_deb2 = x.lower();
        let mut index_fin1 = n - 1;
        let mut index_fin2 = x.upper() - self.with_aux_value;

        // calculation of variables of constraints
        if self.contr_order1 >= 1 {
            x[index_deb2] = self.lambda0();
            index_deb1 += 1;
            index_deb2 += 1;
        }
        if self.contr_order1 == 2 {
            let b1b2 = Vec2d::from_points(&self.poles[1], &self.poles[2]);
            x[index_deb2] = b1b2.xy().dot(self.linear_form[0]);
            index_deb1 += 1;
            index_deb2 += 1;
        }
        if self.contr_order2 == 2 {
            let bn2bn1 = Vec2d::from_points(&self.poles[n - 3], &self.poles[n - 2]);
            x[index_fin2] = bn2bn1.reversed().xy().dot(self.linear_form[1]);
            index_fin1 -= 1;
            index_fin2 -= 1;
        }
        if self.contr_order2 >= 1 {
            x[index_fin2] = self.lambda1();
            index_fin1 -= 1;
        }

        // copy poles to variables
        for pole in self.poles.get(index_deb1..index_fin1).unwrap_or_default() {
            x[index_deb2] = pole.x();
            x[index_deb2 + 1] = pole.y();
            index_deb2 += 2;
        }
    }

    /// `ComputePoles(X)`: the poles from the variables.
    fn compute_poles(&mut self, x: &Vector) {
        let n = self.poles.len();
        let mut index_deb1 = 1;
        let mut index_deb2 = x.lower();
        let mut index_fin1 = n - 1;
        let mut index_fin2 = x.upper() - self.with_aux_value;

        if self.contr_order1 >= 1 {
            index_deb1 += 1;
            index_deb2 += 1;
            self.poles[1] = self.pole_g1(0, x[1], &self.poles[0]);
        }
        if self.contr_order1 == 2 {
            index_deb1 += 1;
            index_deb2 += 1;
            self.poles[2] = self.pole_g2(0, x[1], x[2], &self.poles[0]);
        }
        if self.contr_order2 == 2 {
            index_fin1 -= 1;
            index_fin2 -= 1;
            self.poles[n - 3] = self.pole_g2(1, x[index_fin2], x[index_fin2 + 1], &self.poles[n - 1]);
        }
        if self.contr_order2 >= 1 {
            index_fin1 -= 1;
            self.poles[n - 2] = self.pole_g1(1, x[index_fin2], &self.poles[n - 1]);
        }

        // recopy others
        for pole in self.poles.get_mut(index_deb1..index_fin1).unwrap_or_default() {
            pole.set_x(x[index_deb2]);
            pole.set_y(x[index_deb2 + 1]);
            index_deb2 += 2;
        }
    }

    /// `ComputePolesG1(Side, Lambda, P1, P2)`.
    fn pole_g1(&self, side: usize, lambda: f64, p1: &Pnt2d) -> Pnt2d {
        Pnt2d::from_xy(p1.xy() + self.linear_form[side] * lambda)
    }

    /// `ComputePolesG2(Side, Lambda, Rho, P1, P2)`.
    fn pole_g2(&self, side: usize, lambda: f64, rho: f64, p1: &Pnt2d) -> Pnt2d {
        let linear = self.linear_form[side] * (lambda + rho);
        Pnt2d::from_xy(p1.xy() + linear + self.quad_form[side] * (lambda * lambda))
    }
}

/// `FairCurve_EnergyOfBatten`: the energy of a batten that is pulled long and bent.
pub(crate) struct EnergyOfBatten {
    pub energy: Energy,
    length_sliding: f64,
    original_sliding: f64,
    tension: Tension,
    sagging: Sagging,
    status: AnalysisCode,
}

impl EnergyOfBatten {
    pub fn new(
        bspl_order: i32,
        flat_knots: &[f64],
        poles: Vec<Pnt2d>,
        contr_order1: i32,
        contr_order2: i32,
        law: BattenLaw,
        length_sliding: f64,
        free_sliding: bool,
        angle1: f64,
        angle2: f64,
    ) -> Self {
        let d = Distribution::new(bspl_order, flat_knots, poles.len() as i32, 1, i32::from(free_sliding));
        Self {
            energy: Energy::new(poles, contr_order1, contr_order2, free_sliding, angle1, angle2, 2, 0.0, 0.0),
            length_sliding,
            original_sliding: length_sliding,
            tension: Tension::new(d.clone(), length_sliding, law),
            sagging: Sagging::new(d, law),
            status: AnalysisCode::Ok,
        }
    }

    /// `Status()`.
    pub fn status(&self) -> AnalysisCode {
        self.status
    }

    /// `Variable(X)`: the variables as they are now.
    pub fn variable(&self, x: &mut Vector) {
        self.energy.variable(x);
        if self.energy.with_aux_value == 1 {
            let up = x.upper();
            x[up] = self.length_sliding;
        }
    }

    /// `ComputePoles(X)`.
    fn compute_poles(&mut self, x: &Vector) {
        self.energy.compute_poles(x);
        if self.energy.with_aux_value == 1 {
            self.length_sliding = x[x.upper()];
        }
    }

    /// `Compute(DerivativeOrder, Result)`: the energy and its derivatives by the coordinates of all poles and the length.
    ///
    /// The laws of the tension and the sagging keep the first length: `SetSliding` of the C++ changes a third copy that
    /// nobody reads.
    fn compute(&mut self, derivative_order: i32, result: &mut Vector) -> bool {
        // A guard against lengths of sliding that are too exotic
        self.status = AnalysisCode::Ok;
        if self.length_sliding > 10.0 * self.original_sliding {
            self.status = AnalysisCode::InfiniteSliding;
            return false;
        }
        if self.length_sliding < self.original_sliding / 100.0 {
            self.length_sliding = self.original_sliding / 100.0;
        }

        self.tension.base.set_derivative_order(derivative_order);
        self.tension.set_length_sliding(self.length_sliding);
        self.sagging.base.set_derivative_order(derivative_order);

        // One cuts so that there are at least 2 points of integration for each pole
        // 24 points of Gauss => 12 poles at most.
        let poles = &self.energy.poles[..];
        let my_order = IntegerVector::with_value(1, 1, 24);
        let nb_interv = (poles.len() - 1) / 12 + 1;
        let delta = 1.0 / nb_interv as f64;
        result.init(0.0);
        for ii in 1..=nb_interv {
            let debut = Vector::with_value(1, 1, (ii - 1) as f64 * delta);
            let fin = Vector::with_value(1, 1, ii as f64 * delta);
            let tension = GaussSetIntegration::new(&mut OnPoles(&self.tension, poles), &debut, &fin, &my_order);
            let Some(tension) = tension.ok().and_then(|s| s.value().ok().cloned()) else { return false };
            let sagging = GaussSetIntegration::new(&mut OnPoles(&self.sagging, poles), &debut, &fin, &my_order);
            let Some(sagging) = sagging.ok().and_then(|s| s.value().ok().cloned()) else { return false };
            result.add(&sagging.added(&tension));
        }
        true
    }
}

impl MultipleVarFunction for EnergyOfBatten {
    fn nb_variables(&self) -> i32 {
        self.energy.nb_var
    }

    fn value(&mut self, x: &Vector, e: &mut f64) -> bool {
        // The C++ gives what lies in memory when the batten is too long.
        let mut energie = Vector::with_value(0, 0, f64::INFINITY);
        self.compute_poles(x);
        let is_done = self.compute(0, &mut energie);
        *e = energie[0];
        is_done
    }
}

impl MultipleVarFunctionWithGradient for EnergyOfBatten {
    fn gradient(&mut self, x: &Vector, g: &mut Vector) -> bool {
        self.values(x, &mut 0.0, g)
    }

    fn values(&mut self, x: &Vector, e: &mut f64, g: &mut Vector) -> bool {
        self.compute_poles(x);
        let mut gradient = Vector::with_value(0, self.energy.nb_values, 0.0);
        let is_done = self.compute(1, &mut gradient);
        if is_done {
            *e = gradient[0];
            self.energy.gradient1(&gradient, g);
        }
        is_done
    }
}

impl MultipleVarFunctionWithHessian for EnergyOfBatten {
    fn values_hessian(&mut self, x: &Vector, e: &mut f64, g: &mut Vector, h: &mut Matrix) -> bool {
        self.compute_poles(x);
        let nb = self.energy.nb_values;
        let mut hessian = Vector::with_value(0, nb + nb * (nb + 1) / 2, 0.0);
        let is_done = self.compute(2, &mut hessian);
        if is_done {
            *e = hessian[0];
            self.energy.gradient1(&hessian, g);
            self.energy.hessian1(&hessian, h);
        }
        is_done
    }
}
