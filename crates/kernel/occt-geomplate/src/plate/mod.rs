// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Plate_Plate: a function from the plane to space that satisfies constraints on its values and derivatives and has the
//! least energy among all that do. It is a sum of fundamental solutions, one per constraint, and a polynomial.

mod constraint;
mod gtoc;
mod sol_em;

pub use constraint::{LinearConstraint, LinearScalarConstraint, LinearXYZConstraint, PinpointConstraint};
pub use gtoc::{FreeGtoCConstraint, FromTo, GtoCConstraint, D1, D2, D3};

use crate::error::{Error, Result};
use occt_gp::{XY, XYZ};
use occt_math::{Gauss, Matrix, Vector};
use sol_em::SolEmPoint;

/// A constraint that the plate knows how to load (the overloads of Plate_Plate::Load). Plate_LineConstraint,
/// Plate_PlaneConstraint, Plate_SampledCurveConstraint and Plate_GlobalTranslationConstraint are constructors of the
/// linear constraints here.
pub trait Loadable {
    fn load_into(&self, plate: &mut Plate);
}

impl Loadable for PinpointConstraint {
    fn load_into(&self, plate: &mut Plate) {
        plate.n_el += 1;
        plate.raise_order(std::slice::from_ref(self));
        plate.constraints.push(*self);
    }
}

impl Loadable for LinearXYZConstraint {
    fn load_into(&self, plate: &mut Plate) {
        plate.n_el += self.nb_cols();
        plate.raise_order(self.ppc());
        plate.xyz_constraints.push(self.clone());
    }
}

impl Loadable for LinearScalarConstraint {
    fn load_into(&self, plate: &mut Plate) {
        plate.n_el += self.nb_cols();
        plate.raise_order(self.ppc());
        plate.scalar_constraints.push(self.clone());
    }
}

impl Loadable for GtoCConstraint {
    fn load_into(&self, plate: &mut Plate) {
        self.ppc().iter().for_each(|c| plate.load(c));
    }
}

impl Loadable for FreeGtoCConstraint {
    fn load_into(&self, plate: &mut Plate) {
        self.ppc().iter().for_each(|c| plate.load(c));
        self.lsc().iter().for_each(|c| plate.load(c));
    }
}

/// A place in the plane and the derivative that a constraint fixes there.
#[derive(Clone, Copy, Debug)]
struct Site {
    point: XY,
    du: i32,
    dv: i32,
}

impl Site {
    fn of(c: &PinpointConstraint) -> Site {
        Site { point: c.pnt2d(), du: c.idu(), dv: c.idv() }
    }
    /// The sign that the derivatives of this side of the kernel bring.
    fn sign(&self) -> f64 {
        if (self.du + self.dv) % 2 == 1 {
            -1.
        } else {
            1.
        }
    }
}

/// Plate_Plate.
#[derive(Clone, Debug)]
pub struct Plate {
    order: i32,
    n_el: usize,
    solution: Vec<XYZ>,
    sites: Vec<Site>,
    ok: bool,
    constraints: Vec<PinpointConstraint>,
    xyz_constraints: Vec<LinearXYZConstraint>,
    scalar_constraints: Vec<LinearScalarConstraint>,
    /// The scales in u and v to the power of the index.
    ddu: [f64; 10],
    ddv: [f64; 10],
    max_constraint_order: i32,
    polynomial_part_only: bool,
}

impl Default for Plate {
    fn default() -> Self {
        Plate {
            order: 0,
            n_el: 0,
            solution: vec![],
            sites: vec![],
            ok: false,
            constraints: vec![],
            xyz_constraints: vec![],
            scalar_constraints: vec![],
            ddu: [0.0; 10],
            ddv: [0.0; 10],
            max_constraint_order: 0,
            polynomial_part_only: false,
        }
    }
}

impl Plate {
    pub fn new() -> Plate {
        Plate::default()
    }

    /// Init: forgets the constraints and the solution. The scales stay, as in OCCT, and the empty plate counts as done.
    pub fn init(&mut self) {
        *self = Plate { ok: true, ddu: self.ddu, ddv: self.ddv, polynomial_part_only: self.polynomial_part_only, ..Plate::default() };
    }

    /// Load.
    pub fn load(&mut self, constraint: &impl Loadable) {
        self.ok = false;
        constraint.load_into(self);
    }

    fn raise_order(&mut self, constraints: &[PinpointConstraint]) {
        for c in constraints {
            self.max_constraint_order = self.max_constraint_order.max(c.idu() + c.idv());
        }
    }

    /// SolveTI(ord, anisotropie): `ord` from 2 to 9 is the power of the Laplacian. Nothing happens when a parameter is out of
    /// range; [`Plate::is_done`] tells.
    pub fn solve_ti(&mut self, ord: i32, anisotropie: f64) -> Result<()> {
        self.ok = false;
        self.order = ord;
        if ord <= 1 || ord > 9 || self.n_el < 1 || anisotropie < 1.0e-6 || anisotropie > 1.0e6 {
            return Ok(());
        }
        let (xmin, xmax, ymin, ymax) = self.uv_box()?;
        let mut du = 0.5 * (xmax - xmin);
        if anisotropie > 1. {
            du *= anisotropie;
        }
        if du < 1.0e-10 {
            return Ok(());
        }
        let mut dv = 0.5 * (ymax - ymin);
        if anisotropie < 1. {
            dv /= anisotropie;
        }
        Self::set_scales(&mut self.ddu, du);
        if dv < 1.0e-10 {
            return Ok(());
        }
        Self::set_scales(&mut self.ddv, dv);
        self.solve()
    }

    fn set_scales(dd: &mut [f64; 10], d: f64) {
        dd[0] = 1.;
        for i in 1..=9 {
            dd[i] = dd[i - 1] / d;
        }
    }

    /// The number of monomials below the order.
    fn nb_monomials(&self) -> usize {
        (self.order * (self.order + 1) / 2) as usize
    }

    /// The exponents of the monomials, in OCCT's order.
    fn monomials(order: i32) -> impl Iterator<Item = (i32, i32)> {
        (0..order).flat_map(move |iu| (0..order - iu).map(move |iv| (iu, iv)))
    }

    /// SolveTI1, SolveTI2 and SolveTI3. The first two are the third without scalar constraints: then the system for one
    /// coordinate serves all three.
    fn solve(&mut self) -> Result<()> {
        self.sites = self.constraints.iter().map(Site::of).collect();
        self.sites.extend(self.xyz_constraints.iter().flat_map(|c| c.ppc()).map(Site::of));
        let first_scalar = self.sites.len();
        self.sites.extend(self.scalar_constraints.iter().flat_map(|c| c.ppc()).map(Site::of));

        let ncc1 = self.constraints.len();
        let ncc2: usize = self.xyz_constraints.iter().map(|c| c.nb_rows()).sum();
        let ncc3: usize = self.scalar_constraints.iter().map(|c| c.nb_rows()).sum();
        let nbm = self.nb_monomials();
        let n_sub = ncc1 + ncc2 + nbm;
        let coupled = !self.scalar_constraints.is_empty();
        let n_mat = if coupled { 3 * n_sub + ncc3 } else { n_sub };
        let mut mat = Matrix::new(0, n_mat as i32 - 1, 0, n_mat as i32 - 1);
        self.fill_xyz_matrix(&mut mat, ncc1);
        if coupled {
            self.fill_scalar_matrix(&mut mat, n_sub, ncc1, ncc2, first_scalar);
        }

        self.ok = true;
        let mut gauss = Gauss::new(&mat, 1.0e-12)?;
        if !gauss.is_done() {
            // The constraints do not fix the polynomial: a small weight does.
            for block in 0..if coupled { 3 } else { 1 } {
                for i in ncc1 + ncc2..n_sub {
                    let k = (block * n_sub + i) as i32;
                    mat[(k, k)] = 1.0e-8;
                }
            }
            gauss = Gauss::new(&mat, 1.0e-18)?;
            self.ok = gauss.is_done();
        }
        if !self.ok {
            return Ok(());
        }

        let mut solution = vec![[0.0; 3]; self.n_el + nbm];
        let mut sec_member = Vector::with_value(0, n_mat as i32 - 1, 0.);
        let mut sol = Vector::new(0, n_mat as i32 - 1);
        for icoor in 0..3 {
            // Without scalar constraints OCCT adds the linear combinations of a coordinate to those of the one before.
            let base = if coupled { icoor * n_sub } else { 0 };
            self.fill_second_member(&mut sec_member, base, icoor);
            if !coupled {
                gauss.solve(&sec_member, &mut sol)?;
                self.distribute(&sol, base, icoor, &mut solution);
            }
        }
        if coupled {
            let mut k = 3 * n_sub;
            for c in &self.scalar_constraints {
                for irow in 0..c.nb_rows() {
                    for (coeff, ppc) in c.row(irow).iter().zip(c.ppc()) {
                        sec_member[k as i32] += coeff.dot(ppc.value());
                    }
                    k += 1;
                }
            }
            gauss.solve(&sec_member, &mut sol)?;
            for icoor in 0..3 {
                self.distribute(&sol, icoor * n_sub, icoor, &mut solution);
            }
        }
        self.solution = solution.iter().map(|s| XYZ::new(s[0], s[1], s[2])).collect();
        if coupled {
            let mut k = 3 * n_sub;
            let mut out = first_scalar;
            for c in &self.scalar_constraints {
                for icol in 0..c.nb_cols() {
                    let mut vsol = XYZ::new(0., 0., 0.);
                    for irow in 0..c.nb_rows() {
                        vsol += c.row(irow)[icol] * sol[(k + irow) as i32];
                    }
                    self.solution[out] = vsol;
                    out += 1;
                }
                k += c.nb_rows();
            }
        }
        Ok(())
    }

    /// The right side for one coordinate.
    fn fill_second_member(&self, sec_member: &mut Vector, base: usize, icoor: usize) {
        let coord = |v: XYZ| v.to_array()[icoor];
        for (i, c) in self.constraints.iter().enumerate() {
            sec_member[(base + i) as i32] = coord(c.value());
        }
        let mut k = base + self.constraints.len();
        for c in &self.xyz_constraints {
            for irow in 0..c.nb_rows() {
                for (coeff, ppc) in c.row(irow).iter().zip(c.ppc()) {
                    sec_member[k as i32] += coeff * coord(ppc.value());
                }
                k += 1;
            }
        }
    }

    /// The weights of the fundamental solutions and the coefficients of the polynomial for one coordinate.
    fn distribute(&self, sol: &Vector, base: usize, icoor: usize, solution: &mut [[f64; 3]]) {
        let ncc1 = self.constraints.len();
        for i in 0..ncc1 {
            solution[i][icoor] = sol[(base + i) as i32];
        }
        let mut out = ncc1;
        let mut k = base + ncc1;
        for c in &self.xyz_constraints {
            for icol in 0..c.nb_cols() {
                let mut vsol = 0.;
                for irow in 0..c.nb_rows() {
                    vsol += c.row(irow)[icol] * sol[(k + irow) as i32];
                }
                solution[out][icoor] = vsol;
                out += 1;
            }
            k += c.nb_rows();
        }
        for i in 0..self.nb_monomials() {
            solution[self.n_el + i][icoor] = sol[(k + i) as i32];
        }
    }

    /// SolEm between two constraints: how the one at `b` acts on the one at `a`.
    fn interaction(&self, a: &Site, b: &Site) -> f64 {
        let d = a.point.subtracted(b.point);
        b.sign() * self.sol_em(&self.scaled(d), a.du + b.du, a.dv + b.dv)
    }

    fn scaled(&self, d: XY) -> SolEmPoint {
        SolEmPoint::new(d.x() * self.ddu[1], d.y() * self.ddv[1])
    }

    /// SolEm(point2d, iu, iv).
    fn sol_em(&self, p: &SolEmPoint, iu: i32, iv: i32) -> f64 {
        match (self.ddu.get(iu as usize), self.ddv.get(iv as usize)) {
            (Some(ddu), Some(ddv)) => p.derivative(self.order, iu, iv) * ddu * ddv,
            // Such an order has no formula, and OCCT reads past the end of the scales.
            _ => 0.,
        }
    }

    /// Polm(point2d, iu, iv, idu, idv): a derivative of a monomial.
    fn polm(&self, p: XY, (iu, iv): (i32, i32), idu: i32, idv: i32) -> f64 {
        if idu > iu || idv > iv {
            return 0.;
        }
        let mut value = 1.;
        for (x, degree, derivative) in [(p.x(), iu, idu), (p.y(), iv, idv)] {
            let deg = degree - derivative;
            for _ in 0..deg {
                value *= x;
            }
            for i in (deg + 1..=degree).rev() {
                value *= f64::from(i);
            }
        }
        value * self.ddu[iu as usize] * self.ddv[iv as usize]
    }

    /// fillXYZmatrix: the system of the pinpoint and the linear XYZ constraints for one coordinate, at (0, 0).
    fn fill_xyz_matrix(&self, mat: &mut Matrix, ncc1: usize) {
        let sites = &self.sites;
        for i in 0..ncc1 {
            for j in 0..i {
                mat[(i as i32, j as i32)] = self.interaction(&sites[i], &sites[j]);
            }
        }
        // The rows of the linear constraints: how all sites act on each of their columns, combined.
        let mut k = ncc1;
        let mut site = ncc1;
        for (i, c) in self.xyz_constraints.iter().enumerate() {
            let own = &sites[site..site + c.nb_cols()];
            for j in 0..ncc1 {
                let vmat: Vec<f64> = own.iter().map(|s| self.interaction(s, &sites[j])).collect();
                for irow in 0..c.nb_rows() {
                    for (coeff, v) in c.row(irow).iter().zip(&vmat) {
                        mat[((k + irow) as i32, j as i32)] += coeff * v;
                    }
                }
            }
            let mut k2 = ncc1;
            let mut site2 = ncc1;
            for c2 in &self.xyz_constraints[..=i] {
                let tmpmat = self.interactions(own, &sites[site2..site2 + c2.nb_cols()]);
                for irow in 0..c.nb_rows() {
                    for irow2 in 0..c2.nb_rows() {
                        let m = &mut mat[((k + irow) as i32, (k2 + irow2) as i32)];
                        for (coeff, line) in c.row(irow).iter().zip(&tmpmat) {
                            for (coeff2, t) in c2.row(irow2).iter().zip(line) {
                                *m += coeff * coeff2 * t;
                            }
                        }
                    }
                }
                k2 += c2.nb_rows();
                site2 += c2.nb_cols();
            }
            k += c.nb_rows();
            site += c.nb_cols();
        }
        // The rows of the polynomial.
        for exponents in Self::monomials(self.order) {
            for j in 0..ncc1 {
                mat[(k as i32, j as i32)] = self.polm(sites[j].point, exponents, sites[j].du, sites[j].dv);
            }
            let mut k2 = ncc1;
            let mut site2 = ncc1;
            for c2 in &self.xyz_constraints {
                let own = &sites[site2..site2 + c2.nb_cols()];
                for irow2 in 0..c2.nb_rows() {
                    for (coeff2, s) in c2.row(irow2).iter().zip(own) {
                        mat[(k as i32, (k2 + irow2) as i32)] += coeff2 * self.polm(s.point, exponents, s.du, s.dv);
                    }
                }
                k2 += c2.nb_rows();
                site2 += c2.nb_cols();
            }
            k += 1;
        }
        Self::mirror(mat, 0, k);
    }

    /// The upper triangle of the columns from `first` to `last` from the lower one.
    fn mirror(mat: &mut Matrix, first: usize, last: usize) {
        for j in first as i32..last as i32 {
            for i in 0..j {
                mat[(i, j)] = mat[(j, i)];
            }
        }
    }

    fn interactions(&self, a: &[Site], b: &[Site]) -> Vec<Vec<f64>> {
        a.iter().map(|s| b.iter().map(|t| self.interaction(s, t)).collect()).collect()
    }

    /// The part of SolveTI3 that fills the matrix: the system of one coordinate three times, then the rows of the scalar
    /// constraints.
    fn fill_scalar_matrix(&self, mat: &mut Matrix, n_sub: usize, ncc1: usize, ncc2: usize, first_scalar: usize) {
        for block in 1..3 {
            let o = (block * n_sub) as i32;
            for i in 0..n_sub as i32 {
                for j in 0..n_sub as i32 {
                    mat[(o + i, o + j)] = mat[(i, j)];
                }
            }
        }
        let sites = &self.sites;
        // Adds a factor to the columns of the three coordinates.
        let add = |mat: &mut Matrix, row: usize, col: usize, coeff: &XYZ, v: f64| {
            for (block, x) in coeff.to_array().into_iter().enumerate() {
                mat[(row as i32, (block * n_sub + col) as i32)] += x * v;
            }
        };
        let mut k = 3 * n_sub;
        let mut site = first_scalar;
        for (i, c) in self.scalar_constraints.iter().enumerate() {
            let own = &sites[site..site + c.nb_cols()];
            for j in 0..ncc1 {
                let vmat: Vec<f64> = own.iter().map(|s| self.interaction(s, &sites[j])).collect();
                for irow in 0..c.nb_rows() {
                    for (coeff, v) in c.row(irow).iter().zip(&vmat) {
                        add(mat, k + irow, j, coeff, *v);
                    }
                }
            }
            let mut k2 = ncc1;
            let mut site2 = ncc1;
            for c2 in &self.xyz_constraints {
                let tmpmat = self.interactions(own, &sites[site2..site2 + c2.nb_cols()]);
                for irow in 0..c.nb_rows() {
                    for irow2 in 0..c2.nb_rows() {
                        for (coeff, line) in c.row(irow).iter().zip(&tmpmat) {
                            for (coeff2, t) in c2.row(irow2).iter().zip(line) {
                                for (block, x) in coeff.to_array().into_iter().enumerate() {
                                    mat[((k + irow) as i32, (block * n_sub + k2 + irow2) as i32)] += x * coeff2 * t;
                                }
                            }
                        }
                    }
                }
                k2 += c2.nb_rows();
                site2 += c2.nb_cols();
            }
            for (j, exponents) in Self::monomials(self.order).enumerate() {
                for irow in 0..c.nb_rows() {
                    for (coeff, s) in c.row(irow).iter().zip(own) {
                        add(mat, k + irow, ncc1 + ncc2 + j, coeff, self.polm(s.point, exponents, s.du, s.dv));
                    }
                }
            }
            let mut k2 = 3 * n_sub;
            let mut site2 = first_scalar;
            for c2 in &self.scalar_constraints[..=i] {
                let tmpmat = self.interactions(own, &sites[site2..site2 + c2.nb_cols()]);
                for irow in 0..c.nb_rows() {
                    for irow2 in 0..c2.nb_rows() {
                        let m = &mut mat[((k + irow) as i32, (k2 + irow2) as i32)];
                        for (coeff, line) in c.row(irow).iter().zip(&tmpmat) {
                            for (coeff2, t) in c2.row(irow2).iter().zip(line) {
                                *m += coeff.dot(*coeff2) * t;
                            }
                        }
                    }
                }
                k2 += c2.nb_rows();
                site2 += c2.nb_cols();
            }
            k += c.nb_rows();
            site += c.nb_cols();
        }
        Self::mirror(mat, 3 * n_sub, k);
    }

    pub fn is_done(&self) -> bool {
        self.ok
    }

    /// Evaluate(point2d).
    pub fn evaluate(&self, point2d: XY) -> XYZ {
        self.evaluate_derivatives(point2d, [(0, 0)])[0]
    }

    /// EvaluateDerivative(point2d, iu, iv).
    pub fn evaluate_derivative(&self, point2d: XY, iu: i32, iv: i32) -> XYZ {
        self.evaluate_derivatives(point2d, [(iu, iv)])[0]
    }

    /// Several derivatives at one point at once.
    pub fn evaluate_derivatives<const N: usize>(&self, point2d: XY, orders: [(i32, i32); N]) -> [XYZ; N] {
        let mut values = [XYZ::new(0., 0., 0.); N];
        if self.solution.is_empty() || !self.ok {
            return values;
        }
        if !self.polynomial_part_only {
            for (site, solution) in self.sites.iter().zip(&self.solution) {
                let p = self.scaled(point2d.subtracted(site.point));
                let sign = site.sign();
                for (value, (iu, iv)) in values.iter_mut().zip(orders) {
                    *value += *solution * (sign * self.sol_em(&p, site.du + iu, site.dv + iv));
                }
            }
        }
        for (exponents, solution) in Self::monomials(self.order).zip(&self.solution[self.n_el..]) {
            for (value, (iu, iv)) in values.iter_mut().zip(orders) {
                *value += *solution * self.polm(point2d, exponents, iu, iv);
            }
        }
        values
    }

    /// CoefPol: the coefficients of the polynomial, `order` rows for the powers of u with `order` columns for those of v.
    pub fn coef_pol(&self) -> Vec<Vec<XYZ>> {
        let n = self.order.max(0) as usize;
        let mut coefs = vec![vec![XYZ::new(0., 0., 0.); n]; n];
        let polynomial = self.solution.get(self.n_el..).unwrap_or(&[]);
        for ((iu, iv), solution) in Self::monomials(self.order).zip(polynomial) {
            let (iu, iv) = (iu as usize, iv as usize);
            coefs[iu][iv] = *solution * self.ddu[iu] * self.ddv[iv];
        }
        coefs
    }

    /// SetPolynomialPartOnly.
    pub fn set_polynomial_part_only(&mut self, pp_only: bool) {
        self.polynomial_part_only = pp_only;
    }

    /// Continuity: the order up to which the function is continuous.
    pub fn continuity(&self) -> i32 {
        2 * self.order - 3 - self.max_constraint_order
    }

    /// UVBox: (UMin, UMax, VMin, VMax) of the constraints. As in OCCT it needs a pinpoint constraint.
    pub fn uv_box(&self) -> Result<(f64, f64, f64, f64)> {
        let first = self.constraints.first().ok_or(Error::OutOfRange("Plate_Plate::UVBox"))?.pnt2d();
        let (mut umin, mut umax, mut vmin, mut vmax) = (first.x(), first.x(), first.y(), first.y());
        let xyz = self.xyz_constraints.iter().flat_map(|c| c.ppc());
        let scalar = self.scalar_constraints.iter().flat_map(|c| c.ppc());
        for c in self.constraints.iter().chain(xyz).chain(scalar) {
            let (x, y) = (c.pnt2d().x(), c.pnt2d().y());
            if x < umin {
                umin = x;
            }
            if x > umax {
                umax = x;
            }
            if y < vmin {
                vmin = y;
            }
            if y > vmax {
                vmax = y;
            }
        }
        // A box is never thinner than this.
        const BMIN: f64 = 1.0e-3;
        if umax - umin < BMIN {
            let um = 0.5 * (umin + umax);
            umin = um - 0.5 * BMIN;
            umax = um + 0.5 * BMIN;
        }
        if vmax - vmin < BMIN {
            let vm = 0.5 * (vmin + vmax);
            vmin = vm - 0.5 * BMIN;
            vmax = vm + 0.5 * BMIN;
        }
        Ok((umin, umax, vmin, vmax))
    }

    /// UVConstraints: the places of the pinpoint constraints on the value itself.
    pub fn uv_constraints(&self) -> Vec<XY> {
        self.constraints.iter().filter(|c| c.idu() == 0 && c.idv() == 0).map(|c| c.pnt2d()).collect()
    }
}
