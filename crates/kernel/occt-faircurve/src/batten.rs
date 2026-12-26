// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1996-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `FairCurve_Batten.{hxx,lxx,cxx}`, and `FairCurve_Newton`, the end of its search.

use std::f64::consts::PI;

use occt_approx2::plib_hermit_jacobi::hermite_coefficients;
use occt_bspl::plib::coefficients_poles;
use occt_geom::geom2d::BSplineCurve2d;
use occt_gp::{precision, Pnt2d, Vec2d, XY};
use occt_math::function::MultipleVarFunction;
use occt_math::minimum_nd::NewtonMinimum;
use occt_math::Vector;

use crate::distribution::BattenLaw;
use crate::energy::EnergyOfBatten;
use crate::error::{Error, Result};

/// `FairCurve_AnalysisCode`: how a computation went.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AnalysisCode {
    Ok,
    /// The search did not converge: the curve may be bad.
    NotConverged,
    /// The batten gets longer without an end. A sliding that is given helps.
    InfiniteSliding,
    /// The height is zero at one end. Another slope helps.
    NullHeight,
}

/// What a batten is made for.
#[derive(Clone, Copy)]
struct State {
    p1: Pnt2d,
    p2: Pnt2d,
    angle1: f64,
    angle2: f64,
    height: f64,
    slope: f64,
    sliding_factor: f64,
    free_sliding: bool,
    constraint_order1: i32,
    constraint_order2: i32,
}

/// `FairCurve_Batten`: a batten of a height that is bent between two points, with an angle to the line between them at each
/// end, or without one where the constraint order is 0.
#[derive(Clone)]
pub struct Batten {
    code: AnalysisCode,
    old: State,
    new: State,
    curve: BSplineCurve2d,
}

const DEGREE: i32 = 9;

/// `FairCurve_Newton::IsConverged`: the steps are too small, or the criterion makes little progress with a reasonable
/// step. The second one finds infinite slidings.
fn is_converged(newton: &NewtonMinimum, sp_tol: f64) -> bool {
    let n = newton.current_step().norm();
    let (now, before) = (newton.current_minimum(), newton.current_previous_minimum());
    n <= 0.01 * sp_tol || (n <= sp_tol && (now - before).abs() <= newton.tolerance() * before.abs())
}

impl Batten {
    /// `FairCurve_Batten(P1, P2, Height, Slope = 0)`: starts as a straight line.
    pub fn new(p1: &Pnt2d, p2: &Pnt2d, height: f64, slope: f64) -> Result<Self> {
        if p1.is_equal(p2, precision::confusion()) {
            return Err(Error::NullValue("FairCurve : P1 and P2 are confused"));
        }
        if height <= 0.0 {
            return Err(Error::NegativeValue("FairCurve : Height is not positive"));
        }
        let mut curve = BSplineCurve2d::new(vec![*p1, *p2], vec![0.0, 1.0], vec![2, 2], 1, false)?;
        curve.increase_degree(DEGREE)?;
        let state = State {
            p1: *p1,
            p2: *p2,
            angle1: 0.0,
            angle2: 0.0,
            height,
            slope,
            sliding_factor: 1.0,
            free_sliding: false,
            constraint_order1: 1,
            constraint_order2: 1,
        };
        Ok(Self { code: AnalysisCode::Ok, old: state, new: state, curve })
    }

    /// `Angles(P1, P2)`: turns the angles with the line between the points.
    fn angles(&mut self, p1: &Pnt2d, p2: &Pnt2d) -> Result<()> {
        let v_old = Vec2d::from_points(&self.new.p1, &self.new.p2);
        let dangle = v_old.angle(&Vec2d::from_points(p1, p2))?;
        self.new.angle1 -= dangle;
        self.new.angle2 += dangle;
        Ok(())
    }

    /// `SetP1(P1)`.
    pub fn set_p1(&mut self, p1: &Pnt2d) -> Result<()> {
        if p1.is_equal(&self.new.p2, precision::confusion()) {
            return Err(Error::NullValue("FairCurve : P1 and P2 are confused"));
        }
        self.angles(p1, &self.new.p2.clone())?;
        self.new.p1 = *p1;
        Ok(())
    }

    /// `SetP2(P2)`.
    pub fn set_p2(&mut self, p2: &Pnt2d) -> Result<()> {
        if self.new.p1.is_equal(p2, precision::confusion()) {
            return Err(Error::NullValue("FairCurve : P1 and P2 are confused"));
        }
        self.angles(&self.new.p1.clone(), p2)?;
        self.new.p2 = *p2;
        Ok(())
    }

    /// `SetFreeSliding(FreeSliding)`: the length of the batten is free.
    pub fn set_free_sliding(&mut self, free_sliding: bool) {
        self.new.free_sliding = free_sliding;
    }

    /// `SetConstraintOrder1(ConstraintOrder)`: 0 for a free direction at the first point, 1 for a given one.
    pub fn set_constraint_order1(&mut self, constraint_order: i32) {
        self.new.constraint_order1 = constraint_order;
    }

    /// `SetConstraintOrder2(ConstraintOrder)`.
    pub fn set_constraint_order2(&mut self, constraint_order: i32) {
        self.new.constraint_order2 = constraint_order;
    }

    /// `SetAngle1(Angle1)`.
    pub fn set_angle1(&mut self, angle1: f64) {
        self.new.angle1 = angle1;
    }

    /// `SetAngle2(Angle2)`.
    pub fn set_angle2(&mut self, angle2: f64) {
        self.new.angle2 = angle2;
    }

    /// `SetHeight(Height)`.
    pub fn set_height(&mut self, height: f64) -> Result<()> {
        if height <= 0.0 {
            return Err(Error::NegativeValue("FairCurve : Height is no positive"));
        }
        self.new.height = height;
        Ok(())
    }

    /// `SetSlope(Slope)`.
    pub fn set_slope(&mut self, slope: f64) {
        self.new.slope = slope;
    }

    /// `SetSlidingFactor(SlidingFactor)`: the length by that of the reference.
    pub fn set_sliding_factor(&mut self, sliding_factor: f64) {
        self.new.sliding_factor = sliding_factor;
    }

    /// `Compute(Code, NbIterations = 50, Tolerance = 1.0e-3)`: bends the batten in steps that are not too large.
    pub fn compute(&mut self, code: &mut AnalysisCode, nb_iterations: i32, tolerance: f64) -> Result<bool> {
        let mut ok = true;
        let mut end = false;
        let angle_max = 0.7; // parameter ruling the function of increment ( 40 degrees )
        let angle_min = 2.0 * PI / 100.0; // full passage should not cost more than 100 steps.

        while ok && !end {
            occt_parallel::tick();
            let (old, new) = (self.old, self.new);
            let mut dangle1 = new.angle1 - old.angle1;
            let mut dangle2 = new.angle2 - old.angle2;
            let mut ratio = 1.0;
            let mut limit = |fraction: f64| {
                if fraction > 1.0 {
                    ratio = if ratio < 1.0 / fraction { ratio } else { 1.0 / fraction };
                }
            };
            let of_angle = |dangle: f64, angle: f64| {
                dangle.abs() / (angle_max * (-angle.abs() / angle_max).exp() + angle_min)
            };
            if new.constraint_order1 > 0 {
                limit(of_angle(dangle1, old.angle1));
            }
            if new.constraint_order2 > 0 {
                limit(of_angle(dangle2, old.angle2));
            }
            let old_dist = old.p1.distance(&old.p2);
            let new_dist = new.p1.distance(&new.p2);
            limit((old_dist - new_dist).abs() / (old_dist / 3.0));

            let mut delta_p1 = Vec2d::from_points(&old.p1, &new.p1);
            let mut delta_p2 = Vec2d::from_points(&old.p2, &new.p2);
            let toler;
            if ratio == 1.0 {
                end = true;
                toler = tolerance;
            } else {
                delta_p1.multiply(ratio);
                delta_p2.multiply(ratio);
                dangle1 *= ratio;
                dangle2 *= ratio;
                toler = 10.0 * tolerance;
            }

            ok = self.step(&delta_p1, &delta_p2, dangle1, dangle2, code, nb_iterations, toler)?;

            if *code != AnalysisCode::Ok {
                end = true;
            }
            if self.new.free_sliding {
                self.new.sliding_factor = self.old.sliding_factor;
            }
            if self.new.constraint_order1 == 0 {
                self.new.angle1 = self.old.angle1;
            }
            if self.new.constraint_order2 == 0 {
                self.new.angle2 = self.old.angle2;
            }
        }
        self.code = *code;
        Ok(ok)
    }

    /// The private `Compute`: one step, by these changes of the points and the angles.
    fn step(
        &mut self,
        delta_p1: &Vec2d,
        delta_p2: &Vec2d,
        delta_angle1: f64,
        delta_angle2: f64,
        code: &mut AnalysisCode,
        nb_iterations: i32,
        tolerance: f64,
    ) -> Result<bool> {
        *code = AnalysisCode::Ok;
        let (order1, order2) = (self.new.constraint_order1, self.new.constraint_order2);

        // Deformation of the curve by adding a polynom of interpolation
        let l = 2 + order1 + order2;
        let Some(hermite_coef) = hermite_coefficients(0.0, 1.0, order1, order2)? else { return Ok(false) };

        // Definition of constraints of interpolation
        let poles = self.curve.poles();
        let knots = self.curve.knots().to_vec();
        let (n, k) = (poles.len(), knots.len());
        let v_old = Vec2d::from_points(&self.old.p1, &self.old.p2);
        let v_new = Vec2d::from_xy(
            -(self.old.p1.xy() + delta_p1.xy()) + (self.old.p2.xy() + delta_p2.xy()),
        );
        let dangle_ref = v_new.angle(&v_old)?;
        // How the derivative at an end turns.
        let turned = |from: &Pnt2d, to: &Pnt2d, knot_gap: f64, angle: f64| -> XY {
            let mut old_derive = Vec2d::from_points(from, to);
            if knot_gap.abs() > precision::computational() {
                old_derive.multiply(f64::from(DEGREE) / knot_gap);
            }
            old_derive.rotated(angle).subtracted(&old_derive).xy()
        };
        let mut a_delta = vec![delta_p1.xy()];
        if order1 > 0 {
            a_delta.push(turned(&poles[0], &poles[1], knots[1] - knots[0], delta_angle1 - dangle_ref));
        }
        a_delta.push(delta_p2.xy());
        if order2 > 0 {
            a_delta.push(turned(&poles[n - 2], &poles[n - 1], knots[k - 1] - knots[k - 2], dangle_ref - delta_angle2));
        }

        // Interpolation
        let mut interpolation = Vec::with_capacity(2 * l as usize);
        for ii in 1..=l {
            let mut aux_xy = XY::new(0.0, 0.0);
            for (kk, delta) in (1..=l).zip(&a_delta) {
                aux_xy += hermite_coef[(kk, ii)] * *delta;
            }
            interpolation.extend(aux_xy.to_array());
        }
        // Conversion into BSpline of the same structure as the current batten.
        let mut hermite_poles = vec![0.0; interpolation.len()];
        coefficients_poles(2, &interpolation, None, &mut hermite_poles, None);
        let hermite_poles = hermite_poles.chunks_exact(2).map(|c| Pnt2d::new(c[0], c[1])).collect();
        let mut delta_curve = BSplineCurve2d::new(hermite_poles, vec![0.0, 1.0], vec![l, l], l - 1, false)?;
        delta_curve.increase_degree(DEGREE)?;
        let mults = self.curve.multiplicities().to_vec();
        if mults.len() > 2 {
            delta_curve.insert_knots(&knots, &mults, 1.0e-10, false)?;
        }

        // Summing
        let n_poles: Vec<Pnt2d> =
            delta_curve.poles().iter().zip(&poles).map(|(d, p)| Pnt2d::from_xy(d.xy() + p.xy())).collect();

        // Intermediary data
        let (alph1, alph2) = (self.old.angle1 + delta_angle1, self.old.angle2 + delta_angle2);
        let (first, last) = (n_poles[0], n_poles[n - 1]);
        let dist = last.distance(&first);
        let l_reference = self.sliding_of_reference_for(dist, alph1, alph2);
        let ox = Vec2d::new(1.0, 0.0);
        let p1p2 = Vec2d::from_xy(last.xy() - first.xy());

        // Angles corresponding to axis ox
        let angle1 = ox.angle(&p1p2)? + alph1;
        let angle2 = -ox.angle(&p1p2)? + alph2;

        // Calculation of the length of sliding (imposed or initial);
        let sliding_length = if !self.new.free_sliding {
            self.new.sliding_factor * l_reference
        } else if self.old.free_sliding {
            self.old.sliding_factor * l_reference
        } else {
            l_reference
        };

        // Energy and vectors of initialisation
        let l_batten = BattenLaw::new(self.new.height, self.new.slope, sliding_length);
        let mut e_batten = EnergyOfBatten::new(
            DEGREE + 1,
            self.curve.knot_sequence(),
            n_poles,
            order1,
            order2,
            l_batten,
            sliding_length,
            self.new.free_sliding,
            angle1,
            angle2,
        );
        let mut v_init = Vector::new(1, e_batten.nb_variables());

        // The valeur below is the smallest value of the criterion of flexion.
        let mut v_convex = 0.01 * (self.new.height / sliding_length).powf(3.0);
        if v_convex < 1.0e-12 {
            v_convex = 1.0e-12;
        }
        e_batten.variable(&mut v_init);

        // Minimisation
        let sp_tol = tolerance * p1p2.magnitude() / 10.0;
        let mut newton = NewtonMinimum::new(&e_batten, tolerance, nb_iterations, v_convex, true);
        newton.perform_with(&mut e_batten, &v_init, |s| is_converged(s, sp_tol));
        if !newton.is_done() {
            *code = e_batten.status();
            if !l_batten.value(0.0).1 || !l_batten.value(1.0).1 {
                *code = AnalysisCode::NullHeight;
                return Ok(true);
            }
            return Ok(false);
        }

        // The poles are those that the search looked at last.
        let poles = e_batten.energy.poles.clone();
        v_init.assign(newton.location()?);
        let sliding_factor =
            if self.new.free_sliding { v_init[v_init.upper()] / l_reference } else { self.new.sliding_factor };
        let angle1 = if order1 == 0 {
            p1p2.angle(&Vec2d::from_xy(poles[1].xy() - poles[0].xy()))?
        } else {
            alph1
        };
        let angle2 = if order2 == 0 {
            let tangente = Vec2d::from_xy(poles[n - 1].xy() - poles[n - 2].xy());
            tangente.reversed().angle(&p1p2.reversed())?
        } else {
            alph2
        };
        self.old = State { p1: poles[0], p2: poles[n - 1], angle1, angle2, sliding_factor, ..self.new };
        self.curve = BSplineCurve2d::new(poles, knots, mults, DEGREE, false)?;

        e_batten.variable(&mut v_init);

        // Processing of non-convergence
        if !is_converged(&newton, sp_tol) {
            *code = AnalysisCode::NotConverged;
        }

        // Prevention of infinite sliding
        if self.new.free_sliding && v_init[v_init.upper()] > 2.0 * l_reference {
            *code = AnalysisCode::InfiniteSliding;
        }

        // Eventual insertion of Nodes
        let (a1, a2) = (self.old.angle1, self.old.angle2);
        let mut nb_knots = k as i32;
        let val_angles = a1.abs() + a2.abs() + 2.0 * (a2 - a1).abs();
        while val_angles > f64::from((2 * (nb_knots - 2) + 1) * (1 + 2 * nb_knots)) {
            occt_parallel::tick();
            nb_knots += nb_knots - 1;
        }
        if nb_knots != k as i32 {
            let n_mults = vec![DEGREE - 3; nb_knots as usize];
            let n_knots: Vec<f64> = (0..nb_knots).map(|ii| f64::from(ii) / f64::from(nb_knots - 1)).collect();
            self.curve.insert_knots(&n_knots, &n_mults, 1.0e-10, false)?;
        }
        Ok(true)
    }

    /// `SlidingOfReference()`: an estimate of the length of the curve.
    pub fn sliding_of_reference(&self) -> f64 {
        self.sliding_of_reference_for(self.new.p1.distance(&self.new.p2), self.new.angle1, self.new.angle2)
    }

    fn sliding_of_reference_for(&self, dist: f64, angle1: f64, angle2: f64) -> f64 {
        let (order1, order2) = (self.new.constraint_order1, self.new.constraint_order2);
        // case of angle without constraints
        if order1 == 0 && order2 == 0 {
            return dist;
        }
        let half = |new_angle: f64, angle: f64| (if new_angle.abs() < PI { angle / 2.0 } else { PI / 2.0 }).abs();
        let a1 = if order1 == 0 { half(self.new.angle2, angle2) } else { angle1.abs() };
        let a2 = if order2 == 0 { half(self.new.angle1, angle1) } else { angle2.abs() };

        // case of angle of the same sign
        if angle1 * angle2 >= 0.0 {
            return length_of_two(dist, a1, a2);
        }

        // case of angle of opposite sign
        let sum = a1 + a2;
        if sum.abs() < precision::angular() {
            return length_of_two(dist, a1, PI / 2.0);
        }
        let ratio = a1 / sum;
        let rest = 1.0 - ratio;
        let mut angle_milieu = rest * rest * a1 + ratio * ratio * a2;
        if angle_milieu > PI / 2.0 {
            angle_milieu = PI / 2.0;
        }
        ratio * length_of_two(dist, a1, angle_milieu) + (1.0 - ratio) * length_of_two(dist, a2, angle_milieu)
    }

    /// `GetFreeSliding()`.
    pub fn get_free_sliding(&self) -> bool {
        self.old.free_sliding
    }

    /// `GetConstraintOrder1()`.
    pub fn get_constraint_order1(&self) -> i32 {
        self.old.constraint_order1
    }

    /// `GetConstraintOrder2()`.
    pub fn get_constraint_order2(&self) -> i32 {
        self.old.constraint_order2
    }

    /// `GetP1()`.
    pub fn get_p1(&self) -> &Pnt2d {
        &self.old.p1
    }

    /// `GetP2()`.
    pub fn get_p2(&self) -> &Pnt2d {
        &self.old.p2
    }

    /// `GetAngle1()`.
    pub fn get_angle1(&self) -> f64 {
        self.old.angle1
    }

    /// `GetAngle2()`.
    pub fn get_angle2(&self) -> f64 {
        self.old.angle2
    }

    /// `GetHeight()`.
    pub fn get_height(&self) -> f64 {
        self.old.height
    }

    /// `GetSlope()`.
    pub fn get_slope(&self) -> f64 {
        self.old.slope
    }

    /// `GetSlidingFactor()`.
    pub fn get_sliding_factor(&self) -> f64 {
        self.old.sliding_factor
    }

    /// How the last computation went.
    pub fn code(&self) -> AnalysisCode {
        self.code
    }

    /// `Curve()`.
    pub fn curve(&self) -> &BSplineCurve2d {
        &self.curve
    }
}

/// `Compute(Dist, Angle1, Angle2)`.
fn length_of_two(dist: f64, angle1: f64, angle2: f64) -> f64 {
    let (l1, l2) = (length_of(dist, angle1), length_of(dist, angle2));
    let (l1, l2) = if l1 < l2 { (l2, l1) } else { (l1, l2) };
    0.3 * l1 + 0.7 * l2
}

/// `Compute(Dist, Angle)`: the length of a circle with this angle to its chord, as long as that is not too large.
fn length_of(dist: f64, angle: f64) -> f64 {
    if angle < precision::angular() {
        return dist;
    }
    if angle < PI / 2.0 {
        return angle * dist / angle.sin();
    }
    if angle > PI {
        (angle * PI).sqrt() * dist
    } else {
        angle * dist
    }
}
