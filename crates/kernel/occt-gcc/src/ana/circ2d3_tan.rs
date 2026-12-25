// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GccAna_Circ2d3Tan.

use crate::ana::{Circ2dBisec, CircLin2dBisec, CircPnt2dBisec, Lin2dBisec, LinPnt2dBisec, Pnt2dBisec};
use crate::bisec::IType;
use crate::ent::{Position, QualifiedCirc, QualifiedLin};
use crate::error::{Error, Result};
use crate::util::{circ2d, dir2d, dir2d_xy, Arr1};
use occt_gp::{elclib, precision, Ax2d, Circ2d, Dir2d, Lin2d, Pnt2d, XY};
use occt_intana::ana2d::{AnaIntersection, Conic};
use occt_math::DirectPolynomialRoots;

#[derive(Clone, Debug)]
pub struct Circ2d3Tan {
    well_done: bool,
    nbr_sol: i32,
    cirsol: Arr1<Circ2d>,
    qualifier1: Arr1<Position>,
    qualifier2: Arr1<Position>,
    qualifier3: Arr1<Position>,
    the_same1: Arr1<i32>,
    the_same2: Arr1<i32>,
    the_same3: Arr1<i32>,
    pnttg1sol: Arr1<Pnt2d>,
    pnttg2sol: Arr1<Pnt2d>,
    pnttg3sol: Arr1<Pnt2d>,
    par1sol: Arr1<f64>,
    par2sol: Arr1<f64>,
    par3sol: Arr1<f64>,
    pararg1: Arr1<f64>,
    pararg2: Arr1<f64>,
    pararg3: Arr1<f64>,
}

impl Circ2d3Tan {
    fn empty(n: i32) -> Circ2d3Tan {
        Circ2d3Tan {
            well_done: false,
            nbr_sol: 0,
            cirsol: Arr1::new(n),
            qualifier1: Arr1::new(n),
            qualifier2: Arr1::new(n),
            qualifier3: Arr1::new(n),
            the_same1: Arr1::new(n),
            the_same2: Arr1::new(n),
            the_same3: Arr1::new(n),
            pnttg1sol: Arr1::new(n),
            pnttg2sol: Arr1::new(n),
            pnttg3sol: Arr1::new(n),
            par1sol: Arr1::new(n),
            par2sol: Arr1::new(n),
            par3sol: Arr1::new(n),
            pararg1: Arr1::new(n),
            pararg2: Arr1::new(n),
            pararg3: Arr1::new(n),
        }
    }

    /// GccAna_Circ2d3Tan::GccAna_Circ2d3Tan(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedCirc Qualified2, GccEnt_QualifiedCirc Qualified3, double Tolerance)
    pub fn circ_circ_circ(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCirc,
        qualified3: &QualifiedCirc,
        tolerance: f64,
    ) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(16);

        let mut dirx = Dir2d::DX;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
            || !(qualified3.is_enclosed()
                || qualified3.is_enclosing()
                || qualified3.is_outside()
                || qualified3.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut cir1 = qualified1.qualified();
        let mut cir2 = qualified2.qualified();
        let mut cir3 = qualified3.qualified();
        let mut r1 = cir1.radius();
        let mut r2 = cir2.radius();
        let mut r3 = cir3.radius();
        let mut center1 = *cir1.location();
        let mut center2 = *cir2.location();
        let mut center3 = *cir3.location();
        let mut x1 = center1.x();
        let mut x2 = center2.x();
        let mut x3 = center3.x();
        let mut y1 = center1.y();
        let mut y2 = center2.y();
        let mut y3 = center3.y();
        let mut dir2 = center1.xy() - center2.xy();
        let mut dir3 = center1.xy() - center3.xy();
        if (r1 - r2).abs() <= tolerance && center1.is_equal(&center2, tolerance)
            || (r1 - r3).abs() <= tolerance && center1.is_equal(&center3, tolerance)
            || (r2 - r3).abs() <= tolerance && center2.is_equal(&center3, tolerance)
        {
            return Ok(s);
        } else {
            if dir2.crossed(dir3).abs() <= tolerance {
                let mut dist1 = center1.distance(&center2);
                let mut dist2 = center1.distance(&center3);
                let mut dist3 = center2.distance(&center3);
                if ((r1 - r2).abs() - dist1).abs() <= tolerance {
                    if ((r1 - r3).abs() - dist2).abs() <= tolerance {
                        if ((r2 - r3).abs() - dist3).abs() <= tolerance {
                            return Ok(s);
                        }
                    } else if (r1 + r3 - dist2).abs() <= tolerance {
                        if (r2 + r3 - dist3).abs() <= tolerance {
                            return Ok(s);
                        }
                    }
                } else if (r1 + r2 - dist1).abs() <= tolerance {
                    if ((r1 - r3).abs() - dist2).abs() <= tolerance && (r2 + r3 - dist3).abs() <= tolerance {
                    } else {
                        if ((r2 - r3).abs() - dist3).abs() <= tolerance && (r1 + r3 - dist2).abs() <= tolerance {
                            return Ok(s);
                        }
                    }
                }
            }
        }
        let mut a2: Arr1<f64> = Arr1::new(8);
        let mut b2: Arr1<f64> = Arr1::new(8);
        let mut c2: Arr1<f64> = Arr1::new(8);
        let mut d2: Arr1<f64> = Arr1::new(8);
        let mut e2: Arr1<f64> = Arr1::new(8);
        let mut f2: Arr1<f64> = Arr1::new(8);
        let mut a3: Arr1<f64> = Arr1::new(8);
        let mut b3: Arr1<f64> = Arr1::new(8);
        let mut c3: Arr1<f64> = Arr1::new(8);
        let mut d3: Arr1<f64> = Arr1::new(8);
        let mut e3: Arr1<f64> = Arr1::new(8);
        let mut f3: Arr1<f64> = Arr1::new(8);
        let mut beta2: Arr1<f64> = Arr1::new(8);
        let mut gamma2: Arr1<f64> = Arr1::new(8);
        let mut delta2: Arr1<f64> = Arr1::new(8);
        let mut beta3: Arr1<f64> = Arr1::new(8);
        let mut gamma3: Arr1<f64> = Arr1::new(8);
        let mut delta3: Arr1<f64> = Arr1::new(8);
        let mut a2_2: f64;
        let mut b2_2: f64;
        let mut c2_2: f64;
        let mut d2_2: f64;
        let mut e2_2: f64;
        let mut f2_2: f64;
        let mut a3_2: f64;
        let mut b3_2: f64;
        let mut c3_2: f64;
        let mut d3_2: f64;
        let mut e3_2: f64;
        let mut f3_2: f64;
        let mut a: f64;
        let mut b: f64;
        let mut c: f64;
        let mut d: f64;
        let mut e: f64;
        let mut is_same: bool;
        let mut is_touch: bool;
        let mut first_index: i32;
        let mut i: i32;
        let mut j: i32;
        let mut k: i32;
        let mut l: i32;
        let mut x_sol: Arr1<f64> = Arr1::new(64);
        let mut y_sol: Arr1<f64> = Arr1::new(64);
        let mut r_sol: Arr1<f64> = Arr1::new(16);
        let mut first_sol: Arr1<i32> = Arr1::new(9);
        let mut x_sol1: Arr1<f64> = Arr1::new(32);
        let mut y_sol1: Arr1<f64> = Arr1::new(32);
        let mut r_sol1: Arr1<f64> = Arr1::new(32);
        let mut first_sol1: Arr1<i32> = Arr1::new(9);
        let mut x: f64;
        let mut y: f64;
        let mut r: f64;
        let mut m: f64;
        let mut n: f64;
        let mut t: f64;
        let mut s_2: f64;
        let mut v: f64;
        let mut p: f64;
        let mut q: f64;
        let mut epsilon: f64;
        let mut cur_sol: i32;
        // Actually we have to find solutions of eight systems of equations:
        // Each equation (X - Xi)2 + (Y - Yi)2 = (R +- Ri)2 means that the circle (X,Y,R) is tangent
        // To the circle (Xi,Yi,Ri)
        // The number of each system is very important
        // Further index i shows the number of the system
        // Further Beta, Gamma and Delta are coefficients of the equation:
        // R +- Ri = Beta*X + Gamma*Y + Delta  where i=2 or i=3
        // Verification do two circles touch each other or not
        // If at least one circle touches other one IsTouch become Standard_Standard_True
        is_touch = ((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2) - (r1 - r2) * (r1 - r2)).abs() <= tolerance
            || ((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2) - (r1 + r2) * (r1 + r2)).abs() <= tolerance
            || ((x1 - x3) * (x1 - x3) + (y1 - y3) * (y1 - y3) - (r1 - r3) * (r1 - r3)).abs() <= tolerance
            || ((x1 - x3) * (x1 - x3) + (y1 - y3) * (y1 - y3) - (r1 + r3) * (r1 + r3)).abs() <= tolerance
            || ((x2 - x3) * (x2 - x3) + (y2 - y3) * (y2 - y3) - (r2 - r3) * (r2 - r3)).abs() <= tolerance
            || ((x2 - x3) * (x2 - x3) + (y2 - y3) * (y2 - y3) - (r2 + r3) * (r2 + r3)).abs() <= tolerance;
        // First step:
        // We are searching for Beta, Gamma and Delta coefficients
        // And also coefficients of the system of second order equations:
        // Obtained by exclusion of R from source systems
        i = 1;
        while i <= 8 {
            if i == 1 || i == 4 || i == 5 || i == 8 {
                if (r1 - r2).abs() > tolerance {
                    beta2.set(i, (x1 - x2) / (r1 - r2))?;
                    gamma2.set(i, (y1 - y2) / (r1 - r2))?;
                    delta2.set(
                        i,
                        (x2 * x2 - x1 * x1 + y2 * y2 - y1 * y1 + (r1 - r2) * (r1 - r2)) / (2.0 * (r1 - r2)),
                    )?;
                }
            } else {
                beta2.set(i, (x1 - x2) / (r1 + r2))?;
                gamma2.set(i, (y1 - y2) / (r1 + r2))?;
                delta2.set(
                    i,
                    (x2 * x2 - x1 * x1 + y2 * y2 - y1 * y1 + (r1 + r2) * (r1 + r2)) / (2.0 * (r1 + r2)),
                )?;
            }
            if (i == 1 || i == 4 || i == 5 || i == 8) && (r1 - r2).abs() <= tolerance {
                a2.set(i, 0.0)?;
                b2.set(i, 0.0)?;
                c2.set(i, 0.0)?;
                d2.set(i, x2 - x1)?;
                e2.set(i, y2 - y1)?;
                f2.set(i, x1 * x1 - x2 * x2 + y1 * y1 - y2 * y2)?;
            } else {
                a2.set(i, beta2.at(i)? * beta2.at(i)? - 1.0)?;
                b2.set(i, beta2.at(i)? * gamma2.at(i)?)?;
                c2.set(i, gamma2.at(i)? * gamma2.at(i)? - 1.0)?;
                d2.set(i, beta2.at(i)? * delta2.at(i)? + x2)?;
                e2.set(i, gamma2.at(i)? * delta2.at(i)? + y2)?;
                f2.set(i, delta2.at(i)? * delta2.at(i)? - x2 * x2 - y2 * y2)?;
            }
            if i == 1 || i == 3 || i == 6 || i == 8 {
                if (r1 - r3).abs() > tolerance {
                    beta3.set(i, (x1 - x3) / (r1 - r3))?;
                    gamma3.set(i, (y1 - y3) / (r1 - r3))?;
                    delta3.set(
                        i,
                        (x3 * x3 - x1 * x1 + y3 * y3 - y1 * y1 + (r1 - r3) * (r1 - r3)) / (2.0 * (r1 - r3)),
                    )?;
                }
            } else {
                beta3.set(i, (x1 - x3) / (r1 + r3))?;
                gamma3.set(i, (y1 - y3) / (r1 + r3))?;
                delta3.set(
                    i,
                    (x3 * x3 - x1 * x1 + y3 * y3 - y1 * y1 + (r1 + r3) * (r1 + r3)) / (2.0 * (r1 + r3)),
                )?;
            }
            if (i == 1 || i == 3 || i == 6 || i == 8) && (r1 - r3).abs() <= tolerance {
                a3.set(i, 0.0)?;
                b3.set(i, 0.0)?;
                c3.set(i, 0.0)?;
                d3.set(i, x3 - x1)?;
                e3.set(i, y3 - y1)?;
                f3.set(i, x1 * x1 - x3 * x3 + y1 * y1 - y3 * y3)?;
            } else {
                a3.set(i, beta3.at(i)? * beta3.at(i)? - 1.0)?;
                b3.set(i, beta3.at(i)? * gamma3.at(i)?)?;
                c3.set(i, gamma3.at(i)? * gamma3.at(i)? - 1.0)?;
                d3.set(i, beta3.at(i)? * delta3.at(i)? + x3)?;
                e3.set(i, gamma3.at(i)? * delta3.at(i)? + y3)?;
                f3.set(i, delta3.at(i)? * delta3.at(i)? - x3 * x3 - y3 * y3)?;
            }
            i += 1;
        }
        // Second step:
        // We are searching for the couple (X,Y) as a solution  of the system:
        cur_sol = 1;
        i = 1;
        while i <= 8 {
            a2_2 = a2.at(i)?;
            a3_2 = a3.at(i)?;
            b2_2 = b2.at(i)?;
            b3_2 = b3.at(i)?;
            c2_2 = c2.at(i)?;
            c3_2 = c3.at(i)?;
            d2_2 = d2.at(i)?;
            d3_2 = d3.at(i)?;
            e2_2 = e2.at(i)?;
            e3_2 = e3.at(i)?;
            f2_2 = f2.at(i)?;
            f3_2 = f3.at(i)?;
            first_sol.set(i, cur_sol)?;
            // In some cases we know that some systems have no solution in any case due to qualifiers
            if (i == 2 || i == 5 || i == 6 || i == 8) && (qualified1.is_enclosed() || qualified1.is_enclosing())
                || (i == 1 || i == 3 || i == 4 || i == 7) && qualified1.is_outside()
            {
                i += 1;
                continue;
            }
            if (i == 3 || i == 5 || i == 7 || i == 8) && (qualified2.is_enclosed() || qualified2.is_enclosing())
                || (i == 1 || i == 2 || i == 4 || i == 6) && qualified2.is_outside()
            {
                i += 1;
                continue;
            }
            if (i == 4 || i == 6 || i == 7 || i == 8) && (qualified3.is_enclosed() || qualified3.is_enclosing())
                || (i == 1 || i == 2 || i == 3 || i == 5) && qualified3.is_outside()
            {
                i += 1;
                continue;
            }
            // Check is Cir1 a solution of this system or not
            // In that case equations are equal to each other
            if (a2_2 - a3_2).abs() <= tolerance
                && (b2_2 - b3_2).abs() <= tolerance
                && (c2_2 - c3_2).abs() <= tolerance
                && (d2_2 - d3_2).abs() <= tolerance
                && (e2_2 - e3_2).abs() <= tolerance
                && (f2_2 - f3_2).abs() <= tolerance
            {
                x_sol.set(cur_sol, x1)?;
                y_sol.set(cur_sol, y1)?;
                cur_sol += 1;
                i += 1;
                continue;
            }
            if a2_2.abs() <= tolerance {
                // Searching for solution of the equation Ay2 + By + C = 0
                a = c2_2;
                b = 2.0 * e2_2;
                c = f2_2;
                let mut y_roots = DirectPolynomialRoots::quadratic(a, b, c);
                if y_roots.is_done() && !y_roots.infinite_roots() {
                    k = 1;
                    while k <= y_roots.nb_solutions() {
                        // For each y solution:
                        y = y_roots.value(k)?;
                        // Searching for solution of the equation Ax2 + Bx + C = 0
                        if (k != 2 || (y - y_roots.value(1)?).abs() > 10.0 * tolerance)
                            && (b2_2 * y + d2_2).abs() <= b2_2 * tolerance
                        {
                            a = a3_2;
                            b = 2.0 * (b3_2 * y + d3_2);
                            c = c3_2 * (y * y) + 2.0 * e3_2 * y + f3_2;
                            let mut x_roots = DirectPolynomialRoots::quadratic(a, b, c);
                            if x_roots.is_done() && !x_roots.infinite_roots() {
                                j = 1;
                                while j <= x_roots.nb_solutions() {
                                    x = x_roots.value(j)?;
                                    if j != 2 || (x - x_roots.value(1)?).abs() > 10.0 * tolerance {
                                        x_sol.set(cur_sol, x)?;
                                        y_sol.set(cur_sol, y)?;
                                        cur_sol += 1;
                                    }
                                    j += 1;
                                }
                            }
                        }
                        k += 1;
                    }
                }
                a = a3_2 * c2_2 * c2_2 - 4.0 * b2_2 * (b3_2 * c2_2 - b2_2 * c3_2);
                b = 4.0 * a3_2 * c2_2 * e2_2 - 4.0 * b3_2 * (c2_2 * d2_2 + 2.0 * b2_2 * e2_2)
                    + 4.0 * b2_2 * (2.0 * c3_2 * d2_2 - c2_2 * d3_2 + 2.0 * b2_2 * e3_2);
                c = 2.0 * a3_2 * (c2_2 * f2_2 + 2.0 * e2_2 * e2_2) - 4.0 * b3_2 * (b2_2 * f2_2 + 2.0 * e2_2 * d2_2)
                    + 4.0 * c3_2 * d2_2 * d2_2
                    - 4.0 * d3_2 * (c2_2 * d2_2 + 2.0 * b2_2 * e2_2)
                    + 16.0 * b2_2 * e3_2 * d2_2
                    + 4.0 * b2_2 * b2_2 * f3_2;
                d = 4.0 * a3_2 * e2_2 * f2_2
                    - 4.0 * b3_2 * d2_2 * f2_2
                    - 4.0 * d3_2 * (b2_2 * f2_2 + 2.0 * d2_2 * e2_2)
                    + 8.0 * d2_2 * d2_2 * e3_2
                    + 8.0 * b2_2 * d2_2 * f3_2;
                e = a3_2 * f2_2 * f2_2 - 4.0 * d2_2 * d3_2 * f2_2 + 4.0 * d2_2 * d2_2 * f3_2;
                // Searching for solution of the equation Ay4 + By3 + Cy2 + Dy + E = 0
                // Special case: one circle touches other
                if is_touch {
                    // Derivation of the equation Ay4 + By3 + Cy2 + Dy + E
                    let mut y_roots1 = DirectPolynomialRoots::cubic(4.0 * a, 3.0 * b, 2.0 * c, d);
                    if y_roots1.is_done() && !y_roots1.infinite_roots() {
                        k = 1;
                        while k <= y_roots1.nb_solutions() {
                            y = y_roots1.value(k)?;
                            // Check if this value is already caught
                            is_same = false;
                            l = 1;
                            while l < k {
                                if (y - y_roots1.value(l)?).abs() <= 10.0 * tolerance {
                                    is_same = true;
                                }
                                l += 1;
                            }
                            epsilon = (((((4.0 * a * y).abs() + (3.0 * b).abs()) * y).abs() + (2.0 * c).abs()) * y)
                                .abs()
                                + d.abs();
                            if ((((a * y + b) * y + c) * y + d) * y + e).abs() <= epsilon * tolerance {
                                if !is_same && (b2_2 * y + d2_2).abs() > b2_2 * tolerance {
                                    x = -(c2_2 * (y * y) + 2.0 * e2_2 * y + f2_2) / (2.0 * (b2_2 * y + d2_2));
                                    x_sol.set(cur_sol, x)?;
                                    y_sol.set(cur_sol, y)?;
                                    cur_sol += 1;
                                }
                            }
                            k += 1;
                        }
                    }
                }
                let mut y_roots1 = DirectPolynomialRoots::quartic(a, b, c, d, e);
                if y_roots1.is_done() && !y_roots1.infinite_roots() {
                    k = 1;
                    while k <= y_roots1.nb_solutions() {
                        y = y_roots1.value(k)?;
                        // Check if this value is already caught
                        is_same = false;
                        first_index = if i == 1 { 1 } else { first_sol.at(i)? };
                        l = first_index;
                        while l < cur_sol {
                            if (y - y_sol.at(l)?).abs() <= 10.0 * tolerance {
                                is_same = true;
                            }
                            l += 1;
                        }
                        if !is_same && (b2_2 * y + d2_2).abs() > b2_2 * tolerance {
                            x = -(c2_2 * (y * y) + 2.0 * e2_2 * y + f2_2) / (2.0 * (b2_2 * y + d2_2));
                            x_sol.set(cur_sol, x)?;
                            y_sol.set(cur_sol, y)?;
                            cur_sol += 1;
                        }
                        k += 1;
                    }
                }
            } else {
                // Coefficients of the equation     (sy + v)std::sqrt(p2 - q) = (my2 + ny + t)
                m = 2.0 * a3_2 * b2_2 * b2_2 / (a2_2 * a2_2) - 2.0 * b2_2 * b3_2 / a2_2 - a3_2 * c2_2 / a2_2 + c3_2;
                n = 4.0 * a3_2 * b2_2 * d2_2 / (a2_2 * a2_2)
                    - 2.0 * b3_2 * d2_2 / a2_2
                    - 2.0 * b2_2 * d3_2 / a2_2
                    - 2.0 * a3_2 * e2_2 / a2_2
                    + 2.0 * e3_2;
                t = 2.0 * a3_2 * d2_2 * d2_2 / (a2_2 * a2_2) - 2.0 * d2_2 * d3_2 / a2_2 - a3_2 * f2_2 / a2_2 + f3_2;
                s_2 = 2.0 * b3_2 - 2.0 * a3_2 * b2_2 / a2_2;
                v = 2.0 * d3_2 - 2.0 * d2_2 * a3_2 / a2_2;
                if s_2.abs() <= tolerance && v.abs() <= tolerance {
                    let mut y_roots = DirectPolynomialRoots::quadratic(m, n, t);
                    if y_roots.is_done() && !y_roots.infinite_roots() {
                        k = 1;
                        while k <= y_roots.nb_solutions() {
                            // For each y solution:
                            y = y_roots.value(k)?;
                            p = -(b2_2 * y + d2_2) / a2_2;
                            q = (c2_2 * (y * y) + 2.0 * e2_2 * y + f2_2) / a2_2;
                            epsilon = 2.0
                                * (((b2_2 * b2_2 + (a2_2 * c2_2).abs()) * y).abs()
                                    + (b2_2 * d2_2).abs()
                                    + (a2_2 * e2_2).abs())
                                / (a2_2 * a2_2);
                            if (k != 2 || (y - y_roots.value(1)?).abs() > 10.0 * tolerance)
                                && p * p - q >= -epsilon * tolerance
                            {
                                a = a2_2;
                                b = 2.0 * (b2_2 * y + d2_2);
                                c = c2_2 * y * y + 2.0 * e2_2 * y + f2_2;
                                let mut x_roots = DirectPolynomialRoots::quadratic(a, b, c);
                                if x_roots.is_done() && !x_roots.infinite_roots() {
                                    l = 1;
                                    while l <= x_roots.nb_solutions() {
                                        // For each x solution:
                                        x = x_roots.value(l)?;
                                        if l != 2 || (x - x_roots.value(1)?).abs() > 10.0 * tolerance {
                                            x_sol.set(cur_sol, x)?;
                                            y_sol.set(cur_sol, y)?;
                                            cur_sol += 1;
                                        }
                                        l += 1;
                                    }
                                }
                            }
                            k += 1;
                        }
                    }
                } else {
                    a = s_2 * s_2 * (b2_2 * b2_2 - a2_2 * c2_2) - m * m * a2_2 * a2_2;
                    b = 2.0 * s_2 * v * (b2_2 * b2_2 - a2_2 * c2_2) + 2.0 * s_2 * s_2 * (b2_2 * d2_2 - a2_2 * e2_2)
                        - 2.0 * m * n * a2_2 * a2_2;
                    c = v * v * (b2_2 * b2_2 - a2_2 * c2_2)
                        + 4.0 * s_2 * v * (b2_2 * d2_2 - a2_2 * e2_2)
                        + s_2 * s_2 * (d2_2 * d2_2 - a2_2 * f2_2)
                        - a2_2 * a2_2 * (2.0 * m * t + n * n);
                    d = 2.0 * v * v * (b2_2 * d2_2 - a2_2 * e2_2) + 2.0 * s_2 * v * (d2_2 * d2_2 - a2_2 * f2_2)
                        - 2.0 * n * t * a2_2 * a2_2;
                    e = v * v * (d2_2 * d2_2 - a2_2 * f2_2) - t * t * a2_2 * a2_2;
                    // Searching for solution of the equation Ay4 + By3 + Cy2 + Dy + E = 0
                    // Special case: one circle touches other
                    if is_touch {
                        // Derivation of the equation Ay4 + By3 + Cy2 + Dy + E
                        let mut y_roots1 = DirectPolynomialRoots::cubic(4.0 * a, 3.0 * b, 2.0 * c, d);
                        if y_roots1.is_done() && !y_roots1.infinite_roots() {
                            k = 1;
                            while k <= y_roots1.nb_solutions() {
                                y = y_roots1.value(k)?;
                                p = -(b2_2 * y + d2_2) / a2_2;
                                q = (c2_2 * (y * y) + 2.0 * e2_2 * y + f2_2) / a2_2;
                                // Check if this value is already caught
                                is_same = false;
                                first_index = if i == 1 { 1 } else { first_sol.at(i)? };
                                l = first_index;
                                while l < cur_sol {
                                    if (y - y_sol.at(l)?).abs() <= 10.0 * tolerance {
                                        is_same = true;
                                    }
                                    l += 1;
                                }
                                epsilon = (((((4.0 * a * y).abs() + (3.0 * b).abs()) * y).abs() + (2.0 * c).abs()) * y)
                                    .abs()
                                    + d.abs();
                                if ((((a * y + b) * y + c) * y + d) * y + e).abs() <= epsilon * tolerance {
                                    epsilon = 2.0
                                        * (((b2_2 * b2_2 + (a2_2 * c2_2).abs()) * y).abs()
                                            + (b2_2 * d2_2).abs()
                                            + (a2_2 * e2_2).abs())
                                        / (a2_2 * a2_2);
                                    if !is_same && p * p - q >= -epsilon * tolerance {
                                        a = a2_2;
                                        b = 2.0 * (b2_2 * y + d2_2);
                                        c = c2_2 * y * y + 2.0 * e2_2 * y + f2_2;
                                        let mut x_roots = DirectPolynomialRoots::quadratic(a, b, c);
                                        if x_roots.is_done() && !x_roots.infinite_roots() {
                                            l = 1;
                                            while l <= x_roots.nb_solutions() {
                                                // For each x solution:
                                                x = x_roots.value(l)?;
                                                if l != 2 || (x - x_roots.value(1)?).abs() > 10.0 * tolerance {
                                                    x_sol.set(cur_sol, x)?;
                                                    y_sol.set(cur_sol, y)?;
                                                    cur_sol += 1;
                                                }
                                                l += 1;
                                            }
                                        }
                                    }
                                }
                                k += 1;
                            }
                        }
                    }
                    let mut y_roots = DirectPolynomialRoots::quartic(a, b, c, d, e);
                    if y_roots.is_done() && !y_roots.infinite_roots() {
                        k = 1;
                        while k <= y_roots.nb_solutions() {
                            // For each y solution:
                            y = y_roots.value(k)?;
                            p = -(b2_2 * y + d2_2) / a2_2;
                            q = (c2_2 * (y * y) + 2.0 * e2_2 * y + f2_2) / a2_2;
                            // Check if this value is already caught
                            is_same = false;
                            l = 1;
                            while l < k {
                                if (y - y_roots.value(l)?).abs() <= 10.0 * tolerance {
                                    is_same = true;
                                }
                                l += 1;
                            }
                            epsilon = 2.0
                                * (((b2_2 * b2_2 + (a2_2 * c2_2).abs()) * y).abs()
                                    + (b2_2 * d2_2).abs()
                                    + (a2_2 * e2_2).abs())
                                / (a2_2 * a2_2);
                            if !is_same && p * p - q >= -epsilon * tolerance {
                                a = a2_2;
                                b = 2.0 * (b2_2 * y + d2_2);
                                c = c2_2 * y * y + 2.0 * e2_2 * y + f2_2;
                                let mut x_roots = DirectPolynomialRoots::quadratic(a, b, c);
                                if x_roots.is_done() && !x_roots.infinite_roots() {
                                    l = 1;
                                    while l <= x_roots.nb_solutions() {
                                        // For each x solution:
                                        x = x_roots.value(l)?;
                                        if l != 2 || (x - x_roots.value(1)?).abs() > 10.0 * tolerance {
                                            x_sol.set(cur_sol, x)?;
                                            y_sol.set(cur_sol, y)?;
                                            cur_sol += 1;
                                        }
                                        l += 1;
                                    }
                                }
                            }
                            k += 1;
                        }
                    }
                }
            }
            i += 1;
        }
        first_sol.set(9, cur_sol)?;
        // Third step:
        // Check of couples (X,Y) and searching for R. R must be great than 0
        cur_sol = 1;
        i = 1;
        while i <= 8 {
            first_sol1.set(i, cur_sol)?;
            j = first_sol.at(i)?;
            while j < first_sol.at(i + 1)? {
                x = x_sol.at(j)?;
                y = y_sol.at(j)?;
                // In some cases when R1 = R2 :
                if (i == 1 || i == 4 || i == 5 || i == 8) && (r1 - r2).abs() <= tolerance {
                    if i == 1 || i == 4 {
                        r = r1 + ((x - x1) * (x - x1) + (y - y1) * (y - y1)).sqrt();
                        epsilon = 10.0 * (2.0 * (r - r2).abs() + (x - x2).abs() + (y - y2).abs());
                        if ((r - r2) * (r - r2) - (x - x2) * (x - x2) - (y - y2) * (y - y2)).abs()
                            <= epsilon * tolerance
                        {
                            x_sol1.set(cur_sol, x)?;
                            y_sol1.set(cur_sol, y)?;
                            r_sol1.set(cur_sol, r)?;
                            cur_sol += 1;
                        }
                        r = r1 - ((x - x1) * (x - x1) + (y - y1) * (y - y1)).sqrt();
                        epsilon = 10.0 * (2.0 * (r - r2).abs() + (x - x2).abs() + (y - y2).abs());
                        if r > tolerance
                            && ((r - r2) * (r - r2) - (x - x2) * (x - x2) - (y - y2) * (y - y2)).abs()
                                <= epsilon * tolerance
                        {
                            x_sol1.set(cur_sol, x)?;
                            y_sol1.set(cur_sol, y)?;
                            r_sol1.set(cur_sol, r)?;
                            cur_sol += 1;
                        }
                    } else {
                        r = -r1 + ((x - x1) * (x - x1) + (y - y1) * (y - y1)).sqrt();
                        if r > tolerance {
                            x_sol1.set(cur_sol, x)?;
                            y_sol1.set(cur_sol, y)?;
                            r_sol1.set(cur_sol, r)?;
                            cur_sol += 1;
                        }
                    }
                } else {
                    // Other cases
                    if i == 1 || i == 4 {
                        r = r2 + beta2.at(i)? * x + gamma2.at(i)? * y + delta2.at(i)?;
                        if r > tolerance {
                            x_sol1.set(cur_sol, x)?;
                            y_sol1.set(cur_sol, y)?;
                            r_sol1.set(cur_sol, r)?;
                            cur_sol += 1;
                        }
                    }
                    if i == 5 || i == 8 {
                        r = -r2 - beta2.at(i)? * x - gamma2.at(i)? * y - delta2.at(i)?;
                        if r > tolerance {
                            x_sol1.set(cur_sol, x)?;
                            y_sol1.set(cur_sol, y)?;
                            r_sol1.set(cur_sol, r)?;
                            cur_sol += 1;
                        }
                    }
                    if i == 3 || i == 7 {
                        r = -r2 + beta2.at(i)? * x + gamma2.at(i)? * y + delta2.at(i)?;
                        if r > tolerance {
                            x_sol1.set(cur_sol, x)?;
                            y_sol1.set(cur_sol, y)?;
                            r_sol1.set(cur_sol, r)?;
                            cur_sol += 1;
                        }
                    }
                    if i == 2 || i == 6 {
                        r = r2 - beta2.at(i)? * x - gamma2.at(i)? * y - delta2.at(i)?;
                        if r > tolerance {
                            x_sol1.set(cur_sol, x)?;
                            y_sol1.set(cur_sol, y)?;
                            r_sol1.set(cur_sol, r)?;
                            cur_sol += 1;
                        }
                    }
                }
                j += 1;
            }
            i += 1;
        }
        first_sol1.set(9, cur_sol)?;
        // Fourth step
        // Check of triplets (X,Y,R)
        cur_sol = 1;
        i = 1;
        while i <= 8 {
            first_sol.set(i, cur_sol)?;
            j = first_sol1.at(i)?;
            while j < first_sol1.at(i + 1)? {
                x = x_sol1.at(j)?;
                y = y_sol1.at(j)?;
                r = r_sol1.at(j)?;
                // In some cases when R1 = R3 :
                if (i == 1 || i == 3 || i == 6 || i == 8) && (r1 - r3).abs() <= tolerance {
                    if i == 1 || i == 3 {
                        epsilon = 10.0 * (2.0 * (r - r3).abs() + (x - x3).abs() + (y - y3).abs());
                        if ((r - r3) * (r - r3) - (x - x3) * (x - x3) - (y - y3) * (y - y3)).abs()
                            <= epsilon * tolerance
                        {
                            x_sol.set(cur_sol, x)?;
                            y_sol.set(cur_sol, y)?;
                            r_sol.set(cur_sol, r)?;
                            cur_sol += 1;
                        }
                    } else {
                        epsilon = 10.0 * (2.0 * (r + r3) + (x - x3).abs() + (y - y3).abs());
                        if ((r + r3) * (r + r3) - (x - x3) * (x - x3) - (y - y3) * (y - y3)).abs()
                            <= epsilon * tolerance
                        {
                            x_sol.set(cur_sol, x)?;
                            y_sol.set(cur_sol, y)?;
                            r_sol.set(cur_sol, r)?;
                            cur_sol += 1;
                        }
                    }
                } else {
                    // Other cases
                    epsilon = 10.0 * (beta3.at(i)?.abs() + gamma3.at(i)?.abs() + 1.0);
                    if i == 1 || i == 3 {
                        if (r3 + beta3.at(i)? * x + gamma3.at(i)? * y + delta3.at(i)? - r).abs() <= epsilon * tolerance
                        {
                            x_sol.set(cur_sol, x)?;
                            y_sol.set(cur_sol, y)?;
                            r_sol.set(cur_sol, r)?;
                            cur_sol += 1;
                        }
                    }
                    if i == 6 || i == 8 {
                        if (r3 + beta3.at(i)? * x + gamma3.at(i)? * y + delta3.at(i)? + r).abs() <= epsilon * tolerance
                        {
                            x_sol.set(cur_sol, x)?;
                            y_sol.set(cur_sol, y)?;
                            r_sol.set(cur_sol, r)?;
                            cur_sol += 1;
                        }
                    }
                    if i == 4 || i == 7 {
                        if (beta3.at(i)? * x + gamma3.at(i)? * y + delta3.at(i)? - r - r3).abs() <= epsilon * tolerance
                        {
                            x_sol.set(cur_sol, x)?;
                            y_sol.set(cur_sol, y)?;
                            r_sol.set(cur_sol, r)?;
                            cur_sol += 1;
                        }
                    }
                    if i == 2 || i == 5 {
                        if (r - r3 + beta3.at(i)? * x + gamma3.at(i)? * y + delta3.at(i)?).abs() <= epsilon * tolerance
                        {
                            x_sol.set(cur_sol, x)?;
                            y_sol.set(cur_sol, y)?;
                            r_sol.set(cur_sol, r)?;
                            cur_sol += 1;
                        }
                    }
                }
                j += 1;
            }
            i += 1;
        }
        first_sol.set(9, cur_sol)?;
        // Fifth step:
        // We have found all solutions. We have to calculate some parameters for each one
        i = 1;
        while i <= 8 {
            j = first_sol.at(i)?;
            while j < first_sol.at(i + 1)? {
                if qualified1.is_enclosed() && r_sol.at(j)? > r1 || qualified1.is_enclosing() && r_sol.at(j)? < r1 {
                    j += 1;
                    continue;
                }
                if qualified2.is_enclosed() && r_sol.at(j)? > r2 || qualified2.is_enclosing() && r_sol.at(j)? < r2 {
                    j += 1;
                    continue;
                }
                if qualified3.is_enclosed() && r_sol.at(j)? > r3 || qualified3.is_enclosing() && r_sol.at(j)? < r3 {
                    j += 1;
                    continue;
                }
                s.nbr_sol += 1;
                // RLE, avoid out of range
                if s.nbr_sol > s.cirsol.upper() {
                    s.nbr_sol = s.cirsol.upper();
                }
                let mut center = Pnt2d::new(x_sol.at(j)?, y_sol.at(j)?);
                s.cirsol
                    .set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), r_sol.at(j)?))?;
                let mut distcc1 = center.distance(&center1);
                if !qualified1.is_unqualified() {
                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                } else if (distcc1 + r_sol.at(j)? - r1).abs() <= tol {
                    s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                } else if (distcc1 - r1 - r_sol.at(j)?).abs() <= tol {
                    s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                } else {
                    s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                }
                let mut distcc2 = center.distance(&center1);
                if !qualified2.is_unqualified() {
                    s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                } else if (distcc2 + r_sol.at(j)? - r2).abs() <= tol {
                    s.qualifier2.set(s.nbr_sol, Position::Enclosed)?;
                } else if (distcc2 - r2 - r_sol.at(j)?).abs() <= tol {
                    s.qualifier2.set(s.nbr_sol, Position::Outside)?;
                } else {
                    s.qualifier2.set(s.nbr_sol, Position::Enclosing)?;
                }
                let mut distcc3 = center.distance(&center1);
                if !qualified3.is_unqualified() {
                    s.qualifier3.set(s.nbr_sol, qualified3.qualifier())?;
                } else if (distcc3 + r_sol.at(j)? - r3).abs() <= tol {
                    s.qualifier3.set(s.nbr_sol, Position::Enclosed)?;
                } else if (distcc3 - r3 - r_sol.at(j)?).abs() <= tol {
                    s.qualifier3.set(s.nbr_sol, Position::Outside)?;
                } else {
                    s.qualifier3.set(s.nbr_sol, Position::Enclosing)?;
                }
                if center.distance(cir1.location()) <= tolerance {
                    s.the_same1.set(s.nbr_sol, 1)?;
                } else {
                    s.the_same1.set(s.nbr_sol, 0)?;
                    let mut dc: Dir2d;
                    if i == 2 || i == 5 || i == 6 || i == 8 || r_sol.at(j)? > r1 {
                        dc = dir2d_xy(cir1.location().xy() - center.xy());
                    } else {
                        dc = dir2d_xy(center.xy() - cir1.location().xy());
                    }
                    s.pnttg1sol
                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + r_sol.at(j)? * dc.xy()))?;
                    s.par1sol.set(
                        s.nbr_sol,
                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                    )?;
                    s.pararg1
                        .set(s.nbr_sol, elclib::parameter_circ2d(&cir1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                }
                if center.distance(cir2.location()) <= tolerance {
                    s.the_same2.set(s.nbr_sol, 1)?;
                } else {
                    s.the_same2.set(s.nbr_sol, 0)?;
                    let mut dc: Dir2d;
                    if i == 3 || i == 5 || i == 7 || i == 8 || r_sol.at(j)? > r2 {
                        dc = dir2d_xy(cir2.location().xy() - center.xy());
                    } else {
                        dc = dir2d_xy(center.xy() - cir2.location().xy());
                    }
                    s.pnttg2sol
                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + r_sol.at(j)? * dc.xy()))?;
                    s.par2sol.set(
                        s.nbr_sol,
                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                    )?;
                    s.pararg2
                        .set(s.nbr_sol, elclib::parameter_circ2d(&cir2, &s.pnttg2sol.at(s.nbr_sol)?))?;
                }
                if center.distance(cir3.location()) <= tolerance {
                    s.the_same3.set(s.nbr_sol, 1)?;
                } else {
                    s.the_same3.set(s.nbr_sol, 0)?;
                    let mut dc: Dir2d;
                    if i == 4 || i == 6 || i == 7 || i == 8 || r_sol.at(j)? > r3 {
                        dc = dir2d_xy(cir3.location().xy() - center.xy());
                    } else {
                        dc = dir2d_xy(center.xy() - cir3.location().xy());
                    }
                    s.pnttg3sol
                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + r_sol.at(j)? * dc.xy()))?;
                    s.par3sol.set(
                        s.nbr_sol,
                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg3sol.at(s.nbr_sol)?),
                    )?;
                    s.pararg3
                        .set(s.nbr_sol, elclib::parameter_circ2d(&cir3, &s.pnttg3sol.at(s.nbr_sol)?))?;
                }
                j += 1;
            }
            i += 1;
        }
        s.well_done = true;
        Ok(s)
    }

    /// GccAna_Circ2d3Tan::GccAna_Circ2d3Tan(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedCirc Qualified2, GccEnt_QualifiedLin Qualified3, double Tolerance)
    pub fn circ_circ_lin(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCirc,
        qualified3: &QualifiedLin,
        tolerance: f64,
    ) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(16);

        let mut dirx = Dir2d::DX;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
            || !(qualified3.is_enclosed() || qualified3.is_outside() || qualified3.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut c1 = qualified1.qualified();
        let mut c2 = qualified2.qualified();
        let mut l3 = qualified3.qualified();
        let mut r1 = c1.radius();
        let mut r2 = c2.radius();
        let mut center1 = *c1.location();
        let mut center2 = *c2.location();
        let mut origin3 = *l3.location();
        let mut dir3 = *l3.direction();
        let mut norm_l3 = dir2d(-dir3.y(), dir3.x());
        let mut radius: Arr1<f64> = Arr1::new(2);
        let mut bis1 = CircLin2dBisec::circ_lin(&c1, &l3)?;
        let mut bis2 = CircLin2dBisec::circ_lin(&c2, &l3)?;
        if bis1.is_done() && bis2.is_done() {
            let mut nbsolution1 = bis1.nb_solutions()?;
            let mut nbsolution2 = bis2.nb_solutions()?;
            for i in 1..=nbsolution1 {
                let mut sol1 = bis1.this_solution(i)?;
                let mut typ1 = sol1.arc_type();
                let mut intp = AnaIntersection::default();
                for k in 1..=nbsolution2 {
                    let mut sol2 = bis2.this_solution(k)?;
                    let mut typ2 = sol2.arc_type();
                    if typ1 == IType::Lin {
                        if typ2 == IType::Lin {
                            intp.perform_lin_lin(&sol1.line()?, &sol2.line()?);
                        } else if typ2 == IType::Par {
                            intp.perform_lin_conic(&sol1.line()?, &Conic::from_parab(&sol2.parabola()?));
                        }
                    } else if typ1 == IType::Par {
                        if typ2 == IType::Lin {
                            intp.perform_lin_conic(&sol2.line()?, &Conic::from_parab(&sol1.parabola()?));
                        } else if typ2 == IType::Par {
                            intp.perform_parab_conic(&sol1.parabola()?, &Conic::from_parab(&sol2.parabola()?));
                        }
                    }
                    if intp.is_done() {
                        if !intp.is_empty()? {
                            for j in 1..=intp.nb_points()? {
                                let mut rradius = 0.0;
                                let mut center = *intp.point(j)?.value();
                                // Pop : if the coordinates are too great, no creation
                                if center.x() > 10000000000.0 || center.y() > 10000000000.0 {
                                    break;
                                }
                                let mut dist1 = center.distance(c1.location());
                                let mut dist2 = center.distance(c2.location());
                                let mut dist3 = l3.distance(&center);
                                // Pop : if the coordinates are too great, no creation
                                if dist3 > 10000000000.0 {
                                    break;
                                }
                                let mut nbsol1 = 0;
                                let mut nbsol2 = 0;
                                let mut nbsol3 = 0;
                                let mut ok = false;
                                if qualified1.is_enclosed() {
                                    if dist1 - r1 < tolerance {
                                        radius.set(1, (r1 - dist1).abs())?;
                                        nbsol1 = 1;
                                        ok = true;
                                    }
                                } else if qualified1.is_outside() {
                                    if r1 - dist1 < tolerance {
                                        radius.set(1, (r1 - dist1).abs())?;
                                        nbsol1 = 1;
                                        ok = true;
                                    }
                                } else if qualified1.is_enclosing() {
                                    ok = true;
                                    nbsol1 = 1;
                                    radius.set(1, (r1 - dist1).abs())?;
                                } else if qualified1.is_unqualified() {
                                    ok = true;
                                    nbsol1 = 2;
                                    radius.set(1, (r1 - dist1).abs())?;
                                    radius.set(2, r1 + dist1)?;
                                }
                                if qualified2.is_enclosed() && ok {
                                    if dist2 - r2 < tolerance {
                                        for ii in 1..=nbsol1 {
                                            if (radius.at(ii)? - (r2 - dist2).abs()).abs() < tol {
                                                radius.set(1, (r2 - dist2).abs())?;
                                                ok = true;
                                                nbsol2 = 1;
                                            }
                                        }
                                    }
                                } else if qualified2.is_outside() && ok {
                                    if r2 - dist2 < tolerance {
                                        for ii in 1..=nbsol1 {
                                            if (radius.at(ii)? - (r2 - dist2).abs()).abs() < tol {
                                                radius.set(1, (r2 - dist2).abs())?;
                                                ok = true;
                                                nbsol2 = 1;
                                            }
                                        }
                                    }
                                } else if qualified2.is_enclosing() && ok {
                                    for ii in 1..=nbsol1 {
                                        if (radius.at(ii)? - r2 - dist2).abs() < tol {
                                            radius.set(1, r2 + dist2)?;
                                            ok = true;
                                            nbsol2 = 1;
                                        }
                                    }
                                } else if qualified2.is_unqualified() && ok {
                                    for ii in 1..=nbsol1 {
                                        if (radius.at(ii)? - (r2 - dist2).abs()).abs() < tol {
                                            rradius = (r2 - dist2).abs();
                                            ok = true;
                                            nbsol2 += 1;
                                        } else if (radius.at(ii)? - r2 - dist2).abs() < tol {
                                            rradius = r2 + dist2;
                                            ok = true;
                                            nbsol2 += 1;
                                        }
                                    }
                                    if nbsol2 == 1 {
                                        radius.set(1, rradius)?;
                                    } else if nbsol2 == 2 {
                                        radius.set(1, (r2 - dist2).abs())?;
                                        radius.set(2, r2 + dist2)?;
                                    }
                                }
                                if qualified3.is_enclosed() && ok {
                                    if (l3.location().x() - center.x()) * -l3.direction().y()
                                        + (l3.location().y() - center.y()) * l3.direction().x()
                                        <= 0.0
                                    {
                                        ok = true;
                                        nbsol3 = 1;
                                    }
                                } else if qualified2.is_outside() && ok {
                                    if (l3.location().x() - center.x()) * -l3.direction().y()
                                        + (l3.location().y() - center.y()) * l3.direction().x()
                                        >= 0.0
                                    {
                                        ok = true;
                                        nbsol3 = 1;
                                    }
                                } else if qualified2.is_unqualified() && ok {
                                    ok = true;
                                    nbsol3 = 1;
                                }
                                if ok {
                                    for ind3 in 1..=nbsol3 {
                                        s.nbr_sol += 1;
                                        s.cirsol
                                            .set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius.at(ind3)?))?;
                                        let mut distcc1 = center.distance(&center1);
                                        if !qualified1.is_unqualified() {
                                            s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                        } else if (distcc1 + radius.at(ind3)? - r1).abs() < tol {
                                            s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                        } else if (distcc1 - r1 - radius.at(ind3)?).abs() < tol {
                                            s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                        } else {
                                            s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                        }
                                        let mut distcc2 = center.distance(&center1);
                                        if !qualified2.is_unqualified() {
                                            s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                        } else if (distcc2 + radius.at(ind3)? - r2).abs() < tol {
                                            s.qualifier2.set(s.nbr_sol, Position::Enclosed)?;
                                        } else if (distcc2 - r2 - radius.at(ind3)?).abs() < tol {
                                            s.qualifier2.set(s.nbr_sol, Position::Outside)?;
                                        } else {
                                            s.qualifier2.set(s.nbr_sol, Position::Enclosing)?;
                                        }
                                        let mut dc3 = dir2d_xy(origin3.xy() - center.xy());
                                        if !qualified3.is_unqualified() {
                                            s.qualifier3.set(s.nbr_sol, qualified3.qualifier())?;
                                        } else if dc3.dot(&norm_l3) > 0.0 {
                                            s.qualifier3.set(s.nbr_sol, Position::Outside)?;
                                        } else {
                                            s.qualifier3.set(s.nbr_sol, Position::Enclosed)?;
                                        }
                                        if center.distance(c1.location()) <= tolerance
                                            && (radius.at(ind3)? - r1).abs() <= tolerance
                                        {
                                            s.the_same1.set(s.nbr_sol, 1)?;
                                        } else {
                                            s.the_same1.set(s.nbr_sol, 0)?;
                                            let mut dc = dir2d_xy(c1.location().xy() - center.xy());
                                            s.pnttg1sol.set(
                                                s.nbr_sol,
                                                Pnt2d::from_xy(center.xy() + radius.at(ind3)? * dc.xy()),
                                            )?;
                                            // POP for protection if cirsol(NbrSol).Location == pnttg1sol(NbrSol)
                                            if s.cirsol
                                                .at(s.nbr_sol)?
                                                .location()
                                                .is_equal(&s.pnttg1sol.at(s.nbr_sol)?, precision::confusion())
                                            {
                                                s.par1sol.set(s.nbr_sol, 1.0)?;
                                            } else {
                                                s.par1sol.set(
                                                    s.nbr_sol,
                                                    elclib::parameter_circ2d(
                                                        &s.cirsol.at(s.nbr_sol)?,
                                                        &s.pnttg1sol.at(s.nbr_sol)?,
                                                    ),
                                                )?;
                                            }
                                            // POP for protection if C1.Location == pnttg1sol(NbrSol)
                                            if c1
                                                .location()
                                                .is_equal(&s.pnttg1sol.at(s.nbr_sol)?, precision::confusion())
                                            {
                                                s.pararg1.set(s.nbr_sol, 1.0)?;
                                            } else {
                                                s.pararg1.set(
                                                    s.nbr_sol,
                                                    elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?),
                                                )?;
                                            }
                                        }
                                        if center.distance(c2.location()) <= tolerance
                                            && (radius.at(ind3)? - r2).abs() <= tolerance
                                        {
                                            s.the_same2.set(s.nbr_sol, 1)?;
                                        } else {
                                            s.the_same2.set(s.nbr_sol, 0)?;
                                            let mut dc = dir2d_xy(c2.location().xy() - center.xy());
                                            s.pnttg2sol.set(
                                                s.nbr_sol,
                                                Pnt2d::from_xy(center.xy() + radius.at(ind3)? * dc.xy()),
                                            )?;
                                            // POP for protection if cirsol(NbrSol).Location == pnttg1sol(NbrSol)
                                            if s.cirsol
                                                .at(s.nbr_sol)?
                                                .location()
                                                .is_equal(&s.pnttg1sol.at(s.nbr_sol)?, precision::confusion())
                                            {
                                                s.par1sol.set(s.nbr_sol, 1.0)?;
                                            } else {
                                                s.par2sol.set(
                                                    s.nbr_sol,
                                                    elclib::parameter_circ2d(
                                                        &s.cirsol.at(s.nbr_sol)?,
                                                        &s.pnttg2sol.at(s.nbr_sol)?,
                                                    ),
                                                )?;
                                            }
                                            // POP for protection if C2.Location == pnttg2sol(NbrSol)
                                            if c2
                                                .location()
                                                .is_equal(&s.pnttg2sol.at(s.nbr_sol)?, precision::confusion())
                                            {
                                                s.pararg2.set(s.nbr_sol, 1.0)?;
                                            } else {
                                                s.pararg2.set(
                                                    s.nbr_sol,
                                                    elclib::parameter_circ2d(&c2, &s.pnttg2sol.at(s.nbr_sol)?),
                                                )?;
                                            }
                                        }
                                        s.the_same3.set(s.nbr_sol, 0)?;
                                        let mut dc = dir2d_xy(l3.location().xy() - center.xy());
                                        let mut sign = dc.dot(&dir2d(-l3.direction().y(), l3.direction().x()));
                                        dc = dir2d_xy(sign * XY::new(-l3.direction().y(), l3.direction().x()));
                                        s.pnttg3sol
                                            .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius.at(ind3)? * dc.xy()))?;
                                        s.par3sol.set(
                                            s.nbr_sol,
                                            elclib::parameter_circ2d(
                                                &s.cirsol.at(s.nbr_sol)?,
                                                &s.pnttg3sol.at(s.nbr_sol)?,
                                            ),
                                        )?;
                                        s.pararg3.set(
                                            s.nbr_sol,
                                            elclib::parameter_lin2d(&l3, &s.pnttg3sol.at(s.nbr_sol)?),
                                        )?;
                                    }
                                }
                            }
                        }
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d3Tan::GccAna_Circ2d3Tan(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedLin Qualified2, GccEnt_QualifiedLin Qualified3, double Tolerance)
    pub fn circ_lin_lin(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedLin,
        qualified3: &QualifiedLin,
        tolerance: f64,
    ) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(8);

        s.the_same1.init(0);
        let mut dirx = Dir2d::DX;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
            || !(qualified3.is_enclosed() || qualified3.is_outside() || qualified3.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut c1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let mut l3 = qualified3.qualified();
        let mut r1 = c1.radius();
        let mut center1 = *c1.location();
        let mut origin2 = *l2.location();
        let mut dir2 = *l2.direction();
        let mut norm_l2 = dir2d(-dir2.y(), dir2.x());
        let mut origin3 = *l3.location();
        let mut dir3 = *l3.direction();
        let mut norm_l3 = dir2d(-dir3.y(), dir3.x());
        let mut radius: Arr1<f64> = Arr1::new(2);
        let mut bis1 = CircLin2dBisec::circ_lin(&c1, &l2)?;
        let mut bis2 = Lin2dBisec::lin_lin(&l2, &l3)?;
        if bis1.is_done() && bis2.is_done() {
            let mut nbsolution1 = bis1.nb_solutions()?;
            let mut nbsolution2 = bis2.nb_solutions()?;
            for i in 1..=nbsolution1 {
                let mut sol1 = bis1.this_solution(i)?;
                let mut typ1 = sol1.arc_type();
                let mut intp = AnaIntersection::default();
                for k in 1..=nbsolution2 {
                    if typ1 == IType::Lin {
                        intp.perform_lin_lin(&sol1.line()?, &bis2.this_solution(k)?);
                    } else if typ1 == IType::Par {
                        intp.perform_lin_conic(&bis2.this_solution(k)?, &Conic::from_parab(&sol1.parabola()?));
                    }
                    if intp.is_done() {
                        if !intp.is_empty()? && !intp.parallel_elements()? && !intp.identical_elements()? {
                            for j in 1..=intp.nb_points()? {
                                let mut center = *intp.point(j)?.value();
                                let mut dist1 = center.distance(&center1);
                                let mut dist2 = l2.distance(&center);
                                let mut dist3 = l3.distance(&center);
                                let mut nbsol1 = 0;
                                let mut nbsol3 = 0;
                                let mut ok = false;
                                if qualified1.is_enclosed() {
                                    if dist1 - r1 < tolerance {
                                        radius.set(1, (r1 - dist1).abs())?;
                                        nbsol1 = 1;
                                        ok = true;
                                    }
                                } else if qualified1.is_outside() {
                                    if r1 - dist1 < tolerance {
                                        radius.set(1, (r1 - dist1).abs())?;
                                        nbsol1 = 1;
                                        ok = true;
                                    }
                                } else if qualified1.is_enclosing() {
                                    ok = true;
                                    nbsol1 = 1;
                                    radius.set(1, (r1 - dist1).abs())?;
                                } else if qualified1.is_unqualified() {
                                    ok = true;
                                    nbsol1 = 2;
                                    radius.set(1, (r1 - dist1).abs())?;
                                    radius.set(2, r1 + dist1)?;
                                }
                                if qualified2.is_enclosed() && ok {
                                    if (origin2.x() - center.x()) * -dir2.y() + (origin2.y() - center.y()) * dir2.x()
                                        <= 0.0
                                    {
                                        for ii in 1..=nbsol1 {
                                            if (dist2 - radius.at(ii)?).abs() < tol {
                                                ok = true;
                                                radius.set(1, radius.at(ii)?)?;
                                            }
                                        }
                                    }
                                } else if qualified2.is_outside() && ok {
                                    if (origin2.x() - center.x()) * -dir2.y() + (origin2.y() - center.y()) * dir2.x()
                                        >= 0.0
                                    {
                                        for ii in 1..=nbsol1 {
                                            if (dist2 - radius.at(ii)?).abs() < tol {
                                                ok = true;
                                                radius.set(1, radius.at(ii)?)?;
                                            }
                                        }
                                    }
                                } else if qualified2.is_unqualified() && ok {
                                    for ii in 1..=nbsol1 {
                                        if (dist2 - radius.at(ii)?).abs() < tol {
                                            ok = true;
                                            radius.set(1, radius.at(ii)?)?;
                                        }
                                    }
                                }
                                if qualified3.is_enclosed() && ok {
                                    if (origin3.x() - center.x()) * -dir3.y() + (origin3.y() - center.y()) * dir3.x()
                                        <= 0.0
                                    {
                                        if (dist3 - radius.at(1)?).abs() < tol {
                                            ok = true;
                                            nbsol3 = 1;
                                        }
                                    }
                                } else if qualified3.is_outside() && ok {
                                    if (origin3.x() - center.x()) * -dir3.y() + (origin3.y() - center.y()) * dir3.x()
                                        >= 0.0
                                    {
                                        if (dist3 - radius.at(1)?).abs() < tol {
                                            ok = true;
                                            nbsol3 = 1;
                                        }
                                    }
                                } else if qualified3.is_unqualified() && ok {
                                    if (dist3 - radius.at(1)?).abs() < tol {
                                        ok = true;
                                        nbsol3 = 1;
                                    }
                                }
                                if ok {
                                    for m in 1..=nbsol3 {
                                        s.nbr_sol += 1;
                                        s.cirsol
                                            .set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius.at(m)?))?;
                                        let mut distcc1 = center.distance(&center1);
                                        if !qualified1.is_unqualified() {
                                            s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                        } else if (distcc1 + radius.at(m)? - r1).abs() < tol {
                                            s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                        } else if (distcc1 - r1 - radius.at(m)?).abs() < tol {
                                            s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                        } else {
                                            s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                        }
                                        let mut dc2 = dir2d_xy(origin2.xy() - center.xy());
                                        if !qualified2.is_unqualified() {
                                            s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                        } else if dc2.dot(&norm_l2) > 0.0 {
                                            s.qualifier2.set(s.nbr_sol, Position::Outside)?;
                                        } else {
                                            s.qualifier2.set(s.nbr_sol, Position::Enclosed)?;
                                        }
                                        let mut dc3 = dir2d_xy(origin3.xy() - center.xy());
                                        if !qualified3.is_unqualified() {
                                            s.qualifier3.set(s.nbr_sol, qualified3.qualifier())?;
                                        } else if dc3.dot(&norm_l3) > 0.0 {
                                            s.qualifier3.set(s.nbr_sol, Position::Outside)?;
                                        } else {
                                            s.qualifier3.set(s.nbr_sol, Position::Enclosed)?;
                                        }
                                        if center.distance(&center1) <= tolerance
                                            && (radius.at(m)? - r1).abs() <= tolerance
                                        {
                                            s.the_same1.set(s.nbr_sol, 1)?;
                                        } else {
                                            s.the_same1.set(s.nbr_sol, 0)?;
                                            let mut dc = dir2d_xy(center1.xy() - center.xy());
                                            s.pnttg1sol.set(
                                                s.nbr_sol,
                                                Pnt2d::from_xy(center.xy() + radius.at(m)? * dc.xy()),
                                            )?;
                                            s.par1sol.set(
                                                s.nbr_sol,
                                                elclib::parameter_circ2d(
                                                    &s.cirsol.at(s.nbr_sol)?,
                                                    &s.pnttg1sol.at(s.nbr_sol)?,
                                                ),
                                            )?;
                                            s.pararg1.set(
                                                s.nbr_sol,
                                                elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?),
                                            )?;
                                        }
                                        s.the_same2.set(s.nbr_sol, 0)?;
                                        s.the_same3.set(s.nbr_sol, 0)?;
                                        let mut dc = dir2d_xy(origin2.xy() - center.xy());
                                        let mut sign = dc.dot(&dir2d(-dir2.y(), dir2.x()));
                                        dc = dir2d_xy(sign * XY::new(-dir2.y(), dir2.x()));
                                        s.pnttg2sol
                                            .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius.at(m)? * dc.xy()))?;
                                        s.par2sol.set(
                                            s.nbr_sol,
                                            elclib::parameter_circ2d(
                                                &s.cirsol.at(s.nbr_sol)?,
                                                &s.pnttg2sol.at(s.nbr_sol)?,
                                            ),
                                        )?;
                                        s.pararg2.set(
                                            s.nbr_sol,
                                            elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(s.nbr_sol)?),
                                        )?;
                                        dc = dir2d_xy(origin3.xy() - center.xy());
                                        sign = dc.dot(&dir2d(-dir3.y(), dir3.x()));
                                        dc = dir2d_xy(sign * XY::new(-dir3.y(), dir3.x()));
                                        s.pnttg3sol
                                            .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius.at(m)? * dc.xy()))?;
                                        s.par3sol.set(
                                            s.nbr_sol,
                                            elclib::parameter_circ2d(
                                                &s.cirsol.at(s.nbr_sol)?,
                                                &s.pnttg3sol.at(s.nbr_sol)?,
                                            ),
                                        )?;
                                        s.pararg3.set(
                                            s.nbr_sol,
                                            elclib::parameter_lin2d(&l3, &s.pnttg3sol.at(s.nbr_sol)?),
                                        )?;
                                    }
                                }
                            }
                        }
                        s.well_done = true;
                    }
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d3Tan::GccAna_Circ2d3Tan(GccEnt_QualifiedLin Qualified1, GccEnt_QualifiedLin Qualified2, GccEnt_QualifiedLin Qualified3, double)
    pub fn lin_lin_lin(
        qualified1: &QualifiedLin,
        qualified2: &QualifiedLin,
        qualified3: &QualifiedLin,
        _: f64,
    ) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(4);

        s.the_same1.init(0);
        s.the_same2.init(0);
        s.the_same3.init(0);
        let mut dirx = Dir2d::DX;
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
            || !(qualified3.is_enclosed() || qualified3.is_outside() || qualified3.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut l1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let mut l3 = qualified3.qualified();
        let mut origin1 = *l1.location();
        let mut dir1 = *l1.direction();
        let mut norm_l1 = dir2d(-dir1.y(), dir1.x());
        let mut origin2 = *l2.location();
        let mut dir2 = *l2.direction();
        let mut norm_l2 = dir2d(-dir2.y(), dir2.x());
        let mut origin3 = *l3.location();
        let mut dir3 = *l3.direction();
        let mut norm_l3 = dir2d(-dir3.y(), dir3.x());
        let mut xloc1 = origin1.x();
        let mut xloc2 = origin2.x();
        let mut xloc3 = origin3.x();
        let mut yloc1 = origin1.y();
        let mut yloc2 = origin2.y();
        let mut yloc3 = origin3.y();
        let mut xdir1 = dir1.x();
        let mut xdir2 = dir2.x();
        let mut xdir3 = dir3.x();
        let mut ydir1 = dir1.y();
        let mut ydir2 = dir2.y();
        let mut ydir3 = dir3.y();
        let mut bisec1 = Lin2dBisec::lin_lin(&l1, &l2)?;
        let mut bisec2 = Lin2dBisec::lin_lin(&l1, &l3)?;
        let mut ncote1 = 0;
        let mut ncote2 = 0;
        let mut ncote3 = 0;
        let mut cote1: Arr1<f64> = Arr1::new(2);
        let mut cote2: Arr1<f64> = Arr1::new(2);
        let mut cote3: Arr1<f64> = Arr1::new(2);
        let mut nbsol = 0;
        if bisec1.is_done() && bisec2.is_done() {
            for i in 1..=bisec1.nb_solutions()? {
                for j in 1..=bisec2.nb_solutions()? {
                    let mut intp = AnaIntersection::lin_lin(&bisec1.this_solution(i)?, &bisec2.this_solution(j)?);
                    if intp.is_done() {
                        if !intp.is_empty()? {
                            for k in 1..=intp.nb_points()? {
                                nbsol += 1;
                                let mut radius = (l1.distance(intp.point(k)?.value())
                                    + l2.distance(intp.point(k)?.value())
                                    + l3.distance(intp.point(k)?.value()))
                                    / 3.0;
                                let mut center = *intp.point(k)?.value();
                                let mut cx = center.x();
                                let mut cy = center.y();
                                s.cirsol.set(nbsol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                let mut dc1 = dir2d_xy(origin1.xy() - center.xy());
                                if !qualified1.is_unqualified() {
                                    s.qualifier1.set(nbsol, qualified1.qualifier())?;
                                } else if dc1.dot(&norm_l1) > 0.0 {
                                    s.qualifier1.set(nbsol, Position::Outside)?;
                                } else {
                                    s.qualifier1.set(nbsol, Position::Enclosed)?;
                                }
                                let mut dc2 = dir2d_xy(origin2.xy() - center.xy());
                                if !qualified2.is_unqualified() {
                                    s.qualifier2.set(nbsol, qualified2.qualifier())?;
                                } else if dc2.dot(&norm_l2) > 0.0 {
                                    s.qualifier2.set(nbsol, Position::Outside)?;
                                } else {
                                    s.qualifier2.set(nbsol, Position::Enclosed)?;
                                }
                                let mut dc3 = dir2d_xy(origin3.xy() - center.xy());
                                if !qualified3.is_unqualified() {
                                    s.qualifier3.set(nbsol, qualified3.qualifier())?;
                                } else if dc3.dot(&norm_l3) > 0.0 {
                                    s.qualifier3.set(nbsol, Position::Outside)?;
                                } else {
                                    s.qualifier3.set(nbsol, Position::Enclosed)?;
                                }
                                let mut cross1 = dir2d(-ydir1, xdir1).dot(&dir2d(xloc1 - cx, yloc1 - cy));
                                let mut cross2 = dir2d(-ydir2, xdir2).dot(&dir2d(xloc2 - cx, yloc2 - cy));
                                let mut cross3 = dir2d(-ydir3, xdir3).dot(&dir2d(xloc3 - cx, yloc3 - cy));
                                if cross1 != 0.0 {
                                    cross1 = cross1 / cross1.abs();
                                }
                                s.pnttg1sol.set(
                                    nbsol,
                                    Pnt2d::from_xy(XY::new(cx, cy) + cross1 * radius * XY::new(-ydir1, xdir1)),
                                )?;
                                if cross2 != 0.0 {
                                    cross2 = cross2 / cross2.abs();
                                }
                                s.pnttg2sol.set(
                                    nbsol,
                                    Pnt2d::from_xy(XY::new(cx, cy) + cross2 * radius * XY::new(-ydir2, xdir2)),
                                )?;
                                if cross3 != 0.0 {
                                    cross3 = cross3 / cross3.abs();
                                }
                                s.pnttg3sol.set(
                                    nbsol,
                                    Pnt2d::from_xy(XY::new(cx, cy) + cross3 * radius * XY::new(-ydir3, xdir3)),
                                )?;
                                s.par1sol.set(
                                    nbsol,
                                    elclib::parameter_circ2d(&s.cirsol.at(nbsol)?, &s.pnttg1sol.at(nbsol)?),
                                )?;
                                s.pararg1
                                    .set(nbsol, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(nbsol)?))?;
                                s.par2sol.set(
                                    nbsol,
                                    elclib::parameter_circ2d(&s.cirsol.at(nbsol)?, &s.pnttg2sol.at(nbsol)?),
                                )?;
                                s.pararg2
                                    .set(nbsol, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(nbsol)?))?;
                                s.par3sol.set(
                                    nbsol,
                                    elclib::parameter_circ2d(&s.cirsol.at(nbsol)?, &s.pnttg3sol.at(nbsol)?),
                                )?;
                                s.pararg3
                                    .set(nbsol, elclib::parameter_lin2d(&l3, &s.pnttg3sol.at(nbsol)?))?;
                            }
                        }
                        s.well_done = true;
                    }
                }
            }
        }
        if qualified1.is_enclosed() && qualified2.is_enclosed() && qualified3.is_enclosed() {
            ncote1 = 1;
            ncote2 = 1;
            ncote3 = 1;
            cote1.set(1, 1.0)?;
            cote2.set(1, 1.0)?;
            cote3.set(1, 1.0)?;
        } else if qualified1.is_enclosed() && qualified2.is_enclosed() && qualified3.is_outside() {
            ncote1 = 1;
            ncote2 = 1;
            ncote3 = 1;
            cote1.set(1, 1.0)?;
            cote2.set(1, 1.0)?;
            cote3.set(1, -1.0)?;
        } else if qualified1.is_enclosed() && qualified2.is_outside() && qualified3.is_enclosed() {
            ncote1 = 1;
            ncote2 = 1;
            ncote3 = 1;
            cote1.set(1, 1.0)?;
            cote2.set(1, -1.0)?;
            cote3.set(1, 1.0)?;
        } else if qualified1.is_enclosed() && qualified2.is_outside() && qualified3.is_outside() {
            ncote1 = 1;
            ncote2 = 1;
            ncote3 = 1;
            cote1.set(1, 1.0)?;
            cote2.set(1, -1.0)?;
            cote3.set(1, -1.0)?;
        } else if qualified1.is_outside() && qualified2.is_enclosed() && qualified3.is_enclosed() {
            ncote1 = 1;
            ncote2 = 1;
            ncote3 = 1;
            cote1.set(1, -1.0)?;
            cote2.set(1, 1.0)?;
            cote3.set(1, 1.0)?;
        } else if qualified1.is_outside() && qualified2.is_enclosed() && qualified3.is_outside() {
            ncote1 = 1;
            ncote2 = 1;
            ncote3 = 1;
            cote1.set(1, -1.0)?;
            cote2.set(1, 1.0)?;
            cote3.set(1, -1.0)?;
        } else if qualified1.is_outside() && qualified2.is_outside() && qualified3.is_enclosed() {
            ncote1 = 1;
            ncote2 = 1;
            ncote3 = 1;
            cote1.set(1, -1.0)?;
            cote2.set(1, -1.0)?;
            cote3.set(1, 1.0)?;
        } else if qualified1.is_outside() && qualified2.is_outside() && qualified3.is_outside() {
            ncote1 = 1;
            ncote2 = 1;
            ncote3 = 1;
            cote1.set(1, -1.0)?;
            cote2.set(1, -1.0)?;
            cote3.set(1, -1.0)?;
        } else {
            if qualified1.is_unqualified() {
                ncote1 = 2;
                cote1.set(1, 1.0)?;
                cote1.set(2, -1.0)?;
                if qualified2.is_unqualified() {
                    ncote2 = 2;
                    cote2.set(1, 1.0)?;
                    cote2.set(2, -1.0)?;
                    if qualified3.is_unqualified() {
                        ncote3 = 2;
                        cote2.set(1, 1.0)?;
                        cote2.set(2, -1.0)?;
                        s.nbr_sol = nbsol;
                        s.well_done = true;
                    } else if qualified3.is_enclosed() {
                        ncote3 = 1;
                        cote3.set(1, 1.0)?;
                    } else if qualified3.is_outside() {
                        ncote3 = 1;
                        cote3.set(1, -1.0)?;
                    }
                } else if qualified2.is_enclosed() {
                    ncote2 = 1;
                    cote2.set(1, 1.0)?;
                    if qualified3.is_unqualified() {
                        ncote3 = 2;
                        cote3.set(1, 1.0)?;
                        cote3.set(1, -1.0)?;
                    } else if qualified3.is_enclosed() {
                        ncote3 = 1;
                        cote3.set(1, 1.0)?;
                    } else if qualified3.is_outside() {
                        ncote3 = 1;
                        cote3.set(1, -1.0)?;
                    }
                } else if qualified2.is_outside() {
                    ncote2 = 1;
                    cote2.set(1, -1.0)?;
                    if qualified3.is_unqualified() {
                        ncote3 = 2;
                        cote3.set(1, 1.0)?;
                        cote3.set(2, -1.0)?;
                    } else if qualified3.is_enclosed() {
                        ncote3 = 1;
                        cote3.set(1, 1.0)?;
                    } else if qualified3.is_outside() {
                        ncote3 = 1;
                        cote3.set(1, -1.0)?;
                    }
                }
            } else if qualified2.is_unqualified() {
                ncote2 = 2;
                cote2.set(1, 1.0)?;
                cote2.set(2, -1.0)?;
                if qualified1.is_enclosed() {
                    ncote1 = 1;
                    cote1.set(1, 1.0)?;
                    if qualified3.is_unqualified() {
                        ncote3 = 2;
                        cote3.set(1, -1.0)?;
                        cote3.set(1, -1.0)?;
                    } else if qualified3.is_enclosed() {
                        ncote3 = 1;
                        cote3.set(1, 1.0)?;
                    } else if qualified3.is_outside() {
                        ncote3 = 1;
                        cote3.set(1, -1.0)?;
                    }
                } else if qualified1.is_outside() {
                    ncote1 = 1;
                    cote1.set(1, 1.0)?;
                    if qualified3.is_unqualified() {
                        ncote3 = 2;
                        cote3.set(1, 1.0)?;
                        cote3.set(2, -1.0)?;
                    } else if qualified3.is_enclosed() {
                        ncote3 = 1;
                        cote3.set(1, 1.0)?;
                    } else if qualified3.is_outside() {
                        ncote3 = 1;
                        cote3.set(1, -1.0)?;
                    }
                }
            } else if qualified3.is_unqualified() {
                ncote3 = 2;
                cote3.set(1, 1.0)?;
                cote3.set(2, -1.0)?;
                if qualified1.is_enclosed() {
                    ncote1 = 1;
                    cote1.set(1, 1.0)?;
                    if qualified2.is_enclosed() {
                        ncote2 = 1;
                        cote2.set(1, 1.0)?;
                    } else if qualified2.is_outside() {
                        ncote2 = 1;
                        cote2.set(1, -1.0)?;
                    }
                } else if qualified1.is_outside() {
                    ncote1 = 1;
                    cote1.set(1, -1.0)?;
                    if qualified2.is_enclosed() {
                        ncote2 = 1;
                        cote2.set(1, 1.0)?;
                    } else if qualified2.is_outside() {
                        ncote2 = 1;
                        cote2.set(1, -1.0)?;
                    }
                }
            }
        }
        if s.nbr_sol > 0 {
            return Ok(s);
        }
        for i in 1..=nbsol {
            for j1 in 1..=ncote1 {
                for j2 in 1..=ncote2 {
                    for j3 in 1..=ncote3 {
                        if cote2.at(j2)?
                            * ((s.cirsol.at(i)?.location().x() - origin2.x()) * -dir2.y()
                                + (s.cirsol.at(i)?.location().y() - origin2.y()) * dir2.x())
                            > 0.0
                            && cote3.at(j3)?
                                * ((s.cirsol.at(i)?.location().x() - origin3.x()) * -dir3.y()
                                    + (s.cirsol.at(i)?.location().y() - origin3.y()) * dir3.x())
                                > 0.0
                            && cote1.at(j1)?
                                * ((s.cirsol.at(i)?.location().x() - origin1.x()) * -dir1.y()
                                    + (s.cirsol.at(i)?.location().y() - origin1.y()) * dir1.x())
                                > 0.0
                        {
                            s.nbr_sol += 1;
                            s.cirsol.set(s.nbr_sol, s.cirsol.at(i)?)?;
                            let mut radius = s.cirsol.at(s.nbr_sol)?.radius();
                            let mut center = *s.cirsol.at(s.nbr_sol)?.location();
                            let mut dc = dir2d_xy(origin1.xy() - center.xy());
                            let mut sign = dc.dot(&dir2d(-dir1.y(), dir1.x()));
                            dc = dir2d_xy(sign * XY::new(-dir1.y(), dir1.x()));
                            s.pnttg1sol
                                .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc.xy()))?;
                            dc = dir2d_xy(origin2.xy() - center.xy());
                            sign = dc.dot(&dir2d(-dir2.y(), dir2.x()));
                            dc = dir2d_xy(sign * XY::new(-dir2.y(), dir2.x()));
                            s.pnttg2sol
                                .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc.xy()))?;
                            dc = dir2d_xy(origin3.xy() - center.xy());
                            sign = dc.dot(&dir2d(-dir3.y(), dir3.x()));
                            dc = dir2d_xy(sign * XY::new(-dir3.y(), dir3.x()));
                            s.pnttg3sol
                                .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc.xy()))?;
                            s.par1sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                            )?;
                            s.pararg1
                                .set(s.nbr_sol, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                            s.par2sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                            )?;
                            s.pararg2
                                .set(s.nbr_sol, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(s.nbr_sol)?))?;
                            s.par3sol.set(
                                s.nbr_sol,
                                elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg3sol.at(s.nbr_sol)?),
                            )?;
                            s.pararg3
                                .set(s.nbr_sol, elclib::parameter_lin2d(&l3, &s.pnttg3sol.at(s.nbr_sol)?))?;
                        }
                    }
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d3Tan::GccAna_Circ2d3Tan(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedCirc Qualified2, gp_Pnt2d Point3, double Tolerance)
    pub fn circ_circ_pnt(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedCirc,
        point3: &Pnt2d,
        tolerance: f64,
    ) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(20);

        let mut dirx = Dir2d::DX;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed()
                || qualified2.is_enclosing()
                || qualified2.is_outside()
                || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut c1 = qualified1.qualified();
        let mut c2 = qualified2.qualified();
        let mut r1 = c1.radius();
        let mut r2 = c2.radius();
        let mut center1 = *c1.location();
        let mut center2 = *c2.location();
        let mut radius: Arr1<f64> = Arr1::new(2);
        let mut bis1 = Circ2dBisec::circ_circ(&c1, &c2)?;
        let mut bis2 = CircPnt2dBisec::circ_pnt(&c1, point3)?;
        if bis1.is_done() && bis2.is_done() {
            let mut nbsolution1 = bis1.nb_solutions()?;
            let mut nbsolution2 = bis2.nb_solutions()?;
            for i in 1..=nbsolution1 {
                let mut sol1 = bis1.this_solution(i)?;
                let mut typ1 = sol1.arc_type();
                let mut intp = AnaIntersection::default();
                for k in 1..=nbsolution2 {
                    let mut sol2 = bis2.this_solution(k)?;
                    let mut typ2 = sol2.arc_type();
                    if typ1 == IType::Cir {
                        if typ2 == IType::Cir {
                            intp.perform_circ_circ(&sol1.circle()?, &sol2.circle()?);
                        } else if typ2 == IType::Lin {
                            intp.perform_lin_circ(&sol2.line()?, &sol1.circle()?);
                        } else if typ2 == IType::Hpr {
                            intp.perform_circ_conic(&sol1.circle()?, &Conic::from_hypr(&sol2.hyperbola()?));
                        } else if typ2 == IType::Ell {
                            intp.perform_circ_conic(&sol1.circle()?, &Conic::from_elips(&sol2.ellipse()?));
                        }
                    } else if typ1 == IType::Ell {
                        if typ2 == IType::Cir {
                            intp.perform_circ_conic(&sol2.circle()?, &Conic::from_elips(&sol1.ellipse()?));
                        } else if typ2 == IType::Lin {
                            intp.perform_lin_conic(&sol2.line()?, &Conic::from_elips(&sol1.ellipse()?));
                        } else if typ2 == IType::Hpr {
                            intp.perform_elips_conic(&sol1.ellipse()?, &Conic::from_hypr(&sol2.hyperbola()?));
                        } else if typ2 == IType::Ell {
                            intp.perform_elips_conic(&sol1.ellipse()?, &Conic::from_elips(&sol2.ellipse()?));
                        }
                    } else if typ1 == IType::Lin {
                        if typ2 == IType::Cir {
                            intp.perform_lin_circ(&sol1.line()?, &sol2.circle()?);
                        } else if typ2 == IType::Lin {
                            intp.perform_lin_lin(&sol1.line()?, &sol2.line()?);
                        } else if typ2 == IType::Hpr {
                            intp.perform_lin_conic(&sol1.line()?, &Conic::from_hypr(&sol2.hyperbola()?));
                        } else if typ2 == IType::Ell {
                            intp.perform_lin_conic(&sol1.line()?, &Conic::from_elips(&sol2.ellipse()?));
                        }
                    } else if typ1 == IType::Hpr {
                        if typ2 == IType::Cir {
                            intp.perform_circ_conic(&sol2.circle()?, &Conic::from_hypr(&sol1.hyperbola()?));
                        } else if typ2 == IType::Lin {
                            intp.perform_lin_conic(&sol2.line()?, &Conic::from_hypr(&sol1.hyperbola()?));
                        } else if typ2 == IType::Hpr {
                            intp.perform_hypr_conic(&sol2.hyperbola()?, &Conic::from_hypr(&sol1.hyperbola()?));
                        } else if typ2 == IType::Ell {
                            intp.perform_elips_conic(&sol2.ellipse()?, &Conic::from_hypr(&sol1.hyperbola()?));
                        }
                    }
                    if intp.is_done() {
                        if !intp.is_empty()? {
                            for j in 1..=intp.nb_points()? {
                                let mut rradius = 0.0;
                                let mut center = *intp.point(j)?.value();
                                let mut dist1 = center.distance(&center1);
                                let mut dist2 = center.distance(&center2);
                                let mut dist3 = center.distance(point3);
                                let mut nbsol1 = 0;
                                let mut nbsol2 = 0;
                                let mut nbsol3 = 0;
                                let mut ok = false;
                                if qualified1.is_enclosed() {
                                    if dist1 - r1 < tolerance {
                                        radius.set(1, (r1 - dist1).abs())?;
                                        nbsol1 = 1;
                                        ok = true;
                                    }
                                } else if qualified1.is_outside() {
                                    if r1 - dist1 < tolerance {
                                        radius.set(1, (r1 - dist1).abs())?;
                                        nbsol1 = 1;
                                        ok = true;
                                    }
                                } else if qualified1.is_enclosing() {
                                    ok = true;
                                    nbsol1 = 1;
                                    radius.set(1, r1 + dist1)?;
                                } else if qualified1.is_unqualified() {
                                    ok = true;
                                    nbsol1 = 2;
                                    radius.set(1, (r1 - dist1).abs())?;
                                    radius.set(2, r1 + dist1)?;
                                }
                                if qualified2.is_enclosed() && ok {
                                    if dist2 - r2 < tolerance {
                                        for ii in 1..=nbsol1 {
                                            if (radius.at(ii)? - (r2 - dist2).abs()).abs() < tol {
                                                radius.set(1, (r2 - dist2).abs())?;
                                                ok = true;
                                                nbsol2 = 1;
                                            }
                                        }
                                    }
                                } else if qualified2.is_outside() && ok {
                                    if r2 - dist2 < tolerance {
                                        for ii in 1..=nbsol1 {
                                            if (radius.at(ii)? - (r2 - dist2).abs()).abs() < tol {
                                                radius.set(1, (r2 - dist2).abs())?;
                                                ok = true;
                                                nbsol2 = 1;
                                            }
                                        }
                                    }
                                } else if qualified2.is_enclosing() && ok {
                                    for ii in 1..=nbsol1 {
                                        if (radius.at(ii)? - r2 - dist2).abs() < tol {
                                            radius.set(1, r2 + dist2)?;
                                            ok = true;
                                            nbsol2 = 1;
                                        }
                                    }
                                } else if qualified2.is_unqualified() && ok {
                                    for ii in 1..=nbsol1 {
                                        if (radius.at(ii)? - (r2 - dist2).abs()).abs() < tol {
                                            rradius = (r2 - dist2).abs();
                                            ok = true;
                                            nbsol2 += 1;
                                        } else if (radius.at(ii)? - r2 - dist2).abs() < tol {
                                            rradius = r2 + dist2;
                                            ok = true;
                                            nbsol2 += 1;
                                        }
                                    }
                                    if nbsol2 == 1 {
                                        radius.set(1, rradius)?;
                                    } else if nbsol2 == 2 {
                                        radius.set(1, (r2 - dist2).abs())?;
                                        radius.set(2, r2 + dist2)?;
                                    }
                                }
                                for ii in 1..=nbsol2 {
                                    if (dist3 - radius.at(ii)?).abs() <= tol {
                                        nbsol3 += 1;
                                        ok = true;
                                    }
                                }
                                if ok {
                                    for k1 in 1..=nbsol3 {
                                        s.nbr_sol += 1;
                                        s.cirsol
                                            .set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius.at(k1)?))?;
                                        let mut distcc1 = center.distance(&center1);
                                        if !qualified1.is_unqualified() {
                                            s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                        } else if (distcc1 + radius.at(k1)? - r1).abs() < tol {
                                            s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                        } else if (distcc1 - r1 - radius.at(k1)?).abs() < tol {
                                            s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                        } else {
                                            s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                        }
                                        let mut distcc2 = center.distance(&center2);
                                        if !qualified2.is_unqualified() {
                                            s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                        } else if (distcc2 + radius.at(k1)? - r2).abs() < tol {
                                            s.qualifier2.set(s.nbr_sol, Position::Enclosed)?;
                                        } else if (distcc2 - r2 - radius.at(k1)?).abs() < tol {
                                            s.qualifier2.set(s.nbr_sol, Position::Outside)?;
                                        } else {
                                            s.qualifier2.set(s.nbr_sol, Position::Enclosing)?;
                                        }
                                        s.qualifier3.set(s.nbr_sol, Position::NoQualifier)?;
                                        if center.distance(&center1) <= tolerance
                                            && (radius.at(k1)? - r1).abs() <= tolerance
                                        {
                                            s.the_same1.set(s.nbr_sol, 1)?;
                                        } else {
                                            s.the_same1.set(s.nbr_sol, 0)?;
                                            let mut dc = dir2d_xy(center1.xy() - center.xy());
                                            if s.qualifier1.at(s.nbr_sol)? == Position::Enclosed {
                                                // Clang-format off
                                                dc.reverse();
                                            }
                                            // Clang-format on
                                            s.pnttg1sol.set(
                                                s.nbr_sol,
                                                Pnt2d::from_xy(center.xy() + radius.at(k1)? * dc.xy()),
                                            )?;
                                            s.par1sol.set(
                                                s.nbr_sol,
                                                elclib::parameter_circ2d(
                                                    &s.cirsol.at(s.nbr_sol)?,
                                                    &s.pnttg1sol.at(s.nbr_sol)?,
                                                ),
                                            )?;
                                            s.pararg1.set(
                                                s.nbr_sol,
                                                elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?),
                                            )?;
                                        }
                                        if center.distance(&center2) <= tolerance
                                            && (radius.at(k1)? - r2).abs() <= tolerance
                                        {
                                            s.the_same2.set(s.nbr_sol, 1)?;
                                        } else {
                                            s.the_same2.set(s.nbr_sol, 0)?;
                                            let mut dc = dir2d_xy(center2.xy() - center.xy());
                                            // Case of concentric circles :
                                            // 2nd tangency point is at the other side of the circle solution
                                            let mut alpha = 1.0;
                                            if center1.distance(&center2) <= tolerance {
                                                alpha = -1.0;
                                            }
                                            s.pnttg2sol.set(
                                                s.nbr_sol,
                                                Pnt2d::from_xy(center.xy() + alpha * radius.at(k1)? * dc.xy()),
                                            )?;
                                            s.par2sol.set(
                                                s.nbr_sol,
                                                elclib::parameter_circ2d(
                                                    &s.cirsol.at(s.nbr_sol)?,
                                                    &s.pnttg2sol.at(s.nbr_sol)?,
                                                ),
                                            )?;
                                            s.pararg2.set(
                                                s.nbr_sol,
                                                elclib::parameter_circ2d(&c2, &s.pnttg2sol.at(s.nbr_sol)?),
                                            )?;
                                        }
                                        s.the_same3.set(s.nbr_sol, 0)?;
                                        s.pnttg3sol.set(s.nbr_sol, *point3)?;
                                        s.par3sol.set(
                                            s.nbr_sol,
                                            elclib::parameter_circ2d(
                                                &s.cirsol.at(s.nbr_sol)?,
                                                &s.pnttg3sol.at(s.nbr_sol)?,
                                            ),
                                        )?;
                                        s.pararg3.set(s.nbr_sol, 0.0)?;
                                        s.well_done = true;
                                        if s.nbr_sol == 20 {
                                            break;
                                        }
                                    }
                                }
                            }
                        }
                        s.well_done = true;
                        if s.nbr_sol == 20 {
                            break;
                        }
                    }
                    if s.nbr_sol == 20 {
                        break;
                    }
                }
                if s.nbr_sol == 20 {
                    break;
                }
            }
        }
        // Debug to create the point on the solution circles
        let mut kk: i32;
        kk = 1;
        while kk <= s.nbr_sol {
            let mut cc = s.cirsol.at(kk)?;
            let mut nr = cc.location().distance(point3);
            if (nr - cc.radius()).abs() > tol {
                s.cirsol.at_mut(kk)?.set_radius(nr)?;
            }
            kk += 1;
        }
        // Debug to eliminate multiple solution
        // This happens in case of intersection line hyperbola
        let mut tol2 = tol * tol;
        kk = 1;
        while kk < s.nbr_sol {
            let mut pk = *s.cirsol.at(kk)?.location();
            let mut ll = kk + 1;
            while ll <= s.nbr_sol {
                let mut pl = *s.cirsol.at(ll)?.location();
                if pk.square_distance(&pl) < tol2 {
                    for mm in ll + 1..=s.nbr_sol {
                        s.cirsol.set(mm - 1, s.cirsol.at(mm)?)?;
                        s.pnttg1sol.set(mm - 1, s.pnttg1sol.at(mm)?)?;
                        s.pnttg2sol.set(mm - 1, s.pnttg2sol.at(mm)?)?;
                        s.pnttg3sol.set(mm - 1, s.pnttg3sol.at(mm)?)?;
                        s.par1sol.set(mm - 1, s.par1sol.at(mm)?)?;
                        s.par2sol.set(mm - 1, s.par2sol.at(mm)?)?;
                        s.par3sol.set(mm - 1, s.par3sol.at(mm)?)?;
                        s.pararg1.set(mm - 1, s.pararg1.at(mm)?)?;
                        s.pararg2.set(mm - 1, s.pararg2.at(mm)?)?;
                        s.pararg3.set(mm - 1, s.pararg3.at(mm)?)?;
                        s.qualifier1.set(mm - 1, s.qualifier1.at(mm)?)?;
                        s.qualifier2.set(mm - 1, s.qualifier2.at(mm)?)?;
                        s.qualifier3.set(mm - 1, s.qualifier3.at(mm)?)?;
                    }
                    s.nbr_sol -= 1;
                }
                ll += 1;
            }
            kk += 1;
        }
        Ok(s)
    }

    /// GccAna_Circ2d3Tan::GccAna_Circ2d3Tan(GccEnt_QualifiedCirc Qualified1, GccEnt_QualifiedLin Qualified2, gp_Pnt2d Point3, double Tolerance)
    pub fn circ_lin_pnt(
        qualified1: &QualifiedCirc,
        qualified2: &QualifiedLin,
        point3: &Pnt2d,
        tolerance: f64,
    ) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(4);

        let mut dirx = Dir2d::DX;
        let mut tol = tolerance.abs();
        let mut max_rad = 10000000000.0;
        let mut min_rad = 1e-06;
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut c1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let mut r1 = c1.radius();
        let mut center1 = *c1.location();
        let mut origin2 = *l2.location();
        let mut dir2 = *l2.direction();
        let mut norm_l2 = dir2d(-dir2.y(), dir2.x());
        let mut radius: Arr1<f64> = Arr1::new(2);
        let mut bis1 = CircLin2dBisec::circ_lin(&c1, &l2)?;
        let mut bis2 = LinPnt2dBisec::lin_pnt(&l2, point3)?;
        if bis1.is_done() && bis2.is_done() {
            let mut nbsolution1 = bis1.nb_solutions()?;
            for i in 1..=nbsolution1 {
                let mut sol1 = bis1.this_solution(i)?;
                let mut sol2 = bis2.this_solution()?;
                let mut typ1 = sol1.arc_type();
                let mut typ2 = sol2.arc_type();
                let mut intp = AnaIntersection::default();
                if typ1 == IType::Lin {
                    if typ2 == IType::Lin {
                        intp.perform_lin_lin(&sol1.line()?, &sol2.line()?);
                    } else if typ2 == IType::Par {
                        intp.perform_lin_conic(&sol1.line()?, &Conic::from_parab(&sol2.parabola()?));
                    }
                } else if typ1 == IType::Par {
                    if typ2 == IType::Lin {
                        intp.perform_lin_conic(&sol2.line()?, &Conic::from_parab(&sol1.parabola()?));
                    } else if typ2 == IType::Par {
                        intp.perform_parab_conic(&sol1.parabola()?, &Conic::from_parab(&sol2.parabola()?));
                    }
                }
                if intp.is_done() {
                    if !intp.is_empty()? {
                        for j in 1..=intp.nb_points()? {
                            let mut center = *intp.point(j)?.value();
                            let mut dist1 = center.distance(c1.location());
                            let mut dist2 = l2.distance(&center);
                            let mut dist3 = center.distance(point3);
                            let mut nbsol1 = 0;
                            let mut nbsol3 = 0;
                            let mut ok = false;
                            if qualified1.is_enclosed() {
                                if dist1 - r1 < tolerance {
                                    radius.set(1, (r1 - dist1).abs())?;
                                    nbsol1 = 1;
                                    ok = true;
                                }
                            } else if qualified1.is_outside() {
                                if r1 - dist1 < tolerance {
                                    radius.set(1, (r1 - dist1).abs())?;
                                    nbsol1 = 1;
                                    ok = true;
                                }
                            } else if qualified1.is_enclosing() {
                                ok = true;
                                nbsol1 = 1;
                                radius.set(1, (r1 - dist1).abs())?;
                            } else if qualified1.is_unqualified() {
                                ok = true;
                                nbsol1 = 2;
                                radius.set(1, (r1 - dist1).abs())?;
                                radius.set(2, r1 + dist1)?;
                            }
                            if qualified2.is_enclosed() && ok {
                                if (l2.location().x() - center.x()) * -l2.direction().y()
                                    + (l2.location().y() - center.y()) * l2.direction().x()
                                    <= 0.0
                                {
                                    for ii in 1..=nbsol1 {
                                        if (dist2 - radius.at(ii)?).abs() < tol {
                                            ok = true;
                                            radius.set(1, radius.at(ii)?)?;
                                        }
                                    }
                                }
                            } else if qualified2.is_outside() && ok {
                                if (l2.location().x() - center.x()) * -l2.direction().y()
                                    + (l2.location().y() - center.y()) * l2.direction().x()
                                    >= 0.0
                                {
                                    for ii in 1..=nbsol1 {
                                        if (dist2 - radius.at(ii)?).abs() < tol {
                                            ok = true;
                                            radius.set(1, radius.at(ii)?)?;
                                        }
                                    }
                                }
                            } else if qualified2.is_unqualified() && ok {
                                for ii in 1..=nbsol1 {
                                    if (dist2 - radius.at(ii)?).abs() < tol {
                                        ok = true;
                                        radius.set(1, radius.at(ii)?)?;
                                    }
                                }
                            }
                            if (dist3 - radius.at(1)?).abs() <= tol && ok {
                                ok = true;
                                nbsol3 = 1;
                            }
                            if ok {
                                for k in 1..=nbsol3 {
                                    if s.nbr_sol == 4 {
                                        break;
                                    }
                                    // Pop : if the radius is too great - no creation
                                    if radius.at(k)? > max_rad {
                                        break;
                                    }
                                    if radius.at(k)?.abs() < min_rad {
                                        break;
                                    }
                                    s.nbr_sol += 1;
                                    s.cirsol
                                        .set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius.at(k)?))?;
                                    let mut distcc1 = center.distance(&center1);
                                    if !qualified1.is_unqualified() {
                                        s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                    } else if (distcc1 + radius.at(k)? - r1).abs() < tol {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                    } else if (distcc1 - r1 - radius.at(k)?).abs() < tol {
                                        s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                    }
                                    let mut dc2 = dir2d_xy(origin2.xy() - center.xy());
                                    if !qualified2.is_unqualified() {
                                        s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                    } else if dc2.dot(&norm_l2) > 0.0 {
                                        s.qualifier2.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier2.set(s.nbr_sol, Position::Enclosed)?;
                                    }
                                    s.qualifier3.set(s.nbr_sol, Position::NoQualifier)?;
                                    if center.distance(c1.location()) <= tolerance
                                        && (radius.at(k)? - r1).abs() <= tolerance
                                    {
                                        s.the_same1.set(s.nbr_sol, 1)?;
                                    } else {
                                        s.the_same1.set(s.nbr_sol, 0)?;
                                        let mut dc = dir2d_xy(center.xy() - c1.location().xy());
                                        s.pnttg1sol
                                            .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius.at(k)? * dc.xy()))?;
                                        s.par1sol.set(
                                            s.nbr_sol,
                                            elclib::parameter_circ2d(
                                                &s.cirsol.at(s.nbr_sol)?,
                                                &s.pnttg1sol.at(s.nbr_sol)?,
                                            ),
                                        )?;
                                        s.pararg1.set(
                                            s.nbr_sol,
                                            elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?),
                                        )?;
                                    }
                                    s.the_same2.set(s.nbr_sol, 0)?;
                                    s.the_same3.set(s.nbr_sol, 0)?;
                                    let mut dc = dir2d_xy(l2.location().xy() - center.xy());
                                    let mut sign = dc.dot(&dir2d(-l2.direction().y(), l2.direction().x()));
                                    dc = dir2d_xy(sign * XY::new(-l2.direction().y(), l2.direction().x()));
                                    s.pnttg2sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius.at(k)? * dc.xy()))?;
                                    s.par2sol.set(
                                        s.nbr_sol,
                                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                    )?;
                                    s.pararg2
                                        .set(s.nbr_sol, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(s.nbr_sol)?))?;
                                    s.pnttg3sol.set(s.nbr_sol, *point3)?;
                                    s.par3sol.set(
                                        s.nbr_sol,
                                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg3sol.at(s.nbr_sol)?),
                                    )?;
                                    s.pararg3.set(s.nbr_sol, 0.0)?;
                                }
                            }
                        }
                    }
                    s.well_done = true;
                }
                if s.nbr_sol == 4 {
                    break;
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d3Tan::GccAna_Circ2d3Tan(GccEnt_QualifiedLin Qualified1, GccEnt_QualifiedLin Qualified2, gp_Pnt2d Point3, double Tolerance)
    pub fn lin_lin_pnt(
        qualified1: &QualifiedLin,
        qualified2: &QualifiedLin,
        point3: &Pnt2d,
        tolerance: f64,
    ) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(2);

        let mut dirx = Dir2d::DX;
        s.well_done = false;
        let mut tol = tolerance.abs();
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified())
            || !(qualified2.is_enclosed() || qualified2.is_outside() || qualified2.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        s.pnttg3sol.init(*point3);
        let mut l1 = qualified1.qualified();
        let mut l2 = qualified2.qualified();
        let mut origin1 = *l1.location();
        let mut dir1 = *l1.direction();
        let mut norm_l1 = dir2d(-dir1.y(), dir1.x());
        let mut origin2 = *l2.location();
        let mut dir2 = *l2.direction();
        let mut norm_l2 = dir2d(-dir2.y(), dir2.x());
        let mut bis1 = Lin2dBisec::lin_lin(&l1, &l2)?;
        let mut bis2 = LinPnt2dBisec::lin_pnt(&l1, point3)?;
        if bis1.is_done() && bis2.is_done() {
            let mut nbsolution1 = bis1.nb_solutions()?;
            let mut sol2 = bis2.this_solution()?;
            for i in 1..=nbsolution1 {
                let sol1 = bis1.this_solution(i)?;
                let mut typ2 = sol2.arc_type();
                let mut intp = AnaIntersection::default();
                if typ2 == IType::Lin {
                    intp.perform_lin_lin(&sol1, &sol2.line()?);
                } else if typ2 == IType::Par {
                    intp.perform_lin_conic(&sol1, &Conic::from_parab(&sol2.parabola()?));
                }
                if intp.is_done() {
                    if !intp.is_empty()? {
                        for j in 1..=intp.nb_points()? {
                            let mut center = *intp.point(j)?.value();
                            let mut dist1 = l1.distance(&center);
                            let mut dist2 = l2.distance(&center);
                            let mut dist3 = center.distance(point3);
                            let mut radius = 0.0;
                            let mut nbsol3 = 0;
                            let mut ok = false;
                            if qualified1.is_enclosed() {
                                if (origin1.x() - center.x()) * -dir1.y() + (origin1.y() - center.y()) * dir1.x() <= 0.0
                                {
                                    ok = true;
                                    radius = dist1;
                                }
                            } else if qualified1.is_outside() {
                                if (origin1.x() - center.x()) * -dir1.y() + (origin1.y() - center.y()) * dir1.x() >= 0.0
                                {
                                    ok = true;
                                    radius = dist1;
                                }
                            } else if qualified1.is_unqualified() {
                                ok = true;
                                radius = dist1;
                            }
                            if qualified2.is_enclosed() {
                                if (origin2.x() - center.x()) * -dir2.y() + (origin2.y() - center.y()) * dir2.x() <= 0.0
                                {
                                    if (dist2 - radius).abs() < tol {
                                    } else {
                                        ok = false;
                                    }
                                }
                            } else if qualified2.is_outside() && ok {
                                if (origin2.x() - center.x()) * -dir2.y() + (origin2.y() - center.y()) * dir2.x() >= 0.0
                                {
                                    if (dist2 - radius).abs() < tol {
                                    } else {
                                        ok = false;
                                    }
                                }
                            } else if qualified2.is_unqualified() && ok {
                                if (dist2 - radius).abs() < tol {
                                } else {
                                    ok = false;
                                }
                            }
                            if ok {
                                if (dist3 - radius).abs() < tol {
                                    nbsol3 = 1;
                                } else {
                                    ok = false;
                                }
                            }
                            if ok {
                                for k in 1..=nbsol3 {
                                    s.nbr_sol += 1;
                                    s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                    let mut dc1 = dir2d_xy(origin1.xy() - center.xy());
                                    if !qualified1.is_unqualified() {
                                        s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                    } else if dc1.dot(&norm_l1) > 0.0 {
                                        s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                    }
                                    let mut dc2 = dir2d_xy(origin2.xy() - center.xy());
                                    if !qualified2.is_unqualified() {
                                        s.qualifier2.set(s.nbr_sol, qualified2.qualifier())?;
                                    } else if dc2.dot(&norm_l2) > 0.0 {
                                        s.qualifier2.set(s.nbr_sol, Position::Outside)?;
                                    } else {
                                        s.qualifier2.set(s.nbr_sol, Position::Enclosed)?;
                                    }
                                    s.qualifier3.set(s.nbr_sol, Position::NoQualifier)?;
                                    s.the_same1.set(s.nbr_sol, 0)?;
                                    let mut dc = dir2d_xy(origin1.xy() - center.xy());
                                    let mut sign = dc.dot(&dir2d(-dir1.y(), dir1.x()));
                                    dc = dir2d_xy(sign * XY::new(-dir1.y(), dir1.x()));
                                    s.pnttg1sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc.xy()))?;
                                    s.par1sol.set(
                                        s.nbr_sol,
                                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                                    )?;
                                    s.pararg1
                                        .set(s.nbr_sol, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                                    s.the_same2.set(s.nbr_sol, 0)?;
                                    dc = dir2d_xy(origin2.xy() - center.xy());
                                    sign = dc.dot(&dir2d(-dir2.y(), dir2.x()));
                                    dc = dir2d_xy(sign * XY::new(-dir2.y(), dir2.x()));
                                    s.pnttg2sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc.xy()))?;
                                    s.par2sol.set(
                                        s.nbr_sol,
                                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                    )?;
                                    s.pararg2
                                        .set(s.nbr_sol, elclib::parameter_lin2d(&l2, &s.pnttg2sol.at(s.nbr_sol)?))?;
                                    s.the_same3.set(s.nbr_sol, 0)?;
                                    s.par3sol.set(
                                        s.nbr_sol,
                                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg3sol.at(s.nbr_sol)?),
                                    )?;
                                    s.pararg3.set(s.nbr_sol, 0.0)?;
                                }
                            }
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d3Tan::GccAna_Circ2d3Tan(GccEnt_QualifiedCirc Qualified1, gp_Pnt2d Point2, gp_Pnt2d Point3, double Tolerance)
    pub fn circ_pnt_pnt(
        qualified1: &QualifiedCirc,
        point2: &Pnt2d,
        point3: &Pnt2d,
        tolerance: f64,
    ) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(2);

        let mut dirx = Dir2d::DX;
        let mut tol = tolerance.abs();
        s.well_done = false;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed()
            || qualified1.is_enclosing()
            || qualified1.is_outside()
            || qualified1.is_unqualified())
        {
            return Err(Error::BadQualifier);
        }
        let mut c1 = qualified1.qualified();
        let mut r1 = c1.radius();
        let mut center1 = *c1.location();
        let mut radius: Arr1<f64> = Arr1::new(2);
        if point2.is_equal(point3, precision::confusion()) {
            s.well_done = false;
            return Ok(s);
        }
        let mut bis1 = Pnt2dBisec::pnt_pnt(point2, point3)?;
        let mut bis2 = CircPnt2dBisec::circ_pnt(&c1, point2)?;
        if bis1.is_done() && bis2.is_done() {
            let mut nbsolution2 = bis2.nb_solutions()?;
            for i in 1..=nbsolution2 {
                let mut sol2 = bis2.this_solution(i)?;
                let mut typ2 = sol2.arc_type();
                let mut sol1 = bis1.this_solution()?;
                let mut intp = AnaIntersection::default();
                if typ2 == IType::Cir {
                    intp.perform_lin_circ(&sol1, &sol2.circle()?);
                } else if typ2 == IType::Lin {
                    intp.perform_lin_lin(&sol1, &sol2.line()?);
                } else if typ2 == IType::Hpr {
                    intp.perform_lin_conic(&sol1, &Conic::from_hypr(&sol2.hyperbola()?));
                } else if typ2 == IType::Ell {
                    intp.perform_lin_conic(&sol1, &Conic::from_elips(&sol2.ellipse()?));
                }
                if intp.is_done() {
                    if !intp.is_empty()? {
                        for j in 1..=intp.nb_points()? {
                            let mut center = *intp.point(j)?.value();
                            let mut dist1 = center.distance(&center1);
                            let mut dist2 = center.distance(point2);
                            let mut dist3 = center.distance(point3);
                            let mut nbsol1 = 0;
                            let mut nbsol3 = 0;
                            let mut ok = false;
                            if qualified1.is_enclosed() {
                                if dist1 - r1 < tolerance {
                                    radius.set(1, (r1 - dist1).abs())?;
                                    nbsol1 = 1;
                                    ok = true;
                                }
                            } else if qualified1.is_outside() {
                                if r1 - dist1 < tolerance {
                                    radius.set(1, (r1 - dist1).abs())?;
                                    nbsol1 = 1;
                                    ok = true;
                                }
                            } else if qualified1.is_enclosing() {
                                ok = true;
                                nbsol1 = 1;
                                radius.set(1, r1 + dist1)?;
                            } else if qualified1.is_unqualified() {
                                ok = true;
                                nbsol1 = 2;
                                radius.set(1, (r1 - dist1).abs())?;
                                radius.set(2, r1 + dist1)?;
                            }
                            if ok {
                                ok = false;
                                for ii in 1..=nbsol1 {
                                    // Pop		 if (std::abs(dist2-Radius(ii))<=Tol &&
                                    // Std::abs(dist2-Radius(ii))<=Tol){
                                    if (dist2 - radius.at(ii)?).abs() <= tol && (dist3 - radius.at(ii)?).abs() <= tol {
                                        nbsol3 = ii;
                                        ok = true;
                                    }
                                }
                            }
                            if ok {
                                // 	       for (int k = 1 ; k <= nbsol3 ; k++) {
                                if s.nbr_sol >= 2 {
                                    break;
                                }
                                s.nbr_sol += 1;
                                s.cirsol
                                    .set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius.at(nbsol3)?))?;
                                let mut distcc1 = center.distance(&center1);
                                if !qualified1.is_unqualified() {
                                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                } else if (distcc1 + radius.at(nbsol3)? - r1).abs() < tol {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                } else if (distcc1 - r1 - radius.at(nbsol3)?).abs() < tol {
                                    s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                } else {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosing)?;
                                }
                                s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                                s.qualifier3.set(s.nbr_sol, Position::NoQualifier)?;
                                if center.distance(&center1) <= tolerance
                                    && (radius.at(nbsol3)? - r1).abs() <= tolerance
                                {
                                    s.the_same1.set(s.nbr_sol, 1)?;
                                } else {
                                    s.the_same1.set(s.nbr_sol, 0)?;
                                    let mut dc = dir2d_xy(center1.xy() - center.xy());
                                    if s.qualifier1.at(s.nbr_sol)? == Position::Enclosed {
                                        // Clang-format off
                                        dc.reverse();
                                    }
                                    // Clang-format on
                                    s.pnttg1sol
                                        .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius.at(nbsol3)? * dc.xy()))?;
                                    s.par1sol.set(
                                        s.nbr_sol,
                                        elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                                    )?;
                                    s.pararg1
                                        .set(s.nbr_sol, elclib::parameter_circ2d(&c1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                                }
                                s.the_same2.set(s.nbr_sol, 0)?;
                                s.pnttg2sol.set(s.nbr_sol, *point2)?;
                                s.par2sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                )?;
                                s.pararg2.set(s.nbr_sol, 0.0)?;
                                s.the_same3.set(s.nbr_sol, 0)?;
                                s.pnttg3sol.set(s.nbr_sol, *point3)?;
                                s.par3sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg3sol.at(s.nbr_sol)?),
                                )?;
                                s.pararg3.set(s.nbr_sol, 0.0)?;
                            }
                        }
                    }
                    s.well_done = true;
                }
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d3Tan::GccAna_Circ2d3Tan(GccEnt_QualifiedLin Qualified1, gp_Pnt2d Point2, gp_Pnt2d Point3, double Tolerance)
    pub fn lin_pnt_pnt(
        qualified1: &QualifiedLin,
        point2: &Pnt2d,
        point3: &Pnt2d,
        tolerance: f64,
    ) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(2);

        s.well_done = false;
        let mut tol = tolerance.abs();
        let mut dirx = Dir2d::DX;
        s.nbr_sol = 0;
        if !(qualified1.is_enclosed() || qualified1.is_outside() || qualified1.is_unqualified()) {
            return Err(Error::BadQualifier);
        }
        let mut l1 = qualified1.qualified();
        let mut origin1 = *l1.location();
        let mut dir1 = *l1.direction();
        let mut norm_l1 = dir2d(-dir1.y(), dir1.x());
        if point2.is_equal(point3, precision::confusion()) {
            s.well_done = false;
            return Ok(s);
        }
        let mut bis1 = Pnt2dBisec::pnt_pnt(point2, point3)?;
        let mut bis2 = LinPnt2dBisec::lin_pnt(&l1, point2)?;
        if bis1.is_done() && bis2.is_done() {
            let linint1 = bis1.this_solution()?;
            let mut sol2 = bis2.this_solution()?;
            let mut typ2 = sol2.arc_type();
            let mut intp = AnaIntersection::default();
            if typ2 == IType::Lin {
                let mut linint2 = sol2.line()?;
                intp.perform_lin_lin(&linint1, &linint2);
            } else if typ2 == IType::Par {
                intp.perform_lin_conic(&linint1, &Conic::from_parab(&sol2.parabola()?));
            }
            if intp.is_done() {
                if !intp.is_empty()? && !intp.parallel_elements()? && !intp.identical_elements()? {
                    for j in 1..=intp.nb_points()? {
                        let mut center = *intp.point(j)?.value();
                        let mut dist1 = l1.distance(&center);
                        let mut dist2 = center.distance(point2);
                        let mut radius = 0.0;
                        let mut nbsol3 = 0;
                        let mut ok = false;
                        let mut difference =
                            (origin1.x() - center.x()) * -dir1.y() + (origin1.y() - center.y()) * dir1.x();
                        if qualified1.is_enclosed() && difference <= 0.0
                            || qualified1.is_outside() && difference >= 0.0
                            || qualified1.is_unqualified()
                        {
                            ok = true;
                            radius = dist1;
                        }
                        if ok {
                            if (dist2 - radius).abs() <= tol {
                                nbsol3 = 1;
                            } else {
                                ok = false;
                            }
                        }
                        if ok {
                            for k in 1..=nbsol3 {
                                s.nbr_sol += 1;
                                s.cirsol.set(s.nbr_sol, circ2d(&Ax2d::new(center, dirx), radius))?;
                                let mut dc1 = dir2d_xy(origin1.xy() - center.xy());
                                if !qualified1.is_unqualified() {
                                    s.qualifier1.set(s.nbr_sol, qualified1.qualifier())?;
                                } else if dc1.dot(&norm_l1) > 0.0 {
                                    s.qualifier1.set(s.nbr_sol, Position::Outside)?;
                                } else {
                                    s.qualifier1.set(s.nbr_sol, Position::Enclosed)?;
                                }
                                s.qualifier2.set(s.nbr_sol, Position::NoQualifier)?;
                                s.qualifier3.set(s.nbr_sol, Position::NoQualifier)?;
                                s.the_same1.set(s.nbr_sol, 0)?;
                                let mut dc = dir2d_xy(origin1.xy() - center.xy());
                                let mut sign = dc.dot(&dir2d(-dir1.y(), dir1.x()));
                                dc = dir2d_xy(sign * XY::new(-dir1.y(), dir1.x()));
                                s.pnttg1sol
                                    .set(s.nbr_sol, Pnt2d::from_xy(center.xy() + radius * dc.xy()))?;
                                s.par1sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                                )?;
                                s.pararg1
                                    .set(s.nbr_sol, elclib::parameter_lin2d(&l1, &s.pnttg1sol.at(s.nbr_sol)?))?;
                                s.the_same2.set(s.nbr_sol, 0)?;
                                s.pnttg2sol.set(s.nbr_sol, *point2)?;
                                s.par2sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                                )?;
                                s.pararg2.set(s.nbr_sol, 0.0)?;
                                s.the_same3.set(s.nbr_sol, 0)?;
                                s.pnttg3sol.set(s.nbr_sol, *point3)?;
                                s.par3sol.set(
                                    s.nbr_sol,
                                    elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg3sol.at(s.nbr_sol)?),
                                )?;
                                s.pararg3.set(s.nbr_sol, 0.0)?;
                            }
                        }
                    }
                }
                s.well_done = true;
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d3Tan::GccAna_Circ2d3Tan(gp_Pnt2d Point1, gp_Pnt2d Point2, gp_Pnt2d Point3, double Tolerance)
    pub fn pnt_pnt_pnt(point1: &Pnt2d, point2: &Pnt2d, point3: &Pnt2d, tolerance: f64) -> Result<Circ2d3Tan> {
        let mut s = Circ2d3Tan::empty(1);

        let mut dirx = Dir2d::DX;
        s.well_done = false;
        s.nbr_sol = 0;
        let mut dist1 = point1.distance(point2);
        let mut dist2 = point1.distance(point3);
        let mut dist3 = point2.distance(point3);
        s.qualifier1.set(1, Position::NoQualifier)?;
        s.qualifier2.set(1, Position::NoQualifier)?;
        s.qualifier3.set(1, Position::NoQualifier)?;
        if dist1 < tolerance && dist2 < tolerance && dist3 < tolerance {
            s.nbr_sol += 1;
            s.well_done = true;
            s.cirsol.set(1, circ2d(&Ax2d::new(*point1, dirx), 0.0))?;
            s.the_same1.set(1, 0)?;
            s.the_same2.set(1, 0)?;
            s.the_same3.set(1, 0)?;
            s.pnttg1sol.set(1, *point1)?;
            s.pnttg2sol.set(1, *point2)?;
            s.pnttg3sol.set(1, *point3)?;
            s.par1sol.set(1, 0.0)?;
            s.par2sol.set(1, 0.0)?;
            s.par3sol.set(1, 0.0)?;
            s.pararg1.set(1, 0.0)?;
            s.pararg2.set(1, 0.0)?;
            s.pararg3.set(1, 0.0)?;
        } else {
            let mut l1: Lin2d = Lin2d::default();
            let mut l2: Lin2d = Lin2d::default();
            if dist1 >= tolerance {
                l1 = Lin2d::new(
                    Pnt2d::from_xy((point1.xy() + point2.xy()).divided(2.0)),
                    dir2d(point1.y() - point2.y(), point2.x() - point1.x()),
                );
            }
            if dist2 >= tolerance {
                l2 = Lin2d::new(
                    Pnt2d::from_xy((point1.xy() + point3.xy()).divided(2.0)),
                    dir2d(point1.y() - point3.y(), point3.x() - point1.x()),
                );
            }
            if dist2 <= tolerance {
                l2 = Lin2d::new(*point1, dir2d(point1.y() - point2.y(), point2.x() - point1.x()));
            } else if dist1 <= tolerance {
                l1 = Lin2d::new(*point1, dir2d(point1.y() - point3.y(), point3.x() - point1.x()));
            } else if dist3 <= tolerance {
                l2 = Lin2d::new(*point1, dir2d(point1.y() - point2.y(), point2.x() - point1.x()));
            }
            let mut intp = AnaIntersection::lin_lin(&l1, &l2);
            if intp.is_done() {
                if !intp.is_empty()? {
                    for i in 1..=intp.nb_points()? {
                        s.nbr_sol += 1;
                        s.cirsol.set(
                            s.nbr_sol,
                            circ2d(
                                &Ax2d::new(*intp.point(i)?.value(), dirx),
                                point1.distance(intp.point(i)?.value()),
                            ),
                        )?;
                        s.the_same1.set(s.nbr_sol, 0)?;
                        s.the_same2.set(s.nbr_sol, 0)?;
                        s.the_same3.set(s.nbr_sol, 0)?;
                        s.pnttg1sol.set(s.nbr_sol, *point1)?;
                        s.pnttg2sol.set(s.nbr_sol, *point2)?;
                        s.pnttg3sol.set(s.nbr_sol, *point3)?;
                        s.par1sol.set(
                            s.nbr_sol,
                            elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg1sol.at(s.nbr_sol)?),
                        )?;
                        s.par2sol.set(
                            s.nbr_sol,
                            elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg2sol.at(s.nbr_sol)?),
                        )?;
                        s.par3sol.set(
                            s.nbr_sol,
                            elclib::parameter_circ2d(&s.cirsol.at(s.nbr_sol)?, &s.pnttg3sol.at(s.nbr_sol)?),
                        )?;
                        s.pararg1.set(s.nbr_sol, 0.0)?;
                        s.pararg2.set(s.nbr_sol, 0.0)?;
                        s.pararg3.set(s.nbr_sol, 0.0)?;
                    }
                }
                s.well_done = true;
            }
        }
        Ok(s)
    }

    /// GccAna_Circ2d3Tan::IsDone()
    pub fn is_done(&self) -> bool {
        self.well_done
    }

    /// GccAna_Circ2d3Tan::NbSolutions()
    pub fn nb_solutions(&self) -> Result<i32> {
        Ok(self.nbr_sol)
    }

    /// GccAna_Circ2d3Tan::ThisSolution(int Index)
    pub fn this_solution(&self, index: i32) -> Result<Circ2d> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        Ok(self.cirsol.at(index)?)
    }

    /// GccAna_Circ2d3Tan::WhichQualifier(int Index, GccEnt_Position Qualif1, GccEnt_Position Qualif2, GccEnt_Position Qualif3)
    pub fn which_qualifier(&self, index: i32) -> Result<(Position, Position, Position)> {
        let qualif1: Position;
        let qualif2: Position;
        let qualif3: Position;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            qualif1 = self.qualifier1.at(index)?;
            qualif2 = self.qualifier2.at(index)?;
            qualif3 = self.qualifier3.at(index)?;
        }
        Ok((qualif1, qualif2, qualif3))
    }

    /// GccAna_Circ2d3Tan::Tangency1(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency1(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            if self.the_same1.at(index)? == 0 {
                par_sol = self.par1sol.at(index)?;
                par_arg = self.pararg1.at(index)?;
                pnt_sol = self.pnttg1sol.at(index)?;
            } else {
                return Err(Error::NotDone);
            }
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// GccAna_Circ2d3Tan::Tangency2(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency2(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            if self.the_same2.at(index)? == 0 {
                par_sol = self.par2sol.at(index)?;
                par_arg = self.pararg2.at(index)?;
                pnt_sol = self.pnttg2sol.at(index)?;
            } else {
                return Err(Error::NotDone);
            }
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// GccAna_Circ2d3Tan::Tangency3(int Index, double ParSol, double ParArg, gp_Pnt2d PntSol)
    pub fn tangency3(&self, index: i32) -> Result<(f64, f64, Pnt2d)> {
        let par_sol: f64;
        let par_arg: f64;
        let pnt_sol: Pnt2d;

        if !self.well_done {
            return Err(Error::NotDone);
        } else if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        } else {
            if self.the_same3.at(index)? == 0 {
                par_sol = self.par3sol.at(index)?;
                par_arg = self.pararg3.at(index)?;
                pnt_sol = self.pnttg3sol.at(index)?;
            } else {
                return Err(Error::NotDone);
            }
        }
        Ok((par_sol, par_arg, pnt_sol))
    }

    /// GccAna_Circ2d3Tan::IsTheSame1(int Index)
    pub fn is_the_same1(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if self.the_same1.at(index)? == 0 {
            return Ok(false);
        }
        Ok(true)
    }

    /// GccAna_Circ2d3Tan::IsTheSame2(int Index)
    pub fn is_the_same2(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if self.the_same2.at(index)? == 0 {
            return Ok(false);
        }
        Ok(true)
    }

    /// GccAna_Circ2d3Tan::IsTheSame3(int Index)
    pub fn is_the_same3(&self, index: i32) -> Result<bool> {
        if !self.well_done {
            return Err(Error::NotDone);
        }
        if index <= 0 || index > self.nbr_sol {
            return Err(Error::OutOfRange);
        }
        if self.the_same3.at(index)? == 0 {
            return Ok(false);
        }
        Ok(true)
    }
}
