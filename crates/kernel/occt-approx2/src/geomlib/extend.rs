// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! GeomLib::ExtendCurveToPoint and GeomLib::ExtendSurfByLength (TKGeomBase/GeomLib/GeomLib.cxx) with
//! GeomLib_PolyFunc and GeomLib_LogSample, and BSplCLib::TangExtendToConstraint, which needs the linear algebra that
//! `occt-bspl` lies below.

use std::sync::Arc;

use occt_bspl::{bsplclib, plib};
use occt_convert::geom_convert::{surface_to_bspline_surface, CompCurveToBSplineCurve};
use occt_convert::ParameterisationType;
use occt_geom::{
    BSplineSurface, BezierCurve, Curve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface,
    RectangularTrimmedSurface, Shape, Surface, SurfaceType,
};
use occt_gp::{precision, Pnt, Vec3, XYZ};
use occt_math::function_all_roots::{FunctionAllRoots, Sample};
use occt_math::{gauss_points, gauss_weights, Function, FunctionWithDerivative, Matrix, Vector};

use crate::approx_surface::ApproxSurface;
use crate::error::{Error, Result};
use crate::plib_hermit_jacobi::hermite_coefficients;

/// The B-spline that BSplCLib::TangExtendToConstraint makes.
#[derive(Clone, Debug)]
pub struct TangExtension {
    pub nb_poles: usize,
    /// The flat knots.
    pub flat_knots: Vec<f64>,
    pub poles: Vec<f64>,
}

/// BSplCLib::TangExtendToConstraint: a B-spline in `dimension` coordinates gets longer, up to `constraint_point`, at
/// its end or before its start. `c1_coefficient` scales the tangent, `continuity` holds at the connection.
pub fn tang_extend_to_constraint(
    flat_knots: &[f64],
    c1_coefficient: f64,
    num_poles: usize,
    poles: &[f64],
    dimension: usize,
    degree: usize,
    constraint_point: &[f64],
    continuity: usize,
    after: bool,
) -> Result<TangExtension> {
    let c_dim = dimension;
    let nb_k1 = flat_knots.len();
    if nb_k1 < 2 * degree + 2 || poles.len() < num_poles * c_dim || constraint_point.len() < c_dim || degree < continuity + 1 {
        return Err(Error::Dimension("BSplCLib::TangExtendToConstraint"));
    }

    // 1. The extension.
    let c_size = continuity + 2;
    let cont = continuity as i32;
    let hermite = if after { hermite_coefficients(0., 1., cont, 0)? } else { hermite_coefficients(0., 1., 0, cont)? };
    let mat_coefs = hermite.ok_or(Error::Construction("BSplCLib::TangExtendToConstraint"))?;

    let t_bord = if after { flat_knots[nb_k1 - 1 - degree] } else { flat_knots[degree] };
    let derivative_request = continuity.max(1);
    let extrap_mode = [degree as i32; 2];
    let mut eval_bs = vec![0.0; c_dim * (derivative_request + 1)];
    bsplclib::eval_extrap(
        t_bord,
        false,
        derivative_request as i32,
        extrap_mode,
        degree as i32,
        flat_knots,
        c_dim,
        poles,
        &mut eval_bs,
    )?;
    let l1 = Vector::from_slice(1, &eval_bs[c_dim..2 * c_dim]).norm();

    // The rows of the constraints: the point and the derivatives at the connection, and the point to reach.
    let coeff2 = c1_coefficient * c1_coefficient;
    let coeff3 = coeff2 * c1_coefficient;
    let mut constraints = vec![0.0; c_size * c_dim];
    let first_row = if after { 0 } else { 1 };
    for ipos in 0..c_dim {
        let mut put = |row: usize, v: f64| constraints[row * c_dim + ipos] = v;
        put(first_row, eval_bs[ipos]);
        if continuity >= 1 || after {
            put(first_row + 1, c1_coefficient * eval_bs[ipos + c_dim]);
        }
        if continuity >= 2 {
            put(first_row + 2, eval_bs[ipos + 2 * c_dim] * coeff2);
        }
        if continuity >= 3 {
            put(first_row + 3, eval_bs[ipos + 3 * c_dim] * coeff3);
        }
        put(if after { continuity + 1 } else { 0 }, constraint_point[ipos]);
    }

    let mut extra_coeffs = vec![0.0; c_size * c_dim];
    for ii in 0..c_size {
        for jj in 0..c_size {
            for kk in 0..c_dim {
                extra_coeffs[kk + jj * c_dim] += mat_coefs[(ii as i32 + 1, jj as i32 + 1)] * constraints[ii * c_dim + kk];
            }
        }
    }
    let mut extrap_poles = vec![0.0; c_size * c_dim];
    plib::coefficients_poles(c_dim as i32, &extra_coeffs, None, &mut extrap_poles, None);

    let extrap_knots = [0., 1.];
    let extrap_mults = [c_size as i32; 2];
    let mut fk2 = vec![0.0; c_size * 2];
    bsplclib::knot_sequence0(&extrap_knots, &extrap_mults, &mut fk2, false);

    // The tangent of the extension at the connection.
    bsplclib::eval_extrap(
        if after { 0. } else { 1. },
        false,
        1,
        extrap_mode,
        c_size as i32 - 1,
        &fk2,
        c_dim,
        &extrap_poles,
        &mut eval_bs,
    )?;
    let l2 = Vector::from_slice(1, &eval_bs[c_dim..2 * c_dim]).norm();

    // The same degree for both.
    let (new_p2, new_k2, new_m2) = if c_size - 1 < degree {
        let mut p = vec![0.0; (degree + 1) * c_dim];
        let mut k = [0.0; 2];
        let mut m = [0; 2];
        bsplclib::increase_degree(
            c_size as i32 - 1,
            degree as i32,
            false,
            c_dim,
            &extrap_poles,
            &extrap_knots,
            &extrap_mults,
            &mut p,
            &mut k,
            &mut m,
        );
        (p, k, m)
    } else {
        (extrap_poles, extrap_knots, extrap_mults)
    };
    let mut new_fk2 = vec![0.0; (degree + 1) * 2];
    bsplclib::knot_sequence0(&new_k2, &new_m2, &mut new_fk2, false);

    // 2. The two in one, continuous.
    let mut ratio = 1.;
    if l1 > precision::confusion() && l2 > precision::confusion() {
        ratio = l2 / l1;
    }
    if !(1.0e-5..=1.0e5).contains(&ratio) {
        ratio = 1.;
    }
    let delta = if after {
        ratio * new_fk2[0] - flat_knots[nb_k1 - 1]
    } else {
        ratio * new_fk2[new_fk2.len() - 1] - flat_knots[0]
    };
    let (nb_p1, nb_p2) = (num_poles, degree + 1);
    let nb_k2 = 2 * (degree + 1);
    let (first_poles, second_poles) = if after { (&poles[..nb_p1 * c_dim], &new_p2[..]) } else { (&new_p2[..], &poles[..nb_p1 * c_dim]) };
    let mut new_poles = first_poles[..first_poles.len() - c_dim].to_vec();
    new_poles.extend_from_slice(second_poles);

    let mut new_flats = Vec::with_capacity(nb_k1 + nb_k2 - degree - 2);
    if after {
        new_flats.extend_from_slice(&flat_knots[..nb_k1 - 1]);
        new_flats.extend(new_fk2[degree + 1..].iter().map(|k| ratio * k - delta));
    } else {
        new_flats.extend(new_fk2[..nb_k2 - degree - 1].iter().map(|k| ratio * k - delta));
        new_flats.extend_from_slice(&flat_knots[1..]);
    }

    // 3. The connection gets as smooth as the continuity asks for.
    let k_length = bsplclib::knots_length(&new_flats) as usize;
    let mut new_knots = vec![0.0; k_length];
    let mut new_mults = vec![0; k_length];
    bsplclib::knots_from_sequence(&new_flats, &mut new_knots, &mut new_mults);
    let index = if after { k_length as i32 - 1 } else { 2 };
    let mut m = degree;
    let mut result_poles = vec![0.0; (nb_p1 + nb_p2 - 1) * c_dim];
    let mut result_knots = vec![0.0; k_length];
    let mut result_mults = vec![0; k_length];
    let mut ok = true;
    while m > degree - continuity && ok {
        occt_parallel::tick();
        // One pole less for each multiplicity that goes.
        let nb = (nb_p1 + nb_p2 - 1 - (degree - m + 1)) * c_dim;
        ok = bsplclib::remove_knot(
            index,
            m as i32 - 1,
            degree as i32,
            false,
            c_dim,
            &new_poles,
            &new_knots,
            &new_mults,
            &mut result_poles[..nb],
            &mut result_knots,
            &mut result_mults,
            1.0e-6,
        );
        if ok {
            m -= 1;
        }
    }

    let flat = |knots: &[f64], mults: &[i32]| -> Vec<f64> {
        knots.iter().zip(mults).flat_map(|(k, m)| std::iter::repeat_n(*k, *m as usize)).collect()
    };
    let nb_poles = nb_p1 + nb_p2 - 1 - degree + m;
    Ok(if m == degree {
        TangExtension { nb_poles, flat_knots: flat(&new_knots, &new_mults), poles: new_poles }
    } else {
        result_poles.truncate(nb_poles * c_dim);
        TangExtension { nb_poles, flat_knots: flat(&result_knots, &result_mults), poles: result_poles }
    })
}

/// GeomLib_PolyFunc: the derivative of a polynomial.
struct PolyFunc {
    coeffs: Vec<f64>,
}

impl PolyFunc {
    fn new(coeffs: &[f64]) -> PolyFunc {
        PolyFunc { coeffs: coeffs.iter().enumerate().skip(1).map(|(i, c)| i as f64 * c).collect() }
    }
}

impl Function for PolyFunc {
    fn value(&mut self, x: f64, f: &mut f64) -> bool {
        let mut r = [0.0];
        plib::eval_polynomial(x, 0, self.coeffs.len() as i32 - 1, 1, &self.coeffs, &mut r);
        *f = r[0];
        true
    }
}

impl FunctionWithDerivative for PolyFunc {
    fn derivative(&mut self, x: f64, d: &mut f64) -> bool {
        let mut f = 0.;
        self.values(x, &mut f, d)
    }
    fn values(&mut self, x: f64, f: &mut f64, d: &mut f64) -> bool {
        let mut aux = [0.0; 2];
        plib::eval_polynomial(x, 1, self.coeffs.len() as i32 - 1, 1, &self.coeffs, &mut aux);
        [*f, *d] = aux;
        true
    }
}

/// GeomLib_LogSample: a sample whose steps grow.
struct LogSample {
    a: f64,
    b: f64,
    n: i32,
    f: f64,
    exp: f64,
}

impl LogSample {
    fn new(a: f64, b: f64, n: i32) -> LogSample {
        LogSample { a, b, n, f: a - 1., exp: (b - a).ln() / n as f64 }
    }
}

impl Sample for LogSample {
    fn nb_points(&self) -> i32 {
        self.n
    }
    fn get_parameter(&self, index: i32) -> f64 {
        if index <= 1 {
            self.a
        } else if index >= self.n {
            self.b
        } else {
            self.f + (self.exp * index as f64).exp()
        }
    }
}

/// ComputeLambda: the factor of the tangent for which the speed of the extension changes least.
fn compute_lambda(constraint: &Matrix, hermit: &Matrix, length: f64, lambda: &mut f64) -> Result<()> {
    let size = hermit.row_number();
    let continuity = size - 2;

    // The derivatives of the Hermite polynomials, one row for each power.
    let mut h_der = vec![0.0; ((size - 1) * size) as usize];
    for jj in 1..=size {
        for ii in 1..size {
            h_der[((ii - 1) * size + jj - 1) as usize] = ii as f64 * hermit[(jj, ii + 1)];
        }
    }
    let mut vec2 = constraint.col(2);
    vec2.divide(length)?;
    let squared1 = vec2.norm2();

    let g_ordre = 4 + 4 * continuity;
    let d_dim = continuity * (continuity + 2);
    let mut gauss_p = Vector::new(1, g_ordre);
    let mut gauss_w = Vector::new(1, g_ordre);
    gauss_points(g_ordre, &mut gauss_p);
    gauss_weights(g_ordre, &mut gauss_w);
    let mut pol2 = Vector::with_value(1, 2 * continuity + 1, 0.);
    let mut pol4 = Vector::with_value(1, 4 * continuity + 1, 0.);
    let mut v = Vector::new(1, size);

    for ip in 1..=g_ordre {
        let t = (gauss_p[ip] + 1.) / 2.;
        let gw = gauss_w[ip];
        plib::no_derivative_eval_polynomial(t, continuity, continuity + 2, d_dim, &h_der, v.as_mut_slice());
        v.divide(length)?;

        // C'(t) = SUM Vi * Lambda^i
        let mut vec1 = constraint.col(1);
        vec1 *= v[1];
        vec1 += &(v[size] * &constraint.col(size));
        let mut vec2 = constraint.col(2);
        vec2 *= v[2];

        // C'(t)^2 - C'(0)^2
        pol2[1] = vec1.norm2();
        pol2[2] = 2. * vec1.dot(&vec2);
        pol2[3] = vec2.norm2() - squared1;
        if continuity > 1 {
            let mut vec3 = constraint.col(3);
            vec3 *= v[3];
            pol2[3] += 2. * vec1.dot(&vec3);
            pol2[4] = 2. * vec2.dot(&vec3);
            pol2[5] = vec3.norm2();
            if continuity > 2 {
                let mut vec4 = constraint.col(4);
                vec4 *= v[4];
                pol2[4] += 2. * vec1.dot(&vec4);
                pol2[5] += 2. * vec2.dot(&vec4);
                pol2[6] = 2. * vec3.dot(&vec4);
                pol2[7] = vec4.norm2();
            }
        }

        // The integral of (C'(t)^2 - C'(0)^2)^2
        for ii in 1..=pol2.length() {
            let mut pp = ii;
            for jj in 1..ii {
                pol4[pp] += 2. * gw * pol2[ii] * pol2[jj];
                pp += 1;
            }
            pol4[2 * ii - 1] += gw * (pol2[ii] * pol2[ii]);
        }
    }

    let degree = pol4.length() - 1;
    let energy = |x: f64| {
        let mut e = [0.0];
        plib::no_derivative_eval_polynomial(x, degree, 1, degree, pol4.as_slice(), &mut e);
        e[0]
    };
    let mut e_min = energy(*lambda);
    if e_min > precision::confusion() {
        let mut ff = PolyFunc::new(pol4.as_slice());
        let s = LogSample::new(*lambda / 1000., 50. * *lambda, 100);
        let solve = FunctionAllRoots::new(
            &mut ff,
            &s,
            precision::confusion(),
            precision::confusion() * (length + 1.),
            1.0e-15,
        );
        if solve.is_done() {
            for ii in 1..=solve.nb_points() {
                let t = solve.get_point(ii);
                let e = energy(t);
                if e < e_min {
                    *lambda = t;
                    e_min = e;
                }
            }
        }
    }
    Ok(())
}

/// GeomLib::ExtendCurveToPoint: `curve` gets longer up to `point`, at its end or before its start. The result is a
/// B-spline; the curve stays as it is when it reaches the point already.
pub fn extend_curve_to_point(curve: &mut HCurve, point: &Pnt, continuity: i32, after: bool) -> Result<()> {
    if !(1..=3).contains(&continuity) {
        return Ok(());
    }
    let size = continuity + 2;
    let mut tol = 1.0e-6;
    let mut concat = CompCurveToBSplineCurve::with_curve(curve, ParameterisationType::QuasiAngular)?;

    let u_bord = if after { curve.last_parameter() } else { curve.first_parameter() };
    let mat_coefs = hermite_coefficients(0., 1., continuity, 0)?.ok_or(Error::Construction("ExtendCurveToPoint"))?;

    let d = curve.d3(u_bord)?;
    let (p0, mut d1, d2, mut d3) = (d.p, d.d1, d.d2, d.d3);
    if !after {
        d1.multiply(-1.);
        d3.multiply(-1.);
    }

    let l1 = p0.distance(point);
    if l1 <= tol {
        return Ok(());
    }
    // The extension should have the mean speed of the curve.
    let f = curve.first_parameter();
    let dt = (curve.last_parameter() - f) / 9.;
    let mut norm = d1.magnitude();
    let mut t = f + dt;
    for _ in 1..=8 {
        norm += curve.d1(t)?.d1.magnitude();
        t += dt;
    }
    norm /= 9.;
    let part = d1.magnitude() / norm;
    let speed = if part < 1.5 && part > 0.75 { d1.magnitude() } else { norm };
    let mut lambda = 1. / (speed / l1).max(tol);

    let mut cons = Matrix::new(1, 3, 1, size);
    let mut set = |col: i32, c: [f64; 3]| {
        for (row, x) in c.into_iter().enumerate() {
            cons[(row as i32 + 1, col)] = x;
        }
    };
    set(1, [p0.x(), p0.y(), p0.z()]);
    set(2, [d1.x(), d1.y(), d1.z()]);
    set(size, [point.x(), point.y(), point.z()]);
    if continuity >= 2 {
        set(3, [d2.x(), d2.y(), d2.z()]);
    }
    if continuity >= 3 {
        set(4, [d3.x(), d3.y(), d3.z()]);
    }
    compute_lambda(&cons, &mat_coefs, l1, &mut lambda)?;

    let mut cont: Vec<XYZ> = vec![p0.xyz(), d1.xyz().multiplied(lambda)];
    if continuity >= 2 {
        cont.push(d2.xyz().multiplied(lambda * lambda));
    }
    if continuity >= 3 {
        cont.push(d3.xyz().multiplied(lambda.powf(3.)));
    }
    cont.push(point.xyz());

    let n = size as usize;
    let mut extra_coeffs = vec![0.0; 3 * n];
    for (ii, c) in cont.iter().enumerate() {
        for jj in 0..n {
            let part = c.multiplied(mat_coefs[(ii as i32 + 1, jj as i32 + 1)]);
            for (k, x) in [part.x(), part.y(), part.z()].into_iter().enumerate() {
                extra_coeffs[3 * jj + k] += x;
            }
        }
    }
    let mut extrap_poles = vec![0.0; 3 * n];
    plib::coefficients_poles(3, &extra_coeffs, None, &mut extrap_poles, None);
    let extrap_poles: Vec<Pnt> = extrap_poles.chunks_exact(3).map(|p| Pnt::new(p[0], p[1], p[2])).collect();

    tol += extrap_poles[0].distance(&p0);
    let bezier = Curve::Bezier(BezierCurve::new(extrap_poles)?);
    if !concat.add(&bezier, tol, after, true, 0)? {
        return Err(Error::Construction("ExtendCurveToPoint"));
    }
    let extended = concat.bspline_curve().ok_or(Error::NullObject("ExtendCurveToPoint"))?;
    *curve = Arc::new(Curve::BSpline(extended.clone()));
    Ok(())
}

/// ExtendKPart: surfaces that get longer by their bounds alone.
fn extend_k_part(surface: &RectangularTrimmedSurface, whole: &HSurface, length: f64, in_u: bool, after: bool) -> Result<Option<HSurface>> {
    let (mut uf, mut ul, mut vf, mut vl) = surface.bounds();
    let ty = GeomAdaptorSurface::new(whole)?.get_type();
    let long = if in_u {
        matches!(ty, SurfaceType::Plane)
    } else {
        matches!(ty, SurfaceType::Plane | SurfaceType::Cylinder | SurfaceType::SurfaceOfExtrusion)
    };
    if !long {
        return Ok(None);
    }
    match (in_u, after) {
        (true, true) => ul += length,
        (true, false) => uf -= length,
        (false, true) => vl += length,
        (false, false) => vf -= length,
    }
    let support = surface.basis_surface().clone();
    Ok(Some(Arc::new(Surface::RectangularTrimmed(RectangularTrimmedSurface::with_bounds(support, uf, ul, vf, vl)?))))
}

/// GeomLib::ExtendSurfByLength: a bounded surface gets longer by `length` in u or v, at the end or before the start.
/// A plane, a cylinder and an extruded surface keep their kind where they can; the rest becomes a B-spline surface.
pub fn extend_surf_by_length(surface: &mut HSurface, length: f64, continuity: i32, in_u: bool, after: bool) -> Result<()> {
    if !(0..=3).contains(&continuity) {
        return Ok(());
    }
    if let Surface::RectangularTrimmed(ts) = surface.as_ref() {
        if let Some(s) = extend_k_part(ts, surface, length, in_u, after)? {
            *surface = s;
            return Ok(());
        }
    }

    let mut bs = match surface.as_ref() {
        Surface::BSpline(b) => b.clone(),
        _ => {
            let approx = ApproxSurface::new(surface, precision::confusion(), [Shape::C1; 2], [14; 2], 16, 1)?;
            match approx.surface() {
                Some(b) if approx.has_result() => b.clone(),
                _ => surface_to_bspline_surface(surface)?,
            }
        }
    };
    if in_u && bs.u_degree() < continuity + 1 {
        bs.increase_degree(continuity + 1, bs.v_degree())?;
    }
    if !in_u && bs.v_degree() < continuity + 1 {
        bs.increase_degree(bs.u_degree(), continuity + 1)?;
    }
    // The surface is no longer periodic in the direction of the extension.
    if (in_u && bs.is_u_periodic()) || (!in_u && bs.is_v_periodic()) {
        let (u0, u1, v0, v1) = bs.bounds();
        bs.segment(u0, u1, v0, v1, precision::p_confusion(), precision::p_confusion())?;
    }

    let rational = bs.is_u_rational() || bs.is_v_rational();
    let eps_w = 10. * precision::p_confusion();
    let gap = if rational { 4 } else { 3 };
    let tgtol = 1.0e-12;
    let mut lambmin = length;
    let mut kount = 0;

    // The surface as a B-spline curve in (number of poles across) x 3 or 4 coordinates.
    let (cdeg, nb_p, cdim, flat_knots, mut poles, constraint_point) = loop {
        occt_parallel::tick();
        let (cdeg, nb_p, nb_across) =
            if in_u { (bs.u_degree(), bs.nb_u_poles(), bs.nb_v_poles()) } else { (bs.v_degree(), bs.nb_v_poles(), bs.nb_u_poles()) };
        let cdim = nb_across as usize * gap;
        let flat_knots = if in_u { bs.u_knot_sequence().to_vec() } else { bs.v_knot_sequence().to_vec() };
        let t_bord = if after { flat_knots[flat_knots.len() - 1 - cdeg as usize] } else { flat_knots[cdeg as usize] };
        let mut poles = Vec::with_capacity(cdim * nb_p as usize);
        for along in 1..=nb_p {
            for across in 1..=nb_across {
                let (ii, jj) = if in_u { (along, across) } else { (across, along) };
                let p = bs.pole(ii, jj)?;
                poles.extend_from_slice(&[p.x(), p.y(), p.z()]);
                if rational {
                    poles.push(bs.weight(ii, jj)?);
                }
            }
        }

        let derivative_request = continuity.max(1);
        let mut result = vec![0.0; cdim * (derivative_request as usize + 1)];
        bsplclib::eval_extrap(t_bord, false, derivative_request, [cdeg; 2], cdeg, &flat_knots, cdim, &poles, &mut result)?;
        let point = &result[..cdim];
        let mut tgte = result[cdim..2 * cdim].to_vec();
        let mut lamb = vec![0.0; cdim];

        let mut ok = true;
        let mut old_n = 0.0;
        let mut old_t = Vec3::default();
        for (tg, la) in tgte.chunks_exact_mut(gap).zip(lamb.chunks_exact_mut(gap)) {
            if rational {
                tg[3] = 0.;
            }
            let cur_t = Vec3::new(tg[0], tg[1], tg[2]);
            let n_tgte = cur_t.magnitude();
            if n_tgte > tgtol {
                let val = length / n_tgte;
                // The poles may run against the direction of the derivative, as on parts of a torus.
                if old_n > tgtol && cur_t.angle(&old_t)? > 2. {
                    ok = false;
                }
                la[..3].fill(val);
                lambmin = if val < lambmin { val } else { lambmin };
            }
            old_t = cur_t;
            old_n = n_tgte;
        }
        if ok || kount == 2 {
            let sign = |x: f64, d: f64| if after { x + d } else { x - d };
            let constraint: Vec<f64> = (0..cdim).map(|i| sign(point[i], lamb[i] * tgte[i])).collect();
            break (cdeg, nb_p, cdim, flat_knots, poles, constraint);
        }
        // A higher degree across brings the poles closer to the surface.
        if in_u {
            bs.increase_degree(bs.u_degree(), bs.v_degree() + 2)?;
        } else {
            bs.increase_degree(bs.u_degree() + 2, bs.v_degree())?;
        }
        kount += 1;
    };
    let mut constraint_point = constraint_point;
    if rational {
        for p in poles.chunks_exact_mut(4).chain(constraint_point.chunks_exact_mut(4)) {
            p[0] *= p[3];
            p[1] *= p[3];
            p[2] *= p[3];
        }
    }

    let nb_across = cdim / gap;
    let mut done = None;
    for _ in 1..=5 {
        let ext = tang_extend_to_constraint(
            &flat_knots,
            lambmin,
            nb_p as usize,
            &poles,
            cdim,
            cdeg as usize,
            &constraint_point,
            continuity as usize,
            after,
        )?;
        let (nu, nv) = if in_u { (ext.nb_poles, nb_across) } else { (nb_across, ext.nb_poles) };
        let mut new_poles = vec![Pnt::default(); nu * nv];
        let mut new_weights = vec![1.0; nu * nv];
        let mut null_weight = false;
        'poles: for (along, row) in ext.poles.chunks_exact(cdim).enumerate() {
            for (across, p) in row.chunks_exact(gap).enumerate() {
                let at = if in_u { along * nv + across } else { across * nv + along };
                let mut xyz = [p[0], p[1], p[2]];
                if rational {
                    let mut ww = p[3];
                    if (ww - 1.0).abs() < eps_w {
                        ww = 1.0;
                    }
                    if ww < eps_w {
                        null_weight = true;
                        break 'poles;
                    }
                    new_weights[at] = ww;
                    xyz = xyz.map(|x| x / ww);
                }
                new_poles[at] = Pnt::new(xyz[0], xyz[1], xyz[2]);
            }
        }
        if !null_weight {
            done = Some((new_poles, new_weights, nv, ext.flat_knots));
            break;
        }
        lambmin /= 3.;
    }
    let (new_poles, new_weights, nv, fk_res) = done.ok_or(Error::Construction("GeomLib::ExtendSurfByLength"))?;

    let nb_knots = if in_u { bs.nb_u_knots() } else { bs.nb_v_knots() } as usize + 1;
    if bsplclib::knots_length(&fk_res) as usize != nb_knots {
        return Err(Error::OutOfRange("GeomLib::ExtendSurfByLength"));
    }
    let mut knots = vec![0.0; nb_knots];
    let mut mults = vec![0; nb_knots];
    bsplclib::knots_from_sequence(&fk_res, &mut knots, &mut mults);
    mults[nb_knots - 1] = cdeg + 1;
    let res = if in_u {
        BSplineSurface::new_rational(
            &new_poles,
            &new_weights,
            nv,
            &knots,
            bs.v_knots(),
            &mults,
            bs.v_multiplicities(),
            cdeg,
            bs.v_degree(),
            bs.is_u_periodic(),
            bs.is_v_periodic(),
        )?
    } else {
        BSplineSurface::new_rational(
            &new_poles,
            &new_weights,
            nv,
            bs.u_knots(),
            &knots,
            bs.u_multiplicities(),
            &mults,
            bs.u_degree(),
            cdeg,
            bs.is_u_periodic(),
            bs.is_v_periodic(),
        )?
    };
    *surface = Arc::new(Surface::BSpline(res));
    Ok(())
}
