// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomLib::ExtendSurfByLength` and `BSplCLib::TangExtendToConstraint`: a surface made longer beyond one border.

use std::sync::Arc;

use occt_approx2::plib_hermit_jacobi::hermite_coefficients;
use occt_bspl::bsplclib;
use occt_bspl::plib::coefficients_poles;
use occt_brepadaptor::SurfaceAdaptor;
use occt_convert::geom_convert::surface_to_bspline_surface;
use occt_geom::{BSplineSurface, GeomAdaptorSurface, GeomSurface, RectangularTrimmedSurface, Shape, Surface, SurfaceType};
use occt_gp::precision::{confusion, p_confusion};
use occt_gp::{Pnt, Vec3};

use crate::geom_convert_approx_surface::GeomConvertApproxSurface;
use crate::{Error, Result};

/// `ExtendKPart` in `GeomLib.cxx`: a trimmed plane, cylinder or extrusion only gets other bounds.
fn extend_kpart(surface: &Surface, length: f64, in_u: bool, after: bool) -> Result<Option<Surface>> {
    let Surface::RectangularTrimmed(ts) = surface else {
        return Ok(None);
    };
    let kind = GeomAdaptorSurface::new(&Arc::new(surface.clone()))?.get_type();
    let longer = match kind {
        SurfaceType::Plane => true,
        SurfaceType::Cylinder | SurfaceType::SurfaceOfExtrusion => !in_u,
        _ => false,
    };
    if !longer {
        return Ok(None);
    }
    let (mut uf, mut ul, mut vf, mut vl) = surface.bounds();
    match (in_u, after) {
        (true, true) => ul += length,
        (true, false) => uf -= length,
        (false, true) => vl += length,
        (false, false) => vf -= length,
    }
    Ok(Some(Surface::RectangularTrimmed(RectangularTrimmedSurface::new(ts.basis_surface().clone(), uf, ul, vf, vl, true, true)?)))
}

fn norm(v: &[f64]) -> f64 {
    let mut n = 0.0;
    for x in v {
        n += x * x;
    }
    n.sqrt()
}

/// `BSplCLib::TangExtendToConstraint`: a B-spline of dimension `dim` is made longer to `constraint`, with the
/// derivatives up to `continuity` kept where the new span begins. Gives the poles and the flat knots.
#[allow(clippy::too_many_arguments)]
pub fn tang_extend_to_constraint(
    flat_knots: &[f64],
    c1_coefficient: f64,
    poles: &[f64],
    dim: usize,
    degree: usize,
    constraint: &[f64],
    continuity: usize,
    after: bool,
) -> Result<(Vec<f64>, Vec<f64>)> {
    let nb_p1 = poles.len() / dim;
    // The Hermite polynomials of the new span.
    let csize = continuity + 2;
    let (o1, o2) = if after { (continuity as i32, 0) } else { (0, continuity as i32) };
    let mat = hermite_coefficients(0.0, 1.0, o1, o2)?.ok_or(Error::Failure("PLib::HermiteCoefficients"))?;

    let tbord = if after { flat_knots[flat_knots.len() - 1 - degree] } else { flat_knots[degree] };
    let request = continuity.max(1);
    let mode = [degree as i32; 2];
    let mut eval = vec![0.0; dim * (request + 1)];
    bsplclib::eval_extrap(tbord, false, request as i32, mode, degree as i32, flat_knots, dim, poles, &mut eval)?;
    let l1 = norm(&eval[dim..2 * dim]);

    let powers = [1.0, c1_coefficient, c1_coefficient * c1_coefficient, c1_coefficient * c1_coefficient * c1_coefficient];
    let mut rows: Vec<Vec<f64>> = Vec::with_capacity(csize);
    if !after {
        rows.push(constraint.to_vec());
    }
    for k in 0..=continuity {
        rows.push(eval[k * dim..(k + 1) * dim].iter().map(|e| if k == 0 { *e } else { powers[k] * e }).collect());
    }
    if after {
        rows.push(constraint.to_vec());
    }

    let mut coeffs = vec![0.0; csize * dim];
    for (ii, row) in rows.iter().enumerate() {
        for jj in 0..csize {
            let m = mat.value(ii as i32 + 1, jj as i32 + 1);
            for (kk, r) in row.iter().enumerate() {
                coeffs[jj * dim + kk] += m * r;
            }
        }
    }
    let mut ext_poles = vec![0.0; csize * dim];
    coefficients_poles(dim as i32, &coeffs, None, &mut ext_poles, None);
    let (ext_knots, ext_mults) = ([0.0, 1.0], [csize as i32; 2]);
    let mut fk2 = vec![0.0; 2 * csize];
    bsplclib::knot_sequence0(&ext_knots, &ext_mults, &mut fk2, false);
    let at = if after { 0.0 } else { 1.0 };
    bsplclib::eval_extrap(at, false, 1, mode, csize as i32 - 1, &fk2, dim, &ext_poles, &mut eval)?;
    let l2 = norm(&eval[dim..2 * dim]);

    // The new span gets the degree of the curve.
    let (new_p2, new_k2, new_m2) = if csize - 1 < degree {
        let mut p = vec![0.0; (degree + 1) * dim];
        let (mut k, mut m) = ([0.0; 2], [0; 2]);
        bsplclib::increase_degree(csize as i32 - 1, degree as i32, false, dim, &ext_poles, &ext_knots, &ext_mults, &mut p, &mut k, &mut m);
        (p, k, m)
    } else {
        (ext_poles, ext_knots, ext_mults)
    };
    let mut new_fk2 = vec![0.0; (degree + 1) * 2];
    bsplclib::knot_sequence0(&new_k2, &new_m2, &mut new_fk2, false);

    // The two are joined, with the parameters of the new span scaled so that the tangents have the same length.
    let mut ratio = 1.0;
    if l1 > confusion() && l2 > confusion() {
        ratio = l2 / l1;
    }
    if !(1.0e-5..=1.0e5).contains(&ratio) {
        ratio = 1.0;
    }
    let mut new_poles = Vec::with_capacity((nb_p1 + degree) * dim);
    let mut new_flats = Vec::with_capacity(flat_knots.len() + degree);
    if after {
        let delta = ratio * new_fk2[0] - flat_knots[flat_knots.len() - 1];
        new_poles.extend_from_slice(&poles[..(nb_p1 - 1) * dim]);
        new_poles.extend_from_slice(&new_p2);
        new_flats.extend_from_slice(&flat_knots[..flat_knots.len() - 1]);
        new_flats.extend(new_fk2[degree + 1..].iter().map(|k| ratio * k - delta));
    } else {
        let delta = ratio * new_fk2[new_fk2.len() - 1] - flat_knots[0];
        new_poles.extend_from_slice(&new_p2[..degree * dim]);
        new_poles.extend_from_slice(poles);
        new_flats.extend(new_fk2[..degree + 1].iter().map(|k| ratio * k - delta));
        new_flats.extend_from_slice(&flat_knots[1..]);
    }

    let nb_knots = bsplclib::knots_length(&new_flats) as usize;
    let (mut knots, mut mults) = (vec![0.0; nb_knots], vec![0; nb_knots]);
    bsplclib::knots_from_sequence(&new_flats, &mut knots, &mut mults);

    // The knot between them loses as much of its multiplicity as the shape allows.
    let index = if after { nb_knots as i32 - 1 } else { 2 };
    let mut m = degree;
    let mut res_poles = vec![0.0; new_poles.len()];
    let (mut res_knots, mut res_mults) = (vec![0.0; nb_knots], vec![0; nb_knots]);
    while m > degree - continuity {
        let ok = bsplclib::remove_knot(
            index,
            m as i32 - 1,
            degree as i32,
            false,
            dim,
            &new_poles,
            &knots,
            &mults,
            &mut res_poles,
            &mut res_knots,
            &mut res_mults,
            1.0e-6,
        );
        if !ok {
            break;
        }
        m -= 1;
    }
    let (mut p, k, mu) = if m == degree { (new_poles, knots, mults) } else { (res_poles, res_knots, res_mults) };
    p.truncate((nb_p1 + m) * dim);
    let flats = k.iter().zip(&mu).flat_map(|(k, m)| std::iter::repeat_n(*k, *m as usize)).collect();
    Ok((p, flats))
}

/// `GeomLib::ExtendSurfByLength`: the surface goes on for `length` beyond its first or last border in u or v.
pub fn extend_surf_by_length(surface: &Surface, length: f64, continuity: usize, in_u: bool, after: bool) -> Result<Surface> {
    if continuity > 3 {
        return Ok(surface.clone());
    }
    if let Some(s) = extend_kpart(surface, length, in_u, after)? {
        return Ok(s);
    }
    let mut bs = match surface {
        Surface::BSpline(b) => b.clone(),
        _ => {
            let adaptor = SurfaceAdaptor::Geom(GeomAdaptorSurface::new(&Arc::new(surface.clone()))?);
            let approx = GeomConvertApproxSurface::new(&adaptor, confusion(), [Shape::C1; 2], [14; 2], 16, 1)?;
            match approx.surface() {
                Some(s) => s.clone(),
                None => surface_to_bspline_surface(surface)?,
            }
        }
    };
    let wanted = continuity as i32 + 1;
    if in_u && bs.u_degree() < wanted {
        let v = bs.v_degree();
        bs.increase_degree(wanted, v)?;
    }
    if !in_u && bs.v_degree() < wanted {
        let u = bs.u_degree();
        bs.increase_degree(u, wanted)?;
    }
    if (in_u && bs.is_u_periodic()) || (!in_u && bs.is_v_periodic()) {
        let (u0, u1, v0, v1) = bs.bounds();
        bs.segment(u0, u1, v0, v1, p_confusion(), p_confusion())?;
    }

    // Seen as a curve in u or v whose poles are the rows of the poles of the surface. (OCCT works with weighted poles
    // only after the constraint is known.)
    let rational = bs.is_u_rational() || bs.is_v_rational();
    let eps_w = 10.0 * p_confusion();
    let gap = if rational { 4 } else { 3 };
    let mut lambmin = length;
    let mut attempt = 0;
    let (cdeg, cdim, nb_p, fknots, mut poles, mut constraint) = loop {
        let (cdeg, nb_p, across) =
            if in_u { (bs.u_degree(), bs.nb_u_poles(), bs.nb_v_poles()) } else { (bs.v_degree(), bs.nb_v_poles(), bs.nb_u_poles()) };
        let cdeg = cdeg as usize;
        let cdim = across as usize * gap;
        let fknots = if in_u { bs.u_knot_sequence().to_vec() } else { bs.v_knot_sequence().to_vec() };
        let tbord = if after { fknots[fknots.len() - 1 - cdeg] } else { fknots[cdeg] };
        let mut poles = Vec::with_capacity(cdim * nb_p as usize);
        for i in 1..=nb_p {
            for j in 1..=across {
                let (iu, iv) = if in_u { (i, j) } else { (j, i) };
                let p = bs.pole(iu, iv)?;
                poles.extend_from_slice(&[p.x(), p.y(), p.z()]);
                if rational {
                    poles.push(bs.weight(iu, iv)?);
                }
            }
        }
        let request = continuity.max(1);
        let mut result = vec![0.0; cdim * (request + 1)];
        bsplclib::eval_extrap(tbord, false, request as i32, [cdeg as i32; 2], cdeg as i32, &fknots, cdim, &poles, &mut result)?;
        let point = &result[..cdim];
        let mut tgte = result[cdim..2 * cdim].to_vec();
        let mut lambda = vec![0.0; cdim];

        let mut ok = true;
        let mut old = (Vec3::default(), 0.0);
        for (t, l) in tgte.chunks_exact_mut(gap).zip(lambda.chunks_exact_mut(gap)) {
            if rational {
                t[3] = 0.0;
            }
            let cur = Vec3::new(t[0], t[1], t[2]);
            let n = cur.magnitude();
            if n > 1.0e-12 {
                let val = length / n;
                // The end tangents of two neighbours point in opposite directions.
                if old.1 > 1.0e-12 && cur.angle(&old.0)? > 2.0 {
                    ok = false;
                }
                l[..3].fill(val);
                lambmin = if val < lambmin { val } else { lambmin };
            }
            old = (cur, n);
        }
        if ok || attempt == 2 {
            let sign = if after { 1.0 } else { -1.0 };
            let c: Vec<f64> = (0..cdim).map(|i| point[i] + sign * (lambda[i] * tgte[i])).collect();
            break (cdeg, cdim, nb_p, fknots, poles, c);
        }
        // A higher degree brings the poles closer to the surface.
        let (u, v) = (bs.u_degree(), bs.v_degree());
        if in_u {
            bs.increase_degree(u, v + 2)?;
        } else {
            bs.increase_degree(u + 2, v)?;
        }
        attempt += 1;
    };
    debug_assert_eq!(poles.len(), cdim * nb_p as usize);
    if rational {
        for p in poles.chunks_exact_mut(4).chain(constraint.chunks_exact_mut(4)) {
            for k in 0..3 {
                p[k] *= p[3];
            }
        }
    }

    let across = cdim / gap;
    let mut found = None;
    for _ in 0..5 {
        let (p, fk) = tang_extend_to_constraint(&fknots, lambmin, &poles, cdim, cdeg, &constraint, continuity, after)?;
        let along = p.len() / cdim;
        let (nu, nv) = if in_u { (along, across) } else { (across, along) };
        let mut new_p = vec![Pnt::default(); nu * nv];
        let mut new_w = vec![1.0; nu * nv];
        let mut null_weight = false;
        'poles: for a in 0..along {
            for c in 0..across {
                let q = &p[a * cdim + c * gap..][..gap];
                let at = if in_u { a * nv + c } else { c * nv + a };
                let mut pnt = Pnt::new(q[0], q[1], q[2]);
                if rational {
                    let ww = if (q[3] - 1.0).abs() < eps_w { 1.0 } else { q[3] };
                    if ww < eps_w {
                        null_weight = true;
                        break 'poles;
                    }
                    new_w[at] = ww;
                    pnt = Pnt::new(q[0] / ww, q[1] / ww, q[2] / ww);
                }
                new_p[at] = pnt;
            }
        }
        found = Some((new_p, new_w, nv, fk));
        if !null_weight {
            break;
        }
        lambmin /= 3.0;
    }
    let (new_p, new_w, nv, fk) = found.ok_or(Error::Failure("GeomLib::ExtendSurfByLength"))?;
    let n = bsplclib::knots_length(&fk) as usize;
    let (mut knots, mut mults) = (vec![0.0; n], vec![0; n]);
    bsplclib::knots_from_sequence(&fk, &mut knots, &mut mults);
    mults[n - 1] = cdeg as i32 + 1;
    let (uk, um, vk, vm, ud, vd) = if in_u {
        (knots, mults, bs.v_knots().to_vec(), bs.v_multiplicities().to_vec(), cdeg as i32, bs.v_degree())
    } else {
        (bs.u_knots().to_vec(), bs.u_multiplicities().to_vec(), knots, mults, bs.u_degree(), cdeg as i32)
    };
    Ok(Surface::BSpline(BSplineSurface::new_rational(&new_p, &new_w, nv, &uk, &vk, &um, &vm, ud, vd, bs.is_u_periodic(), bs.is_v_periodic())?))
}
