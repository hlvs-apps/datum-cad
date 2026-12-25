// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Geom_OsculatingSurface: where a side of a B-spline or Bezier surface is a point, the surface divided by the distance
//! from this side, one B-spline patch for each span along the side. Its derivatives there give the normal.

use std::sync::Arc;

use occt_bspl::{bsplclib, bsplslib};
use occt_gp::XYZ;

use crate::bspline_surface::surf_util::{u_trimming, v_trimming};
use crate::grid_polynomial::GridPolynomialToPoles;
use crate::{BSplineSurface, Error, GeomSurface, Result, Surface};

/// Geom_OsculatingSurface.
#[derive(Clone, Debug)]
pub(crate) struct OsculatingSurface {
    basis: Arc<Surface>,
    /// Along the first side, one for each span.
    first: Vec<Arc<BSplineSurface>>,
    /// Along the last side.
    last: Vec<Arc<BSplineSurface>>,
    /// How often the surface was divided along the last side.
    kdeg: Vec<i32>,
    /// Which sides are points: at V1, V2, U1, U2.
    along: [bool; 4],
}

/// Geom_OffsetSurfaceUtils::OsculatingInfo with the surface.
#[derive(Clone, Debug)]
pub(crate) struct Osculation {
    pub(crate) along_u: bool,
    /// The derivative of the osculating surface points the other way than that of the basis.
    pub(crate) is_opposite: bool,
    pub(crate) surface: Arc<BSplineSurface>,
}

impl Osculation {
    pub(crate) fn sign(o: &Option<Osculation>) -> f64 {
        if o.as_ref().is_some_and(|o| o.is_opposite) {
            -1.0
        } else {
            1.0
        }
    }
}

/// Geom_OsculatingSurface::isQPunctual: the iso at `param` has |D1| from `tol_min` to `tol_max` at 11 samples.
fn is_q_punctual(s: &impl GeomSurface, param: f64, iso_v: bool, tol_min: f64, tol_max: f64) -> Result<bool> {
    let (u1, u2, v1, v2) = s.bounds();
    let (first, last) = if iso_v { (u1, u2) } else { (v1, v2) };
    let step = (last - first) / 10.;
    let mut d1_norm_max: f64 = 0.;
    let mut t = first;
    while t <= last {
        occt_parallel::tick();
        let norm = if iso_v { s.d1(t, param)?.d1u.magnitude() } else { s.d1(param, t)?.d1v.magnitude() };
        d1_norm_max = d1_norm_max.max(norm);
        t += step;
    }
    Ok(!(d1_norm_max > tol_max || d1_norm_max < tol_min))
}

impl OsculatingSurface {
    /// Geom_OsculatingSurface::Init. `None` when no side is a point, or when it cannot be divided.
    pub(crate) fn new(bs: &Arc<Surface>, tol: f64) -> Result<Option<OsculatingSurface>> {
        if !matches!(&**bs, Surface::BSpline(_) | Surface::Bezier(_)) {
            return Ok(None);
        }
        let (u1, u2, v1, v2) = bs.bounds();
        let along = [
            is_q_punctual(&**bs, v1, true, 0., tol)?,
            is_q_punctual(&**bs, v2, true, 0., tol)?,
            is_q_punctual(&**bs, u1, false, 0., tol)?,
            is_q_punctual(&**bs, u2, false, 0., tol)?,
        ];
        let mut r = OsculatingSurface { basis: bs.clone(), first: Vec::new(), last: Vec::new(), kdeg: Vec::new(), along };
        if r.is_along_u() == r.is_along_v() {
            return Ok(None);
        }
        let of_bezier;
        let init_surf = match &**bs {
            Surface::BSpline(b) => b,
            Surface::Bezier(b) => {
                let (ud, vd) = (b.u_degree(), b.v_degree());
                let (um, vm) = ([ud + 1; 2], [vd + 1; 2]);
                of_bezier = BSplineSurface::new(b.poles(), b.nb_v_poles() as usize, &[0., 1.], &[0., 1.], &um, &vm, ud, vd, false, false)?;
                &of_bezier
            }
            _ => return Ok(None),
        };
        if !((r.is_along_u() && init_surf.v_degree() > 1) || (r.is_along_v() && init_surf.u_degree() > 1)) {
            return Ok(None);
        }
        for (iso_v, [first, last], [t1, t2], nb_spans, nb_across) in [
            (true, [0, 1], [v1, v2], init_surf.nb_u_knots() - 1, init_surf.nb_v_knots() - 1),
            (false, [2, 3], [u1, u2], init_surf.nb_v_knots() - 1, init_surf.nb_u_knots() - 1),
        ] {
            if !(r.along[first] || r.along[last]) {
                continue;
            }
            for i in 1..=nb_spans {
                let knots = |across: i32| if iso_v { (i, across) } else { (across, i) };
                let mut done = true;
                let mut at_last = true;
                if r.along[first] {
                    match r.divided(init_surf, t1, knots(1), iso_v, tol)? {
                        Some((l, _)) => r.first.push(Arc::new(l)),
                        None => done = false,
                    }
                    at_last = r.along[last] && done;
                }
                if at_last {
                    match r.divided(init_surf, t2, knots(nb_across), iso_v, tol)? {
                        Some((l, k)) => {
                            r.last.push(Arc::new(l));
                            r.kdeg.push(k);
                        }
                        // The flags stay when only the last of two sides cannot be divided, as in OCCT.
                        None => done = r.along[first],
                    }
                }
                if !done {
                    r.along = [false; 4];
                }
            }
        }
        Ok((r.is_along_u() || r.is_along_v()).then_some(r))
    }

    fn is_along_u(&self) -> bool {
        self.along[0] || self.along[1]
    }
    fn is_along_v(&self) -> bool {
        self.along[2] || self.along[3]
    }

    /// Divides the surface by the distance from the side at `t` until this side is not a point any more, and tells how
    /// often.
    fn divided(
        &self,
        s: &BSplineSurface,
        t: f64,
        (u_knot, v_knot): (i32, i32),
        iso_v: bool,
        tol: f64,
    ) -> Result<Option<(BSplineSurface, i32)>> {
        let Some(mut l) = self.build(t, u_knot, v_knot, s)? else { return Ok(None) };
        let mut k = 1;
        // Every division takes 1 from the degree, and a surface of degree 1 is not divided.
        while is_q_punctual(&l, t, iso_v, 0., tol)? {
            occt_parallel::tick();
            let Some(next) = self.build(t, 1, 1, &l)? else { return Ok(None) };
            l = next;
            k += 1;
        }
        Ok(Some((l, k)))
    }

    /// Geom_OsculatingSurface::UOsculatingSurface and VOsculatingSurface: only one of the two can answer.
    pub(crate) fn at(&self, u: f64, v: f64) -> Result<Option<Osculation>> {
        let along_u = self.is_along_u();
        if !along_u && !self.is_along_v() {
            return Ok(None);
        }
        let mut span = 1;
        let mut across = 1;
        let mut nb_across = 2;
        let mut skip_last = false;
        if let Surface::BSpline(b) = &*self.basis {
            let (uk, vk) = (b.u_knots(), b.v_knots());
            let (along_knots, t, across_knots, w) = if along_u { (uk, u, vk, v) } else { (vk, v, uk, u) };
            nb_across = across_knots.len() as i32;
            span = bsplclib::hunt(along_knots, t).clamp(1, along_knots.len() as i32 - 1);
            across = bsplclib::hunt(across_knots, w);
            if let ([first, last], 1) = (across_knots, across) {
                // One span: the closest end counts.
                skip_last = last - w > w - first;
            }
        }
        let (at_first, at_last) = if along_u { (self.along[0], self.along[1]) } else { (self.along[2], self.along[3]) };
        let nth = span as usize - 1;
        let none = Error::OutOfRange("Geom_OsculatingSurface");
        let mut r = None;
        if at_first && across == 1 {
            r = Some((false, self.first.get(nth).ok_or(none.clone())?));
        }
        if at_last && across == nb_across - 1 && !skip_last {
            // (v - t)^k is negative before the last parameter t when k is odd.
            let is_opposite = self.kdeg.get(nth).ok_or(none.clone())? % 2 != 0;
            r = Some((is_opposite, self.last.get(nth).ok_or(none)?));
        }
        Ok(r.map(|(is_opposite, s)| Osculation { along_u, is_opposite, surface: s.clone() }))
    }

    /// Geom_OsculatingSurface::buildOsculatingSurface: one patch of the surface divided once by the distance from the
    /// side at `param`; `None` when the degree is too low.
    fn build(&self, param: f64, su_knot: i32, sv_knot: i32, bs: &BSplineSurface) -> Result<Option<BSplineSurface>> {
        let (udeg, vdeg) = (bs.u_degree(), bs.v_degree());
        let (along_u, along_v) = (self.is_along_u(), self.is_along_v());
        if (along_u && vdeg <= 1) || (along_v && udeg <= 1) || along_u == along_v {
            return Ok(None);
        }
        let (min_degree, max_degree) = (udeg.min(vdeg), udeg.max(vdeg));
        let true_u = [bs.u_knot(su_knot)?, bs.u_knot(su_knot + 1)?];
        let true_v = [bs.v_knot(sv_knot)?, bs.v_knot(sv_knot + 1)?];
        let (nu, nv) = if along_u { (udeg + 1, vdeg) } else { (udeg, vdeg + 1) };

        // The powers are taken from the side that is a point.
        let (mut ucache, mut vcache) = (true_u[0], true_v[0]);
        let (ulen, vlen) = (true_u[1] - true_u[0], true_v[1] - true_v[0]);
        let is_v_negative = param > vcache + vlen / 2.;
        let is_u_negative = param > ucache + ulen / 2.;
        if along_u && is_v_negative {
            vcache += vlen;
        }
        if along_v && is_u_negative {
            ucache += ulen;
        }
        let row = min_degree as usize + 1;
        let mut cache = vec![[0.0; 3]; (max_degree as usize + 1) * row];
        bsplslib::build_cache(
            ucache,
            vcache,
            ulen,
            vlen,
            bs.is_u_periodic(),
            bs.is_v_periodic(),
            udeg,
            vdeg,
            0,
            0,
            bs.u_knot_sequence(),
            bs.v_knot_sequence(),
            bs.poles(),
            bs.nb_v_poles() as usize,
            None,
            &mut cache,
            None,
        )?;

        // Without the row of the lowest power, which is the point.
        let (skip_u, skip_v) = if along_u { (0, 1) } else { (1, 0) };
        let mut osc_coeff = Vec::with_capacity((nu * nv) as usize);
        for n in 0..nu as usize {
            for m in 0..nv as usize {
                let (pu, pv) = (n + skip_u, m + skip_v);
                let [x, y, z] = if udeg > vdeg { cache[pu * row + pv] } else { cache[pv * row + pu] };
                osc_coeff.push(XYZ::new(x, y, z));
            }
        }
        if along_u && is_v_negative {
            v_trimming(-1., 0., &mut osc_coeff, nv as usize, None);
        }
        if along_v && is_u_negative {
            u_trimming(-1., 0., &mut osc_coeff, nv as usize, None);
        }
        let coefficients: Vec<f64> = osc_coeff.iter().flat_map(|p| [p.x, p.y, p.z]).collect();
        let data = GridPolynomialToPoles::new(
            1,
            1,
            -1,
            -1,
            nu - 1,
            nv - 1,
            &[[nu, nv]],
            &coefficients,
            [0., 1.],
            [0., 1.],
            &true_u,
            &true_v,
        )?;
        Ok(Some(BSplineSurface::new(
            &data.poles,
            data.nb_v_poles,
            &data.u_knots,
            &data.v_knots,
            &data.u_mults,
            &data.v_mults,
            data.u_degree,
            data.v_degree,
            false,
            false,
        )?))
    }
}
