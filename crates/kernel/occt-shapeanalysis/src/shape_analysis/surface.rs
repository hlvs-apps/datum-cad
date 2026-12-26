// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `ShapeAnalysis_Surface.{hxx,lxx,cxx}`.

use std::ops::Sub;
use std::sync::Arc;

use occt_bnd::geom_bnd_lib;
use occt_bnd::BndBox;
use occt_brepadaptor::{IsoCurve, SurfaceAdaptor};
use occt_extrema2::ext_ps::ExtPS;
use occt_extrema2::gen_ext_ps::ExtFlag;
use occt_geom::{Curve, GeomAdaptorCurve, GeomAdaptorSurface, GeomCurve, GeomSurface, HCurve, HSurface, Shape, Surface, SurfaceOfRevolution, SurfaceType};
use occt_approx2::iso_curve::iso_curve;
use occt_gp::{elslib, Pnt, Pnt2d, precision, Vec3};

use crate::shape_analysis::curve::ShapeAnalysisCurve;
use crate::shape_analysis::adjust_by_period;
use crate::{Error, Result};

#[inline]
fn restrict_bound(first: &mut f64, last: &mut f64) {
    let is_f_inf = precision::is_negative_infinite(*first);
    let is_l_inf = precision::is_positive_infinite(*last);
    if is_f_inf || is_l_inf {
        if is_f_inf && is_l_inf {
            *first = -1000.0;
            *last = 1000.0;
        } else if is_f_inf {
            *first = *last - 2000.0;
        } else {
            *last = *first + 2000.0;
        }
    }
}

#[inline]
fn restrict_bounds(uf: &mut f64, ul: &mut f64, vf: &mut f64, vl: &mut f64) {
    restrict_bound(uf, ul);
    restrict_bound(vf, vl);
}

fn compute_iso(surf: &HSurface, utype: bool, par: f64) -> Option<HCurve> {
    iso_curve(surf, utype, par).ok().map(Arc::new)
}

/// Where the meridian of a turned surface meets the axis between `vf` and `vl`: the parameters, and how far it stays away.
fn poles_inside(s: &SurfaceOfRevolution, vf: f64, vl: f64) -> Vec<(f64, f64)> {
    const STEPS: usize = 8;
    const HALVES: usize = 60;
    let Ok(meridian) = GeomAdaptorCurve::new(s.basis_curve()) else { return Vec::new() };
    let (origin, axis) = (*s.location(), Vec3::from_dir(s.direction()));
    let across = |p: Vec3| p - axis * p.dot(&axis);
    let place = |v: f64| meridian.d1(v).map(|d| (across(Vec3::from_points(&origin, &d.p)), across(d.d1))).ok();

    let mut knots = if precision::is_infinite(vf) || precision::is_infinite(vl) {
        // Of the curves without an end only a line is asked for.
        let (Curve::Line(_), Some((p, d))) = (s.basis_curve().as_ref(), place(0.)) else { return Vec::new() };
        if d.magnitude() < precision::angular() {
            return Vec::new();
        }
        let v = -p.dot(&d) / d.dot(&d);
        vec![(v - 1.).max(vf), (v + 1.).min(vl)]
    } else {
        let inner = meridian.spans(Shape::CN).unwrap_or_default();
        std::iter::once(vf).chain(inner.into_iter().filter(|v| (vf..vl).contains(v))).chain([vl]).collect()
    };
    knots.dedup();
    let mut all = Vec::new();
    for k in knots.windows(2) {
        let steps = if knots.len() == 2 { 4 * STEPS } else { STEPS };
        all.extend((0..steps).map(|i| k[0] + (k[1] - k[0]) * i as f64 / steps as f64));
    }
    all.extend(knots.last());
    let Some(places) = all.iter().map(|&v| Some((v, place(v)?))).collect::<Option<Vec<_>>>() else { return Vec::new() };

    // The meridian lies in a plane with the axis: how far it is from the axis has a sign.
    let far = |p: &(f64, (Vec3, Vec3))| p.1 .0.magnitude();
    let Some(side) = places.iter().max_by(|a, b| far(a).total_cmp(&far(b))).map(|p| p.1 .0) else { return Vec::new() };
    if side.magnitude() < precision::confusion() {
        return Vec::new();
    }
    let side = side * (1. / side.magnitude());
    let mut poles: Vec<(f64, f64)> = Vec::new();
    for w in places.windows(2) {
        // It touches the axis where the distance is least, or crosses it where the sign changes.
        for touches in [true, false] {
            let of = |p: &(Vec3, Vec3)| if touches { p.1.dot(&side) } else { p.0.dot(&side) };
            let (mut a, mut b) = (w[0].0, w[1].0);
            let first = of(&w[0].1);
            if first * of(&w[1].1) > 0. {
                continue;
            }
            for _ in 0..HALVES {
                let mid = 0.5 * (a + b);
                let Some(at) = place(mid) else { break };
                *(if of(&at) * first > 0. { &mut a } else { &mut b }) = mid;
            }
            let v = 0.5 * (a + b);
            let Some((p, _)) = place(v) else { continue };
            let small = 1e-6 * (vl - vf).min(1.);
            let is_new = poles.iter().all(|q| (q.0 - v).abs() > small);
            if p.magnitude() <= precision::confusion() && is_new && v - vf > small && vl - v > small {
                poles.push((v, p.magnitude()));
            }
        }
    }
    poles
}

/// What the search for the parameters of a point found.
enum Found {
    Uv(f64, f64),
    OnConicExtrusion(Pnt2d),
}

/// `ShapeAnalysis_Surface`: surface analysis, singularity detection, closedness checks,
/// and 3D-to-UV projection (`ValueOfUV`, `NextValueOfUV`, `UVFromIso`).
pub struct ShapeAnalysisSurface {
    surf: HSurface,
    ad_sur: GeomAdaptorSurface,
    ext_ps: Option<ExtPS>,
    ext_ok: bool,
    nb_deg: i32,
    has_inner_poles: bool,
    preci: Vec<f64>,
    p3d: Vec<Pnt>,
    first_p2d: Vec<Pnt2d>,
    last_p2d: Vec<Pnt2d>,
    first_par: Vec<f64>,
    last_par: Vec<f64>,
    u_iso_deg: Vec<bool>,
    isos: bool,
    iso_boxes: bool,
    iso_uf: Option<HCurve>,
    iso_ul: Option<HCurve>,
    iso_vf: Option<HCurve>,
    iso_vl: Option<HCurve>,
    bnd_uf: BndBox,
    bnd_ul: BndBox,
    bnd_vf: BndBox,
    bnd_vl: BndBox,
    gap: f64,
    u_delt: f64,
    v_delt: f64,
    u_close_val: f64,
    v_close_val: f64,
    uf: f64,
    ul: f64,
    vf: f64,
    vl: f64,
}

impl ShapeAnalysisSurface {
    pub fn new(surf: HSurface) -> Result<Self> {
        let (uf, ul, vf, vl) = surf.bounds();
        let ad_sur = GeomAdaptorSurface::new(&surf)?;
        Ok(Self {
            surf,
            ad_sur,
            ext_ps: None,
            ext_ok: false,
            nb_deg: -1,
            has_inner_poles: false,
            preci: vec![0.0; 4],
            p3d: vec![Pnt::new(0.0, 0.0, 0.0); 4],
            first_p2d: vec![Pnt2d::new(0.0, 0.0); 4],
            last_p2d: vec![Pnt2d::new(0.0, 0.0); 4],
            first_par: vec![0.0; 4],
            last_par: vec![0.0; 4],
            u_iso_deg: vec![false; 4],
            isos: false,
            iso_boxes: false,
            iso_uf: None,
            iso_ul: None,
            iso_vf: None,
            iso_vl: None,
            bnd_uf: BndBox::new(),
            bnd_ul: BndBox::new(),
            bnd_vf: BndBox::new(),
            bnd_vl: BndBox::new(),
            gap: 0.0,
            u_delt: 0.01,
            v_delt: 0.01,
            u_close_val: -1.0,
            v_close_val: -1.0,
            uf,
            ul,
            vf,
            vl,
        })
    }

    pub fn init(&mut self, surf: HSurface) -> Result<()> {
        if Arc::ptr_eq(&self.surf, &surf) {
            return Ok(());
        }
        let ad_sur = GeomAdaptorSurface::new(&surf)?;
        let (uf, ul, vf, vl) = surf.bounds();
        self.ext_ok = false;
        self.ext_ps = None;
        self.surf = surf.clone();
        self.nb_deg = -1;
        self.u_close_val = -1.0;
        self.v_close_val = -1.0;
        self.gap = 0.0;
        self.uf = uf;
        self.ul = ul;
        self.vf = vf;
        self.vl = vl;
        self.ad_sur = ad_sur;
        self.isos = false;
        self.iso_boxes = false;
        self.iso_uf = None;
        self.iso_ul = None;
        self.iso_vf = None;
        self.iso_vl = None;
        Ok(())
    }

    pub fn surface(&self) -> &HSurface {
        &self.surf
    }

    pub fn adaptor3d(&self) -> &GeomAdaptorSurface {
        &self.ad_sur
    }

    pub fn gap(&self) -> f64 {
        self.gap
    }

    pub fn bounds(&self) -> (f64, f64, f64, f64) {
        (self.uf, self.ul, self.vf, self.vl)
    }

    pub fn set_domain(&mut self, u1: f64, u2: f64, v1: f64, v2: f64) {
        self.uf = u1;
        self.ul = u2;
        self.vf = v1;
        self.vl = v2;
    }

    pub fn u_close_val(&self) -> f64 {
        self.u_close_val
    }

    pub fn v_close_val(&self) -> f64 {
        self.v_close_val
    }

    pub fn value(&self, u: f64, v: f64) -> Result<Pnt> {
        Ok(self.ad_sur.d0(u, v)?)
    }

    pub fn value_pnt2d(&self, p2d: Pnt2d) -> Result<Pnt> {
        self.value(p2d.x(), p2d.y())
    }

    pub fn compute_singularities(&mut self) -> Result<()> {
        if self.nb_deg >= 0 {
            return Ok(());
        }
        let (su1, su2, sv1, sv2) = self.bounds();
        self.nb_deg = 0;

        match self.surf.as_ref() {
            Surface::Cone(cone) => {
                let v_apex = -cone.ref_radius() / cone.semi_angle().sin();
                self.preci[0] = 0.0;
                self.p3d[0] = cone.apex();
                self.first_p2d[0] = Pnt2d::new(su1, v_apex);
                self.last_p2d[0] = Pnt2d::new(su2, v_apex);
                self.first_par[0] = su1;
                self.last_par[0] = su2;
                self.u_iso_deg[0] = false;
                self.nb_deg = 1;
            }
            Surface::Torus(tor) => {
                let minor_r = tor.minor_radius();
                let major_r = tor.major_radius();
                let ang = (major_r / minor_r).min(1.0).acos();
                let prec = (major_r - minor_r).max(0.0);
                self.preci[0] = prec;
                self.preci[1] = prec;
                let pi = std::f64::consts::PI;
                self.p3d[0] = self.surf.value(0.0, pi - ang)?;
                self.first_p2d[0] = Pnt2d::new(su1, pi - ang);
                self.last_p2d[0] = Pnt2d::new(su2, pi - ang);
                self.p3d[1] = self.surf.value(0.0, pi + ang)?;
                self.first_p2d[1] = Pnt2d::new(su2, pi + ang);
                self.last_p2d[1] = Pnt2d::new(su1, pi + ang);
                self.first_par[0] = su1;
                self.first_par[1] = su1;
                self.last_par[0] = su2;
                self.last_par[1] = su2;
                self.u_iso_deg[0] = false;
                self.u_iso_deg[1] = false;
                self.nb_deg = if major_r > minor_r { 1 } else { 2 };
            }
            Surface::Sphere(_) => {
                self.preci[0] = 0.0;
                self.preci[1] = 0.0;
                self.p3d[0] = self.surf.value(su1, sv2)?;
                self.p3d[1] = self.surf.value(su1, sv1)?;
                self.first_p2d[0] = Pnt2d::new(su2, sv2);
                self.last_p2d[0] = Pnt2d::new(su1, sv2);
                self.first_p2d[1] = Pnt2d::new(su1, sv1);
                self.last_p2d[1] = Pnt2d::new(su2, sv1);
                self.first_par[0] = su1;
                self.first_par[1] = su1;
                self.last_par[0] = su2;
                self.last_par[1] = su2;
                self.u_iso_deg[0] = false;
                self.u_iso_deg[1] = false;
                self.nb_deg = 2;
            }
            Surface::Bezier(_)
            | Surface::BSpline(_)
            | Surface::RectangularTrimmed(_)
            | Surface::Revolution(_)
            | Surface::Offset(_) => {
                let um = 0.5 * (su1 + su2);
                let vm = 0.5 * (sv1 + sv2);
                self.p3d[0] = self.value(su1, vm)?;
                self.first_p2d[0] = Pnt2d::new(su1, sv2);
                self.last_p2d[0] = Pnt2d::new(su1, sv1);

                self.p3d[1] = self.value(su2, vm)?;
                self.first_p2d[1] = Pnt2d::new(su2, sv1);
                self.last_p2d[1] = Pnt2d::new(su2, sv2);

                self.p3d[2] = self.value(um, sv1)?;
                self.first_p2d[2] = Pnt2d::new(su1, sv1);
                self.last_p2d[2] = Pnt2d::new(su2, sv1);

                self.p3d[3] = self.value(um, sv2)?;
                self.first_p2d[3] = Pnt2d::new(su2, sv2);
                self.last_p2d[3] = Pnt2d::new(su1, sv2);

                self.first_par = vec![sv1, sv1, su1, su1];
                self.last_par = vec![sv2, sv2, su2, su2];
                self.u_iso_deg = vec![true, true, false, false];

                let c1 = self.value(su1, sv1)?;
                let c2 = self.value(su1, sv2)?;
                let c3 = self.value(su2, sv1)?;
                let c4 = self.value(su2, sv2)?;

                self.preci[0] = c1.distance(&c2).max(self.p3d[0].distance(&c1).max(self.p3d[0].distance(&c2)));
                self.preci[1] = c3.distance(&c4).max(self.p3d[1].distance(&c3).max(self.p3d[1].distance(&c4)));
                self.preci[2] = c1.distance(&c3).max(self.p3d[2].distance(&c1).max(self.p3d[2].distance(&c3)));
                self.preci[3] = c2.distance(&c4).max(self.p3d[3].distance(&c2).max(self.p3d[3].distance(&c4)));

                self.nb_deg = 4;
            }
            _ => {}
        }
        let poles = match self.surf.as_ref() {
            Surface::Revolution(s) if self.has_inner_poles => poles_inside(s, sv1, sv2),
            _ => Vec::new(),
        };
        for (v, gap) in poles {
            let at = self.nb_deg as usize;
            self.preci.truncate(at);
            self.p3d.truncate(at);
            self.first_p2d.truncate(at);
            self.last_p2d.truncate(at);
            self.preci.push(gap);
            self.p3d.push(self.value(su1, v)?);
            self.first_p2d.push(Pnt2d::new(su1, v));
            self.last_p2d.push(Pnt2d::new(su2, v));
            self.first_par.push(su1);
            self.last_par.push(su2);
            self.u_iso_deg.push(false);
            self.nb_deg += 1;
        }
        self.sort_singularities();
        Ok(())
    }

    fn sort_singularities(&mut self) {
        let nb = self.nb_deg as usize;
        for i in 0..nb.saturating_sub(1) {
            let mut min_preci = self.preci[i];
            let mut min_index = i;
            for j in i + 1..nb {
                if min_preci > self.preci[j] {
                    min_preci = self.preci[j];
                    min_index = j;
                }
            }
            if min_index != i {
                self.preci.swap(min_index, i);
                self.p3d.swap(min_index, i);
                self.first_p2d.swap(min_index, i);
                self.last_p2d.swap(min_index, i);
                self.first_par.swap(min_index, i);
                self.last_par.swap(min_index, i);
                self.u_iso_deg.swap(min_index, i);
            }
        }
    }

    pub fn has_singularities(&mut self, preci: f64) -> Result<bool> {
        Ok(self.nb_singularities(preci)? > 0)
    }

    pub fn nb_singularities(&mut self, preci: f64) -> Result<i32> {
        if self.nb_deg < 0 {
            self.compute_singularities()?;
        }
        let mut nb = 0;
        for i in 0..self.nb_deg as usize {
            if self.preci[i] <= preci {
                nb += 1;
            }
        }
        Ok(nb)
    }

    /// 1-based lookup. Returns `(preci, p3d, first_p2d, last_p2d, first_par, last_par, u_iso_deg)`.
    #[allow(clippy::type_complexity)]
    pub fn singularity(&mut self, num: i32) -> Result<Option<(f64, Pnt, Pnt2d, Pnt2d, f64, f64, bool)>> {
        if self.nb_deg < 0 {
            self.compute_singularities()?;
        }
        if num < 1 || num > self.nb_deg {
            return Ok(None);
        }
        let i = (num - 1) as usize;
        Ok(Some((
            self.preci[i],
            self.p3d[i],
            self.first_p2d[i],
            self.last_p2d[i],
            self.first_par[i],
            self.last_par[i],
            self.u_iso_deg[i],
        )))
    }

    pub fn is_degenerated_pnt(&mut self, p3d: Pnt, preci: f64) -> Result<bool> {
        if self.nb_deg < 0 {
            self.compute_singularities()?;
        }
        let nb = self.nb_deg as usize;
        for i in 0..nb {
            if self.preci[i] > preci {
                break;
            }
            self.gap = self.p3d[i].distance(&p3d);
            if self.gap <= preci {
                return Ok(true);
            }
        }
        Ok(false)
    }

    #[allow(clippy::type_complexity)]
    pub fn degenerated_values(&mut self, p3d: Pnt, preci: f64) -> Result<Option<(Pnt2d, Pnt2d, f64, f64)>> {
        if self.nb_deg < 0 {
            self.compute_singularities()?;
        }
        let mut ind_min = -1i32;
        let mut gap_min = precision::REAL_LAST;
        let nb = self.nb_deg as usize;
        for i in 0..nb {
            if self.preci[i] > preci {
                break;
            }
            self.gap = self.p3d[i].distance(&p3d);
            if self.gap <= preci && gap_min > self.gap {
                gap_min = self.gap;
                ind_min = i as i32;
            }
        }
        if ind_min >= 0 {
            let idx = ind_min as usize;
            self.gap = gap_min;
            Ok(Some((self.first_p2d[idx], self.last_p2d[idx], self.first_par[idx], self.last_par[idx])))
        } else {
            Ok(None)
        }
    }

    pub fn project_degenerated(&mut self, p3d: Pnt, preci: f64, neighbour: Pnt2d, result: &mut Pnt2d) -> Result<bool> {
        if self.nb_deg < 0 {
            self.compute_singularities()?;
        }
        let mut ind_min = -1i32;
        let mut gap_min = precision::REAL_LAST;
        let prec2 = preci * preci;
        let nb = self.nb_deg as usize;
        for i in 0..nb {
            if self.preci[i] > preci {
                break;
            }
            let mut gap2 = self.p3d[i].square_distance(&p3d);
            if gap2 > prec2 {
                let vr = self.value(result.x(), result.y())?;
                gap2 = gap2.min(self.p3d[i].square_distance(&vr));
            }
            if gap2 <= prec2 && gap_min > gap2 {
                gap_min = gap2;
                ind_min = i as i32;
            }
        }
        if ind_min < 0 {
            return Ok(false);
        }
        self.gap = gap_min.sqrt();
        if !self.u_iso_deg[ind_min as usize] {
            result.set_x(neighbour.x());
        } else {
            result.set_y(neighbour.y());
        }
        Ok(true)
    }

    pub fn project_degenerated_seq(
        &mut self,
        points: &[Pnt],
        pnt2d: &mut [Pnt2d],
        preci: f64,
        direct: bool,
    ) -> Result<bool> {
        if self.nb_deg < 0 {
            self.compute_singularities()?;
        }
        let nbr_pnt = points.len() as i32;
        if nbr_pnt == 0 {
            return Ok(false);
        }
        let step = if direct { 1i32 } else { -1i32 };
        let mut ind_min = -1i32;
        let mut gap_min = precision::REAL_LAST;
        let prec2 = preci * preci;
        let j0 = if direct { 1i32 } else { nbr_pnt };
        for i in 0..self.nb_deg as usize {
            if self.preci[i] > preci {
                break;
            }
            let mut gap2 = self.p3d[i].square_distance(&points[(j0 - 1) as usize]);
            if gap2 > prec2 {
                let p = pnt2d[(j0 - 1) as usize];
                gap2 = gap2.min(self.p3d[i].square_distance(&self.value(p.x(), p.y())?));
            }
            if gap2 <= prec2 && gap_min > gap2 {
                gap_min = gap2;
                ind_min = i as i32;
            }
        }
        if ind_min < 0 {
            return Ok(false);
        }
        let idx = ind_min as usize;
        self.gap = gap_min.sqrt();
        let mut pk = Pnt2d::new(0.0, 0.0);
        let mut k = j0 + step;
        while k <= nbr_pnt && k >= 1 {
            occt_parallel::tick();
            pk = pnt2d[(k - 1) as usize];
            let p1 = points[(k - 1) as usize];
            if self.p3d[idx].square_distance(&p1) > prec2
                && self.p3d[idx].square_distance(&self.value(pk.x(), pk.y())?) > prec2
            {
                break;
            }
            k += step;
        }
        if k < 1 || k > nbr_pnt {
            let x1 = if self.u_iso_deg[idx] { pnt2d[0].y() } else { pnt2d[0].x() };
            let x2 = if self.u_iso_deg[idx] {
                pnt2d[(nbr_pnt - 1) as usize].y()
            } else {
                pnt2d[(nbr_pnt - 1) as usize].x()
            };
            for j in 1..=nbr_pnt {
                let x = (x1 * (nbr_pnt - j) as f64 + x2 * (j - 1) as f64) / (nbr_pnt - 1) as f64;
                if !self.u_iso_deg[idx] {
                    pnt2d[(j - 1) as usize].set_x(x);
                } else {
                    pnt2d[(j - 1) as usize].set_y(x);
                }
            }
            return Ok(true);
        }
        let mut j = k - step;
        while j <= nbr_pnt && j >= 1 {
            occt_parallel::tick();
            if !self.u_iso_deg[idx] {
                pnt2d[(j - 1) as usize].set_x(pk.x());
            } else {
                pnt2d[(j - 1) as usize].set_y(pk.y());
            }
            j -= step;
        }
        Ok(true)
    }

    pub fn is_degenerated_segment(&self, p2d1: Pnt2d, p2d2: Pnt2d, tol: f64, ratio: f64) -> Result<bool> {
        let p1 = self.value(p2d1.x(), p2d1.y())?;
        let p2 = self.value(p2d2.x(), p2d2.y())?;
        let pm = self.value(0.5 * (p2d1.x() + p2d2.x()), 0.5 * (p2d1.y() + p2d2.y()))?;
        let mut max3d = p1.distance(&p2).max(pm.distance(&p1).max(pm.distance(&p2)));
        if max3d > tol {
            return Ok(false);
        }
        let ru = self.ad_sur.u_resolution(1.0);
        let rv = self.ad_sur.v_resolution(1.0);
        if ru < precision::p_confusion() || rv < precision::p_confusion() {
            return Ok(false);
        }
        let du = (p2d1.x() - p2d2.x()).abs() / ru;
        let dv = (p2d1.y() - p2d2.y()).abs() / rv;
        max3d *= ratio;
        Ok(du * du + dv * dv > max3d * max3d)
    }

    pub fn compute_bound_isos(&mut self) {
        if self.isos {
            return;
        }
        self.isos = true;
        self.iso_uf = compute_iso(&self.surf, true, self.uf);
        self.iso_ul = compute_iso(&self.surf, true, self.ul);
        self.iso_vf = compute_iso(&self.surf, false, self.vf);
        self.iso_vl = compute_iso(&self.surf, false, self.vl);
    }

    pub fn u_iso(&mut self, u: f64) -> Option<HCurve> {
        if u == self.uf {
            self.compute_bound_isos();
            return self.iso_uf.clone();
        }
        if u == self.ul {
            self.compute_bound_isos();
            return self.iso_ul.clone();
        }
        compute_iso(&self.surf, true, u)
    }

    pub fn v_iso(&mut self, v: f64) -> Option<HCurve> {
        if v == self.vf {
            self.compute_bound_isos();
            return self.iso_vf.clone();
        }
        if v == self.vl {
            self.compute_bound_isos();
            return self.iso_vl.clone();
        }
        compute_iso(&self.surf, false, v)
    }

    pub fn is_u_closed(&mut self, preci: f64) -> Result<bool> {
        let prec = preci.max(precision::confusion());
        let mut mid_val = -1.0;
        if self.u_close_val < 0.0 {
            let (mut uf, mut ul, mut vf, mut vl) = self.bounds();
            restrict_bounds(&mut uf, &mut ul, &mut vf, &mut vl);
            self.u_delt = (ul - uf).abs() / 20.0;
            if self.surf.is_u_closed() {
                self.u_close_val = 0.0;
                self.u_delt = 0.0;
                self.gap = 0.0;
                return Ok(true);
            }
            let surf_type = if matches!(self.surf.as_ref(), Surface::RectangularTrimmed(_)) {
                SurfaceType::OtherSurface
            } else {
                self.ad_sur.get_type()
            };
            match surf_type {
                SurfaceType::Plane => self.u_close_val = precision::REAL_LAST,
                SurfaceType::SurfaceOfExtrusion => {
                    if let Surface::LinearExtrusion(extr) = self.surf.as_ref() {
                        let f = extr.basis_curve().first_parameter();
                        let l = extr.basis_curve().last_parameter();
                        if !precision::is_infinite(f) && !precision::is_infinite(l) {
                            let c = extr.basis_curve();
                            let (p1, p2, pm) = (c.value(f)?, c.value(l)?, c.value((f + l) / 2.0)?);
                            self.u_close_val = p1.square_distance(&p2);
                            mid_val = p1.square_distance(&pm);
                        } else {
                            self.u_close_val = precision::REAL_LAST;
                        }
                    }
                }
                SurfaceType::BSplineSurface => {
                    if let Surface::BSpline(bs) = self.surf.as_ref() {
                        let nbup = bs.nb_u_poles();
                        let mut distmin;
                        if bs.is_u_periodic() {
                            self.u_close_val = 0.0;
                            self.u_delt = 0.0;
                        } else if nbup < 3 {
                            self.u_close_val = precision::REAL_LAST;
                        } else if bs.is_u_rational()
                            || bs.u_multiplicity(1)? != bs.u_degree() + 1
                            || bs.u_multiplicity(bs.nb_u_knots())? != bs.u_degree() + 1
                        {
                            let nbvk = bs.nb_v_knots();
                            let v = bs.v_knot(1)?;
                            let p1 = self.value(uf, v)?;
                            let p2 = self.value(ul, v)?;
                            self.u_close_val = p1.square_distance(&p2);
                            let pm = self.value((uf + ul) / 2.0, v)?;
                            mid_val = p1.square_distance(&pm);
                            distmin = self.u_close_val;
                            for i in 2..=nbvk {
                                let v = 0.5 * (bs.v_knot(i - 1)? + bs.v_knot(i)?);
                                let p1 = bs.value(uf, v)?;
                                let p2 = bs.value(ul, v)?;
                                let d = p1.square_distance(&p2);
                                if d > self.u_close_val {
                                    self.u_close_val = d;
                                    let pm = bs.value((uf + ul) / 2.0, v)?;
                                    mid_val = p1.square_distance(&pm);
                                } else {
                                    distmin = distmin.min(d);
                                }
                            }
                            let ures = self.ad_sur.u_resolution(distmin.sqrt());
                            self.u_delt = self.u_delt.min(0.5 * ures);
                        } else {
                            let nbvp = bs.nb_v_poles();
                            let p11 = bs.pole(1, 1)?;
                            let pn1 = bs.pole(nbup, 1)?;
                            let pm1 = bs.pole(nbup / 2 + 1, 1)?;
                            self.u_close_val = p11.square_distance(&pn1);
                            mid_val = p11.square_distance(&pm1);
                            distmin = self.u_close_val;
                            for i in 2..=nbvp {
                                let p1 = bs.pole(1, i)?;
                                let pn = bs.pole(nbup, i)?;
                                let d = p1.square_distance(&pn);
                                if d > self.u_close_val {
                                    self.u_close_val = d;
                                    let pm = bs.pole(nbup / 2 + 1, i)?;
                                    mid_val = p1.square_distance(&pm);
                                } else {
                                    distmin = distmin.min(d);
                                }
                            }
                            let ures = self.ad_sur.u_resolution(distmin.sqrt());
                            self.u_delt = self.u_delt.min(0.5 * ures);
                        }
                    }
                }
                SurfaceType::BezierSurface => {
                    if let Surface::Bezier(bz) = self.surf.as_ref() {
                        let nbup = bz.nb_u_poles();
                        if nbup < 3 {
                            self.u_close_val = precision::REAL_LAST;
                        } else {
                            let nbvp = bz.nb_v_poles();
                            let p11 = bz.pole(1, 1)?;
                            let pn1 = bz.pole(nbup, 1)?;
                            let pm1 = bz.pole(nbup / 2 + 1, 1)?;
                            self.u_close_val = p11.square_distance(&pn1);
                            mid_val = p11.square_distance(&pm1);
                            let mut distmin = self.u_close_val;
                            for i in 1..=nbvp {
                                let p1 = bz.pole(1, i)?;
                                let pn = bz.pole(nbup, i)?;
                                let d = p1.square_distance(&pn);
                                if d > self.u_close_val {
                                    self.u_close_val = d;
                                    let pm = bz.pole(nbup / 2 + 1, i)?;
                                    mid_val = p1.square_distance(&pm);
                                } else {
                                    distmin = distmin.min(d);
                                }
                            }
                            let ures = self.ad_sur.u_resolution(distmin.sqrt());
                            self.u_delt = self.u_delt.min(0.5 * ures);
                        }
                    }
                }
                _ => {
                    let nbpoints = 101;
                    let p1 = self.value(uf, vf)?;
                    let p2 = self.value(ul, vf)?;
                    let pm = self.value((uf + ul) / 2.0, vf)?;
                    self.u_close_val = p1.square_distance(&p2);
                    mid_val = p1.square_distance(&pm);
                    let mut distmin = self.u_close_val;
                    for i in 1..nbpoints {
                        let vparam = vf + (vl - vf) * i as f64 / (nbpoints - 1) as f64;
                        let p1 = self.value(uf, vparam)?;
                        let p2 = self.value(ul, vparam)?;
                        let d = p1.square_distance(&p2);
                        if d > self.u_close_val {
                            self.u_close_val = d;
                            let pm = self.value((uf + ul) / 2.0, vparam)?;
                            mid_val = p1.square_distance(&pm);
                        } else {
                            distmin = distmin.min(d);
                        }
                    }
                    let ures = self.ad_sur.u_resolution(distmin.sqrt());
                    self.u_delt = self.u_delt.min(0.5 * ures);
                }
            }
            self.gap = self.u_close_val.sqrt();
            self.u_close_val = self.gap;
        }
        if mid_val > 0.0 && self.u_close_val > mid_val.sqrt() {
            self.u_close_val = precision::REAL_LAST;
            return Ok(false);
        }
        Ok(self.u_close_val <= prec)
    }

    pub fn is_v_closed(&mut self, preci: f64) -> Result<bool> {
        let prec = preci.max(precision::confusion());
        let mut mid_val = -1.0;
        if self.v_close_val < 0.0 {
            let (mut uf, mut ul, mut vf, mut vl) = self.bounds();
            restrict_bounds(&mut uf, &mut ul, &mut vf, &mut vl);
            self.v_delt = (vl - vf).abs() / 20.0;
            if self.surf.is_v_closed() {
                self.v_close_val = 0.0;
                self.v_delt = 0.0;
                self.gap = 0.0;
                return Ok(true);
            }
            let surf_type = if matches!(self.surf.as_ref(), Surface::RectangularTrimmed(_)) {
                SurfaceType::OtherSurface
            } else {
                self.ad_sur.get_type()
            };
            match surf_type {
                SurfaceType::Plane
                | SurfaceType::Cone
                | SurfaceType::Cylinder
                | SurfaceType::Sphere
                | SurfaceType::SurfaceOfExtrusion => {
                    self.v_close_val = precision::REAL_LAST;
                }
                SurfaceType::SurfaceOfRevolution => {
                    if let Surface::Revolution(rev) = self.surf.as_ref() {
                        let f = rev.basis_curve().first_parameter();
                        let l = rev.basis_curve().last_parameter();
                        let p1 = rev.basis_curve().value(f)?;
                        let p2 = rev.basis_curve().value(l)?;
                        self.v_close_val = p1.square_distance(&p2);
                    }
                }
                SurfaceType::BSplineSurface => {
                    if let Surface::BSpline(bs) = self.surf.as_ref() {
                        let nbvp = bs.nb_v_poles();
                        let mut distmin;
                        if bs.is_v_periodic() {
                            self.v_close_val = 0.0;
                            self.v_delt = 0.0;
                        } else if nbvp < 3 {
                            self.v_close_val = precision::REAL_LAST;
                        } else if bs.is_v_rational()
                            || bs.v_multiplicity(1)? != bs.v_degree() + 1
                            || bs.v_multiplicity(bs.nb_v_knots())? != bs.v_degree() + 1
                        {
                            let nbuk = bs.nb_u_knots();
                            let u = bs.u_knot(1)?;
                            let p1 = self.value(u, vf)?;
                            let p2 = self.value(u, vl)?;
                            self.v_close_val = p1.square_distance(&p2);
                            let pm = self.value(u, (vf + vl) / 2.0)?;
                            mid_val = p1.square_distance(&pm);
                            distmin = self.v_close_val;
                            for i in 2..=nbuk {
                                let u = 0.5 * (bs.u_knot(i - 1)? + bs.u_knot(i)?);
                                let p1 = self.value(u, vf)?;
                                let p2 = self.value(u, vl)?;
                                let d = p1.square_distance(&p2);
                                if d > self.v_close_val {
                                    self.v_close_val = d;
                                    let pm = self.value(u, (vf + vl) / 2.0)?;
                                    mid_val = p1.square_distance(&pm);
                                } else {
                                    distmin = distmin.min(d);
                                }
                            }
                            let vres = self.ad_sur.v_resolution(distmin.sqrt());
                            self.v_delt = self.v_delt.min(0.5 * vres);
                        } else {
                            let nbup = bs.nb_u_poles();
                            let p11 = bs.pole(1, 1)?;
                            let p1n = bs.pole(1, nbvp)?;
                            let p1m = bs.pole(1, nbvp / 2 + 1)?;
                            self.v_close_val = p11.square_distance(&p1n);
                            mid_val = p11.square_distance(&p1m);
                            distmin = self.v_close_val;
                            for i in 2..=nbup {
                                let p1 = bs.pole(i, 1)?;
                                let pn = bs.pole(i, nbvp)?;
                                let d = p1.square_distance(&pn);
                                if d > self.v_close_val {
                                    self.v_close_val = d;
                                    let pm = bs.pole(i, nbvp / 2 + 1)?;
                                    mid_val = p1.square_distance(&pm);
                                } else {
                                    distmin = distmin.min(d);
                                }
                            }
                            let vres = self.ad_sur.v_resolution(distmin.sqrt());
                            self.v_delt = self.v_delt.min(0.5 * vres);
                        }
                    }
                }
                SurfaceType::BezierSurface => {
                    if let Surface::Bezier(bz) = self.surf.as_ref() {
                        let nbvp = bz.nb_v_poles();
                        if nbvp < 3 {
                            self.v_close_val = precision::REAL_LAST;
                        } else {
                            let nbup = bz.nb_u_poles();
                            let p11 = bz.pole(1, 1)?;
                            let p1n = bz.pole(1, nbvp)?;
                            let p1m = bz.pole(1, nbvp / 2 + 1)?;
                            self.v_close_val = p11.square_distance(&p1n);
                            mid_val = p11.square_distance(&p1m);
                            let mut distmin = self.v_close_val;
                            for i in 2..=nbup {
                                let p1 = bz.pole(i, 1)?;
                                let pn = bz.pole(i, nbvp)?;
                                let d = p1.square_distance(&pn);
                                if d > self.v_close_val {
                                    self.v_close_val = d;
                                    let pm = bz.pole(i, nbvp / 2 + 1)?;
                                    mid_val = p1.square_distance(&pm);
                                } else {
                                    distmin = distmin.min(d);
                                }
                            }
                            let vres = self.ad_sur.v_resolution(distmin.sqrt());
                            self.v_delt = self.v_delt.min(0.5 * vres);
                        }
                    }
                }
                _ => {
                    let nbpoints = 101;
                    let p1 = self.value(uf, vf)?;
                    let p2 = self.value(uf, vl)?;
                    let pm = self.value(uf, (vf + vl) / 2.0)?;
                    self.v_close_val = p1.square_distance(&p2);
                    mid_val = p1.square_distance(&pm);
                    let mut distmin = self.v_close_val;
                    for i in 1..nbpoints {
                        let uparam = uf + (ul - uf) * i as f64 / (nbpoints - 1) as f64;
                        let p1 = self.value(uparam, vf)?;
                        let p2 = self.value(uparam, vl)?;
                        let d = p1.square_distance(&p2);
                        if d > self.v_close_val {
                            self.v_close_val = d;
                            let pm = self.value(uparam, (vf + vl) / 2.0)?;
                            mid_val = p1.square_distance(&pm);
                        } else {
                            distmin = distmin.min(d);
                        }
                    }
                    let vres = self.ad_sur.v_resolution(distmin.sqrt());
                    self.v_delt = self.v_delt.min(0.5 * vres);
                }
            }
            self.gap = self.v_close_val.sqrt();
            self.v_close_val = self.gap;
        }
        if mid_val > 0.0 && self.v_close_val > mid_val.sqrt() {
            self.v_close_val = precision::REAL_LAST;
            return Ok(false);
        }
        Ok(self.v_close_val <= prec)
    }

    pub fn surface_newton(&self, p2d_prev: Pnt2d, p3d: Pnt, preci: f64) -> Result<Option<(i32, Pnt2d)>> {
        let (uf, ul, vf, vl) = self.bounds();
        let du0 = self.ad_sur.u_resolution(preci);
        let dv0 = self.ad_sur.v_resolution(preci);
        let u_min = uf - du0;
        let u_max = ul + du0;
        let v_min = vf - dv0;
        let v_max = vl + dv0;

        let tol = precision::confusion();
        let tol2 = tol * tol;
        let mut u = p2d_prev.x();
        let mut v = p2d_prev.y();
        let rs_first = Vec3::from_xyz(p3d.xyz().sub(self.value(u, v)?.xyz()));

        for _ in 0..25 {
            let d2 = self.ad_sur.d2(u, v)?;
            let ru = d2.d1u;
            let rv = d2.d1v;
            let ruu = d2.d2u;
            let rvv = d2.d2v;
            let ruv = d2.d2uv;

            let ru2 = ru.dot(&ru);
            let rv2 = rv.dot(&rv);
            let n = ru.crossed(&rv);
            let nrm2 = n.square_magnitude();
            if nrm2 < 1e-10 || precision::is_positive_infinite(nrm2) {
                break;
            }

            let rs = Vec3::from_xyz(p3d.xyz().sub(self.value(u, v)?.xyz()));
            let r_suu = rs.dot(&ruu);
            let r_svv = rs.dot(&rvv);
            let r_suv = rs.dot(&ruv);
            let d = -nrm2 + rv2 * r_suu + ru2 * r_svv - 2.0 * r_suv * ru.dot(&rv) + r_suv * r_suv - r_suu * r_svv;
            if d.abs() < 1e-10 {
                break;
            }

            let fract = 1.0 / d;
            let du = rs.dot(&n.crossed(&rv).added(&ru.multiplied(r_svv)).subtracted(&rv.multiplied(r_suv))) * fract;
            let dv = rs.dot(&ru.crossed(&n).added(&rv.multiplied(r_suu)).subtracted(&ru.multiplied(r_suv))) * fract;
            u += du;
            v += dv;
            if u < u_min || u > u_max || v < v_min || v > v_max {
                break;
            }

            let a_res = 1e-12_f64.max((u + v) * 10e-16);
            if du.abs() + dv.abs() > a_res {
                continue;
            }

            let rs2 = rs.square_magnitude();
            if rs2 > rs_first.square_magnitude() {
                break;
            }
            let rsn = rs.dot(&n);
            if rs2 - rsn * rsn / nrm2 > tol2 {
                break;
            }
            let code = if nrm2 < 0.01 * ru2 * rv2 { 2 } else { 1 };
            return Ok(Some((code, Pnt2d::new(u, v))));
        }
        Ok(None)
    }

    pub fn next_value_of_uv(&mut self, p2d_prev: Pnt2d, p3d: Pnt, preci: f64, maxpreci: f64) -> Result<Pnt2d> {
        let surf_type = self.ad_sur.get_type();
        if matches!(
            surf_type,
            SurfaceType::BezierSurface
                | SurfaceType::BSplineSurface
                | SurfaceType::SurfaceOfExtrusion
                | SurfaceType::SurfaceOfRevolution
                | SurfaceType::OffsetSurface
        ) {
            if surf_type == SurfaceType::BSplineSurface {
                if let Surface::BSpline(bs) = self.surf.as_ref() {
                    if self.ad_sur.u_continuity()? == occt_geom::Shape::C0 {
                        for idx in bs.first_u_knot_index()..=bs.last_u_knot_index() {
                            if (bs.u_knot(idx)? - p2d_prev.x()).abs() < precision::confusion() {
                                return self.value_of_uv(p3d, preci);
                            }
                        }
                    }
                    if self.ad_sur.v_continuity()? == occt_geom::Shape::C0 {
                        for idx in bs.first_v_knot_index()..=bs.last_v_knot_index() {
                            if (bs.v_knot(idx)? - p2d_prev.y()).abs() < precision::confusion() {
                                return self.value_of_uv(p3d, preci);
                            }
                        }
                    }
                }
            }

            if let Some((res, sol)) = self.surface_newton(p2d_prev, p3d, preci)? {
                let gap = p3d.distance(&self.value(sol.x(), sol.y())?);
                if res == 2 || (maxpreci > 0.0 && gap - maxpreci > precision::confusion()) {
                    let mut u = sol.x();
                    let mut v = sol.y();
                    self.gap = self.uv_from_iso(p3d, preci, &mut u, &mut v)?;
                    if gap >= self.gap {
                        return Ok(Pnt2d::new(u, v));
                    }
                }
                self.gap = gap;
                return Ok(sol);
            }
        }
        self.value_of_uv(p3d, preci)
    }

    /// ValueOfUV: the parameters of the point of the surface that is nearest to a point. Where the search fails, the
    /// middle of the surface.
    pub fn value_of_uv(&mut self, p3d: Pnt, preci: f64) -> Result<Pnt2d> {
        self.gap = -1.0;
        let mut bounds = self.bounds();
        let (s, t) = match self.search_uv(p3d, preci, &mut bounds) {
            Ok(Found::Uv(s, t)) => (s, t),
            // Newton's method on an infinite extrusion ends the search without a gap.
            Ok(Found::OnConicExtrusion(sol)) => return Ok(sol),
            Err(_) => {
                let (uf, ul, vf, vl) = bounds;
                let middle = |f: f64, l: f64| if precision::is_infinite(f) { 0. } else { (f + l) / 2. };
                (middle(uf, ul), middle(vf, vl))
            }
        };
        if self.gap <= 0.0 {
            self.gap = p3d.distance(&self.value(s, t)?);
        }
        Ok(Pnt2d::new(s, t))
    }

    fn search_uv(&mut self, p3d: Pnt, preci: f64, bounds: &mut (f64, f64, f64, f64)) -> Result<Found> {
        const PI2: f64 = 2.0 * std::f64::consts::PI;
        let (uf, ul, vf, vl) = *bounds;
        let into = |s: f64, f: f64, l: f64| s + adjust_by_period(s, 0.5 * (f + l), PI2);
        match self.ad_sur.get_type() {
            SurfaceType::Plane => {
                let (s, t) = elslib::plane_parameters(self.ad_sur.plane()?.position(), &p3d);
                return Ok(Found::Uv(s, t));
            }
            SurfaceType::Cylinder => {
                let cyl = self.ad_sur.cylinder()?;
                let (s, t) = elslib::cylinder_parameters(cyl.position(), cyl.radius(), &p3d);
                return Ok(Found::Uv(into(s, uf, ul), t));
            }
            SurfaceType::Cone => {
                let cone = self.ad_sur.cone()?;
                let (s, t) = elslib::cone_parameters(cone.position(), cone.ref_radius(), cone.semi_angle(), &p3d);
                return Ok(Found::Uv(into(s, uf, ul), t));
            }
            SurfaceType::Sphere => {
                let sph = self.ad_sur.sphere()?;
                let (s, t) = elslib::sphere_parameters(sph.position(), sph.radius(), &p3d);
                return Ok(Found::Uv(into(s, uf, ul), t));
            }
            SurfaceType::Torus => {
                let tor = self.ad_sur.torus()?;
                let (s, t) = elslib::torus_parameters(tor.position(), tor.major_radius(), tor.minor_radius(), &p3d);
                return Ok(Found::Uv(into(s, uf, ul), into(t, vf, vl)));
            }
            _ => {}
        }

        let (mut s, mut t) = ((uf + ul) / 2.0, (vf + vl) / 2.0);
        if self.ad_sur.get_type() == SurfaceType::SurfaceOfExtrusion && precision::is_infinite(uf) && precision::is_infinite(ul) {
            if let Some((_, sol)) = self.surface_newton(Pnt2d::new(s, t), p3d, preci)? {
                return Ok(Found::OnConicExtrusion(sol));
            }
            (bounds.0, bounds.1) = (-500.0, 500.0);
        }
        restrict_bounds(&mut bounds.0, &mut bounds.1, &mut bounds.2, &mut bounds.3);
        let (uf, ul, vf, vl) = *bounds;
        if !self.ext_ok {
            if self.u_close_val < 0.0 {
                self.is_u_closed(-1.0)?;
            }
            if self.v_close_val < 0.0 {
                self.is_v_closed(-1.0)?;
            }
            let (mut du, mut dv) = (0.0, 0.0);
            // An offset surface may have no value beyond its bounds.
            if !matches!(self.surf.as_ref(), Surface::Offset(_)) {
                du = self.u_delt.min(self.ad_sur.u_resolution(preci));
                dv = self.v_delt.min(self.ad_sur.v_resolution(preci));
            }
            let tol = precision::p_confusion();
            let sa = SurfaceAdaptor::Geom(self.ad_sur.clone());
            let mut ext = ExtPS::empty(&sa);
            ext.set_flag(ExtFlag::Min);
            ext.initialize(&sa, uf - du, ul + du, vf - dv, vl + dv, tol, tol)?;
            self.ext_ps = Some(ext);
            self.ext_ok = true;
        }
        let ext = self.ext_ps.as_mut().ok_or(Error::NotDone("Extrema_ExtPS"))?;
        ext.perform(&p3d)?;
        let nb = if ext.is_done() { ext.nb_ext()? } else { 0 };
        if nb == 0 {
            let (mut uu, mut vv) = (s, t);
            self.gap = self.uv_from_iso(p3d, preci, &mut uu, &mut vv)?;
            return Ok(Found::Uv(uu, vv));
        }

        let (mut dist2_min, mut ind_min) = (ext.square_distance(1)?, 1);
        for sol in 2..=nb {
            let d2 = ext.square_distance(sol)?;
            if dist2_min > d2 {
                (dist2_min, ind_min) = (d2, sol);
            }
        }
        (s, t) = ext.point(ind_min)?.parameter();
        // The distance that Extrema gives need not be that of its point.
        let mut dis_surf = p3d.square_distance(&self.value(s, t)?).sqrt();
        let (mut uu, mut vv) = (s, t);
        let mut dist_min_on_iso = precision::REAL_LAST;
        if dis_surf > preci {
            if let Some((_, pp)) = self.surface_newton(Pnt2d::new(uu, vv), p3d, preci)? {
                let dist = p3d.distance(&self.value(pp.x(), pp.y())?);
                if dist < dis_surf {
                    dis_surf = dist;
                    (s, t) = (pp.x(), pp.y());
                }
                (uu, vv) = (s, t);
            }
            // Is the point on the normal? Then this is the nearest place.
            let mut poss_local = false;
            if dis_surf < 10.0 * preci && self.surf.continuity() != Shape::C0 {
                let d1 = self.ad_sur.d1(uu, vv)?;
                let b = d1.d1u.crossed(&d1.d1v);
                let a = Vec3::from_xyz(p3d.xyz().sub(d1.p.xyz()));
                let ab = a.dot(&b);
                let nrm2 = b.square_magnitude();
                if nrm2 > 1e-10 {
                    poss_local = a.square_magnitude() - (ab * ab) / nrm2 < precision::confusion() * precision::confusion();
                }
            }
            if !poss_local {
                dist_min_on_iso = self.uv_from_iso(p3d, preci, &mut uu, &mut vv)?;
            }
        }
        if dis_surf > dist_min_on_iso {
            (s, t) = (uu, vv);
            self.gap = dist_min_on_iso;
        } else {
            self.gap = dis_surf;
        }
        Ok(Found::Uv(s, t))
    }

    /// UVFromIso: improves parameters with the projections on the borders and on the lines of constant parameter through
    /// the point found so far. The distance reached.
    pub fn uv_from_iso(&mut self, p3d: Pnt, preci: f64, u: &mut f64, v: &mut f64) -> Result<f64> {
        let the_min = self.value(*u, *v)?.distance(&p3d);
        if the_min < preci / 10.0 {
            return Ok(the_min);
        }
        self.compute_boxes();
        if self.iso_uf.is_none() || self.iso_ul.is_none() || self.iso_vf.is_none() || self.iso_vl.is_none() {
            return Ok(the_min);
        }
        let found = if self.ad_sur.get_type() == SurfaceType::OffsetSurface {
            self.uv_from_iso_of_offset(p3d, preci, *u, *v, the_min)
        } else {
            self.uv_from_iso_curves(p3d, preci, *u, *v, the_min)
        };
        let Ok((dist, uu, vv)) = found else { return Ok(precision::REAL_LAST) };
        (*u, *v) = (uu, vv);
        Ok(dist)
    }

    /// The borders with their boxes: the first and the last of the lines of constant U, then of constant V.
    fn borders(&self) -> [(bool, f64, Option<HCurve>, &BndBox); 4] {
        [
            (true, self.uf, self.iso_uf.clone(), &self.bnd_uf),
            (true, self.ul, self.iso_ul.clone(), &self.bnd_ul),
            (false, self.vf, self.iso_vf.clone(), &self.bnd_vf),
            (false, self.vl, self.iso_vl.clone(), &self.bnd_vl),
        ]
    }

    fn uv_from_iso_curves(&mut self, p3d: Pnt, preci: f64, u: f64, v: f64, start: f64) -> Result<(f64, f64, f64)> {
        let mut p_box = BndBox::new();
        p_box.set(&p3d);
        let project = |iso: &HCurve| -> Result<(f64, f64)> {
            let (mut cf, mut cl) = (iso.first_parameter(), iso.last_parameter());
            restrict_bound(&mut cf, &mut cl);
            let (dist, _, other) = ShapeAnalysisCurve::new().project_range(iso, &p3d, preci, cf, cl, false)?;
            Ok((dist, other))
        };
        let (mut the_min, mut uu, mut vv) = (start, u, v);
        let mut on_iso = |the_min: &mut f64, is_u: bool, par: f64, iso: Option<HCurve>, border: Option<&BndBox>| -> Result<()> {
            let Some(iso) = iso.filter(|_| !precision::is_infinite(par)) else { return Ok(()) };
            if border.is_some_and(|b| b.distance(&p_box) > *the_min) {
                return Ok(());
            }
            let (dist, other) = project(&iso)?;
            if dist < *the_min {
                *the_min = dist;
                (uu, vv) = if is_u { (par, other) } else { (other, par) };
            }
            Ok(())
        };
        let (iso_u, iso_v) = (self.u_iso(u), self.v_iso(v));
        let borders = self.borders();
        for (k, (is_u, par, iso, b)) in borders.into_iter().enumerate() {
            on_iso(&mut the_min, is_u, par, iso, Some(b))?;
            if k == 1 {
                on_iso(&mut the_min, true, u, iso_u.clone(), None)?;
            }
        }
        on_iso(&mut the_min, false, v, iso_v, None)?;

        // Along V and along U in turn, from the best point.
        let (mut prev_u, mut prev_v) = (u, v);
        let mut iters = 0;
        while (prev_u != uu || prev_v != vv) && iters < 5 && the_min > preci {
            occt_parallel::tick();
            (prev_u, prev_v) = (uu, vv);
            if let Some(iso) = self.v_iso(vv) {
                let (dist, other) = project(&iso)?;
                if dist < the_min {
                    (the_min, uu) = (dist, other);
                }
            }
            if let Some(iso) = self.u_iso(uu) {
                let (dist, other) = project(&iso)?;
                if dist < the_min {
                    (the_min, vv) = (dist, other);
                }
            }
            iters += 1;
        }
        Ok((the_min, uu, vv))
    }

    /// The same on an offset surface, whose lines are not computed as curves but followed on the surface.
    fn uv_from_iso_of_offset(&self, p3d: Pnt, preci: f64, u: f64, v: f64, start: f64) -> Result<(f64, f64, f64)> {
        let sac = ShapeAnalysisCurve::new();
        let mut p_box = BndBox::new();
        p_box.set(&p3d);
        let surface = SurfaceAdaptor::Geom(self.ad_sur.clone());
        let (mut the_min, mut uu, mut vv) = (start, u, v);
        let on_surface = |is_u: bool, par: f64| -> Result<(f64, f64)> {
            let (dist, _, other) = sac.project_adaptor(&IsoCurve::new(&surface, is_u, par)?, &p3d, preci, true)?;
            Ok((dist, other))
        };
        for (k, (is_u, par, iso, b)) in self.borders().into_iter().enumerate() {
            if let Some(iso) = iso.filter(|_| !(b.distance(&p_box) > the_min)) {
                let (dist, _, other) = sac.project_adaptor(&GeomAdaptorCurve::new(&iso)?, &p3d, preci, true)?;
                if dist < the_min {
                    the_min = dist;
                    (uu, vv) = if is_u { (par, other) } else { (other, par) };
                }
            }
            if k == 1 {
                let (dist, other) = on_surface(true, u)?;
                if dist < the_min {
                    (the_min, uu, vv) = (dist, u, other);
                }
            }
        }
        let (dist, other) = on_surface(false, v)?;
        if dist < the_min {
            (the_min, uu, vv) = (dist, other, v);
        }

        let (mut prev_u, mut prev_v) = (u, v);
        let mut iters = 0;
        while (prev_u != uu || prev_v != vv) && iters < 5 && the_min > preci {
            occt_parallel::tick();
            (prev_u, prev_v) = (uu, vv);
            let (dist, other) = on_surface(false, vv)?;
            if dist < the_min {
                (the_min, uu) = (dist, other);
            }
            let (dist, _, other) = sac.project_act(&IsoCurve::new(&surface, true, uu)?, &p3d, preci)?;
            if dist < the_min {
                (the_min, vv) = (dist, other);
            }
            iters += 1;
        }
        Ok((the_min, uu, vv))
    }

    pub fn compute_boxes(&mut self) {
        if self.iso_boxes {
            return;
        }
        self.iso_boxes = true;
        self.compute_bound_isos();
        if let Some(iso) = &self.iso_uf {
            if let Ok(gac) = GeomAdaptorCurve::new(iso) {
                let _ = geom_bnd_lib::add_curve(&gac, precision::confusion(), &mut self.bnd_uf);
            }
        }
        if let Some(iso) = &self.iso_ul {
            if let Ok(gac) = GeomAdaptorCurve::new(iso) {
                let _ = geom_bnd_lib::add_curve(&gac, precision::confusion(), &mut self.bnd_ul);
            }
        }
        if let Some(iso) = &self.iso_vf {
            if let Ok(gac) = GeomAdaptorCurve::new(iso) {
                let _ = geom_bnd_lib::add_curve(&gac, precision::confusion(), &mut self.bnd_vf);
            }
        }
        if let Some(iso) = &self.iso_vl {
            if let Ok(gac) = GeomAdaptorCurve::new(iso) {
                let _ = geom_bnd_lib::add_curve(&gac, precision::confusion(), &mut self.bnd_vl);
            }
        }
    }

    /// Counts the poles between the borders of a turned surface among its singularities, too: a meridian that is a whole circle
    /// may meet the axis there. OCCT only looks at the borders.
    pub fn count_inner_poles(&mut self) {
        self.has_inner_poles = true;
        self.nb_deg = -1;
    }

    pub fn box_uf(&mut self) -> &BndBox {
        self.compute_boxes();
        &self.bnd_uf
    }

    pub fn box_ul(&mut self) -> &BndBox {
        self.compute_boxes();
        &self.bnd_ul
    }

    pub fn box_vf(&mut self) -> &BndBox {
        self.compute_boxes();
        &self.bnd_vf
    }

    pub fn box_vl(&mut self) -> &BndBox {
        self.compute_boxes();
        &self.bnd_vl
    }
}

/// A ShapeAnalysis_Surface that several tools share, as they share a handle in C++.
#[derive(Clone)]
pub struct HSurfaceAnalysis(std::rc::Rc<std::cell::RefCell<ShapeAnalysisSurface>>);

impl HSurfaceAnalysis {
    pub fn new(s: ShapeAnalysisSurface) -> Self {
        HSurfaceAnalysis(std::rc::Rc::new(std::cell::RefCell::new(s)))
    }
    pub fn from_surface(s: &HSurface) -> Result<Self> {
        Ok(Self::new(ShapeAnalysisSurface::new(s.clone())?))
    }
    /// True when both are the same object.
    pub fn is_same(&self, o: &Self) -> bool {
        std::rc::Rc::ptr_eq(&self.0, &o.0)
    }
    pub fn borrow(&self) -> std::cell::Ref<'_, ShapeAnalysisSurface> {
        self.0.borrow()
    }
    pub fn borrow_mut(&self) -> std::cell::RefMut<'_, ShapeAnalysisSurface> {
        self.0.borrow_mut()
    }
}
