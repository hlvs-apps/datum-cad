// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepTopAdaptor_FClass2d (polygonal classification of UV points with a BRepClass_FaceClassifier fallback near the
//! boundary) and CSLib_Class2d (the polygon test).

use occt_brepadaptor::{BRepAdaptorCurve, BRepAdaptorCurve2d, BRepAdaptorSurface, WireExplorer};
use occt_extrema::gcpnts::QuasiUniformDeflection;
use occt_geom::{GeomSurface, Shape as Cont, SurfaceType};
use occt_gp::precision::REAL_LAST;
use occt_gp::{cmax, cmin, elclib, precision, Lin2d, Pnt2d, Vec2d};
use occt_int2d::curve_tool::CurveTool;
use occt_topo::brep::tool as bt;
use occt_topo::top_abs::{Orientation, ShapeEnum, State};
use occt_topo::top_exp::{self, Explorer};
use occt_topo::topods::{Edge, Face, Vertex, Wire};

use crate::brep_class::FaceClassifier;
use crate::util::dir2d_nc;
use crate::{Error, Result};

/// CSLib_Class2d::Result
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Class2dResult {
    Inside = 1,
    Outside = -1,
    Uncertain = 0,
}

#[inline]
fn to_normalized(u: f64, umin: f64, urange: f64) -> f64 {
    const MIN_RANGE: f64 = 1e-10;
    if urange > MIN_RANGE {
        (u - umin) / urange
    } else {
        u
    }
}

/// CSLib_Class2d
#[derive(Clone, Debug, Default)]
pub struct CSLibClass2d {
    x: Vec<f64>,
    y: Vec<f64>,
    count: usize,
    tol_u: f64,
    tol_v: f64,
    umin: f64,
    vmin: f64,
    umax: f64,
    vmax: f64,
}

impl CSLibClass2d {
    /// CSLib_Class2d(Pnts2d, TolU, TolV, UMin, VMin, UMax, VMax)
    pub fn new(pnts: &[Pnt2d], tol_u: f64, tol_v: f64, umin: f64, vmin: f64, umax: f64, vmax: f64) -> Self {
        let mut c = CSLibClass2d { umin, vmin, umax, vmax, ..Default::default() };
        if umax <= umin || vmax <= vmin || pnts.len() < 3 {
            c.count = 0;
            return c;
        }
        c.count = pnts.len();
        c.tol_u = tol_u;
        c.tol_v = tol_v;
        let du = umax - umin;
        let dv = vmax - vmin;
        c.x = Vec::with_capacity(c.count + 1);
        c.y = Vec::with_capacity(c.count + 1);
        for p in pnts {
            c.x.push(to_normalized(p.x(), umin, du));
            c.y.push(to_normalized(p.y(), vmin, dv));
        }
        c.x.push(c.x[0]);
        c.y.push(c.y[0]);
        const MIN_RANGE: f64 = 1e-10;
        if du > MIN_RANGE {
            c.tol_u /= du;
        }
        if dv > MIN_RANGE {
            c.tol_v /= dv;
        }
        c
    }

    /// SiDans(P)
    pub fn si_dans(&self, p: &Pnt2d) -> Class2dResult {
        if self.count == 0 {
            return Class2dResult::Uncertain;
        }
        let (mut x, mut y) = (p.x(), p.y());
        let tu = self.tol_u * (self.umax - self.umin);
        let tv = self.tol_v * (self.vmax - self.vmin);
        if x < (self.umin - tu) || x > (self.umax + tu) || y < (self.vmin - tv) || y > (self.vmax + tv) {
            return Class2dResult::Outside;
        }
        x = to_normalized(x, self.umin, self.umax - self.umin);
        y = to_normalized(y, self.vmin, self.vmax - self.vmin);
        let r = self.si_dans_ou_on(x, y);
        if r == Class2dResult::Uncertain {
            return r;
        }
        if self.tol_u > 0.0 || self.tol_v > 0.0 {
            let inside = r == Class2dResult::Inside;
            if inside != self.si_dans_raw(x - self.tol_u, y - self.tol_v)
                || inside != self.si_dans_raw(x + self.tol_u, y - self.tol_v)
                || inside != self.si_dans_raw(x - self.tol_u, y + self.tol_v)
                || inside != self.si_dans_raw(x + self.tol_u, y + self.tol_v)
            {
                return Class2dResult::Uncertain;
            }
        }
        r
    }

    /// SiDans_OnMode(P, Tol)
    pub fn si_dans_on_mode(&self, p: &Pnt2d, tol: f64) -> Class2dResult {
        if self.count == 0 {
            return Class2dResult::Uncertain;
        }
        let (mut x, mut y) = (p.x(), p.y());
        if x < (self.umin - tol) || x > (self.umax + tol) || y < (self.vmin - tol) || y > (self.vmax + tol) {
            return Class2dResult::Outside;
        }
        x = to_normalized(x, self.umin, self.umax - self.umin);
        y = to_normalized(y, self.vmin, self.vmax - self.vmin);
        let r = self.si_dans_ou_on(x, y);
        if tol > 0.0 {
            let inside = r == Class2dResult::Inside;
            if inside != self.si_dans_raw(x - tol, y - tol)
                || inside != self.si_dans_raw(x + tol, y - tol)
                || inside != self.si_dans_raw(x - tol, y + tol)
                || inside != self.si_dans_raw(x + tol, y + tol)
            {
                return Class2dResult::Uncertain;
            }
        }
        r
    }

    fn si_dans_raw(&self, px: f64, py: f64) -> bool {
        let mut n = 0;
        let mut pdx = self.x[0] - px;
        let mut pdy = self.y[0] - py;
        let mut pneg = pdy < 0.0;
        for k in 1..=self.count {
            let cdx = self.x[k] - px;
            let cdy = self.y[k] - py;
            let cneg = cdy < 0.0;
            if cneg != pneg {
                if pdx > 0.0 && cdx > 0.0 {
                    n += 1;
                } else if pdx > 0.0 || cdx > 0.0 {
                    let xi = pdx - pdy * (cdx - pdx) / (cdy - pdy);
                    if xi > 0.0 {
                        n += 1;
                    }
                }
                pneg = cneg;
            }
            pdx = cdx;
            pdy = cdy;
        }
        n & 1 != 0
    }

    fn si_dans_ou_on(&self, px: f64, py: f64) -> Class2dResult {
        let mut n = 0;
        let mut pdx = self.x[0] - px;
        let mut pdy = self.y[0] - py;
        let mut pneg = pdy < 0.0;
        for k in 1..=self.count {
            let cdx = self.x[k] - px;
            let cdy = self.y[k] - py;
            if cdx < self.tol_u && cdx > -self.tol_u && cdy < self.tol_v && cdy > -self.tol_v {
                return Class2dResult::Uncertain;
            }
            let edx = self.x[k] - self.x[k - 1];
            if (self.x[k - 1] - px) * cdx < 0.0 && edx.abs() > precision::p_confusion() {
                let iy = self.y[k] - (self.y[k] - self.y[k - 1]) / edx * cdx;
                let d = iy - py;
                if d >= -self.tol_v && d <= self.tol_v {
                    return Class2dResult::Uncertain;
                }
            }
            let cneg = cdy < 0.0;
            if cneg != pneg {
                if pdx > 0.0 && cdx > 0.0 {
                    n += 1;
                } else if pdx > 0.0 || cdx > 0.0 {
                    let xi = pdx - pdy * (cdx - pdx) / (cdy - pdy);
                    if xi > 0.0 {
                        n += 1;
                    }
                }
                pneg = cneg;
            }
            pdx = cdx;
            pdy = cdy;
        }
        if n & 1 != 0 {
            Class2dResult::Inside
        } else {
            Class2dResult::Outside
        }
    }
}

#[inline]
fn safe_increment(v: f64, dir: f64, inc: f64) -> f64 {
    let n = v + inc;
    if n == v {
        next_after(v, dir)
    } else {
        n
    }
}

/// std::nextafter
fn next_after(x: f64, y: f64) -> f64 {
    if x.is_nan() || y.is_nan() {
        return x + y;
    }
    if x == y {
        return y;
    }
    if x == 0.0 {
        let t = f64::from_bits(1);
        return if y > 0.0 { t } else { -t };
    }
    let b = x.to_bits();
    let up = (y > x) == (x > 0.0);
    f64::from_bits(if up { b + 1 } else { b - 1 })
}

fn is_degenerated(c: &BRepAdaptorCurve, start: f64, end: f64) -> Result<bool> {
    let step = (end - start) * 0.1;
    if !(step > 0.0 && step.is_finite() && start.is_finite() && end.is_finite()) {
        return Ok(true);
    }
    let p0 = c.d0(start)?;
    let mut u = start;
    let mut steps = 0usize;
    while u < end && steps < 128 {
        occt_parallel::tick();
        steps += 1;
        let p = c.d0(u)?;
        if p0.square_distance(&p) > precision::confusion() {
            return Ok(false);
        }
        u = safe_increment(u, end, step);
    }
    Ok(true)
}

/// The fleche of the middle of the last three points (dU, dV).
fn fleche(a: &Pnt2d, m: &Pnt2d, b: &Pnt2d) -> (f64, f64) {
    let v = Vec2d::from_points(a, b);
    let lin = Lin2d::new(*a, dir2d_nc(v.x(), v.y()));
    let ul = elclib::parameter_lin2d(&lin, m);
    let pp = elclib::value_lin2d(ul, &lin);
    ((pp.x() - m.x()).abs(), (pp.y() - m.y()).abs())
}

/// The polygon area (OCCT's index walk: pairs (1, n-1), (2, 1), (3, 2), ...) and perimeter; fills `pclass`.
fn area_per(seq: &[Pnt2d], pclass: &mut Vec<Pnt2d>) -> (f64, f64) {
    let n = seq.len();
    pclass.clear();
    pclass.resize(n, Pnt2d::default());
    let mut im1 = n - 1;
    let mut im0 = 1;
    pclass[im1 - 1] = seq[im1 - 1];
    pclass[n - 1] = seq[n - 1];
    let mut square = 0.0;
    let mut per = 0.0;
    #[allow(clippy::explicit_counter_loop)]
    for ii in 1..n {
        if im1 >= n {
            im1 = 1;
        }
        pclass[ii - 1] = seq[ii - 1];
        let (a, b) = (pclass[im0 - 1], pclass[im1 - 1]);
        square += (a.x() - b.x()) * (a.y() + b.y()) * 0.5;
        per += (a.xy() - b.xy()).modulus();
        im0 += 1;
        im1 += 1;
    }
    (square, per)
}

/// The points of a wire at a deflection, one edge after the other. As in OCCT, the fleche is that of the last three points
/// of an edge; the largest one over all points is given back.
#[allow(clippy::too_many_arguments)]
fn discretize_wire(
    wire: &Wire,
    f: &Face,
    defl: f64,
    corners: bool,
    seq: &mut Vec<Pnt2d>,
    fu: &mut f64,
    fv: &mut f64,
) -> Result<(f64, f64)> {
    seq.clear();
    let mut sag = (0.0f64, 0.0f64);
    let mut first = true;
    let mut wex = WireExplorer::with_face(wire, f)?;
    while wex.more() {
        occt_parallel::tick();
        let edge: Edge = wex.current().clone();
        let or = edge.orientation();
        if or == Orientation::Forward || or == Orientation::Reversed {
            let (pf, pl) = bt::range_on_face(&edge, f);
            if (pl - pf).abs() < 1.0e-9 {
                wex.next()?;
                continue;
            }
            let c = BRepAdaptorCurve2d::new(&edge, f)?;
            let discr = QuasiUniformDeflection::new_all(&*c, defl, Cont::C1)?;
            if !discr.is_done() {
                break;
            }
            let nb = discr.nb_points()?;
            let mut order: Vec<i32> = (1..=nb).collect();
            if or == Orientation::Reversed {
                order.reverse();
            }
            // The point it shares with the edge before is there.
            let is_there = match (seq.last(), order.first()) {
                (Some(last), Some(&i)) if !first && corners => !is_corner(f, wex.current_vertex(), last, &c.value(discr.parameter(i)?)?)?,
                _ => !first,
            };
            for i in order.into_iter().skip(usize::from(is_there)) {
                seq.push(c.value(discr.parameter(i)?)?);
            }
            for w in seq[seq.len().saturating_sub(nb as usize)..].windows(3) {
                let (du, dv) = fleche(&w[0], &w[1], &w[2]);
                sag = (sag.0.max(du), sag.1.max(dv));
            }
            if nb > 2 {
                if let [.., a, m, b] = seq[..] {
                    let (du, dv) = fleche(&a, &m, &b);
                    *fu = if du > *fu { du } else { *fu };
                    *fv = if dv > *fv { dv } else { *fv };
                }
            }
            first = false;
        }
        wex.next()?;
    }
    Ok(sag)
}

/// Whether an edge of the face ends in `a` and the next one begins somewhere else, in `b`, both at the vertex `v`. (Where
/// the vertex does not reach them, or they are one place on two sides of a seam, the outline is broken, and OCCT's answer to
/// that stays.)
fn is_corner(f: &Face, v: &Vertex, a: &Pnt2d, b: &Pnt2d) -> Result<bool> {
    if a.distance(b) <= precision::confusion() || v.is_null() {
        return Ok(false);
    }
    let Some(s) = bt::surface_transformed(f)? else { return Ok(false) };
    // (The curve in space ends within the tolerance of the vertex, and the one on the face as near to that.)
    let (p, reach) = (bt::pnt(v), 2.0 * bt::tolerance_vertex(v));
    let (a, b) = (s.d0(a.x(), a.y())?, s.d0(b.x(), b.y())?);
    Ok(a.distance(&b) > precision::confusion() && a.distance(&p) <= reach && b.distance(&p) <= reach)
}

/// A coordinate moved by whole periods to the first place not below `min`.
fn reframe(mut x: f64, min: f64, period: f64) -> f64 {
    // A far point takes as many additions as OCCT does; the limit is for one that can never arrive.
    let mut steps = 0;
    if x < min {
        while x < min && steps < 1_000_000 {
            occt_parallel::tick();
            x += period;
            steps += 1;
        }
        return x;
    }
    while x >= min && steps < 1_000_000 {
        occt_parallel::tick();
        x -= period;
        steps += 1;
    }
    x + period
}

/// BRepTopAdaptor_FClass2d
pub struct FClass2d {
    tab_class: Vec<CSLibClass2d>,
    /// For the narrow wires (by their number) a polygon with the tolerance and the bounds it needs. OCCT takes the
    /// tolerance of the last three points of an edge, next to nothing across the end of an arc, and the bounds of the
    /// first, coarse polygon: points inside the face but outside of these were taken for outside.
    wide_class: Vec<(usize, CSLibClass2d)>,
    tab_orien: Vec<i32>,
    toluv: f64,
    face: Face,
    u1: f64,
    v1: f64,
    u2: f64,
    v2: f64,
    umin: f64,
    umax: f64,
    vmin: f64,
    vmax: f64,
    is_uper: bool,
    is_vper: bool,
    uperiod: f64,
    vperiod: f64,
}

impl FClass2d {
    /// BRepTopAdaptor_FClass2d(F, TolUV)
    pub fn new(face: &Face, toluv: f64) -> Result<FClass2d> {
        FClass2d::made(face, toluv, false)
    }

    /// Not in OCCT, whose polygon leaves out the first point of each edge: where a wide vertex joins two edges that do not
    /// meet, the way from the one to the second point of the other cuts off a part of the face. Here the corner stays. It is
    /// for the booleans; the healing is to find the directions that OCCT finds.
    pub fn with_corners(face: &Face, toluv: f64) -> Result<FClass2d> {
        FClass2d::made(face, toluv, true)
    }

    fn made(face: &Face, toluv: f64, corners: bool) -> Result<FClass2d> {
        let surf = BRepAdaptorSurface::new(face, false)?;
        let is_uper = surf.is_u_periodic();
        let is_vper = surf.is_v_periodic();
        let uperiod = if is_uper { surf.u_period()? } else { 0.0 };
        let vperiod = if is_vper { surf.v_period()? } else { 0.0 };
        let mut me = FClass2d {
            tab_class: Vec::new(),
            wide_class: Vec::new(),
            tab_orien: Vec::new(),
            toluv,
            face: face.oriented(Orientation::Forward),
            u1: 0.0,
            v1: 0.0,
            u2: 0.0,
            v2: 0.0,
            umin: 0.0,
            umax: -0.0,
            vmin: 0.0,
            vmax: -0.0,
            is_uper,
            is_vper,
            uperiod,
            vperiod,
        };
        let f = me.face.clone();
        let mut nb_e;
        const EPS: f64 = 1.0e-10;
        let mut bad_wire = false;
        let mut fex = Explorer::find(&f, ShapeEnum::Wire);
        while fex.more() && !bad_wire {
            occt_parallel::tick();
            let wire = Wire::from_shape_unchecked(fex.current().clone());
            let mut nbpnts = 0usize;
            let mut seq: Vec<Pnt2d> = Vec::new();
            let mut firstpoint = 1;
            let (mut fu, mut fv) = (0.0f64, 0.0f64);
            let mut not_empty = false;
            let mut nb_edges = 0;
            let mut ex = Explorer::find(&wire, ShapeEnum::Edge);
            while ex.more() {
                occt_parallel::tick();
                nb_edges += 1;
                ex.next();
            }
            nb_e = nb_edges;
            let mut ancien = occt_gp::Pnt::new(0.0, 0.0, 0.0);
            let mut ancien_init = false;
            let mut wex = WireExplorer::with_face(&wire, &f)?;
            while wex.more() {
                occt_parallel::tick();
                nb_edges -= 1;
                let edge: Edge = wex.current().clone();
                let or = edge.orientation();
                if or == Orientation::Forward || or == Orientation::Reversed {
                    let (pc, pf, pl, _) = bt::curve_on_surface(&edge, &f);
                    if pc.is_none() {
                        // OCCT returns from the constructor here, with the tables built so far.
                        return Ok(me);
                    }
                    if (pl - pf).abs() < 1.0e-9 {
                        wex.next()?;
                        continue;
                    }
                    let mut degenerated = bt::degenerated(&edge) || bt::is_closed_on_face(&edge, &f);
                    let (va, vb) = top_exp::vertices(&edge, false);
                    if va.is_null() || vb.is_null() {
                        degenerated = true;
                    }
                    let c2 = BRepAdaptorCurve2d::new(&edge, &f)?;
                    let c3 = BRepAdaptorCurve::on_face(&edge, &f)?;
                    if !degenerated {
                        degenerated = is_degenerated(&c3, pf, pl)?;
                    }
                    let mut nbs = CurveTool(&*c2).nb_samples_all()?;
                    if nbs > 2 {
                        nbs *= 4;
                    }
                    let mut du = (pl - pf) / (nbs - 1) as f64;
                    let mut u;
                    if or == Orientation::Forward {
                        u = pf;
                    } else {
                        u = pl;
                        du = -du;
                    }
                    if firstpoint == 2 {
                        let start = c2.value(u)?;
                        if let Some(last) = seq.last().filter(|_| corners) {
                            if is_corner(&f, wex.current_vertex(), last, &start)? {
                                nbpnts += 1;
                                seq.push(start);
                            }
                        }
                        u += du;
                    }
                    let avant = nbpnts;
                    for _e in firstpoint..=nbs {
                        let p2d = c2.value(u)?;
                        if p2d.x() < me.umin {
                            me.umin = p2d.x();
                        }
                        if p2d.x() > me.umax {
                            me.umax = p2d.x();
                        }
                        if p2d.y() < me.vmin {
                            me.vmin = p2d.y();
                        }
                        if p2d.y() > me.vmax {
                            me.vmax = p2d.y();
                        }
                        let mut dist = 1e20;
                        let mut p3d = occt_gp::Pnt::default();
                        if !degenerated {
                            p3d = c3.d0(u)?;
                            if nbpnts > 1 && ancien_init {
                                dist = p3d.distance(&ancien);
                            }
                        }
                        let mut real = true;
                        if dist < precision::confusion() {
                            let mid = c3.d0(u - du / 2.0)?;
                            if p3d.distance(&mid) < precision::confusion() {
                                real = false;
                            }
                        }
                        if real {
                            if !degenerated {
                                ancien = p3d;
                                ancien_init = true;
                            }
                            nbpnts += 1;
                            seq.push(p2d);
                        }
                        u += du;
                        let ii = nbpnts;
                        if ii > avant + 4 && seq[ii - 3].square_distance(&seq[ii - 1]) != 0.0 {
                            let (du_, dv_) = fleche(&seq[ii - 3], &seq[ii - 2], &seq[ii - 1]);
                            if du_ > fu {
                                fu = du_;
                            }
                            if dv_ > fv {
                                fv = dv_;
                            }
                        }
                    }
                    if firstpoint == 1 {
                        firstpoint = 2;
                    }
                    not_empty = true;
                }
                wex.next()?;
            }
            if nb_edges != 0 {
                let pclass = [Pnt2d::new(0.0, 0.0), Pnt2d::new(0.0, 0.0)];
                me.tab_class.push(CSLibClass2d::new(&pclass, fu, fv, me.umin, me.vmin, me.umax, me.vmax));
                bad_wire = true;
                me.tab_orien.push(-1);
            } else if not_empty {
                if nbpnts > 3 {
                    let mut pclass = Vec::new();
                    let (mut square, mut per) = area_per(&seq, &mut pclass);
                    let mut exp_thick = cmax(2.0 * square.abs() / per, 1e-7);
                    let mut defl = cmax(fu, fv);
                    let mut discr_defl = cmin(defl * 0.1, exp_thick * 10.0);
                    // How far the wire is from the finer polygon, over all its points.
                    let mut sag = (0.0f64, 0.0f64);
                    // The polygon is too coarse for a wire this thin: it is made finer until its deflection is less
                    // than the thickness.
                    while defl > exp_thick && discr_defl > 1e-7 {
                        occt_parallel::tick();
                        (fu, fv) = (0.0, 0.0);
                        sag = discretize_wire(&wire, &f, discr_defl, corners, &mut seq, &mut fu, &mut fv)?;
                        if seq.len() < 2 {
                            return Err(Error::OutOfRange("NCollection_Sequence::Value"));
                        }
                        (square, per) = area_per(&seq, &mut pclass);
                        exp_thick = cmax(2.0 * square.abs() / per, 1e-7);
                        defl = cmax(fu, fv);
                        discr_defl = cmin(discr_defl * 0.1, exp_thick * 10.0);
                    }
                    if nb_e == 1 && fu < EPS && fv < EPS && square.abs() < EPS {
                        me.tab_orien.push(1);
                    } else {
                        me.tab_orien.push(if square < 0.0 { 1 } else { 0 });
                    }
                    if fu < toluv {
                        fu = toluv;
                    }
                    if fv < toluv {
                        fv = toluv;
                    }
                    if sag.0 > fu || sag.1 > fv {
                        let (su, sv) = (sag.0.max(fu), sag.1.max(fv));
                        let mut b = [me.umin, me.vmin, me.umax, me.vmax];
                        for p in &pclass {
                            b = [b[0].min(p.x()), b[1].min(p.y()), b[2].max(p.x()), b[3].max(p.y())];
                        }
                        let wide = CSLibClass2d::new(&pclass, su, sv, b[0], b[1], b[2], b[3]);
                        me.wide_class.push((me.tab_class.len(), wide));
                    }
                    me.tab_class.push(CSLibClass2d::new(&pclass, fu, fv, me.umin, me.vmin, me.umax, me.vmax));
                } else {
                    bad_wire = true;
                    me.tab_orien.push(-1);
                    // OCCT reads SeqPnt2d(1) and (2) with range checks off (No_Standard_OutOfRange): undefined
                    // behaviour for a wire of fewer than two points, reported here as an error.
                    if seq.len() < 2 {
                        return Err(Error::OutOfRange("NCollection_Sequence::Value"));
                    }
                    let x = [seq[0], seq[1]];
                    me.tab_class.push(CSLibClass2d::new(&x, fu, fv, me.umin, me.vmin, me.umax, me.vmax));
                }
            }
            fex.next();
        }
        if !me.tab_class.is_empty() {
            if bad_wire {
                me.tab_orien[0] = -1;
            }
            let t = surf.get_type();
            if matches!(t, SurfaceType::Cone | SurfaceType::Cylinder | SurfaceType::Torus | SurfaceType::Sphere | SurfaceType::SurfaceOfRevolution) {
                me.u1 = 0.0;
                me.u2 = 2.0 * std::f64::consts::PI;
            } else {
                me.u1 = 0.0;
                me.u2 = 0.0;
            }
            if t == SurfaceType::Torus {
                me.v1 = 0.0;
                me.v2 = 2.0 * std::f64::consts::PI;
            } else {
                me.v1 = 0.0;
                me.v2 = 0.0;
            }
        }
        Ok(me)
    }

    /// (Umin, Umax, Vmin, Vmax) of the sampled boundary.
    pub fn bounds(&self) -> (f64, f64, f64, f64) {
        (self.umin, self.umax, self.vmin, self.vmax)
    }
    /// TabOrien
    pub fn orientations(&self) -> &[i32] {
        &self.tab_orien
    }
    pub fn classes(&self) -> &[CSLibClass2d] {
        &self.tab_class
    }

    /// PerformInfinitePoint()
    pub fn perform_infinite_point(&self) -> Result<State> {
        if self.umax == -REAL_LAST || self.vmax == -REAL_LAST || self.umin == REAL_LAST || self.vmin == REAL_LAST {
            return Ok(State::In);
        }
        let p = Pnt2d::new(self.umin - (self.umax - self.umin), self.vmin - (self.vmax - self.vmin));
        self.perform(&p, false)
    }

    /// Perform(Puv, RecadreOnPeriodic)
    pub fn perform(&self, puv: &Pnt2d, recadre: bool) -> Result<State> {
        self.run(puv, recadre, None)
    }

    /// TestOnRestriction(Puv, Tol, RecadreOnPeriodic)
    pub fn test_on_restriction(&self, puv: &Pnt2d, tol: f64, recadre: bool) -> Result<State> {
        self.run(puv, recadre, Some(tol))
    }

    /// BRepClass_FaceClassifier, for a point near the boundary or a face with a bad wire.
    fn classify(&self, p: &Pnt2d, tol: f64) -> Result<State> {
        let mut fc = FaceClassifier::new();
        fc.perform(&self.face, p, tol, false, 0.1)?;
        Ok(fc.state())
    }

    fn run(&self, puv: &Pnt2d, recadre: bool, on_tol: Option<f64>) -> Result<State> {
        let n = self.tab_class.len();
        if n == 0 {
            return Ok(State::In);
        }
        let (mut u, mut v) = (puv.x(), puv.y());
        let (mut uu, mut vv) = (u, v);
        let is_uper = self.is_uper;
        let is_vper = self.is_vper;
        let uperiod = self.uperiod;
        let vperiod = self.vperiod;
        let mut status;
        let (mut urecadre, mut vrecadre) = (false, false);
        if recadre {
            if is_uper {
                uu = reframe(uu, self.umin, uperiod);
            }
            if is_vper {
                vv = reframe(vv, self.vmin, vperiod);
            }
        }
        let mut reframe_steps = 0usize;
        loop {
            occt_parallel::tick();
            reframe_steps += 1;
            if reframe_steps > 10_000 {
                return Ok(State::Out);
            }
            let mut dedans = 1;
            let p = Pnt2d::new(u, v);
            if self.tab_orien[0] != -1 {
                for k in 0..n {
                    let cur = match on_tol {
                        None => {
                            let wide = self.wide_class.iter().find(|(w, _)| *w == k);
                            wide.map_or(&self.tab_class[k], |(_, c)| c).si_dans(&p)
                        }
                        Some(t) => self.tab_class[k].si_dans_on_mode(&p, t),
                    };
                    match cur {
                        Class2dResult::Inside => {
                            if self.tab_orien[k] == 0 {
                                dedans = -1;
                                break;
                            }
                        }
                        Class2dResult::Outside => {
                            if self.tab_orien[k] == 1 {
                                dedans = -1;
                                break;
                            }
                        }
                        Class2dResult::Uncertain => {
                            dedans = 0;
                            break;
                        }
                    }
                }
                status = match dedans {
                    0 => match on_tol {
                        None => {
                            let t = if self.toluv > 4.0 { 4.0 } else { self.toluv };
                            self.classify(&p, t)?
                        }
                        Some(_) => State::On,
                    },
                    1 => State::In,
                    _ => State::Out,
                };
            } else {
                status = self.classify(&p, on_tol.unwrap_or(self.toluv))?;
            }
            if !recadre || (!is_uper && !is_vper) {
                return Ok(status);
            }
            if status == State::In || status == State::On {
                return Ok(status);
            }
            if !urecadre {
                u = uu;
                urecadre = true;
            } else if is_uper {
                u += uperiod;
            }
            if u > self.umax || !is_uper {
                if !vrecadre {
                    v = vv;
                    vrecadre = true;
                } else if is_vper {
                    v += vperiod;
                }
                u = uu;
                if v > self.vmax || !is_vper {
                    return Ok(status);
                }
            }
        }
    }
}
