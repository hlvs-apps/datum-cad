// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `GeomFill_ConstrainedFilling` and `GeomFill_CornerState`: a B-spline surface between three or four borders, tangent to
//! the surfaces that some of them lie on.

use std::f64::consts::PI;

use occt_approx2::adv_approx::{ApproxAFunction, EvaluatorFunction};
use occt_bspl::bsplclib;
use occt_geom::{BSplineSurface, GeomSurface, Shape, Surface};
use occt_gp::{Pnt, Vec3, XYZ};

use super::{Boundary, CoonsAlgPatch, TgtOnCoons};
use crate::law::{mix_bnd, mix_bnd_poles, mix_tgt, LawFunc, LawFunction, LawLinear};
use crate::{Error, Result};

/// `GeomFill_CornerState`: how two borders meet.
#[derive(Clone, Copy, Debug)]
pub struct CornerState {
    pub gap: f64,
    pub tgt_ang: f64,
    /// Both borders prescribe a tangent plane.
    pub has_constraint: bool,
    pub nor_ang: f64,
    scal: f64,
    coons_ok: bool,
}

impl Default for CornerState {
    fn default() -> Self {
        Self { gap: f64::MAX, tgt_ang: 0.0, has_constraint: false, nor_ang: 0.0, scal: 1.0, coons_ok: true }
    }
}

impl CornerState {
    /// `IsToKill`: whether the derivatives have to shrink at the corner, and to which part.
    pub fn is_to_kill(&self) -> (bool, f64) {
        (self.has_constraint && !self.coons_ok, self.scal)
    }

    pub fn do_kill(&mut self, scal: f64) {
        self.scal = scal;
        self.coons_ok = false;
    }
}

/// What [`ConstrainedFilling::check_result`] and its sisters measure on one border.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct BorderDeviation {
    pub distance: f64,
    /// Between the normals, in radians; none where the border prescribes nothing.
    pub angle: Option<f64>,
}

/// `inqadd`: the knots that two reduced domains need.
fn knots_to_add(d1: f64, d2: f64, tolk: f64) -> Vec<f64> {
    if d1 != 1.0 && d2 != 1.0 {
        if (d1 + d2 - 1.0).abs() < tolk {
            vec![0.5 * (d1 + 1.0 - d2)]
        } else {
            vec![d1.min(1.0 - d2), d1.max(1.0 - d2)]
        }
    } else if d1 != 1.0 {
        vec![d1]
    } else if d2 != 1.0 {
        vec![d2]
    } else {
        Vec::new()
    }
}

/// `mklin`.
fn as_linear(mut func: LawFunc) -> Result<LawLinear> {
    if let LawFunc::Linear(l) = func {
        return Ok(l);
    }
    let (d, f) = func.bounds()?;
    Ok(LawLinear::with_values(d, func.value(d)?, f, func.value(f)?))
}

fn swapped((a, b): (f64, f64), rev: bool) -> (f64, f64) {
    if rev {
        (b, a)
    } else {
        (a, b)
    }
}

/// `sortbounds`: puts the borders one after the other, notes which run backwards and how the corners look. `order` says
/// which of the given borders lies where.
fn sort_bounds(bound: &mut [Boundary], rev: &mut [bool], stat: &mut [CornerState], order: &mut [usize]) -> Result<()> {
    let nb = bound.len();
    rev[0] = false;
    for i in 0..nb - 1 {
        let (pf, pl) = bound[i].points()?;
        let end = if rev[i] { pf } else { pl };
        for j in i + 1..nb {
            let (qf, ql) = bound[j].points()?;
            let (df, dl) = (qf.distance(&end), ql.distance(&end));
            let (d, turned) = if df < dl { (df, false) } else { (dl, true) };
            if d < stat[i + 1].gap {
                bound.swap(i + 1, j);
                order.swap(i + 1, j);
                stat[i + 1].gap = d;
                rev[i + 1] = turned;
            }
        }
    }
    let (pf, pl) = bound[nb - 1].points()?;
    let end = if rev[nb - 1] { pf } else { pl };
    stat[0].gap = end.distance(&bound[0].points()?.0);

    // `gp_Vec::Angle` of the C++, which does not look for null vectors: the angle to one of them is NaN.
    let angle = |a: &Vec3, b: &Vec3| a.angle(b).unwrap_or(f64::NAN);
    for i in 0..nb {
        let next = (i + 1) % nb;
        let (_, li) = swapped(bound[i].bounds()?, rev[i]);
        let mut tgi = bound[i].d1(li)?.1;
        if rev[i] {
            tgi = tgi.reversed();
        }
        let (fnext, _) = swapped(bound[next].bounds()?, rev[next]);
        let mut tgn = bound[next].d1(fnext)?.1;
        if rev[next] {
            tgn = tgn.reversed();
        }
        stat[next].tgt_ang = PI - angle(&tgi, &tgn);
        if bound[i].has_normals() && bound[next].has_normals() {
            stat[next].has_constraint = true;
            stat[next].nor_ang = angle(&bound[i].norm(li)?, &bound[next].norm(fnext)?);
        }
    }
    Ok(())
}

/// `coonscnd`: at which corners the tangent planes and their change along the borders do not fit together.
fn coons_condition(bound: &[&Boundary], rev: &[bool], stat: &mut [CornerState], mintg: &[f64]) -> Result<()> {
    let nb = bound.len();
    for i in 0..nb {
        if !stat[i].has_constraint {
            continue;
        }
        let ip = (i + nb - 1) % nb;
        let mut tolang = bound[ip].tolang().min(bound[i].tolang());
        let mut an = stat[i].nor_ang;
        let twist = an >= 0.5 * PI;
        if twist {
            an = PI - an;
        }
        if an > tolang {
            stat[i].do_kill(0.0);
            continue;
        }
        let fact = 0.5 * 27.0 / 4.0;
        tolang *= mintg[ip].min(mintg[i]) * fact * 100.0;
        let (_, lp) = swapped(bound[ip].bounds()?, rev[ip]);
        let (tgp, dnorp) = (bound[ip].d1(lp)?.1, bound[ip].d1_norm(lp)?.1);
        let (fi, _) = swapped(bound[i].bounds()?, rev[i]);
        let (tgi, dnori) = (bound[i].d1(fi)?.1, bound[i].d1_norm(fi)?.1);
        let mut scal2 = tgi.dot(&dnorp);
        if !twist {
            scal2 *= -1.0;
        }
        let scal1 = (tgp.dot(&dnori) + scal2).abs();
        if scal1 > tolang {
            stat[i].do_kill(tolang / scal1);
        }
    }
    Ok(())
}

/// `GeomFill_ConstrainedFilling`.
pub struct ConstrainedFilling {
    degmax: i32,
    segmax: i32,
    patch: Option<CoonsAlgPatch>,
    /// Which of the borders given to `init` lies at which side of the patch.
    order: [Option<usize>; 4],
    mig: [f64; 4],
    corners: [CornerState; 4],
    done: bool,
    dom: [f64; 4],
    /// The approximated borders and their fields of tangents.
    curvpol: [Vec<Pnt>; 4],
    tgtepol: [Option<Vec<Pnt>>; 4],
    degree: [i32; 2],
    knots: [Vec<f64>; 2],
    mults: [Vec<i32>; 2],
    surf: Option<BSplineSurface>,
}

const NOT_DONE: Error = Error::NotDone("GeomFill_ConstrainedFilling");

/// `GeomFill_ConstrainedFilling_Eval`: two opposite borders and their fields of tangents at once.
struct Eval<'a> {
    patch: &'a CoonsAlgPatch,
    ibound: [usize; 2],
    ctr: [usize; 2],
    failed: Option<Error>,
}

impl Eval<'_> {
    fn numbers(&self, w: f64, order: i32) -> Result<Vec<f64>> {
        let mut out = Vec::with_capacity(12);
        for (&i, &ctr) in self.ibound.iter().zip(&self.ctr) {
            let tgt = TgtOnCoons { patch: self.patch, ibound: i };
            let b = self.patch.bound(i);
            let mut add = |x: XYZ| out.extend([x.x(), x.y(), x.z()]);
            if ctr > 0 {
                add(if order == 0 { b.value(w)?.xyz() } else { b.d1(w)?.1.xyz() });
            }
            if ctr == 2 {
                add(if order == 0 { tgt.value(w)?.xyz() } else { tgt.d1(w)?.xyz() });
            }
        }
        Ok(out)
    }
}

impl EvaluatorFunction for Eval<'_> {
    type Error = occt_approx2::Error;
    fn evaluate(&mut self, _: i32, _: [f64; 2], parameter: f64, derivative_request: i32, result: &mut [f64]) -> occt_approx2::Result<i32> {
        match self.numbers(parameter, derivative_request) {
            Ok(n) => {
                result[..n.len()].copy_from_slice(&n);
                Ok(0)
            }
            Err(e) => {
                self.failed = Some(e);
                Err(occt_approx2::Error::Failure("GeomFill_ConstrainedFilling::Eval"))
            }
        }
    }
}

impl ConstrainedFilling {
    pub fn new(max_deg: i32, max_seg: i32) -> Self {
        Self {
            degmax: max_deg,
            segmax: max_seg,
            patch: None,
            order: [None; 4],
            mig: [0.0; 4],
            corners: [CornerState::default(); 4],
            done: false,
            dom: [1.0; 4],
            curvpol: Default::default(),
            tgtepol: Default::default(),
            degree: [0; 2],
            knots: Default::default(),
            mults: Default::default(),
            surf: None,
        }
    }

    /// `Init` with three borders. They may come in any order and direction.
    pub fn init3(&mut self, bounds: [Boundary; 3], no_check: bool) -> Result<()> {
        let mut bound = bounds;
        let (mut rev, mut order) = ([false; 3], [0, 1, 2]);
        sort_bounds(&mut bound, &mut rev, &mut self.corners[..3], &mut order)?;
        rev[2] = !rev[2];
        for (b, r) in bound.iter_mut().zip(rev) {
            b.reparametrize(0.0, 1.0, false, false, 1.0, 1.0, r)?;
        }
        // The missing border is the point between the ends of its neighbours.
        let tip = Pnt::from_xyz((bound[1].value(1.0)?.xyz() + bound[2].value(1.0)?.xyz()).multiplied(0.5));
        let t3 = bound[1].tol3d().max(bound[2].tol3d());
        let [b0, b1, b2] = bound;
        self.order = [Some(order[0]), Some(order[1]), None, Some(order[2])];
        self.start(CoonsAlgPatch::new([b0, b1, Boundary::degenerated(tip, 0.0, 1.0, t3, 10.0), b2])?)?;
        if !no_check {
            self.mig[2] = self.mig[3];
            self.check_corners(&[0, 1, 3], &[false, false, true], &rev)?;
        }
        self.corners[3] = self.corners[2];
        self.finish()
    }

    /// `Init` with four borders.
    pub fn init4(&mut self, bounds: [Boundary; 4], no_check: bool) -> Result<()> {
        let mut bound = bounds;
        let (mut rev, mut order) = ([false; 4], [0, 1, 2, 3]);
        sort_bounds(&mut bound, &mut rev, &mut self.corners, &mut order)?;
        rev[2] = !rev[2];
        rev[3] = !rev[3];
        for (b, r) in bound.iter_mut().zip(rev) {
            b.reparametrize(0.0, 1.0, false, false, 1.0, 1.0, r)?;
        }
        self.order = order.map(Some);
        self.start(CoonsAlgPatch::new(bound)?)?;
        if !no_check {
            self.check_corners(&[0, 1, 2, 3], &[false, false, true, true], &rev)?;
        }
        self.finish()
    }

    fn start(&mut self, patch: CoonsAlgPatch) -> Result<()> {
        self.mig = [1.0; 4];
        for i in 0..4 {
            if patch.bound(i).has_normals() {
                self.mig[i] = min_tangent(&patch, i)?;
            }
        }
        self.patch = Some(patch);
        Ok(())
    }

    /// `coonscnd` and `killcorners`. `at` are the sides of the patch, `nrev` says which of them run backwards.
    fn check_corners(&mut self, at: &[usize], nrev: &[bool], rev: &[bool]) -> Result<()> {
        let patch = self.patch.as_mut().ok_or(NOT_DONE)?;
        let nb = at.len();
        let bound: Vec<&Boundary> = at.iter().map(|&i| patch.bound(i)).collect();
        coons_condition(&bound, nrev, &mut self.corners[..nb], &self.mig[..nb])?;
        for i in 0..nb {
            let mut ends = [self.corners[i].is_to_kill(), self.corners[(i + 1) % nb].is_to_kill()];
            if nrev[i] {
                ends.swap(0, 1);
            }
            let [(fnul, fscal), (lnul, lscal)] = ends;
            if fnul || lnul {
                patch.bound_mut(at[i]).reparametrize(0.0, 1.0, fnul, lnul, fscal, lscal, rev[i])?;
            }
        }
        Ok(())
    }

    fn finish(&mut self) -> Result<()> {
        let patch = self.patch.as_mut().ok_or(NOT_DONE)?;
        // The fields of tangents must not change sides along a border.
        for i in 0..4 {
            self.mig[i] = 1.0;
            if patch.bound(i).has_normals() && !check_tangent(patch, i)? {
                let f1 = LawFunc::BSpFunc(mix_bnd(&mut as_linear(patch.func(0))?)?);
                let f2 = LawFunc::BSpFunc(mix_bnd(&mut as_linear(patch.func(1))?)?);
                patch.set_func(f1, f2);
                break;
            }
        }
        // Build
        for count in 0..2 {
            self.perform_approx(count)?;
        }
        self.done = true;
        self.perform_surface()
    }

    /// `SetDomain`: how far the tangent plane of a border (its number in the call of `init`) works into the surface,
    /// as a part of the way across.
    pub fn set_domain(&mut self, l: f64, border: usize) {
        for i in 0..4 {
            if self.order[i] == Some(border) {
                self.dom[i] = l.abs().min(1.0);
                return;
            }
        }
    }

    /// `ReBuild`, after calls of [`Self::set_domain`].
    pub fn rebuild(&mut self) -> Result<()> {
        if !self.done {
            return Err(Error::Failure("GeomFill_ConstrainedFilling::ReBuild Approx non faite"));
        }
        self.perform_surface()
    }

    /// `Boundary(I)`: the border at a side of the patch.
    pub fn boundary(&self, i: usize) -> Option<&Boundary> {
        self.patch.as_ref().map(|p| p.bound(i))
    }

    /// Border number `border` of the call of `init` as that left it: its parameter goes from 0 to 1, along the patch.
    pub fn given(&self, border: usize) -> Option<&Boundary> {
        let side = self.order.iter().position(|&o| o == Some(border))?;
        self.boundary(side)
    }

    pub fn surface(&self) -> Option<&BSplineSurface> {
        self.surf.as_ref()
    }

    /// `PerformApprox`: the borders `count` and `count + 2`.
    fn perform_approx(&mut self, count: usize) -> Result<()> {
        let patch = self.patch.as_ref().ok_or(NOT_DONE)?;
        let ibound = [count, count + 2];
        let ctr = ibound.map(|i| if patch.bound(i).has_normals() { 2 } else { usize::from(!patch.bound(i).is_degenerated()) });
        let nbd3 = ctr[0] + ctr[1];
        if nbd3 == 0 {
            return Ok(());
        }
        let mut tol3d = Vec::with_capacity(nbd3);
        for (&i, &c) in ibound.iter().zip(&ctr) {
            if c > 0 {
                tol3d.push(patch.bound(i).tol3d());
            }
            if c == 2 {
                tol3d.push(0.5 * self.mig[i] * patch.bound(i).tolang());
            }
        }
        let (f, l) = patch.bound(count).bounds()?;
        let mut ev = Eval { patch, ibound, ctr, failed: None };
        let app = ApproxAFunction::new(0, 0, nbd3 as i32, &[], &[], &tol3d, f, l, Shape::C1, self.degmax, self.segmax, &mut ev);
        if let Some(e) = ev.failed {
            return Err(e);
        }
        let app = app?;
        if !app.is_done() && !app.has_result() {
            // (OCCT goes on without poles and crashes.)
            return Err(NOT_DONE);
        }
        self.degree[count] = app.degree();
        self.mults[count] = app.multiplicities().to_vec();
        self.knots[count] = app.knots().to_vec();
        let mut i3d = 0;
        let mut next = || {
            i3d += 1;
            app.poles(i3d)
        };
        for (&i, &c) in ibound.iter().zip(&ctr) {
            self.curvpol[i] = if c > 0 { next() } else { vec![patch.bound(i).value(0.5 * (f + l))?; app.nb_poles() as usize] };
            self.tgtepol[i] = (c == 2).then(&mut next);
        }
        Ok(())
    }

    /// `MatchKnots`, `PerformS0`, `PerformS1` and `PerformSurface`.
    fn perform_surface(&mut self) -> Result<()> {
        let patch = self.patch.as_ref().ok_or(NOT_DONE)?;
        let (mut nk, mut nm) = (self.knots.clone(), self.mults.clone());
        let (mut ncpol, mut ntpol) = (self.curvpol.clone(), self.tgtepol.clone());
        let degree = self.degree;
        let mut ind = [nk[1].len(), 1, 1, nk[0].len()];
        for d in [1, 0] {
            // The knots along `d` belong to the borders `d` and `d + 2`; the domains of the others need knots here.
            let (e1, e2) = (1 - d, 3 - d);
            let tolk = 1.0 / (2.0 * self.knots[d].len() as f64).max(10.0);
            let addk = knots_to_add(self.dom[e1], self.dom[e2], tolk);
            if addk.is_empty() {
                continue;
            }
            let addm = vec![degree[d] - 2; addk.len()];
            let (k, m) = (&self.knots[d], &self.mults[d]);
            let Some((nbnp, nbnk)) = bsplclib::prepare_insert_knots(degree[d], false, k, m, &addk, Some(&addm), tolk, false) else {
                continue;
            };
            nk[d] = vec![0.0; nbnk as usize];
            nm[d] = vec![0; nbnk as usize];
            let mut insert = |poles: &[Pnt]| {
                let mut p = vec![Pnt::default(); nbnp as usize];
                bsplclib::insert_knots_poles(degree[d], false, poles, None, k, m, &addk, Some(&addm), &mut p, None, &mut nk[d], &mut nm[d], tolk, false);
                p
            };
            for i in [d, d + 2] {
                ncpol[i] = insert(&self.curvpol[i]);
                ntpol[i] = self.tgtepol[i].as_deref().map(&mut insert);
            }
            // (OCCT looks for the place of the new knots among the multiplicities.)
            let near = |x: f64, range: std::ops::Range<usize>| range.into_iter().find(|&i| (x - f64::from(nm[d][i - 1])).abs() < tolk);
            let n = nm[d].len();
            if self.dom[e1] != 1.0 {
                ind[e1] = near(self.dom[e1], 2..n + 1).unwrap_or(ind[e1]);
            }
            if self.dom[e2] != 1.0 {
                ind[e2] = near(1.0 - self.dom[e2], 1..n).unwrap_or(ind[e2]);
            }
        }
        let ab0 = mix_bnd_poles(degree[1], &nk[1], &nm[1], &mut as_linear(patch.func(0))?)?;
        let ab1 = mix_bnd_poles(degree[0], &nk[0], &nm[0], &mut as_linear(patch.func(1))?)?;
        let mix = |d: usize, right: bool, i: usize| mix_tgt(degree[d], &nk[d], &nm[d], right, ind[i] as i32);
        let pq = [mix(1, true, 0)?, mix(0, false, 1)?, mix(1, false, 2)?, mix(0, true, 3)?];

        let (ni, nj) = (ncpol[0].len(), ncpol[1].len());
        let mut s0 = vec![XYZ::default(); ni * nj];
        let c = [0, 1, 2, 3].map(|i| patch.corner(i).xyz());
        for i in 0..ni {
            let (a1, a3) = (ab1[i], 1.0 - ab1[i]);
            for j in 0..nj {
                let (a0, a2) = (ab0[j], 1.0 - ab0[j]);
                let mut p = ncpol[0][i].xyz().multiplied(a0);
                p += ncpol[1][j].xyz().multiplied(a1);
                p += ncpol[2][i].xyz().multiplied(a2);
                p += ncpol[3][j].xyz().multiplied(a3);
                p += c[0].multiplied(-a3 * a0);
                p += c[1].multiplied(-a0 * a1);
                p += c[2].multiplied(-a1 * a2);
                p += c[3].multiplied(-a2 * a3);
                s0[i * nj + j] = p;
            }
        }

        // What is missing to the wanted tangents along the borders.
        let first = |d: usize| f64::from(degree[d]) / (nk[d][1] - nk[d][0]);
        let last = |d: usize| f64::from(degree[d]) / (nk[d][nk[d].len() - 1] - nk[d][nk[d].len() - 2]);
        let mut nt: [Option<Vec<XYZ>>; 4] = Default::default();
        for (i, t) in ntpol.iter().enumerate() {
            let Some(t) = t else { continue };
            // OCCT writes -degree / (..), which is the same number.
            let z = -[first(1), last(0), last(1), first(0)][i];
            let at = |k: usize, step: usize| match i {
                0 => k * nj + step,
                1 => (ni - 2 + step) * nj + k,
                2 => k * nj + nj - 2 + step,
                _ => step * nj + k,
            };
            let field = t.iter().enumerate().map(|(k, t)| {
                let mut x = s0[at(k, 0)].multiplied(-1.0);
                x += s0[at(k, 1)];
                x = x.multiplied(z);
                x += t.xyz();
                x
            });
            nt[i] = Some(field.collect());
        }
        // The mixed derivatives at the corners, as the mean of both ways.
        let slope = |f: &[XYZ], at_end: bool, coef: f64| {
            let k = if at_end { f.len() - 2 } else { 0 };
            let mut x = f[k].multiplied(-1.0);
            x += f[k + 1];
            x.multiplied(coef)
        };
        let corner = |a: usize, a_end: bool, b: usize, b_end: bool| {
            let (Some(x), Some(y)) = (&nt[a], &nt[b]) else { return XYZ::default() };
            let (cx, cy) = (if a_end { last(0) } else { first(0) }, if b_end { last(1) } else { first(1) });
            (slope(x, a_end, cx) + slope(y, b_end, cy)).multiplied(0.5)
        };
        let v = [corner(0, false, 3, false), corner(0, true, 1, false), corner(2, true, 1, true), corner(2, false, 3, true)];

        let mut poles = Vec::with_capacity(ni * nj);
        for i in 0..ni {
            for j in 0..nj {
                let along = [i, j, i, j];
                let f: [Option<f64>; 4] = [0, 1, 2, 3].map(|k: usize| {
                    let x = pq[k][along[(k + 1) % 4]];
                    nt[k].as_ref().map(|_| if k == 1 || k == 2 { -x } else { x })
                });
                let mut p = XYZ::new(0.0, 0.0, 0.0);
                for k in 0..4 {
                    if let (Some(t), Some(f)) = (&nt[k], f[k]) {
                        p += t[along[k]].multiplied(f);
                    }
                }
                for (k, (a, b)) in [(3, 0), (0, 1), (1, 2), (2, 3)].into_iter().enumerate() {
                    if let (Some(a), Some(b)) = (f[a], f[b]) {
                        p += v[k].multiplied(-a * b);
                    }
                }
                poles.push(Pnt::from_xyz(s0[i * nj + j] + p));
            }
        }
        self.surf = Some(BSplineSurface::new(&poles, nj, &nk[0], &nk[1], &nm[0], &nm[1], degree[0], degree[1], false, false)?);
        Ok(())
    }

    /// `CheckTgteField`: the largest angle between the field of tangents and the tangent plane, and whether the field
    /// changes sides. None: the border prescribes nothing.
    pub fn check_tangent_field(&self, i: usize) -> Result<Option<(f64, bool)>> {
        let patch = self.patch.as_ref().ok_or(NOT_DONE)?;
        let b = patch.bound(i);
        if !b.has_normals() {
            return Ok(None);
        }
        let (mut max, mut turns, mut pmix) = (0.0, false, 0.0);
        for iu in 0..=30 {
            let uu = f64::from(iu) / 30.0;
            let vtg = TgtOnCoons { patch, ibound: i }.value(uu)?;
            let vnor = b.norm(uu)?;
            let cross = b.d1(uu)?.1.crossed(&vnor).normalized()?;
            if iu == 0 {
                pmix = vtg.dot(&cross);
            } else if pmix * vtg.dot(&cross) < 0.0 {
                turns = true;
            }
            max = larger_tilt(max, &vnor, &vtg)?;
        }
        Ok(Some((max, turns)))
    }

    /// `CheckResult`: how far the surface is from the border, and its normal from the wanted one, at 31 places.
    pub fn check_result(&self, i: usize) -> Result<BorderDeviation> {
        let b = self.boundary(i).ok_or(NOT_DONE)?;
        let s = Surface::BSpline(self.surf.clone().ok_or(NOT_DONE)?);
        let (u1, u2, v1, v2) = s.bounds();
        let (mut out, mut max) = (BorderDeviation::default(), 0.0);
        let (mut du, mut dv) = (0.0, 0.0);
        for _ in 0..=30 {
            let (u, v, w) = match i {
                0 => (u1 + du, v1, u1 + du),
                1 => (u2, v1 + dv, v1 + dv),
                2 => (u1 + du, v2, u1 + du),
                _ => (u1, v1 + dv, v1 + dv),
            };
            let d = s.d1(u, v)?;
            out.distance = d.p.distance(&b.value(w)?).max(out.distance);
            if b.has_normals() {
                let (n, wanted) = (d.d1u.crossed(&d.d1v), b.norm(w)?);
                if n.magnitude() > 1.0e-15 && wanted.magnitude() > 1.0e-15 {
                    let a = n.angle(&wanted)?.abs();
                    max = a.min((PI - a).abs()).max(max);
                }
                out.angle = Some(max);
            }
            du += (u2 - u1) / 30.0;
            dv += (v2 - v1) / 30.0;
        }
        Ok(out)
    }
}

fn larger_tilt(max: f64, normal: &Vec3, tangent: &Vec3) -> Result<f64> {
    if normal.magnitude() > 1.0e-15 && tangent.magnitude() > 1.0e-15 {
        return Ok((PI / 2.0 - normal.angle(tangent)?.abs()).abs().max(max));
    }
    Ok(max)
}

/// `CheckTgte`: whether the field of tangents stays on one side of the border.
fn check_tangent(patch: &CoonsAlgPatch, i: usize) -> Result<bool> {
    let b = patch.bound(i);
    let mut pmix = 0.0;
    for iu in 0..13 {
        let uu = f64::from(iu) * (1.0 / 12.0);
        let tgte = b.d1(uu)?.1;
        let side = TgtOnCoons { patch, ibound: i }.value(uu)?.dot(&tgte.crossed(&b.norm(uu)?));
        if iu == 0 {
            pmix = side;
        } else if pmix * side < 0.0 {
            return Ok(false);
        }
    }
    Ok(true)
}

/// `MinTgte`: the smallest length of the field of tangents.
fn min_tangent(patch: &CoonsAlgPatch, i: usize) -> Result<f64> {
    let mut min = f64::MAX;
    for iu in 0..=30 {
        let m = TgtOnCoons { patch, ibound: i }.value(0.2 + f64::from(iu) * 0.02)?.square_magnitude();
        if m < min {
            min = m;
        }
    }
    Ok(min.sqrt())
}
