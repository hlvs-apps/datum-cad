// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFiDS_FilSpine.{hxx,cxx}`.

use std::ops::{Deref, DerefMut};

use occt_geomfill::law::{HLawFunction, LawComposite, LawConstant, LawFunc, LawFunction, LawInterpol, LawS};
use occt_gp::{elclib, gp, precision, Pnt2d, XY};
use occt_topo::{Edge, Vertex};

use super::{ChFiDSElSpine, ChFiDSSpine, HElSpine};
use crate::error::{Error, Result};
use crate::linear::std_min;
use crate::Handle;

/// The guideline of a fillet, with its radii: pairs of a parameter and a radius, and a law for each elementary spine.
#[derive(Clone, Default)]
pub struct ChFiDSFilSpine {
    spine: ChFiDSSpine,
    parandrad: Vec<XY>,
    /// In the order of `el_spines()`.
    laws: Vec<LawComposite>,
}

impl Deref for ChFiDSFilSpine {
    type Target = ChFiDSSpine;
    fn deref(&self) -> &ChFiDSSpine {
        &self.spine
    }
}

impl DerefMut for ChFiDSFilSpine {
    fn deref_mut(&mut self) -> &mut ChFiDSSpine {
        &mut self.spine
    }
}

impl ChFiDSFilSpine {
    pub fn new() -> Self {
        Self::default()
    }

    /// `ChFiDS_FilSpine(Tol)`.
    pub fn with_tol(tol: f64) -> Self {
        Self { spine: ChFiDSSpine::with_tol(tol), ..Self::default() }
    }

    /// `Reset(AllData = false)`.
    pub fn reset(&mut self, all_data: bool) -> Result<()> {
        self.spine.reset(all_data)?;
        self.laws.clear();
        if all_data {
            self.parandrad.clear();
            return Ok(());
        }
        let spinedeb = self.spine.first_parameter();
        let spinefin = self.spine.last_parameter()?;
        let (Some(&(mut first)), Some(&(mut last))) = (self.parandrad.first(), self.parandrad.last()) else {
            return Err(Error::NoSuchObject("ChFiDS_FilSpine::Reset: no radius"));
        };
        if (spinedeb - first.x()).abs() > gp::resolution() {
            first.set_x(spinedeb);
            self.parandrad.insert(0, first);
        }
        if (spinefin - last.x()).abs() > gp::resolution() {
            last.set_x(spinefin);
            self.parandrad.push(last);
        }
        if self.spine.is_periodic() {
            let r = self.parandrad.first().map(|p| p.y());
            if let (Some(r), Some(l)) = (r, self.parandrad.last_mut()) {
                l.set_y(r);
            }
        }
        Ok(())
    }

    /// `SetRadius(Radius, E)`: one radius on an edge.
    pub fn set_radius_on_edge(&mut self, radius: f64, e: &Edge) -> Result<()> {
        self.spine.splitdone = false;
        let ie = self.spine.index_of_edge(e);
        self.set_radius_at(&XY::new(0.0, radius), ie)?;
        self.set_radius_at(&XY::new(1.0, radius), ie)
    }

    /// `UnSetRadius(E)`: forgets the radii on an edge.
    pub fn unset_radius_on_edge(&mut self, e: &Edge) -> Result<()> {
        self.spine.splitdone = false;
        let ie = self.spine.index_of_edge(e);
        let uf = self.spine.first_parameter_of(ie)?;
        let ul = self.spine.last_parameter_of(ie)?;
        let last_at = |u: f64| self.parandrad.iter().rposition(|p| (p.x() - u).abs() <= gp::resolution());
        if let (Some(a), Some(b)) = (last_at(uf), last_at(ul)) {
            if a <= b {
                self.parandrad.drain(a..=b);
            }
        }
        Ok(())
    }

    /// `SetRadius(Radius, V)`: the radius at a vertex.
    pub fn set_radius_on_vertex(&mut self, radius: f64, v: &Vertex) -> Result<()> {
        let npar = self.spine.absc_vertex(v)?;
        self.set_radius_at(&XY::new(npar, radius), 0)
    }

    /// `UnSetRadius(V)`.
    pub fn unset_radius_on_vertex(&mut self, v: &Vertex) -> Result<()> {
        let npar = self.spine.absc_vertex(v)?;
        if let Some(i) = self.parandrad.iter().position(|p| p.x() == npar) {
            self.parandrad.remove(i);
        }
        Ok(())
    }

    /// `SetRadius(Radius)`: one radius for the contour.
    pub fn set_radius(&mut self, radius: f64) -> Result<()> {
        self.parandrad.clear();
        let first = XY::new(self.spine.first_parameter(), radius);
        let last = XY::new(self.spine.last_parameter()?, radius);
        self.set_radius_at(&first, 0)?;
        self.set_radius_at(&last, 0)
    }

    /// `SetRadius(UandR, IinC)`: a radius at a parameter of the contour, or for an index from 1 at a relative place on
    /// that edge.
    pub fn set_radius_at(&mut self, u_and_r: &XY, i_in_c: i32) -> Result<()> {
        let w = if i_in_c == 0 {
            u_and_r.x()
        } else {
            let uf = self.spine.first_parameter_of(i_in_c)?;
            let ul = self.spine.last_parameter_of(i_in_c)?;
            uf + u_and_r.x() * (ul - uf)
        };
        let pr = XY::new(w, u_and_r.y());
        match self.parandrad.iter().position(|p| p.x() >= w) {
            Some(i) => match self.parandrad.get_mut(i) {
                Some(p) if p.x() == w => p.set_y(u_and_r.y()),
                _ => self.parandrad.insert(i, pr),
            },
            None => self.parandrad.push(pr),
        }
        if self.spine.splitdone {
            self.compute_laws_at(w)?;
        }
        Ok(())
    }

    /// The end of `SetRadius(UandR, IinC)`: the contour is split already, so the laws at the parameter are made anew.
    fn compute_laws_at(&mut self, w: f64) -> Result<()> {
        let spines = self.spine.el_spines().to_vec();
        for (els, i) in spines.iter().zip(0..) {
            let els = els.get();
            let periodic = i == 0 && els.is_periodic();
            if periodic || (els.first_parameter() <= w && w <= els.last_parameter()) {
                let law = self.compute_law(&els)?;
                *self.laws.get_mut(i).ok_or(Error::OutOfRange("ChFiDS_FilSpine: laws"))? = law;
            }
            if periodic {
                break;
            }
        }
        Ok(())
    }

    /// `SetRadius(C, IinC)`: the C++ forgets the radii and does not keep the law.
    pub fn set_radius_law(&mut self, _c: &HLawFunction, _i_in_c: i32) {
        self.spine.splitdone = false;
        self.parandrad.clear();
    }

    /// `IsConstant()`: one radius on the whole contour.
    pub fn is_constant(&self) -> bool {
        match self.parandrad.split_first() {
            Some((r, rest)) => rest.iter().all(|p| (r.y() - p.y()).abs() <= precision::confusion()),
            None => false,
        }
    }

    /// `IsConstant(IE)`: one radius on an edge.
    pub fn is_constant_on_index(&self, ie: i32) -> Result<bool> {
        Ok(self.constant_radius(ie)?.is_some())
    }

    /// The radius of an edge, `None` when it is not constant.
    fn constant_radius(&self, ie: i32) -> Result<Option<f64>> {
        let uf = self.spine.first_parameter_of(ie)?;
        let ul = self.spine.last_parameter_of(ie)?;
        let starts = |a: &XY, b: &XY| {
            (uf - a.x()).abs() <= gp::resolution() || (a.x() < uf && uf < b.x() && b.x() - uf > gp::resolution())
        };
        let n = self.parandrad.len();
        let start = self.parandrad.windows(2).position(|w| matches!(w, [a, b] if starts(a, b)));
        let start_rad = start.and_then(|i| self.parandrad.get(i)).map_or(0.0, |p| p.y());
        // Without a start the C++ goes on behind the last pair.
        for p in self.parandrad.iter().skip(start.map_or(n, |i| i + 1).max(1)) {
            if (p.y() - start_rad).abs() > precision::confusion() {
                return Ok(None);
            }
            if (ul - p.x()).abs() <= gp::resolution() || p.x() > ul {
                break;
            }
        }
        Ok(Some(start_rad))
    }

    /// `Radius()`: an error when it is not constant.
    pub fn radius(&self) -> Result<f64> {
        match self.parandrad.first() {
            Some(p) if self.is_constant() => Ok(p.y()),
            _ => Err(Error::DomainError("Spine is not constant")),
        }
    }

    /// `Radius(IE)`: an error when it is not constant on the edge.
    pub fn radius_on_index(&self, ie: i32) -> Result<f64> {
        self.constant_radius(ie)?.ok_or(Error::DomainError("Edge is not constant"))
    }

    /// `Radius(E)`.
    pub fn radius_on_edge(&self, e: &Edge) -> Result<f64> {
        self.radius_on_index(self.spine.index_of_edge(e))
    }

    /// `AppendElSpine(Els)`: with its law.
    pub fn append_el_spine(&mut self, els: &HElSpine) -> Result<()> {
        self.spine.append_el_spine(els);
        let law = self.compute_law(&els.get())?;
        self.laws.push(law);
        Ok(())
    }

    /// `Law(Els)`: the law of an elementary spine, `None` when it is not one of this contour.
    pub fn law(&self, els: &HElSpine) -> Option<&LawComposite> {
        let i = self.spine.el_spines().iter().position(|x| Handle::is_same(x, els))?;
        self.laws.get(i)
    }

    /// `Law(Els)` to evaluate: its bounds are known only after an evaluation.
    pub fn law_mut(&mut self, els: &HElSpine) -> Option<&mut LawComposite> {
        let i = self.spine.el_spines().iter().position(|x| Handle::is_same(x, els))?;
        self.laws.get_mut(i)
    }

    /// `ChangeLaw(E)`: the elementary law on an edge where the radius is not constant.
    pub fn change_law(&mut self, e: &Edge) -> Result<&mut LawFunc> {
        if !self.spine.split_done() {
            return Err(Error::DomainError("ChFiDS_FilSpine::ChangeLaw : the limits are not up-to-date"));
        }
        let ie = self.spine.index_of_edge(e);
        if self.is_constant_on_index(ie)? {
            return Err(Error::DomainError("ChFiDS_FilSpine::ChangeLaw : no law on constant edges"));
        }
        let w = 0.5 * (self.spine.first_parameter_of(ie)? + self.spine.last_parameter_of(ie)?);
        let hsp = self.spine.el_spine_by_index(ie)?;
        let i = hsp.and_then(|h| self.spine.el_spines().iter().position(|x| Handle::is_same(x, &h)));
        let lc = i.and_then(|i| self.laws.get_mut(i)).ok_or(Error::NullObject("ChFiDS_FilSpine::ChangeLaw"))?;
        Ok(lc.change_elementary_law(w)?)
    }

    /// `ComputeLaw(Els)`: the radius along an elementary spine. Edges of constant radius give a constant; what lies between
    /// them is interpolated through the radii that are set, and joins the constants without a kink.
    pub fn compute_law(&self, els: &ChFiDSElSpine) -> Result<LawComposite> {
        let tol3d = precision::confusion();
        let mut deb = els.first_parameter();
        let mut fin = els.last_parameter();
        let (mut curdeb, mut curfin) = (deb, fin);
        let ideb = self.spine.index(deb, true)?;
        let ifin = self.spine.index(fin, false)?;
        let len = self.spine.nb_edges();
        let periodic = self.spine.is_periodic();

        // On a periodic spine the indices and the parameters go round.
        let mut spinedeb = self.spine.first_parameter();
        let mut spinefin = self.spine.last_parameter()?;
        let mut bidfin = ifin;
        if periodic && ideb > ifin && (deb < 0.0 || fin > self.spine.last_parameter_of(len)?) {
            bidfin += len;
        }
        // The edges below the elementary spine, from 1.
        let mut ind: Vec<i32> = (ideb..=bidfin).map(|i| (i - 1) % len + 1).collect();
        if ind.is_empty() {
            return Err(Error::OutOfRange("ChFiDS_FilSpine::ComputeLaw"));
        }

        let mut loi = LawComposite::new();
        let (mut rdeb, rfin);
        let mut icur = 1;
        let mut lawencours = false;
        let constant = |r: f64, a: f64, b: f64| LawFunc::from_constant(LawConstant::with_values(r, a, b));

        if els.is_periodic() {
            // The composite may start elsewhere than the spine, so that no single point lies at its origin.
            loi.set_periodic();
            let mut constant_edge = None;
            for k in 1..=len {
                if self.is_constant_on_index(k)? {
                    constant_edge = Some(k);
                    break;
                }
            }
            let Some(k) = constant_edge else {
                // No edge is constant.
                if self.parandrad.is_empty() {
                    return Err(Error::DomainError("Radius not defined"));
                }
                let mut nbp = self.parandrad.len();
                if nbp > 1 {
                    deb = self.parandrad[0].x();
                    fin = deb + self.spine.period()?;
                    if self.parandrad[nbp - 1].x() - fin < -tol3d {
                        nbp += 1;
                    }
                } else {
                    nbp += 1;
                }
                let mut pr: Vec<Pnt2d> = self.parandrad[..nbp - 1].iter().map(|p| Pnt2d::from_xy(*p)).collect();
                pr.push(Pnt2d::new(fin, pr[0].y()));
                loi.laws_mut()
                    .push(LawFunc::from_bspfunc(LawInterpol::build(&pr, true)?));
                return Ok(loi);
            };
            deb = self.spine.first_parameter_of(k)?;
            curdeb = deb;
            spinedeb = deb;
            fin = deb + self.spine.period()?;
            spinefin = fin;
            // An edge at the end that is shorter than the tolerance is not below the elementary spine. The C++ writes
            // all edges behind the end of the shorter array and never reads that.
            for (l, i) in (0..len).zip(ind.iter_mut()) {
                *i = (k + l - 1) % len + 1;
            }
            rdeb = self.radius_on_index(k)?;
            rfin = rdeb;
            icur += 1;
            curfin = self.spine.last_parameter_of(k)?;
            // One edge alone would come out of InPeriod at 0.
            if len != 1 {
                curfin = elclib::in_period(curfin, spinedeb, spinefin);
            }
            loi.laws_mut().push(constant(rdeb, curdeb, curfin));
            curdeb = curfin;
        } else {
            let last = ind[ind.len() - 1];
            let missing = |p: &'static str, q: &'static str| Error::DomainError(if periodic { p } else { q });
            // The radius at the start.
            if self.is_constant_on_index(ind[0])? {
                rdeb = self.radius_on_index(ind[0])?;
                curfin = self.spine.last_parameter_of(ind[0])?;
                if periodic {
                    curfin = elclib::in_period(curfin, spinedeb + tol3d, spinefin + tol3d);
                }
                curfin = std_min(fin, curfin);
                loi.laws_mut().push(constant(rdeb, curdeb, curfin));
                curdeb = curfin;
                icur += 1;
            } else {
                // The edge before has to be constant.
                if periodic || ind[0] > 1 {
                    let iprec = if ind[0] == 1 { len } else { ind[0] - 1 };
                    if !self.is_constant_on_index(iprec)? {
                        return Err(missing(
                            "AppendLaw : previous constant is missing!",
                            "AppendLaw : previous constant is missing",
                        ));
                    }
                    rdeb = self.radius_on_index(iprec)?;
                } else if self.parandrad.is_empty() {
                    return Err(Error::DomainError("AppendLaw : no radius on vertex"));
                } else {
                    rdeb = -1.0;
                }
                lawencours = true;
            }
            // The radius at the end.
            if self.is_constant_on_index(last)? {
                rfin = self.radius_on_index(last)?;
            } else if periodic || last < len {
                let isuiv = if last == len { 1 } else { last + 1 };
                if !self.is_constant_on_index(isuiv)? {
                    return Err(missing(
                        "AppendLaw : next constant is missing!",
                        "AppendLaw : next constant is missing",
                    ));
                }
                rfin = self.radius_on_index(isuiv)?;
            } else if self.parandrad.is_empty() {
                return Err(Error::DomainError("AppendLaw : no radius on vertex"));
            } else {
                rfin = -1.0;
            }
        }

        // The ends are known, now all edges.
        let last = ind[ind.len() - 1];
        let into_period = |w: f64| elclib::in_period(w, spinedeb + tol3d, spinefin + tol3d);
        for &cur in ind.iter().skip(icur - 1) {
            if self.is_constant_on_index(cur)? {
                let rcur = self.radius_on_index(cur)?;
                if lawencours {
                    let ends = LawEnds {
                        curdeb,
                        curfin,
                        rdeb,
                        rfin: rcur,
                    };
                    let period = periodic.then_some((spinedeb, spinefin));
                    mklaw(loi.laws_mut(), &self.parandrad, &ends, period, tol3d)?;
                    lawencours = false;
                    curdeb = curfin;
                }
                curfin = self.spine.last_parameter_of(cur)?;
                if periodic {
                    curfin = into_period(curfin);
                    // The end is wrong when the last edge goes over the origin of the periodic spine.
                    let over = cur == last && into_period(self.spine.first_parameter_of(cur)?) >= curfin;
                    curfin = if over { fin } else { std_min(fin, curfin) };
                }
                if curfin - curdeb > tol3d {
                    rdeb = rcur;
                    loi.laws_mut().push(constant(rdeb, curdeb, curfin));
                    curdeb = curfin;
                }
            } else {
                curfin = self.spine.last_parameter_of(cur)?;
                if periodic {
                    curfin = into_period(curfin);
                }
                curfin = std_min(fin, curfin);
                lawencours = true;
                if cur == last {
                    if periodic {
                        let biddeb = into_period(self.spine.first_parameter_of(cur)?);
                        curfin = into_period(self.spine.last_parameter_of(cur)?);
                        curfin = if biddeb >= curfin { fin } else { std_min(fin, curfin) };
                    } else if cur == len {
                        // The end of the spine with its extension.
                        curfin = fin;
                    }
                    let ends = LawEnds {
                        curdeb,
                        curfin,
                        rdeb,
                        rfin,
                    };
                    let period = periodic.then_some((spinedeb, spinefin));
                    mklaw(loi.laws_mut(), &self.parandrad, &ends, period, tol3d)?;
                }
            }
        }
        Ok(loi)
    }

    /// `MaxRadFromSeqAndLaws`: the greatest radius that is set, or found at six places of each law.
    pub fn max_rad_from_seq_and_laws(&self) -> Result<f64> {
        let mut max_rad = 0.0;
        for p in &self.parandrad {
            if p.y() > max_rad {
                max_rad = p.y();
            }
        }
        for (law, els) in self.laws.iter().zip(self.spine.el_spines()) {
            let mut law = law.clone();
            if law.bounds()?.0 <= -1.0e100 {
                // The bounds are known after an evaluation. Who evaluates a law here has a copy, the C++ has the law.
                law.value(els.get().first_parameter())?;
            }
            let (fpar, lpar) = law.bounds()?;
            let delta = (lpar - fpar) * 0.2;
            for i in 0..=4 {
                let rad = law.value(fpar + f64::from(i) * delta)?;
                if rad > max_rad {
                    max_rad = rad;
                }
            }
            let rad = law.value(lpar)?;
            if rad > max_rad {
                max_rad = rad;
            }
        }
        Ok(max_rad)
    }

    /// The laws of the elementary spines, in their order.
    pub fn laws(&self) -> &[LawComposite] {
        &self.laws
    }

    /// The radii that are set, sorted by parameter.
    pub fn par_and_rad(&self) -> &[XY] {
        &self.parandrad
    }
}

/// A piece of a law: its bounds and the radii at them. A negative radius is one that nobody gives.
struct LawEnds {
    curdeb: f64,
    curfin: f64,
    rdeb: f64,
    rfin: f64,
}

/// `mklaw`: the law between two places, through the radii `pr` that lie between them. With a period the parameters of the
/// radii are moved into it.
fn mklaw(res: &mut Vec<LawFunc>, pr: &[XY], ends: &LawEnds, period: Option<(f64, f64)>, tol3d: f64) -> Result<()> {
    let LawEnds {
        curdeb,
        curfin,
        rdeb,
        rfin,
    } = *ends;
    let mut npr: Vec<XY> = Vec::new();
    let (mut rad, mut raf) = (rdeb, rfin);
    let mut point_at_start = false;
    let mut point_at_end = false;
    for cur in pr {
        let mut wcur = cur.x();
        if let Some((deb, fin)) = period {
            wcur = elclib::in_period(wcur, deb, fin);
        }
        if curdeb - tol3d <= wcur && wcur <= curfin + tol3d {
            if wcur - curdeb < tol3d {
                point_at_start = true;
                if rdeb < 0.0 {
                    rad = cur.y();
                }
                npr.push(XY::new(curdeb, rad));
            } else if curfin - wcur < tol3d {
                point_at_end = true;
                if rfin < 0.0 {
                    raf = cur.y();
                }
                npr.push(XY::new(curfin, raf));
            } else {
                npr.push(XY::new(wcur, cur.y()));
            }
        }
    }
    if npr.is_empty() {
        if rdeb < 0.0 && rfin < 0.0 {
            return Err(Error::DomainError("Impossible to create the law"));
        } else if rdeb < 0.0 || rfin < 0.0 {
            let r = if rfin < 0.0 { rdeb } else { rfin };
            res.push(LawFunc::from_constant(LawConstant::with_values(r, curdeb, curfin)));
        } else {
            res.push(LawFunc::from_bspfunc(LawS::build(curdeb, rdeb, curfin, rfin)?));
        }
        return Ok(());
    }
    if !point_at_start && rdeb >= 0.0 {
        npr.push(XY::new(curdeb, rdeb));
    }
    if !point_at_end && rfin >= 0.0 {
        npr.push(XY::new(curfin, rfin));
    }
    // Sorted by the exchanges of the C++, which decide the order of equal parameters.
    for i in 0..npr.len() {
        for j in i + 1..npr.len() {
            if npr[i].x() > npr[j].x() {
                npr.swap(i, j);
            }
        }
    }
    // Of two points at one place the second stays.
    let mut i = 0;
    while i + 1 < npr.len() {
        occt_parallel::tick();
        if (npr[i].x() - npr[i + 1].x()).abs() < tol3d {
            npr.remove(i);
        } else {
            i += 1;
        }
    }
    let (first, last) = (npr[0], npr[npr.len() - 1]);
    if rad < 0.0 {
        res.push(LawFunc::from_constant(LawConstant::with_values(
            first.y(),
            curdeb,
            first.x(),
        )));
    }
    if npr.len() > 1 {
        let tpr: Vec<Pnt2d> = npr.iter().map(|p| Pnt2d::from_xy(*p)).collect();
        res.push(LawFunc::from_bspfunc(LawInterpol::build_with_slopes(
            &tpr, 0.0, 0.0, false,
        )?));
    }
    if raf < 0.0 {
        res.push(LawFunc::from_constant(LawConstant::with_values(
            last.y(),
            last.x(),
            curfin,
        )));
    }
    Ok(())
}
