// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFiDS_FilSpine.{hxx,cxx}`.

use std::ops::{Deref, DerefMut};

use occt_geomfill::law::{HLawFunction, LawComposite, LawConstant, LawFunc, LawFunction, LawS};
use occt_gp::{gp, precision, XY};
use occt_topo::{Edge, Vertex};

use super::{ChFiDSElSpine, ChFiDSSpine, HElSpine};
use crate::error::{Error, Result};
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

    /// `ComputeLaw(Els)`. Not a port yet: it joins the radii without `mklaw`, periodic contours and the neighbours of
    /// edges without a radius.
    pub fn compute_law(&self, els: &ChFiDSElSpine) -> Result<LawComposite> {
        let mut comp =
            LawComposite::with_bounds(els.first_parameter(), els.last_parameter(), occt_gp::precision::confusion());
        if self.parandrad.is_empty() {
            return Ok(comp);
        }
        let udeb = els.first_parameter();
        let ufin = els.last_parameter();
        let mut funcs: Vec<LawFunc> = Vec::new();
        for w in self.parandrad.windows(2) {
            let (p0, r0) = (w[0].x(), w[0].y());
            let (p1, r1) = (w[1].x(), w[1].y());
            if p1 <= udeb || p0 >= ufin {
                continue;
            }
            let a = p0.max(udeb);
            let b = p1.min(ufin);
            if (r0 - r1).abs() <= occt_gp::precision::confusion() {
                funcs.push(LawFunc::from_constant(LawConstant::with_values(r0, a, b)));
            } else {
                funcs.push(LawFunc::from_bspfunc(LawS::build(a, r0, b, r1)?));
            }
        }
        for f in funcs {
            comp.laws_mut().push(f);
        }
        Ok(comp)
    }

    /// `MaxRadFromSeqAndLaws()`: the largest of the radii given and of six on each law.
    pub fn max_rad_from_seq_and_laws(&self) -> Result<f64> {
        let mut max_rad = self.parandrad.iter().fold(0.0_f64, |m, p| if p.y() > m { p.y() } else { m });
        for law in &self.laws {
            let mut law = law.clone();
            let (fpar, lpar) = law.bounds()?;
            let delta = (lpar - fpar) * 0.2;
            for i in 0..=5 {
                let rad = law.value(if i == 5 { lpar } else { fpar + f64::from(i) * delta })?;
                if rad > max_rad {
                    max_rad = rad;
                }
            }
        }
        Ok(max_rad)
    }
}
