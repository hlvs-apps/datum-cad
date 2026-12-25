// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! Port of OCCT 8.0.2 `ModelingAlgorithms/TKFillet/ChFiDS/`:
//! `ChFiDS_Spine.{hxx,lxx,cxx}`, `ChFiDS_FilSpine.{hxx,cxx}`, and `ChFiDS_ChamfSpine.{hxx,cxx}`.

use std::sync::Arc;

use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepbuilder2::gcpnts::{AbscissaPoint, GcCurve, PolyFacts};
use occt_geom::{CurveType, GeomCurve, Shape as GeomAbsShape};
use occt_geomfill::law::{LawComposite, LawConstant, LawFunc, LawFunction, LawInterpol, LawS};
use occt_gp::{elclib, gp, precision, Circ, Dir, Lin, Pnt, Pnt2d, Vec3, XY};
use occt_topo::{top_exp, Edge, Orientation, Vertex};

use crate::chfids::{ChFiDSElSpine, ChamfMethod, ChamfMode, ErrorStatus, State, TypeOfConcavity};
use crate::error::{Error, Result};
use crate::linear::{std_max, std_min};

const NO_CURVE: Error = Error::NullObject("ChFiDS_Spine: Load comes first");

/// Private wrapper implementing `GcCurve` for `BRepAdaptorCurve`.
struct BRepCurveRef<'a>(&'a BRepAdaptorCurve);

impl GcCurve for BRepCurveRef<'_> {
    const IS_3D: bool = true;
    fn first_parameter(&self) -> f64 {
        self.0.first_parameter()
    }
    fn last_parameter(&self) -> f64 {
        self.0.last_parameter()
    }
    fn get_type(&self) -> CurveType {
        self.0.get_type()
    }
    fn nb_intervals(&self, s: GeomAbsShape) -> occt_brepbuilder2::Result<i32> {
        Ok(self.0.nb_intervals(s)?)
    }
    fn intervals(&self, s: GeomAbsShape) -> occt_brepbuilder2::Result<Vec<f64>> {
        Ok(self.0.intervals(s)?)
    }
    fn resolution(&self, r: f64) -> occt_brepbuilder2::Result<f64> {
        Ok(self.0.resolution(r)?)
    }
    fn is_periodic(&self) -> occt_brepbuilder2::Result<bool> {
        Ok(self.0.is_periodic()?)
    }
    fn is_rational(&self) -> occt_brepbuilder2::Result<bool> {
        Ok(self.0.is_rational()?)
    }
    fn degree(&self) -> occt_brepbuilder2::Result<i32> {
        Ok(self.0.degree()?)
    }
    fn nb_poles(&self) -> occt_brepbuilder2::Result<i32> {
        Ok(self.0.nb_poles()?)
    }
    fn circle_radius(&self) -> occt_brepbuilder2::Result<f64> {
        Ok(self.0.circle()?.radius())
    }
    fn d0(&self, u: f64) -> occt_brepbuilder2::Result<Pnt> {
        Ok(self.0.d0(u)?)
    }
    fn d1(&self, u: f64) -> occt_brepbuilder2::Result<(Pnt, Vec3)> {
        let r = self.0.d1(u)?;
        Ok((r.p, r.d1))
    }
    fn d2(&self, u: f64) -> occt_brepbuilder2::Result<(Pnt, Vec3, Vec3)> {
        let r = self.0.d2(u)?;
        Ok((r.p, r.d1, r.d2))
    }
    fn dn(&self, u: f64, n: i32) -> occt_brepbuilder2::Result<Vec3> {
        Ok(self.0.dn(u, n)?)
    }
    fn bezier_facts(&self) -> occt_brepbuilder2::Result<PolyFacts> {
        let b = self.0.bezier()?;
        Ok(PolyFacts {
            nb_poles: b.nb_poles(),
            degree: b.degree(),
            rational: b.is_rational(),
            first_parameter: 0.0,
        })
    }
    fn bspline_facts(&self) -> occt_brepbuilder2::Result<PolyFacts> {
        let b = self.0.bspline()?;
        Ok(PolyFacts {
            nb_poles: b.nb_poles(),
            degree: b.degree(),
            rational: b.is_rational(),
            first_parameter: b.knots()[0],
        })
    }
    fn bezier_dn(&self, u: f64, n: i32) -> occt_brepbuilder2::Result<Vec3> {
        Ok(self.0.bezier()?.dn(u, n)?)
    }
    fn bspline_dn(&self, u: f64, n: i32) -> occt_brepbuilder2::Result<Vec3> {
        Ok(self.0.bspline()?.dn(u, n)?)
    }
}

/// Port of `ChFiDS_Spine`.
#[derive(Clone)]
pub struct ChFiDSSpine {
    my_curve: Option<BRepAdaptorCurve>,
    spine: Vec<Edge>,
    abscissa: Vec<f64>,
    elspines: Vec<Arc<ChFiDSElSpine>>,
    offset_elspines: Vec<Arc<ChFiDSElSpine>>,
    pub splitdone: bool,
    pub my_mode: ChamfMode,
    indexofcurve: usize,
    my_type_of_concavity: TypeOfConcavity,
    first_state: State,
    last_state: State,
    tolesp: f64,
    firstparam: f64,
    lastparam: f64,
    firstprolon: bool,
    lastprolon: bool,
    // `firstistgt` and `lastistgt` of the C++ are set by nobody.
    firsttgtpar: f64,
    lasttgtpar: f64,
    hasfirsttgt: bool,
    haslasttgt: bool,
    firstori: Pnt,
    lastori: Pnt,
    firsttgt: Vec3,
    lasttgt: Vec3,
    valref: f64,
    hasref: bool,
    errorstate: ErrorStatus,
}

impl Default for ChFiDSSpine {
    fn default() -> Self {
        Self::with_tol(precision::confusion())
    }
}

impl ChFiDSSpine {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn with_tol(tol: f64) -> Self {
        Self {
            my_curve: None,
            spine: Vec::new(),
            abscissa: Vec::new(),
            elspines: Vec::new(),
            offset_elspines: Vec::new(),
            splitdone: false,
            my_mode: ChamfMode::ClassicChamfer,
            indexofcurve: 0,
            my_type_of_concavity: TypeOfConcavity::Other,
            first_state: State::OnSame,
            last_state: State::OnSame,
            tolesp: tol,
            firstparam: 0.0,
            lastparam: 0.0,
            firstprolon: false,
            lastprolon: false,
            firsttgtpar: 0.0,
            lasttgtpar: 0.0,
            hasfirsttgt: false,
            haslasttgt: false,
            firstori: Pnt::default(),
            lastori: Pnt::default(),
            firsttgt: Vec3::default(),
            lasttgt: Vec3::default(),
            valref: 0.0,
            hasref: false,
            errorstate: ErrorStatus::Ok,
        }
    }

    pub fn set_edges(&mut self, e: Edge) {
        self.spine.push(e);
    }

    pub fn put_in_first(&mut self, e: Edge) {
        self.spine.insert(0, e);
    }

    pub fn nb_edges(&self) -> usize {
        self.spine.len()
    }

    /// `Edges(I)`, from 1.
    pub fn edges(&self, i: usize) -> Result<&Edge> {
        i.checked_sub(1)
            .and_then(|k| self.spine.get(k))
            .ok_or(Error::OutOfRange("ChFiDS_Spine::Edges"))
    }

    /// `abscissa->Value(I)`: the length up to the end of an edge, from 1.
    fn abscissa_at(&self, i: usize) -> Result<f64> {
        i.checked_sub(1)
            .and_then(|k| self.abscissa.get(k))
            .copied()
            .ok_or(Error::OutOfRange("ChFiDS_Spine: abscissa"))
    }

    fn is_reversed(&self, i: usize) -> Result<bool> {
        Ok(self.edges(i)?.orientation() == Orientation::Reversed)
    }

    pub fn set_first_status(&mut self, s: State) {
        self.first_state = s;
    }

    pub fn set_last_status(&mut self, s: State) {
        self.last_state = s;
    }

    pub fn first_status(&self) -> State {
        self.first_state
    }

    pub fn last_status(&self) -> State {
        self.last_state
    }

    pub fn set_type_of_concavity(&mut self, t: TypeOfConcavity) {
        self.my_type_of_concavity = t;
    }

    pub fn type_of_concavity(&self) -> TypeOfConcavity {
        self.my_type_of_concavity
    }

    pub fn mode(&self) -> ChamfMode {
        self.my_mode
    }

    pub fn append_el_spine(&mut self, els: Arc<ChFiDSElSpine>) {
        self.elspines.push(els);
    }

    pub fn append_offset_el_spine(&mut self, els: Arc<ChFiDSElSpine>) {
        self.offset_elspines.push(els);
    }

    pub fn el_spine_by_param(&self, w: f64) -> Option<Arc<ChFiDSElSpine>> {
        if self.elspines.len() == 1 {
            return Some(self.elspines[0].clone());
        }
        for cur in &self.elspines {
            if cur.first_parameter() <= w && w <= cur.last_parameter() {
                return Some(cur.clone());
            }
        }
        None
    }

    /// `ElSpine(IE)`: the elementary spine over the middle of an edge.
    pub fn el_spine_by_index(&self, ie: usize) -> Result<Option<Arc<ChFiDSElSpine>>> {
        let mut wmil = 0.5 * (self.first_parameter_of(ie)? + self.last_parameter_of(ie)?);
        if self.is_periodic() {
            wmil = elclib::in_period(wmil, self.first_parameter(), self.last_parameter());
        }
        Ok(self.el_spine_by_param(wmil))
    }

    /// `ElSpine(E)`.
    pub fn el_spine_by_edge(&self, e: &Edge) -> Result<Option<Arc<ChFiDSElSpine>>> {
        self.el_spine_by_index(self.index_of_edge(e))
    }

    pub fn change_el_spines(&mut self) -> &mut Vec<Arc<ChFiDSElSpine>> {
        &mut self.elspines
    }

    pub fn change_offset_el_spines(&mut self) -> &mut Vec<Arc<ChFiDSElSpine>> {
        &mut self.offset_elspines
    }

    pub fn set_split_done(&mut self, b: bool) {
        self.splitdone = b;
    }

    pub fn split_done(&self) -> bool {
        self.splitdone
    }

    /// `Reset(AllData)`: the elementary spines go, and with `all_data` the extensions too.
    pub fn reset(&mut self, all_data: bool) {
        self.splitdone = false;
        self.elspines.clear();
        if all_data {
            self.firstparam = 0.0;
            self.lastparam = self.total_length();
            self.firstprolon = false;
            self.lastprolon = false;
        }
    }

    /// `abscissa->Value(abscissa->Upper())`: 0 before `load`, where the C++ has a null handle.
    fn total_length(&self) -> f64 {
        self.abscissa.last().copied().unwrap_or(0.0)
    }

    pub fn first_parameter(&self) -> f64 {
        if self.firstprolon {
            self.firstparam
        } else {
            0.0
        }
    }

    pub fn last_parameter(&self) -> f64 {
        if self.lastprolon {
            self.lastparam
        } else {
            self.total_length()
        }
    }

    pub fn set_first_parameter(&mut self, par: f64) {
        self.firstprolon = true;
        self.firstparam = par;
    }

    pub fn set_last_parameter(&mut self, par: f64) {
        self.lastprolon = true;
        self.lastparam = par;
    }

    /// `FirstParameter(IndexSpine)`: the start of an edge.
    pub fn first_parameter_of(&self, index_spine: usize) -> Result<f64> {
        if index_spine == 1 {
            return Ok(0.0);
        }
        self.abscissa_at(index_spine.wrapping_sub(1))
    }

    /// `LastParameter(IndexSpine)`: the end of an edge.
    pub fn last_parameter_of(&self, index_spine: usize) -> Result<f64> {
        self.abscissa_at(index_spine)
    }

    /// `Length(IndexSpine)`: the length of an edge.
    pub fn length(&self, index_spine: usize) -> Result<f64> {
        if index_spine == 1 {
            return self.abscissa_at(1);
        }
        Ok(self.abscissa_at(index_spine)? - self.abscissa_at(index_spine.wrapping_sub(1))?)
    }

    pub fn is_periodic(&self) -> bool {
        self.first_state == State::Closed
    }

    pub fn is_closed(&self) -> bool {
        self.first_vertex().is_same(&self.last_vertex())
    }

    pub fn first_vertex(&self) -> Vertex {
        let Some(e) = self.spine.first() else {
            return Vertex::default();
        };
        if e.orientation() == Orientation::Forward {
            top_exp::first_vertex(e, false)
        } else {
            top_exp::last_vertex(e, false)
        }
    }

    pub fn last_vertex(&self) -> Vertex {
        let Some(e) = self.spine.last() else {
            return Vertex::default();
        };
        if e.orientation() == Orientation::Forward {
            top_exp::last_vertex(e, false)
        } else {
            top_exp::first_vertex(e, false)
        }
    }

    /// `Absc(V)`: where a vertex lies on the spine, -1 when it does not.
    pub fn absc_vertex(&self, v: &Vertex) -> Result<f64> {
        for (k, e) in self.spine.iter().enumerate() {
            let i = k + 1;
            let (d, f) = top_exp::vertices(e, false);
            let (forward, reversed) = (Orientation::Forward, Orientation::Reversed);
            if d.is_same(v) && e.orientation() == forward {
                return self.first_parameter_of(i);
            }
            if d.is_same(v) && e.orientation() == reversed {
                return self.last_parameter_of(i);
            }
            if f.is_same(v) && e.orientation() == forward {
                return self.last_parameter_of(i);
            }
            if f.is_same(v) && e.orientation() == reversed {
                return self.first_parameter_of(i);
            }
        }
        Ok(-1.0)
    }

    pub fn period(&self) -> Result<f64> {
        if !self.is_periodic() {
            return Err(Error::Failure("Non-periodic Spine"));
        }
        Ok(self.total_length())
    }

    pub fn resolution(&self, r3d: f64) -> f64 {
        r3d
    }

    /// `SetFirstTgt(W)`: before `w` the spine goes on along its tangent.
    pub fn set_first_tgt(&mut self, w: f64) -> Result<()> {
        if self.is_periodic() {
            return Err(Error::Failure("No extension by tangent on periodic contours"));
        }
        // Without the flag `d1` gives the point of the edge, also when there is an extension already.
        self.hasfirsttgt = false;
        (self.firstori, self.firsttgt) = self.d1(w)?;
        self.hasfirsttgt = true;
        self.firsttgtpar = w;
        Ok(())
    }

    /// `SetLastTgt(W)`: behind `w` the spine goes on along its tangent.
    pub fn set_last_tgt(&mut self, w: f64) -> Result<()> {
        if self.is_periodic() {
            return Err(Error::Failure("No extension by tangent periodic contours"));
        }
        self.haslasttgt = false;
        (self.lastori, self.lasttgt) = self.d1(w)?;
        self.haslasttgt = true;
        self.lasttgtpar = w;
        Ok(())
    }

    pub fn has_first_tgt(&self) -> bool {
        self.hasfirsttgt
    }

    pub fn has_last_tgt(&self) -> bool {
        self.haslasttgt
    }

    pub fn set_reference_param(&mut self, w: f64) {
        self.hasref = true;
        self.valref = if self.is_periodic() {
            elclib::in_period(w, 0.0, self.total_length())
        } else {
            w
        };
    }

    /// `SetReference(I)`: the middle of an edge.
    pub fn set_reference_index(&mut self, i: usize) -> Result<()> {
        self.hasref = true;
        self.valref = if i == 1 {
            self.abscissa_at(1)? * 0.5
        } else {
            (self.abscissa_at(i)? + self.abscissa_at(i.wrapping_sub(1))?) * 0.5
        };
        Ok(())
    }

    pub fn unset_reference(&mut self) {
        self.hasref = false;
    }

    pub fn index(&self, w: f64, forward: bool) -> usize {
        let len = self.abscissa.len();
        let last = self.total_length();
        let t = std_max(self.tolesp, precision::confusion());
        let mut par = w;
        if self.is_periodic() && par.abs() >= t && (par - last).abs() >= t {
            par = elclib::in_period(par, 0.0, last);
        }
        let mut f = 0.0;
        let mut l = 0.0;
        let mut ind = 1;
        for i in 1..=len {
            ind = i;
            f = l;
            l = self.abscissa[i - 1];
            if par < l || i == len {
                break;
            }
        }
        if forward && ind < len && (par - l).abs() < t {
            ind += 1;
        } else if !forward && ind > 1 && (par - f).abs() < t {
            ind -= 1;
        } else if forward && self.is_periodic() && ind == len && (par - l).abs() < t {
            ind = 1;
        } else if !forward && self.is_periodic() && ind == 1 && (par - f).abs() < t {
            ind = len;
        }
        ind
    }

    pub fn index_of_edge(&self, e: &Edge) -> usize {
        for (i, sp_e) in self.spine.iter().enumerate() {
            if e.is_same(sp_e) {
                return i + 1;
            }
        }
        0
    }

    pub fn load(&mut self) -> Result<()> {
        let len = self.spine.len();
        self.abscissa = Vec::with_capacity(len);
        let mut a1 = 0.0;
        for e in &self.spine {
            let c = BRepAdaptorCurve::new(e)?;
            let l = AbscissaPoint::length_all(&BRepCurveRef(&c), None)?;
            a1 += l;
            self.abscissa.push(a1);
        }
        self.indexofcurve = 1;
        self.my_curve = Some(BRepAdaptorCurve::new(self.edges(1)?)?);

        let umin = self.first_parameter();
        let umax = self.last_parameter();
        let new_tolesp = 5.0e-5 * (umax - umin);
        if self.tolesp > new_tolesp {
            self.tolesp = new_tolesp;
        }
        Ok(())
    }

    pub fn set_current(&mut self, index: usize) -> Result<()> {
        if index != self.indexofcurve {
            self.indexofcurve = index;
            self.my_curve = Some(BRepAdaptorCurve::new(self.edges(index)?)?);
        }
        Ok(())
    }

    pub fn current_elementary_spine(&mut self, index: usize) -> Result<&BRepAdaptorCurve> {
        self.set_current(index)?;
        self.my_curve.as_ref().ok_or(NO_CURVE)
    }

    pub fn absc_u(&mut self, u: f64) -> Result<f64> {
        let idx = self.indexofcurve;
        self.absc_u_on(u, idx)
    }

    pub fn absc_u_on(&mut self, u: f64, i: usize) -> Result<f64> {
        self.set_current(i)?;
        let c = self.my_curve.as_ref().ok_or(NO_CURVE)?;
        let mut l = self.first_parameter_of(i)?;
        if self.is_reversed(i)? {
            l += AbscissaPoint::length(&BRepCurveRef(c), u, c.last_parameter(), None)?;
        } else {
            l += AbscissaPoint::length(&BRepCurveRef(c), c.first_parameter(), u, None)?;
        }
        Ok(l)
    }

    pub fn parameter(&mut self, abs_c: f64, oriented: bool) -> Result<f64> {
        let len = self.abscissa.len();
        let mut idx = 1;
        while idx < len {
            if abs_c < self.abscissa[idx - 1] {
                break;
            }
            idx += 1;
        }
        self.parameter_on(idx, abs_c, oriented)
    }

    pub fn parameter_on(&mut self, index: usize, abs_c: f64, oriented: bool) -> Result<f64> {
        self.set_current(index)?;
        let c = self.my_curve.as_ref().ok_or(NO_CURVE)?;
        let or = self.edges(index)?.orientation();
        let l = if or == Orientation::Reversed {
            self.abscissa_at(index)? - abs_c
        } else if index == 1 {
            abs_c
        } else {
            abs_c - self.abscissa_at(index - 1)?
        };
        let t = l / self.length(index)?;
        let uapp = (1.0 - t) * c.first_parameter() + t * c.last_parameter();
        let gcp = AbscissaPoint::with_guess(&BRepCurveRef(c), l, c.first_parameter(), uapp)?;
        let mut u = gcp.parameter()?;
        if or == Orientation::Reversed && oriented {
            u = (c.last_parameter() + c.first_parameter()) - u;
        }
        Ok(u)
    }

    pub fn prepare(&self, l: &mut f64) -> Result<i32> {
        let tol = std_max(self.tolesp, precision::confusion());
        let len = self.abscissa.len();
        let last = self.total_length();
        if self.is_periodic() && l.abs() >= tol && (*l - last).abs() >= tol {
            *l = elclib::in_period(*l, 0.0, last);
        }
        let mut ind: i32;
        if self.hasfirsttgt && *l <= self.firsttgtpar {
            if self.hasref && self.valref >= *l && (*l - self.firsttgtpar).abs() <= tol {
                ind = self.index(*l, true) as i32;
            } else {
                ind = -1;
                *l -= self.firsttgtpar;
            }
        } else if *l <= 0.0 {
            ind = 1;
        } else if self.haslasttgt && *l >= self.lasttgtpar {
            if self.hasref && self.valref <= *l && (*l - self.lasttgtpar).abs() <= tol {
                ind = self.index(*l, true) as i32;
            } else {
                ind = (len + 1) as i32;
                *l -= self.lasttgtpar;
            }
        } else if *l >= last {
            ind = len as i32;
        } else {
            ind = 1;
            while (ind as usize) < len {
                if *l < self.abscissa[ind as usize - 1] {
                    break;
                }
                ind += 1;
            }
            if self.hasref {
                if *l >= self.valref && ind != 1 {
                    if (*l - self.abscissa[ind as usize - 2]).abs() <= precision::confusion() {
                        ind -= 1;
                    }
                } else if *l <= self.valref
                    && (ind as usize) != len
                    && (*l - self.abscissa[ind as usize - 1]).abs() <= precision::confusion()
                {
                    ind += 1;
                }
            }
        }
        if ind >= 1 && (ind as usize) <= len {
            let ui = ind as usize;
            if self.is_reversed(ui)? {
                *l = self.abscissa[ui - 1] - *l;
            } else if ui != 1 {
                *l -= self.abscissa[ui - 2];
            }
        }
        Ok(ind)
    }

    pub fn value(&mut self, abs_c: f64) -> Result<Pnt> {
        let mut l = abs_c;
        let index = self.prepare(&mut l)?;
        if index == -1 {
            return Ok(Pnt::from_xyz(
                self.firstori.xyz().added(self.firsttgt.xyz().multiplied(l)),
            ));
        } else if index == (self.abscissa.len() + 1) as i32 {
            return Ok(Pnt::from_xyz(
                self.lastori.xyz().added(self.lasttgt.xyz().multiplied(l)),
            ));
        }
        let ui = index as usize;
        self.set_current(ui)?;
        let c = self.my_curve.as_ref().ok_or(NO_CURVE)?;
        let t = l / self.length(ui)?;
        let uapp = (1.0 - t) * c.first_parameter() + t * c.last_parameter();
        let gcp = AbscissaPoint::with_guess(&BRepCurveRef(c), l, c.first_parameter(), uapp)?;
        Ok(c.d0(gcp.parameter()?)?)
    }

    pub fn d0(&mut self, abs_c: f64) -> Result<Pnt> {
        self.value(abs_c)
    }

    pub fn d1(&mut self, abs_c: f64) -> Result<(Pnt, Vec3)> {
        let mut l = abs_c;
        let index = self.prepare(&mut l)?;
        if index == -1 {
            let p = Pnt::from_xyz(self.firstori.xyz().added(self.firsttgt.xyz().multiplied(l)));
            return Ok((p, self.firsttgt));
        } else if index == (self.abscissa.len() + 1) as i32 {
            let p = Pnt::from_xyz(self.lastori.xyz().added(self.lasttgt.xyz().multiplied(l)));
            return Ok((p, self.lasttgt));
        }
        let ui = index as usize;
        self.set_current(ui)?;
        let c = self.my_curve.as_ref().ok_or(NO_CURVE)?;
        let t = l / self.length(ui)?;
        let uapp = (1.0 - t) * c.first_parameter() + t * c.last_parameter();
        let gcp = AbscissaPoint::with_guess(&BRepCurveRef(c), l, c.first_parameter(), uapp)?;
        let occt_geom::CurveD1 { p, d1: mut v1 } = c.d1(gcp.parameter()?)?;
        let mut d1 = 1.0 / v1.magnitude();
        if self.is_reversed(ui)? {
            d1 = -d1;
        }
        v1.multiply(d1);
        Ok((p, v1))
    }

    pub fn d2(&mut self, abs_c: f64) -> Result<(Pnt, Vec3, Vec3)> {
        let mut l = abs_c;
        let index = self.prepare(&mut l)?;
        if index == -1 {
            let p = Pnt::from_xyz(self.firstori.xyz().added(self.firsttgt.xyz().multiplied(l)));
            return Ok((p, self.firsttgt, Vec3::default()));
        } else if index == (self.abscissa.len() + 1) as i32 {
            let p = Pnt::from_xyz(self.lastori.xyz().added(self.lasttgt.xyz().multiplied(l)));
            return Ok((p, self.lasttgt, Vec3::default()));
        }
        let ui = index as usize;
        self.set_current(ui)?;
        let c = self.my_curve.as_ref().ok_or(NO_CURVE)?;
        let t = l / self.length(ui)?;
        let uapp = (1.0 - t) * c.first_parameter() + t * c.last_parameter();
        let gcp = AbscissaPoint::with_guess(&BRepCurveRef(c), l, c.first_parameter(), uapp)?;
        let occt_geom::CurveD2 {
            p,
            d1: mut v1,
            d2: mut v2,
        } = c.d2(gcp.parameter()?)?;
        let n1_sq = v1.square_magnitude();
        let d2 = -(v1.dot(&v2)) * (1.0 / n1_sq) * (1.0 / n1_sq);
        v2.multiply(1.0 / n1_sq);
        let n1 = n1_sq.sqrt();
        v2 = v2.added(&v1.multiplied(d2));
        let mut d1 = 1.0 / n1;
        if self.is_reversed(ui)? {
            d1 = -d1;
        }
        v1.multiply(d1);
        Ok((p, v1, v2))
    }

    pub fn curve_type(&self) -> CurveType {
        self.my_curve.as_ref().map_or(CurveType::OtherCurve, |c| c.get_type())
    }

    pub fn line(&self) -> Result<Lin> {
        let c = self.my_curve.as_ref().ok_or(NO_CURVE)?;
        let mut ll = c.line()?;
        if self.is_reversed(self.indexofcurve)? {
            ll.reverse();
            ll.set_location(c.d0(c.last_parameter())?);
        } else {
            ll.set_location(c.d0(c.first_parameter())?);
        }
        Ok(ll)
    }

    pub fn circle(&self) -> Result<Circ> {
        let c = self.my_curve.as_ref().ok_or(NO_CURVE)?;
        let circ = c.circle()?;
        let ac = circ.position();
        let (dc, zz) = if self.is_reversed(self.indexofcurve)? {
            let pt = c.d0(c.last_parameter())?;
            (
                Dir::from_vec(Vec3::from_points(ac.location(), &pt))?,
                ac.direction().reversed(),
            )
        } else {
            let pt = c.d0(c.first_parameter())?;
            (Dir::from_vec(Vec3::from_points(ac.location(), &pt))?, *ac.direction())
        };
        let a = occt_gp::Ax2::new(*ac.location(), zz, dc)?;
        Ok(Circ::new(a, circ.radius())?)
    }

    pub fn set_error_status(&mut self, state: ErrorStatus) {
        self.errorstate = state;
    }

    pub fn error_status(&self) -> ErrorStatus {
        self.errorstate
    }
}

/// Port of `ChFiDS_FilSpine`: the spine of a fillet with its radii.
#[derive(Clone, Default)]
pub struct ChFiDSFilSpine {
    pub spine: ChFiDSSpine,
    /// Parameter and radius, sorted by parameter.
    parandrad: Vec<XY>,
    /// One law for each elementary spine.
    laws: Vec<LawComposite>,
}

impl ChFiDSFilSpine {
    pub fn new() -> Self {
        Self::default()
    }

    /// `ChFiDS_FilSpine(Tol)`.
    pub fn with_tol(tol: f64) -> Self {
        Self {
            spine: ChFiDSSpine::with_tol(tol),
            parandrad: Vec::new(),
            laws: Vec::new(),
        }
    }

    /// `Reset(AllData)`: without `all_data` the radii stay and are carried on to both ends of the spine.
    pub fn reset(&mut self, all_data: bool) {
        self.spine.reset(all_data);
        self.laws.clear();
        if all_data {
            self.parandrad.clear();
            return;
        }
        let spinedeb = self.spine.first_parameter();
        let spinefin = self.spine.last_parameter();
        // The C++ reads the ends of the list even when it is empty.
        let (Some(mut first), Some(mut last)) = (self.parandrad.first().copied(), self.parandrad.last().copied())
        else {
            return;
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
            let r0 = self.parandrad[0].y();
            if let Some(l) = self.parandrad.last_mut() {
                l.set_y(r0);
            }
        }
    }

    /// `SetRadius(Radius, E)`: constant on an edge.
    pub fn set_radius_on_edge(&mut self, radius: f64, e: &Edge) -> Result<()> {
        self.spine.splitdone = false;
        let ie = self.spine.index_of_edge(e);
        self.set_radius_xy(XY::new(0.0, radius), ie)?;
        self.set_radius_xy(XY::new(1.0, radius), ie)
    }

    /// `UnSetRadius(E)`.
    pub fn unset_radius_on_edge(&mut self, e: &Edge) -> Result<()> {
        self.spine.splitdone = false;
        let ie = self.spine.index_of_edge(e);
        let uf = self.spine.first_parameter_of(ie)?;
        let ul = self.spine.last_parameter_of(ie)?;
        let mut ifirst = None;
        let mut ilast = None;
        for (i, pr) in self.parandrad.iter().enumerate() {
            if (pr.x() - uf).abs() <= gp::resolution() {
                ifirst = Some(i);
            }
            if (pr.x() - ul).abs() <= gp::resolution() {
                ilast = Some(i);
            }
        }
        if let (Some(a), Some(b)) = (ifirst, ilast) {
            if a <= b {
                self.parandrad.drain(a..=b);
            }
        }
        Ok(())
    }

    /// `SetRadius(Radius, V)`: the radius at a vertex.
    pub fn set_radius_on_vertex(&mut self, radius: f64, v: &Vertex) -> Result<()> {
        let npar = self.spine.absc_vertex(v)?;
        self.set_radius_xy(XY::new(npar, radius), 0)
    }

    /// `UnSetRadius(V)`.
    pub fn unset_radius_on_vertex(&mut self, v: &Vertex) -> Result<()> {
        let npar = self.spine.absc_vertex(v)?;
        if let Some(i) = self.parandrad.iter().position(|pr| pr.x() == npar) {
            self.parandrad.remove(i);
        }
        Ok(())
    }

    /// `SetRadius(Radius)`: constant on the whole spine.
    pub fn set_radius_const(&mut self, radius: f64) -> Result<()> {
        self.parandrad.clear();
        let first = XY::new(self.spine.first_parameter(), radius);
        let last = XY::new(self.spine.last_parameter(), radius);
        self.set_radius_xy(first, 0)?;
        self.set_radius_xy(last, 0)
    }

    /// `SetRadius(UandR, IinC)`: a radius at a parameter of the spine, or with `i_in_c` at a place from 0 to 1 on that
    /// edge. When the spine is split already, the law there is computed again.
    pub fn set_radius_xy(&mut self, u_and_r: XY, i_in_c: usize) -> Result<()> {
        let w = if i_in_c == 0 {
            u_and_r.x()
        } else {
            let uf = self.spine.first_parameter_of(i_in_c)?;
            let ul = self.spine.last_parameter_of(i_in_c)?;
            uf + u_and_r.x() * (ul - uf)
        };
        match self.parandrad.iter().position(|p| p.x() >= w) {
            Some(i) if self.parandrad[i].x() == w => self.parandrad[i].set_y(u_and_r.y()),
            Some(i) => self.parandrad.insert(i, XY::new(w, u_and_r.y())),
            None => self.parandrad.push(XY::new(w, u_and_r.y())),
        }
        if self.spine.splitdone {
            let elspines = self.spine.elspines.clone();
            let Some(first) = elspines.first() else { return Ok(()) };
            if first.is_periodic() {
                let law = self.compute_law(first)?;
                *self
                    .laws
                    .first_mut()
                    .ok_or(Error::NoSuchObject("ChFiDS_FilSpine::SetRadius"))? = law;
            } else {
                for (i, els) in elspines.iter().enumerate() {
                    if els.first_parameter() <= w && w <= els.last_parameter() {
                        let law = self.compute_law(els)?;
                        *self
                            .laws
                            .get_mut(i)
                            .ok_or(Error::NoSuchObject("ChFiDS_FilSpine::SetRadius"))? = law;
                    }
                }
            }
        }
        Ok(())
    }

    /// `SetRadius(C, IinC)`. The C++ puts the law into a composite that it throws away: only the radii go.
    pub fn set_radius_law(&mut self, _c: &LawFunc, _i_in_c: usize) {
        self.spine.splitdone = false;
        self.parandrad.clear();
    }

    /// `IsConstant()`.
    pub fn is_constant(&self) -> bool {
        match self.parandrad.first() {
            None => false,
            Some(r) => self
                .parandrad
                .iter()
                .all(|p| (r.y() - p.y()).abs() <= precision::confusion()),
        }
    }

    /// The radius at the start of the edge, and whether it stays the same to its end.
    fn radius_along(&self, ie: usize) -> Result<(f64, bool)> {
        let uf = self.spine.first_parameter_of(ie)?;
        let ul = self.spine.last_parameter_of(ie)?;
        let mut start_rad = 0.0;
        let mut i = 1;
        while i < self.parandrad.len() {
            let par = self.parandrad[i - 1].x();
            let nextpar = self.parandrad[i].x();
            if (uf - par).abs() <= gp::resolution() || (par < uf && uf < nextpar && nextpar - uf > gp::resolution()) {
                start_rad = self.parandrad[i - 1].y();
                break;
            }
            i += 1;
        }
        for p in self.parandrad.iter().skip(i) {
            if (p.y() - start_rad).abs() > precision::confusion() {
                return Ok((start_rad, false));
            }
            if (ul - p.x()).abs() <= gp::resolution() || p.x() > ul {
                break;
            }
        }
        Ok((start_rad, true))
    }

    /// `IsConstant(IE)`.
    pub fn is_constant_on_edge(&self, ie: usize) -> Result<bool> {
        Ok(self.radius_along(ie)?.1)
    }

    /// `Radius(E)`.
    pub fn radius_on_edge(&self, e: &Edge) -> Result<f64> {
        self.radius_on_index(self.spine.index_of_edge(e))
    }

    /// `Radius(IE)`.
    pub fn radius_on_index(&self, ie: usize) -> Result<f64> {
        match self.radius_along(ie)? {
            (r, true) => Ok(r),
            _ => Err(Error::DomainError("Edge is not constant")),
        }
    }

    /// `Radius()`.
    pub fn radius(&self) -> Result<f64> {
        if !self.is_constant() {
            return Err(Error::DomainError("Spine is not constant"));
        }
        Ok(self.parandrad[0].y())
    }

    /// `AppendElSpine(Els)`, with its law.
    pub fn append_el_spine(&mut self, els: Arc<ChFiDSElSpine>) -> Result<()> {
        self.spine.append_el_spine(els.clone());
        self.append_law(&els)
    }

    /// `AppendLaw(Els)`.
    pub fn append_law(&mut self, els: &ChFiDSElSpine) -> Result<()> {
        let law = self.compute_law(els)?;
        self.laws.push(law);
        Ok(())
    }

    /// `ComputeLaw(Els)`: the radius along an elementary spine. Edges of constant radius give a constant; what lies between
    /// them is interpolated through the radii that are set, and joins the constants without a kink.
    pub fn compute_law(&mut self, els: &ChFiDSElSpine) -> Result<LawComposite> {
        let tol3d = precision::confusion();
        let mut deb = els.first_parameter();
        let mut fin = els.last_parameter();
        let (mut curdeb, mut curfin) = (deb, fin);
        let ideb = self.spine.index(deb, true);
        let ifin = self.spine.index(fin, false);
        let len = self.spine.nb_edges();
        let periodic = self.spine.is_periodic();

        // On a periodic spine the indices and the parameters go round.
        let mut spinedeb = self.spine.first_parameter();
        let mut spinefin = self.spine.last_parameter();
        let mut bidfin = ifin;
        if periodic && ideb > ifin && (deb < 0.0 || fin > self.spine.last_parameter_of(len)?) {
            bidfin += len;
        }
        // The edges below the elementary spine, from 1.
        let mut ind: Vec<usize> = (ideb..=bidfin).map(|i| (i - 1) % len + 1).collect();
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
                if self.is_constant_on_edge(k)? {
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
            for (l, i) in ind.iter_mut().enumerate().take(len) {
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
            if self.is_constant_on_edge(ind[0])? {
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
                    if !self.is_constant_on_edge(iprec)? {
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
            if self.is_constant_on_edge(last)? {
                rfin = self.radius_on_index(last)?;
            } else if periodic || last < len {
                let isuiv = if last == len { 1 } else { last + 1 };
                if !self.is_constant_on_edge(isuiv)? {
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
            if self.is_constant_on_edge(cur)? {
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

    /// `Law(Els)`: the law of an elementary spine of this spine.
    pub fn law(&self, els: &Arc<ChFiDSElSpine>) -> Option<&LawComposite> {
        let i = self.spine.elspines.iter().position(|e| Arc::ptr_eq(e, els))?;
        self.laws.get(i)
    }

    /// `Law(Els)` to evaluate: a law keeps the place of the last evaluation, and its bounds are known only after one.
    pub fn law_mut(&mut self, els: &Arc<ChFiDSElSpine>) -> Option<&mut LawComposite> {
        let i = self.spine.elspines.iter().position(|e| Arc::ptr_eq(e, els))?;
        self.laws.get_mut(i)
    }

    /// `ChangeLaw(E)`: the part of the law in the middle of an edge.
    pub fn change_law(&mut self, e: &Edge) -> Result<&mut LawFunc> {
        if !self.spine.split_done() {
            return Err(Error::DomainError(
                "ChFiDS_FilSpine::ChangeLaw : the limits are not up-to-date",
            ));
        }
        let ie = self.spine.index_of_edge(e);
        if self.is_constant_on_edge(ie)? {
            return Err(Error::DomainError(
                "ChFiDS_FilSpine::ChangeLaw : no law on constant edges",
            ));
        }
        let hsp = self.spine.el_spine_by_index(ie)?;
        let w = 0.5 * (self.spine.first_parameter_of(ie)? + self.spine.last_parameter_of(ie)?);
        let i = hsp.and_then(|h| self.spine.elspines.iter().position(|e| Arc::ptr_eq(e, &h)));
        let lc = i
            .and_then(|i| self.laws.get_mut(i))
            .ok_or(Error::NullObject("ChFiDS_FilSpine::ChangeLaw"))?;
        Ok(lc.change_elementary_law(w)?)
    }

    /// `MaxRadFromSeqAndLaws`: the greatest radius that is set, or found at six places of each law. A law that was never
    /// evaluated has no bounds yet and gives a value far outside, as in the C++.
    pub fn max_rad_from_seq_and_laws(&mut self) -> Result<f64> {
        let mut max_rad = 0.0;
        for p in &self.parandrad {
            if p.y() > max_rad {
                max_rad = p.y();
            }
        }
        for (law, els) in self.laws.iter_mut().zip(&self.spine.elspines) {
            if law.is_periodic() && law.bounds()?.0 <= -1.0e100 {
                // The C++ would move the parameter -1e100 into the period step by step, for ever.
                law.value(els.first_parameter())?;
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

    pub fn current_elementary_spine(&mut self, index: usize) -> Result<&BRepAdaptorCurve> {
        self.spine.current_elementary_spine(index)
    }

    pub fn line(&self) -> Result<Lin> {
        self.spine.line()
    }

    pub fn circle(&self) -> Result<Circ> {
        self.spine.circle()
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

/// Port of `ChFiDS_ChamfSpine`.
#[derive(Clone)]
pub struct ChFiDSChamfSpine {
    pub spine: ChFiDSSpine,
    d1: f64,
    d2: f64,
    angle: f64,
    m_chamf: ChamfMethod,
}

impl Default for ChFiDSChamfSpine {
    fn default() -> Self {
        Self::new()
    }
}

impl ChFiDSChamfSpine {
    pub fn new() -> Self {
        let mut spine = ChFiDSSpine::new();
        spine.my_mode = ChamfMode::ClassicChamfer;
        Self {
            spine,
            d1: 0.0,
            d2: 0.0,
            angle: 0.0,
            m_chamf: ChamfMethod::Sym,
        }
    }

    pub fn with_tol(tol: f64) -> Self {
        let mut spine = ChFiDSSpine::with_tol(tol);
        spine.my_mode = ChamfMode::ClassicChamfer;
        Self {
            spine,
            d1: 0.0,
            d2: 0.0,
            angle: 0.0,
            m_chamf: ChamfMethod::Sym,
        }
    }

    pub fn get_dist(&self) -> Result<f64> {
        if self.m_chamf != ChamfMethod::Sym {
            return Err(Error::Failure("Chamfer is not symmetric"));
        }
        Ok(self.d1)
    }

    pub fn set_dist(&mut self, dis: f64) {
        self.m_chamf = ChamfMethod::Sym;
        self.d1 = dis;
    }

    pub fn dists(&self) -> Result<(f64, f64)> {
        if self.m_chamf != ChamfMethod::TwoDist {
            return Err(Error::Failure("Chamfer is not a Two Dists Chamfer"));
        }
        Ok((self.d1, self.d2))
    }

    pub fn set_dists(&mut self, dis1: f64, dis2: f64) {
        self.m_chamf = ChamfMethod::TwoDist;
        self.d1 = dis1;
        self.d2 = dis2;
    }

    pub fn get_dist_angle(&self) -> Result<(f64, f64)> {
        if self.m_chamf != ChamfMethod::DistAngle {
            return Err(Error::Failure("Chamfer is not a Two Dists Chamfer"));
        }
        Ok((self.d1, self.angle))
    }

    pub fn set_dist_angle(&mut self, dis: f64, angle: f64) {
        self.m_chamf = ChamfMethod::DistAngle;
        self.d1 = dis;
        self.angle = angle;
    }

    pub fn set_mode(&mut self, mode: ChamfMode) {
        self.spine.my_mode = mode;
    }

    pub fn is_chamfer(&self) -> ChamfMethod {
        self.m_chamf
    }

    pub fn mode(&self) -> ChamfMode {
        self.spine.my_mode
    }

    pub fn current_elementary_spine(&mut self, index: usize) -> Result<&BRepAdaptorCurve> {
        self.spine.current_elementary_spine(index)
    }

    pub fn line(&self) -> Result<Lin> {
        self.spine.line()
    }

    pub fn circle(&self) -> Result<Circ> {
        self.spine.circle()
    }
}

/// Handle of a `ChFiDS_Spine`, which is the spine of a fillet or of a chamfer: what `occ::down_cast` tells apart.
#[derive(Clone)]
pub enum ChFiDSAnySpine {
    Plain(ChFiDSSpine),
    Fil(ChFiDSFilSpine),
    Chamf(ChFiDSChamfSpine),
}

impl ChFiDSAnySpine {
    /// The spine of a fillet.
    pub fn fil(&self) -> Option<&ChFiDSFilSpine> {
        match self {
            ChFiDSAnySpine::Fil(s) => Some(s),
            _ => None,
        }
    }

    pub fn fil_mut(&mut self) -> Option<&mut ChFiDSFilSpine> {
        match self {
            ChFiDSAnySpine::Fil(s) => Some(s),
            _ => None,
        }
    }

    /// The spine of a chamfer.
    pub fn chamf(&self) -> Option<&ChFiDSChamfSpine> {
        match self {
            ChFiDSAnySpine::Chamf(s) => Some(s),
            _ => None,
        }
    }

    pub fn chamf_mut(&mut self) -> Option<&mut ChFiDSChamfSpine> {
        match self {
            ChFiDSAnySpine::Chamf(s) => Some(s),
            _ => None,
        }
    }

    /// `Reset(AllData)`, which the spine of a fillet overrides.
    pub fn reset(&mut self, all_data: bool) {
        match self {
            ChFiDSAnySpine::Fil(s) => s.reset(all_data),
            _ => (**self).reset(all_data),
        }
    }

    /// `AppendElSpine(Els)`, which the spine of a fillet overrides.
    pub fn append_el_spine(&mut self, els: Arc<ChFiDSElSpine>) -> Result<()> {
        match self {
            ChFiDSAnySpine::Fil(s) => s.append_el_spine(els),
            _ => {
                (**self).append_el_spine(els);
                Ok(())
            }
        }
    }
}

impl std::ops::Deref for ChFiDSAnySpine {
    type Target = ChFiDSSpine;
    fn deref(&self) -> &ChFiDSSpine {
        match self {
            ChFiDSAnySpine::Plain(s) => s,
            ChFiDSAnySpine::Fil(s) => &s.spine,
            ChFiDSAnySpine::Chamf(s) => &s.spine,
        }
    }
}

impl std::ops::DerefMut for ChFiDSAnySpine {
    fn deref_mut(&mut self) -> &mut ChFiDSSpine {
        match self {
            ChFiDSAnySpine::Plain(s) => s,
            ChFiDSAnySpine::Fil(s) => &mut s.spine,
            ChFiDSAnySpine::Chamf(s) => &mut s.spine,
        }
    }
}
