// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Copyright (c) 1993-1999 Matra Datavision
// Copyright (c) 1999-2026 Open CASCADE SAS
//
// SPDX-License-Identifier: LGPL-2.1-only WITH OCCT-exception-1.0

//! `ChFiDS_Spine.{hxx,lxx,cxx}`.
//!
//! Indices of edges start at 1. The curve of the current edge is a cache that the C++ changes behind `const`, so
//! `value`, `d1`, `parameter` and the others take `&self`.

use std::cell::RefCell;
use std::rc::Rc;

use occt_brepadaptor::BRepAdaptorCurve;
use occt_brepbuilder2::gcpnts::{AbscissaPoint, GcCurve, PolyFacts};
use occt_geom::{CurveD1, CurveD2, CurveType, GeomCurve, Shape as GeomAbsShape};
use occt_gp::{elclib, Ax2, Circ, Dir, Lin, Pnt, Vec3};
use occt_topo::{top_exp, Edge, Orientation, Vertex};

use super::{ChamfMode, ErrorStatus, HElSpine, State, TypeOfConcavity};
use crate::error::{Error, Result};

/// `BRepAdaptor_Curve` for `GCPnts_AbscissaPoint`.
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
    fn nb_intervals(&self, s: GeomAbsShape) -> occt_extrema::Result<i32> {
        Ok(self.0.nb_intervals(s)?)
    }
    fn intervals(&self, s: GeomAbsShape) -> occt_extrema::Result<Vec<f64>> {
        Ok(self.0.intervals(s)?)
    }
    fn resolution(&self, r: f64) -> occt_extrema::Result<f64> {
        Ok(self.0.resolution(r)?)
    }
    fn is_periodic(&self) -> occt_extrema::Result<bool> {
        Ok(self.0.is_periodic()?)
    }
    fn is_rational(&self) -> occt_extrema::Result<bool> {
        Ok(self.0.is_rational()?)
    }
    fn degree(&self) -> occt_extrema::Result<i32> {
        Ok(self.0.degree()?)
    }
    fn nb_poles(&self) -> occt_extrema::Result<i32> {
        Ok(self.0.nb_poles()?)
    }
    fn circle_radius(&self) -> occt_extrema::Result<f64> {
        Ok(self.0.circle()?.radius())
    }
    fn d0(&self, u: f64) -> occt_extrema::Result<Pnt> {
        Ok(self.0.d0(u)?)
    }
    fn d1(&self, u: f64) -> occt_extrema::Result<(Pnt, Vec3)> {
        let r = self.0.d1(u)?;
        Ok((r.p, r.d1))
    }
    fn d2(&self, u: f64) -> occt_extrema::Result<(Pnt, Vec3, Vec3)> {
        let r = self.0.d2(u)?;
        Ok((r.p, r.d1, r.d2))
    }
    fn dn(&self, u: f64, n: i32) -> occt_extrema::Result<Vec3> {
        Ok(self.0.dn(u, n)?)
    }
    fn bezier_facts(&self) -> occt_extrema::Result<PolyFacts> {
        let b = self.0.bezier()?;
        Ok(PolyFacts { nb_poles: b.nb_poles(), degree: b.degree(), rational: b.is_rational(), first_parameter: 0.0 })
    }
    fn bspline_facts(&self) -> occt_extrema::Result<PolyFacts> {
        let b = self.0.bspline()?;
        Ok(PolyFacts {
            nb_poles: b.nb_poles(),
            degree: b.degree(),
            rational: b.is_rational(),
            first_parameter: b.knots()[0],
        })
    }
    fn bezier_dn(&self, u: f64, n: i32) -> occt_extrema::Result<Vec3> {
        Ok(self.0.bezier()?.dn(u, n)?)
    }
    fn bspline_dn(&self, u: f64, n: i32) -> occt_extrema::Result<Vec3> {
        Ok(self.0.bspline()?.dn(u, n)?)
    }
}

/// The guideline of a contour: a chain of edges with a parameter that is the length along them.
#[derive(Clone)]
pub struct ChFiDSSpine {
    /// `myCurve` and `indexofcurve`.
    current: RefCell<(i32, Rc<BRepAdaptorCurve>)>,
    spine: Vec<Edge>,
    offsetspine: Vec<Edge>,
    abscissa: Vec<f64>,
    elspines: Vec<HElSpine>,
    offset_elspines: Vec<HElSpine>,
    pub(crate) splitdone: bool,
    pub(crate) my_mode: ChamfMode,
    my_type_of_concavity: TypeOfConcavity,
    first_state: State,
    last_state: State,
    tolesp: f64,
    firstparam: f64,
    lastparam: f64,
    firstprolon: bool,
    lastprolon: bool,
    firstistgt: bool,
    lastistgt: bool,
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
    /// `ChFiDS_Spine()`.
    fn default() -> Self {
        Self::with_tol(occt_gp::precision::confusion())
    }
}

const NOT_LOADED: Error = Error::NullObject("ChFiDS_Spine: Load() was not called");
const NO_EDGE: Error = Error::OutOfRange("ChFiDS_Spine: no edge with this index");

/// Where a parameter lies: `Prepare` gives a length along an edge or along the extension by the tangent.
enum Place {
    BeforeFirst,
    On(i32),
    AfterLast,
}

impl ChFiDSSpine {
    pub fn new() -> Self {
        Self::default()
    }

    /// `ChFiDS_Spine(Tol)`.
    pub fn with_tol(tol: f64) -> Self {
        Self {
            current: RefCell::new((0, Rc::new(BRepAdaptorCurve::default()))),
            spine: Vec::new(),
            offsetspine: Vec::new(),
            abscissa: Vec::new(),
            elspines: Vec::new(),
            offset_elspines: Vec::new(),
            splitdone: false,
            my_mode: ChamfMode::ClassicChamfer,
            my_type_of_concavity: TypeOfConcavity::Other,
            first_state: State::OnSame,
            last_state: State::OnSame,
            tolesp: tol,
            firstparam: 0.0,
            lastparam: 0.0,
            firstprolon: false,
            lastprolon: false,
            firstistgt: false,
            lastistgt: false,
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

    /// `SetEdges(E)`: appends an edge.
    pub fn set_edges(&mut self, e: &Edge) {
        self.spine.push(e.clone());
    }

    /// `SetOffsetEdges(E)`: appends an edge of the offset contour.
    pub fn set_offset_edges(&mut self, e: &Edge) {
        self.offsetspine.push(e.clone());
    }

    pub fn put_in_first(&mut self, e: &Edge) {
        self.spine.insert(0, e.clone());
    }

    pub fn put_in_first_offset(&mut self, e: &Edge) {
        self.offsetspine.insert(0, e.clone());
    }

    pub fn nb_edges(&self) -> i32 {
        self.spine.len() as i32
    }

    /// `Edges(I)`.
    pub fn edges(&self, i: i32) -> Result<&Edge> {
        at(&self.spine, i).ok_or(NO_EDGE)
    }

    /// `OffsetEdges(I)`.
    pub fn offset_edges(&self, i: i32) -> Result<&Edge> {
        at(&self.offsetspine, i).ok_or(NO_EDGE)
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

    /// `Status(IsFirst)`.
    pub fn status(&self, is_first: bool) -> State {
        if is_first {
            self.first_state
        } else {
            self.last_state
        }
    }

    /// `SetStatus(S, IsFirst)`.
    pub fn set_status(&mut self, s: State, is_first: bool) {
        if is_first {
            self.first_state = s;
        } else {
            self.last_state = s;
        }
    }

    pub fn set_type_of_concavity(&mut self, t: TypeOfConcavity) {
        self.my_type_of_concavity = t;
    }

    /// `GetTypeOfConcavity()`.
    pub fn type_of_concavity(&self) -> TypeOfConcavity {
        self.my_type_of_concavity
    }

    /// `IsTangencyExtremity(IsFirst)`.
    pub fn is_tangency_extremity(&self, is_first: bool) -> bool {
        if is_first {
            self.firstistgt
        } else {
            self.lastistgt
        }
    }

    /// `SetTangencyExtremity(IsTangency, IsFirst)`.
    pub fn set_tangency_extremity(&mut self, is_tangency: bool, is_first: bool) {
        if is_first {
            self.firstistgt = is_tangency;
        } else {
            self.lastistgt = is_tangency;
        }
    }

    pub fn mode(&self) -> ChamfMode {
        self.my_mode
    }

    pub fn get_tolesp(&self) -> f64 {
        self.tolesp
    }

    /// `ChFiDS_Spine::AppendElSpine(Els)`; `ChFiDS_FilSpine` overrides it, see [`super::AnySpine`].
    pub fn append_el_spine(&mut self, els: &HElSpine) {
        self.elspines.push(els.clone());
    }

    /// `AppendOffsetElSpine(Els)`.
    pub fn append_offset_el_spine(&mut self, els: &HElSpine) {
        self.offset_elspines.push(els.clone());
    }

    /// `ElSpine(W)`: the elementary spine whose range holds the parameter.
    pub fn el_spine_by_param(&self, w: f64) -> Option<HElSpine> {
        if let [only] = self.elspines.as_slice() {
            return Some(only.clone());
        }
        self.elspines.iter().find(|h| h.get().first_parameter() <= w && w <= h.get().last_parameter()).cloned()
    }

    /// `ElSpine(IE)`: the elementary spine at the middle of an edge.
    pub fn el_spine_by_index(&self, ie: i32) -> Result<Option<HElSpine>> {
        let mut wmil = 0.5 * (self.first_parameter_of(ie)? + self.last_parameter_of(ie)?);
        if self.is_periodic() {
            wmil = elclib::in_period(wmil, self.first_parameter(), self.last_parameter()?);
        }
        Ok(self.el_spine_by_param(wmil))
    }

    /// `ElSpine(E)`.
    pub fn el_spine_by_edge(&self, e: &Edge) -> Result<Option<HElSpine>> {
        self.el_spine_by_index(self.index_of_edge(e))
    }

    /// The list that `ChangeElSpines()` gives, to go through.
    pub fn el_spines(&self) -> &[HElSpine] {
        &self.elspines
    }

    pub fn change_el_spines(&mut self) -> &mut Vec<HElSpine> {
        &mut self.elspines
    }

    /// The list that `ChangeOffsetElSpines()` gives, to go through.
    pub fn offset_el_spines(&self) -> &[HElSpine] {
        &self.offset_elspines
    }

    pub fn change_offset_el_spines(&mut self) -> &mut Vec<HElSpine> {
        &mut self.offset_elspines
    }

    /// `SplitDone(B)`.
    pub fn set_split_done(&mut self, b: bool) {
        self.splitdone = b;
    }

    /// `SplitDone()`.
    pub fn split_done(&self) -> bool {
        self.splitdone
    }

    /// `ChFiDS_Spine::Reset(AllData = false)`; `ChFiDS_FilSpine` overrides it, see [`super::AnySpine`].
    pub fn reset(&mut self, all_data: bool) -> Result<()> {
        self.splitdone = false;
        self.elspines.clear();
        if all_data {
            self.firstparam = 0.0;
            self.lastparam = *self.abscissa.last().ok_or(NOT_LOADED)?;
            self.firstprolon = false;
            self.lastprolon = false;
        }
        Ok(())
    }

    /// `FirstParameter()`.
    pub fn first_parameter(&self) -> f64 {
        if self.firstprolon {
            self.firstparam
        } else {
            0.0
        }
    }

    /// `LastParameter()`.
    pub fn last_parameter(&self) -> Result<f64> {
        if self.lastprolon {
            Ok(self.lastparam)
        } else {
            self.total_length()
        }
    }

    /// `abscissa->Value(abscissa->Upper())`.
    fn total_length(&self) -> Result<f64> {
        self.abscissa.last().copied().ok_or(NOT_LOADED)
    }

    /// `abscissa->Value(I)`.
    fn abscissa(&self, i: i32) -> Result<f64> {
        at(&self.abscissa, i).copied().ok_or(NO_EDGE)
    }

    pub fn set_first_parameter(&mut self, par: f64) {
        self.firstprolon = true;
        self.firstparam = par;
    }

    pub fn set_last_parameter(&mut self, par: f64) {
        self.lastprolon = true;
        self.lastparam = par;
    }

    /// `FirstParameter(IndexSpine)`.
    pub fn first_parameter_of(&self, index_spine: i32) -> Result<f64> {
        if index_spine == 1 {
            Ok(0.0)
        } else {
            self.abscissa(index_spine - 1)
        }
    }

    /// `LastParameter(IndexSpine)`.
    pub fn last_parameter_of(&self, index_spine: i32) -> Result<f64> {
        self.abscissa(index_spine)
    }

    /// `Length(IndexSpine)`.
    pub fn length(&self, index_spine: i32) -> Result<f64> {
        if index_spine == 1 {
            self.abscissa(1)
        } else {
            Ok(self.abscissa(index_spine)? - self.abscissa(index_spine - 1)?)
        }
    }

    pub fn is_periodic(&self) -> bool {
        self.first_state == State::Closed
    }

    pub fn is_closed(&self) -> Result<bool> {
        let last = self.last_vertex()?;
        Ok(self.first_vertex()?.is_same(&last))
    }

    pub fn first_vertex(&self) -> Result<Vertex> {
        let e = self.spine.first().ok_or(NO_EDGE)?;
        Ok(if e.orientation() == Orientation::Forward {
            top_exp::first_vertex(e, false)
        } else {
            top_exp::last_vertex(e, false)
        })
    }

    pub fn last_vertex(&self) -> Result<Vertex> {
        let e = self.spine.last().ok_or(NO_EDGE)?;
        Ok(if e.orientation() == Orientation::Forward {
            top_exp::last_vertex(e, false)
        } else {
            top_exp::first_vertex(e, false)
        })
    }

    /// `Absc(V)`: the parameter of a vertex, -1 when it is not on the contour.
    pub fn absc_vertex(&self, v: &Vertex) -> Result<f64> {
        for (e, i) in self.spine.iter().zip(1..) {
            let (d, f) = top_exp::vertices(e, false);
            let forward = e.orientation() == Orientation::Forward;
            let reversed = e.orientation() == Orientation::Reversed;
            if d.is_same(v) && forward {
                return self.first_parameter_of(i);
            }
            if d.is_same(v) && reversed {
                return self.last_parameter_of(i);
            }
            if f.is_same(v) && forward {
                return self.last_parameter_of(i);
            }
            if f.is_same(v) && reversed {
                return self.first_parameter_of(i);
            }
        }
        Ok(-1.0)
    }

    pub fn period(&self) -> Result<f64> {
        if !self.is_periodic() {
            return Err(Error::DomainError("Non-periodic Spine"));
        }
        self.total_length()
    }

    pub fn resolution(&self, r3d: f64) -> f64 {
        r3d
    }

    /// `SetFirstTgt(W)`: before this parameter the contour goes on along its tangent.
    pub fn set_first_tgt(&mut self, w: f64) -> Result<()> {
        if self.is_periodic() {
            return Err(Error::DomainError("No extension by tangent on periodic contours"));
        }
        // An extension that is already there must not hold D1 up.
        self.hasfirsttgt = false;
        (self.firstori, self.firsttgt) = self.d1(w)?;
        self.hasfirsttgt = true;
        self.firsttgtpar = w;
        Ok(())
    }

    /// `SetLastTgt(W)`: after this parameter the contour goes on along its tangent.
    pub fn set_last_tgt(&mut self, w: f64) -> Result<()> {
        if self.is_periodic() {
            return Err(Error::DomainError("No extension by tangent periodic contours"));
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

    /// `SetReference(W)`: at a vertex, the edge towards this parameter is taken.
    pub fn set_reference_param(&mut self, w: f64) -> Result<()> {
        self.hasref = true;
        let last = self.total_length()?;
        self.valref = if self.is_periodic() { elclib::in_period(w, 0.0, last) } else { w };
        Ok(())
    }

    /// `SetReference(I)`: the middle of an edge.
    pub fn set_reference_index(&mut self, i: i32) -> Result<()> {
        self.hasref = true;
        self.valref = if i == 1 { self.abscissa(1)? * 0.5 } else { (self.abscissa(i)? + self.abscissa(i - 1)?) * 0.5 };
        Ok(())
    }

    pub fn unset_reference(&mut self) {
        self.hasref = false;
    }

    /// `Index(W, Forward = true)`: the index of the edge at a parameter; at a vertex, `Forward` says which.
    pub fn index(&self, w: f64, forward: bool) -> Result<i32> {
        let len = self.abscissa.len() as i32;
        let last = self.total_length()?;
        let t = self.tolesp.max(occt_gp::precision::confusion());
        let mut par = w;
        if self.is_periodic() && par.abs() >= t && (par - last).abs() >= t {
            par = elclib::in_period(par, 0.0, last);
        }
        let mut f = 0.0;
        let mut l = 0.0;
        let mut ind = 1;
        while ind <= len {
            occt_parallel::tick();
            f = l;
            l = self.abscissa(ind)?;
            if par < l || ind == len {
                break;
            }
            ind += 1;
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
        Ok(ind)
    }

    /// `Index(E)`: 0 when the edge is not on the contour.
    pub fn index_of_edge(&self, e: &Edge) -> i32 {
        self.spine.iter().position(|x| e.is_same(x)).map_or(0, |i| i as i32 + 1)
    }

    /// `Load()`: computes the lengths, after the edges are set.
    pub fn load(&mut self) -> Result<()> {
        let mut abscissa = Vec::with_capacity(self.spine.len());
        let mut a1 = 0.0;
        for e in &self.spine {
            let c = BRepAdaptorCurve::new(e)?;
            a1 += AbscissaPoint::length_all(&BRepCurveRef(&c), None)?;
            abscissa.push(a1);
        }
        self.abscissa = abscissa;
        let first = BRepAdaptorCurve::new(self.spine.first().ok_or(NO_EDGE)?)?;
        self.current.replace((1, Rc::new(first)));

        let new_tolesp = 5.0e-5 * (self.last_parameter()? - self.first_parameter());
        if self.tolesp > new_tolesp {
            self.tolesp = new_tolesp;
        }
        Ok(())
    }

    /// `SetCurrent(Index)`.
    pub fn set_current(&self, index: i32) -> Result<()> {
        self.current_elementary_spine(index).map(|_| ())
    }

    /// `CurrentElementarySpine(Index)`: the curve of an edge, which becomes the current one.
    pub fn current_elementary_spine(&self, index: i32) -> Result<Rc<BRepAdaptorCurve>> {
        let (i, c) = self.current.borrow().clone();
        if i == index {
            return Ok(c);
        }
        let c = Rc::new(BRepAdaptorCurve::new(self.edges(index)?)?);
        self.current.replace((index, Rc::clone(&c)));
        Ok(c)
    }

    /// `CurrentIndexOfElementarySpine()`: 0 before `Load`.
    pub fn current_index_of_elementary_spine(&self) -> i32 {
        self.current.borrow().0
    }

    fn current_curve(&self) -> Rc<BRepAdaptorCurve> {
        Rc::clone(&self.current.borrow().1)
    }

    fn is_reversed(&self, index: i32) -> Result<bool> {
        Ok(self.edges(index)?.orientation() == Orientation::Reversed)
    }

    /// `Absc(U)`: the parameter on the contour of a parameter on the current edge.
    pub fn absc_u(&self, u: f64) -> Result<f64> {
        self.absc_u_on(u, self.current_index_of_elementary_spine())
    }

    /// `Absc(U, I)`: the same on the edge with an index.
    pub fn absc_u_on(&self, u: f64, i: i32) -> Result<f64> {
        let c = self.current_elementary_spine(i)?;
        let mut l = self.first_parameter_of(i)?;
        if self.is_reversed(i)? {
            l += AbscissaPoint::length(&BRepCurveRef(&c), u, c.last_parameter(), None)?;
        } else {
            l += AbscissaPoint::length(&BRepCurveRef(&c), c.first_parameter(), u, None)?;
        }
        Ok(l)
    }

    /// `Parameter(AbsC, U, Oriented = true)`: the parameter on the edge at a parameter of the contour.
    pub fn parameter(&self, abs_c: f64, oriented: bool) -> Result<f64> {
        let mut index = 1;
        while index < self.abscissa.len() as i32 {
            occt_parallel::tick();
            if abs_c < self.abscissa(index)? {
                break;
            }
            index += 1;
        }
        self.parameter_on(index, abs_c, oriented)
    }

    /// `Parameter(Index, AbsC, U, Oriented = true)`.
    pub fn parameter_on(&self, index: i32, abs_c: f64, oriented: bool) -> Result<f64> {
        let c = self.current_elementary_spine(index)?;
        let reversed = self.is_reversed(index)?;
        let l = if reversed {
            self.abscissa(index)? - abs_c
        } else if index == 1 {
            abs_c
        } else {
            abs_c - self.abscissa(index - 1)?
        };
        let mut u = self.parameter_at_length(&c, index, l)?;
        if reversed && oriented {
            u = (c.last_parameter() + c.first_parameter()) - u;
        }
        Ok(u)
    }

    /// The parameter on the curve of an edge at a length from its start.
    fn parameter_at_length(&self, c: &BRepAdaptorCurve, index: i32, l: f64) -> Result<f64> {
        let t = l / self.length(index)?;
        let uapp = (1.0 - t) * c.first_parameter() + t * c.last_parameter();
        Ok(AbscissaPoint::with_guess(&BRepCurveRef(c), l, c.first_parameter(), uapp)?.parameter()?)
    }

    /// `Prepare(L, Index)`: where the parameter `l` lies, and the length there.
    fn prepare(&self, mut l: f64) -> Result<(Place, f64)> {
        let tol = self.tolesp.max(occt_gp::precision::confusion());
        let last = self.total_length()?;
        let len = self.abscissa.len() as i32;
        if self.is_periodic() && l.abs() >= tol && (l - last).abs() >= tol {
            l = elclib::in_period(l, 0.0, last);
        }
        let mut ind;
        if self.hasfirsttgt && l <= self.firsttgtpar {
            if !(self.hasref && self.valref >= l && (l - self.firsttgtpar).abs() <= tol) {
                return Ok((Place::BeforeFirst, l - self.firsttgtpar));
            }
            ind = self.index(l, true)?;
        } else if l <= 0.0 {
            ind = 1;
        } else if self.haslasttgt && l >= self.lasttgtpar {
            if !(self.hasref && self.valref <= l && (l - self.lasttgtpar).abs() <= tol) {
                return Ok((Place::AfterLast, l - self.lasttgtpar));
            }
            ind = self.index(l, true)?;
        } else if l >= last {
            ind = len;
        } else {
            ind = 1;
            while ind < len {
                occt_parallel::tick();
                if l < self.abscissa(ind)? {
                    break;
                }
                ind += 1;
            }
            if self.hasref {
                if l >= self.valref && ind != 1 {
                    if (l - self.abscissa(ind - 1)?).abs() <= occt_gp::precision::confusion() {
                        ind -= 1;
                    }
                } else if l <= self.valref
                    && ind != len
                    && (l - self.abscissa(ind)?).abs() <= occt_gp::precision::confusion()
                {
                    ind += 1;
                }
            }
        }
        if self.is_reversed(ind)? {
            l = self.abscissa(ind)? - l;
        } else if ind != 1 {
            l -= self.abscissa(ind - 1)?;
        }
        Ok((Place::On(ind), l))
    }

    /// The point and tangent of the extensions by a tangent.
    fn on_tangent(ori: &Pnt, tgt: &Vec3, l: f64) -> Pnt {
        Pnt::from_xyz(ori.xyz().added(tgt.xyz().multiplied(l)))
    }

    /// `Value(AbsC)`.
    pub fn value(&self, abs_c: f64) -> Result<Pnt> {
        match self.prepare(abs_c)? {
            (Place::BeforeFirst, l) => Ok(Self::on_tangent(&self.firstori, &self.firsttgt, l)),
            (Place::AfterLast, l) => Ok(Self::on_tangent(&self.lastori, &self.lasttgt, l)),
            (Place::On(index), l) => {
                let c = self.current_elementary_spine(index)?;
                Ok(c.d0(self.parameter_at_length(&c, index, l)?)?)
            }
        }
    }

    /// `D0(AbsC, P)`.
    pub fn d0(&self, abs_c: f64) -> Result<Pnt> {
        self.value(abs_c)
    }

    /// `D1(AbsC, P, V1)`: the tangent has the length 1.
    pub fn d1(&self, abs_c: f64) -> Result<(Pnt, Vec3)> {
        match self.prepare(abs_c)? {
            (Place::BeforeFirst, l) => Ok((Self::on_tangent(&self.firstori, &self.firsttgt, l), self.firsttgt)),
            (Place::AfterLast, l) => Ok((Self::on_tangent(&self.lastori, &self.lasttgt, l), self.lasttgt)),
            (Place::On(index), l) => {
                let c = self.current_elementary_spine(index)?;
                let CurveD1 { p, d1: mut v1 } = c.d1(self.parameter_at_length(&c, index, l)?)?;
                let mut d1 = 1.0 / v1.magnitude();
                if self.is_reversed(index)? {
                    d1 = -d1;
                }
                v1.multiply(d1);
                Ok((p, v1))
            }
        }
    }

    /// `D2(AbsC, P, V1, V2)`.
    pub fn d2(&self, abs_c: f64) -> Result<(Pnt, Vec3, Vec3)> {
        match self.prepare(abs_c)? {
            (Place::BeforeFirst, l) => {
                Ok((Self::on_tangent(&self.firstori, &self.firsttgt, l), self.firsttgt, Vec3::default()))
            }
            (Place::AfterLast, l) => {
                Ok((Self::on_tangent(&self.lastori, &self.lasttgt, l), self.lasttgt, Vec3::default()))
            }
            (Place::On(index), l) => {
                let c = self.current_elementary_spine(index)?;
                let CurveD2 { p, d1: mut v1, d2: mut v2 } = c.d2(self.parameter_at_length(&c, index, l)?)?;
                let n1_sq = v1.square_magnitude();
                let d2 = -(v1.dot(&v2)) * (1.0 / n1_sq) * (1.0 / n1_sq);
                v2.multiply(1.0 / n1_sq);
                let n1 = n1_sq.sqrt();
                v2 = v2.added(&v1.multiplied(d2));
                let mut d1 = 1.0 / n1;
                if self.is_reversed(index)? {
                    d1 = -d1;
                }
                v1.multiply(d1);
                Ok((p, v1, v2))
            }
        }
    }

    /// `GetType()`: the kind of the curve of the current edge.
    pub fn curve_type(&self) -> CurveType {
        self.current_curve().get_type()
    }

    /// `Line()`: the line of the current edge, from its start.
    pub fn line(&self) -> Result<Lin> {
        let c = self.current_curve();
        let mut ll = c.line()?;
        if self.is_reversed(self.current_index_of_elementary_spine())? {
            ll.reverse();
            ll.set_location(c.d0(c.last_parameter())?);
        } else {
            ll.set_location(c.d0(c.first_parameter())?);
        }
        Ok(ll)
    }

    /// `Circle()`: the circle of the current edge, with its x direction to its start.
    pub fn circle(&self) -> Result<Circ> {
        let c = self.current_curve();
        let circ = c.circle()?;
        let ac = circ.position();
        let to = |u: f64| -> Result<Dir> { Ok(Dir::from_vec(Vec3::from_points(ac.location(), &c.d0(u)?))?) };
        let (dc, zz) = if self.is_reversed(self.current_index_of_elementary_spine())? {
            (to(c.last_parameter())?, ac.direction().reversed())
        } else {
            (to(c.first_parameter())?, *ac.direction())
        };
        let a = Ax2::new(*ac.location(), zz, dc)?;
        Ok(Circ::new(a, circ.radius())?)
    }

    pub fn set_error_status(&mut self, state: ErrorStatus) {
        self.errorstate = state;
    }

    pub fn error_status(&self) -> ErrorStatus {
        self.errorstate
    }
}

/// The element with an index from 1.
fn at<T>(l: &[T], i: i32) -> Option<&T> {
    usize::try_from(i).ok().and_then(|i| i.checked_sub(1)).and_then(|i| l.get(i))
}
