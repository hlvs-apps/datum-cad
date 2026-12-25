// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `Geom2dHatch_*` and `HatchGen_*`: a line laid over a wire of 2D curves, cut into the pieces that lie inside.
//!
//! `BOPTools_AlgoTools3D::PointInFace` takes the point inside a face from it. The dump functions are not ported.

use occt_classify::brep_class::Classifier2d;
use occt_classify::lprop::CLProps2d;
use occt_classify::top_trans::CurveTransition;
use occt_geom::Geom2dAdaptorCurve;
use occt_gp::{elclib, precision, Dir, Dir2d, Lin2d, Pnt2d, Vec2d};
use occt_int2d::intres2d::{IntersectionPoint, Position, Situation, TypeTrans};
use occt_int2d::ginter::GInter;
use occt_int2d::intres2d::Domain as Domain2d;
use occt_topo::nc_map::IntMap;
use occt_topo::{Orientation, State};

use crate::error::{Error, Result};

/// HatchGen_IntersectionType
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IntersectionType {
    True,
    Touch,
    Tangent,
    Undetermined,
}

/// HatchGen_ErrorStatus
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ErrorStatus {
    NoProblem,
    TrimFailure,
    TransitionFailure,
    IncoherentParity,
    IncompatibleStates,
}

/// HatchGen_IntersectionPoint
#[derive(Debug, Clone, Copy, PartialEq)]
struct HatchPoint {
    index: i32,
    param: f64,
    position: Orientation,
    before: State,
    after: State,
    seg_beg: bool,
    seg_end: bool,
}

impl Default for HatchPoint {
    fn default() -> Self {
        HatchPoint {
            index: 0,
            param: f64::MAX,
            position: Orientation::Internal,
            before: State::Unknown,
            after: State::Unknown,
            seg_beg: false,
            seg_end: false,
        }
    }
}

fn position_of(p: Position) -> Orientation {
    match p {
        Position::Head => Orientation::Forward,
        Position::Middle => Orientation::Internal,
        Position::End => Orientation::Reversed,
    }
}

/// HatchGen_PointOnElement
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PointOnElement {
    p: HatchPoint,
    kind: IntersectionType,
}

impl PointOnElement {
    fn new(point: &IntersectionPoint) -> Result<Self> {
        let trs_h = point.transition_of_first();
        let trs_e = point.transition_of_second();
        let position = position_of(trs_e.position_on_curve());
        let crossing = if position == Orientation::Internal { IntersectionType::True } else { IntersectionType::Touch };
        let (before, after, kind) = match trs_h.transition_type() {
            TypeTrans::In => (State::Out, State::In, crossing),
            TypeTrans::Out => (State::In, State::Out, crossing),
            TypeTrans::Touch => {
                let flip = |inside: bool| if inside { (State::In, State::Out) } else { (State::Out, State::In) };
                let (b, a) = match (trs_h.situation()?, position) {
                    (Situation::Unknown, _) => (State::Unknown, State::Unknown),
                    (Situation::Inside, Orientation::Internal) => (State::In, State::In),
                    (Situation::Outside, Orientation::Internal) => (State::Out, State::Out),
                    (Situation::Inside, Orientation::Forward) => flip(trs_e.is_opposite()?),
                    (Situation::Inside, _) => flip(!trs_e.is_opposite()?),
                    (Situation::Outside, Orientation::Forward) => flip(!trs_e.is_opposite()?),
                    (Situation::Outside, _) => flip(trs_e.is_opposite()?),
                };
                (b, a, IntersectionType::Tangent)
            }
            TypeTrans::Undecided => (State::Unknown, State::Unknown, IntersectionType::Undetermined),
        };
        let p = HatchPoint { param: point.param_on_second(), position, before, after, ..HatchPoint::default() };
        Ok(PointOnElement { p, kind })
    }

    /// Index(): the element.
    pub fn index(&self) -> i32 {
        self.p.index
    }

    pub fn parameter(&self) -> f64 {
        self.p.param
    }

    /// Position(): at the start of the element, at its end, or inside it.
    pub fn position(&self) -> Orientation {
        self.p.position
    }

    pub fn intersection_type(&self) -> IntersectionType {
        self.kind
    }

    /// StateBefore() and StateAfter().
    pub fn states(&self) -> (State, State) {
        (self.p.before, self.p.after)
    }

    fn is_different(&self, other: &Self, confusion: f64) -> bool {
        (self.p.param - other.p.param).abs() > confusion
            || self.p.index != other.p.index
            || self.p.position != other.p.position
            || self.kind != other.kind
            || self.p.before != other.p.before
            || self.p.after != other.p.after
            || self.p.seg_beg != other.p.seg_beg
            || self.p.seg_end != other.p.seg_end
    }
}

/// HatchGen_PointOnHatching
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PointOnHatching {
    p: HatchPoint,
    points: Vec<PointOnElement>,
}

impl PointOnHatching {
    fn new(point: &IntersectionPoint) -> Self {
        let position = position_of(point.transition_of_first().position_on_curve());
        PointOnHatching {
            p: HatchPoint { param: point.param_on_first(), position, ..HatchPoint::default() },
            points: Vec::new(),
        }
    }

    pub fn parameter(&self) -> f64 {
        self.p.param
    }

    pub fn set_parameter(&mut self, param: f64) {
        self.p.param = param;
    }

    pub fn position(&self) -> Orientation {
        self.p.position
    }

    /// StateBefore() and StateAfter().
    pub fn states(&self) -> (State, State) {
        (self.p.before, self.p.after)
    }

    /// The elements that pass there, `Point(1)` first.
    pub fn points(&self) -> &[PointOnElement] {
        &self.points
    }

    fn add_point(&mut self, point: &PointOnElement, confusion: f64) {
        if self.points.iter().all(|p| p.is_different(point, confusion)) {
            self.points.push(*point);
        }
    }

    fn is_lower(&self, other: &Self, confusion: f64) -> bool {
        other.p.param - self.p.param > confusion
    }

    fn is_greater(&self, other: &Self, confusion: f64) -> bool {
        self.p.param - other.p.param > confusion
    }
}

/// HatchGen_Domain: a piece of the hatching inside the wire; a missing end is the end of the hatching itself.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct Domain {
    pub first_point: Option<PointOnHatching>,
    pub second_point: Option<PointOnHatching>,
}

/// Geom2dHatch_Intersector
#[derive(Clone)]
pub struct Intersector {
    confusion_tolerance: f64,
    tangency_tolerance: f64,
}

impl Intersector {
    pub fn new(confusion: f64, tangency: f64) -> Self {
        Intersector { confusion_tolerance: confusion, tangency_tolerance: tangency }
    }

    fn intersect(&self, c1: &Geom2dAdaptorCurve, c2: &Geom2dAdaptorCurve) -> Result<GInter> {
        let mut inter = GInter::new();
        inter.perform(c1, c2, self.confusion_tolerance, self.tangency_tolerance)?;
        Ok(inter)
    }

    /// Perform(L, P, Tol, C): the crossings of a line, or of its part from 0 to P, with an element.
    fn perform(l: &Lin2d, p: f64, tol: f64, c: &Geom2dAdaptorCurve) -> Result<GInter> {
        let mut dl = Domain2d::default();
        if p != f64::MAX {
            dl.set_values(l.location(), 0.0, tol, &elclib::value_lin2d(p, l), p, tol);
        } else {
            dl.set_values_half(l.location(), 0.0, tol, true);
        }
        let (f, u) = (c.first_parameter(), c.last_parameter());
        let conf = precision::p_intersection();
        let de = Domain2d::new(&c.value(f)?, f, conf, &c.value(u)?, u, conf);
        let mut inter = GInter::new();
        inter.perform_lin_domains(l, &dl, c, &de, precision::p_confusion(), precision::p_intersection())?;
        Ok(inter)
    }

    /// LocalGeometry(E, U, Tang, Norm, C)
    fn local_geometry(e: &Geom2dAdaptorCurve, u: f64) -> Result<(Dir2d, Dir2d, f64)> {
        let curve = e.curve().ok_or(Error::NoSuchObject("Geom2dHatch_Intersector: empty curve"))?;
        let mut prop = CLProps2d::new(curve, u, 2, precision::p_confusion())?;
        let mut c = 0.0;
        let tang = if prop.is_tangent_defined()? {
            let t = prop.tangent()?;
            c = prop.curvature()?;
            t
        } else {
            Dir2d::new(1.0, 0.0)?
        };
        let norm = if c > precision::p_confusion() && c < f64::MAX {
            prop.normal()?
        } else {
            Dir2d::new(tang.y(), -tang.x())?
        };
        Ok((tang, norm, c))
    }
}

/// Geom2dHatch_Element
#[derive(Clone)]
struct Element {
    curve: Geom2dAdaptorCurve,
    orientation: Orientation,
}

const PROBING_START: f64 = 0.123;
const PROBING_END: f64 = 0.8;
const PROBING_STEP: f64 = 0.2111;

/// Geom2dHatch_Elements: the wire, as the classifier walks over it.
#[derive(Clone, Default)]
struct Elements {
    map: IntMap<Element>,
}

/// Where the next probing segment starts.
struct Probe {
    cur_edge: usize,
    cur_edge_par: f64,
}

impl Elements {
    /// OtherSegment(P, L, Par)
    fn other_segment(&self, probe: &mut Probe, p: &Pnt2d) -> Result<Option<(Lin2d, f64)>> {
        for (i, (_, item)) in self.map.iter().enumerate() {
            if i + 1 < probe.cur_edge {
                continue;
            }
            let e = &item.curve;
            if matches!(item.orientation, Orientation::Forward | Orientation::Reversed) {
                let (mut fpar, mut lpar) = (e.first_parameter(), e.last_parameter());
                if precision::is_negative_infinite(fpar) {
                    if precision::is_positive_infinite(lpar) {
                        fpar = -1.0;
                        lpar = 1.0;
                    } else {
                        fpar = lpar - 1.0;
                    }
                } else if precision::is_positive_infinite(lpar) {
                    lpar = fpar + 1.0;
                }
                while probe.cur_edge_par < PROBING_END {
                    occt_parallel::tick();
                    let here = probe.cur_edge_par;
                    let param = here * fpar + (1.0 - here) * lpar;
                    let d1 = e.d1(param)?;
                    let lin_vec = Vec2d::from_points(p, &d1.p);
                    let par = lin_vec.square_magnitude();
                    if par > precision::square_p_confusion() {
                        let lin_dir = Dir2d::from_vec(&lin_vec)?;
                        let mut tan = d1.d1;
                        let tan_mod = tan.square_magnitude();
                        if tan_mod < precision::square_p_confusion() {
                            probe.cur_edge_par += PROBING_STEP;
                            continue;
                        }
                        tan.divide(tan_mod.sqrt());
                        let sin_a = tan.crossed(&Vec2d::new(lin_dir.x(), lin_dir.y()));
                        if sin_a.abs() < 0.001 && here + PROBING_STEP < PROBING_END {
                            // The line goes almost along the edge there.
                            probe.cur_edge_par += PROBING_STEP;
                            continue;
                        }
                        let l = Lin2d::new(*p, lin_dir);
                        if l.square_distance(&e.value(fpar)?) > precision::square_p_confusion()
                            && l.square_distance(&e.value(lpar)?) > precision::square_p_confusion()
                        {
                            probe.cur_edge_par += PROBING_STEP;
                            if probe.cur_edge_par >= PROBING_END {
                                probe.cur_edge += 1;
                                probe.cur_edge_par = PROBING_START;
                            }
                            return Ok(Some((l, par.sqrt())));
                        }
                    }
                    probe.cur_edge_par += PROBING_STEP;
                }
            }
            probe.cur_edge += 1;
            probe.cur_edge_par = PROBING_START;
        }
        Ok(None)
    }

    /// Geom2dHatch_Classifier: TopClass_FaceClassifier over the elements, which are one wire.
    fn classify(&self, p: &Pnt2d, tol: f64) -> Result<State> {
        let mut probe = Probe { cur_edge: 1, cur_edge_par: PROBING_START };
        let mut classifier = Classifier2d::default();
        let mut segment = self.other_segment(&mut probe, p)?;
        let mut state = State::Unknown;
        let mut no_wires = true;
        while let Some((line, param)) = segment {
            occt_parallel::tick();
            no_wires = false;
            classifier.reset(&line, param, tol);
            for (_, item) in self.map.iter() {
                if !matches!(item.orientation, Orientation::Forward | Orientation::Reversed) {
                    continue;
                }
                classifier.clear_closest();
                let inter = Intersector::perform(&line, classifier.parameter(), tol, &item.curve)?;
                if inter.is_done() {
                    classifier.compare(inter.points(), inter.segments(), item.orientation, |u| {
                        Intersector::local_geometry(&item.curve, u)
                            .map_err(|_| occt_classify::Error::NotDone("Geom2dHatch_Intersector::LocalGeometry"))
                    })?;
                }
                if classifier.state() == State::On {
                    return Ok(State::On);
                }
            }
            state = classifier.state();
            if state == State::Out {
                return Ok(state);
            }
            if !classifier.is_head_or_end() && state != State::Unknown {
                break;
            }
            segment = self.other_segment(&mut probe, p)?;
        }
        Ok(if no_wires { State::In } else { state })
    }
}

/// Geom2dHatch_Hatching
#[derive(Clone)]
struct Hatching {
    curve: Geom2dAdaptorCurve,
    trim_done: bool,
    is_done: bool,
    status: ErrorStatus,
    points: Vec<PointOnHatching>,
    domains: Vec<Domain>,
}

impl Hatching {
    fn new(curve: Geom2dAdaptorCurve) -> Self {
        Hatching {
            curve,
            trim_done: false,
            is_done: false,
            status: ErrorStatus::NoProblem,
            points: Vec::new(),
            domains: Vec::new(),
        }
    }

    fn add_point(&mut self, point: PointOnHatching, confusion: f64) {
        match self.points.iter().position(|p| !p.is_lower(&point, confusion)) {
            None => self.points.push(point),
            Some(i) if self.points[i].is_greater(&point, confusion) => self.points.insert(i, point),
            Some(i) => {
                for e in &point.points {
                    self.points[i].add_point(e, confusion);
                }
            }
        }
        if self.is_done {
            self.clear_domains();
        }
    }

    fn clear_points(&mut self) {
        if self.is_done {
            self.clear_domains();
        }
        self.points.clear();
        self.trim_done = false;
    }

    fn clear_domains(&mut self) {
        self.domains.clear();
        self.is_done = false;
    }

    /// A point of the hatching, to classify it when nothing crosses it.
    fn classification_point(&self) -> Result<Pnt2d> {
        let (a, b) = (self.curve.first_parameter(), self.curve.last_parameter());
        let t = if b >= precision::infinite() {
            if a <= -precision::infinite() {
                0.0
            } else {
                a
            }
        } else {
            b
        };
        Ok(self.curve.value(t)?)
    }
}

/// Geom2dHatch_Hatcher
#[derive(Clone)]
pub struct Hatcher {
    intersector: Intersector,
    confusion_2d: f64,
    confusion_3d: f64,
    keep_points: bool,
    keep_segments: bool,
    elements: Elements,
    nb_elements: i32,
    hatchings: IntMap<Hatching>,
    nb_hatchings: i32,
}

impl Hatcher {
    pub fn new(
        intersector: Intersector,
        confusion_2d: f64,
        confusion_3d: f64,
        keep_points: bool,
        keep_segments: bool,
    ) -> Self {
        Hatcher {
            intersector,
            confusion_2d,
            confusion_3d,
            keep_points,
            keep_segments,
            elements: Elements::default(),
            nb_elements: 0,
            hatchings: IntMap::new(),
            nb_hatchings: 0,
        }
    }

    fn hatching(&self, ind_h: i32) -> Result<&Hatching> {
        self.hatchings.get(&ind_h).ok_or(Error::NoSuchObject("Geom2dHatch_Hatcher: no such hatching"))
    }

    fn change_hatching(&mut self, ind_h: i32) -> Result<&mut Hatching> {
        self.hatchings.get_mut(&ind_h).ok_or(Error::NoSuchObject("Geom2dHatch_Hatcher: no such hatching"))
    }

    pub fn add_element(&mut self, curve: Geom2dAdaptorCurve, orientation: Orientation) -> i32 {
        let ind_e = (1..=self.nb_elements).find(|i| !self.elements.map.contains_key(i)).unwrap_or(self.nb_elements + 1);
        self.nb_elements = self.nb_elements.max(ind_e);
        self.elements.map.insert(ind_e, Element { curve, orientation });
        for ind_h in 1..=self.nb_hatchings {
            if let Some(h) = self.hatchings.get_mut(&ind_h) {
                h.clear_points();
            }
        }
        ind_e
    }

    pub fn add_hatching(&mut self, curve: Geom2dAdaptorCurve) -> i32 {
        let ind_h = (1..=self.nb_hatchings).find(|i| !self.hatchings.contains_key(i)).unwrap_or(self.nb_hatchings + 1);
        self.nb_hatchings = self.nb_hatchings.max(ind_h);
        self.hatchings.insert(ind_h, Hatching::new(curve));
        ind_h
    }

    pub fn remove_hatching(&mut self, ind_h: i32) {
        self.hatchings.remove(&ind_h);
        if ind_h == self.nb_hatchings {
            self.nb_hatchings -= 1;
        }
    }

    pub fn clear_hatchings(&mut self) {
        self.hatchings.clear();
        self.nb_hatchings = 0;
    }

    /// Trims every hatching.
    pub fn trim_all(&mut self) -> Result<()> {
        for ind_h in 1..=self.nb_hatchings {
            if self.hatchings.contains_key(&ind_h) {
                self.trim(ind_h)?;
            }
        }
        Ok(())
    }

    pub fn trim_done(&self, ind_h: i32) -> bool {
        self.hatchings.get(&ind_h).is_some_and(|h| h.trim_done)
    }

    pub fn is_done(&self, ind_h: i32) -> bool {
        self.hatchings.get(&ind_h).is_some_and(|h| h.is_done)
    }

    pub fn status(&self, ind_h: i32) -> Option<ErrorStatus> {
        self.hatchings.get(&ind_h).map(|h| h.status)
    }

    pub fn domains(&self, ind_h: i32) -> &[Domain] {
        self.hatchings.get(&ind_h).map_or(&[], |h| &h.domains)
    }

    /// Domain(IndH, IDom), from 1.
    pub fn domain(&self, ind_h: i32, i_dom: i32) -> Result<&Domain> {
        let i = usize::try_from(i_dom).ok().and_then(|i| i.checked_sub(1));
        i.and_then(|i| self.domains(ind_h).get(i)).ok_or(Error::OutOfRange("Geom2dHatch_Hatcher::Domain"))
    }

    /// The same domain to change. The C++ has only the constant one; who writes to it casts.
    pub fn change_domain(&mut self, ind_h: i32, i_dom: i32) -> Result<&mut Domain> {
        let i = usize::try_from(i_dom).ok().and_then(|i| i.checked_sub(1));
        let domains = &mut self.change_hatching(ind_h)?.domains;
        i.and_then(|i| domains.get_mut(i)).ok_or(Error::OutOfRange("Geom2dHatch_Hatcher::Domain"))
    }

    pub fn hatching_curve(&self, ind_h: i32) -> Result<&Geom2dAdaptorCurve> {
        Ok(&self.hatching(ind_h)?.curve)
    }

    /// Point(IndH, IndP) for all points of a hatching.
    pub fn points(&self, ind_h: i32) -> &[PointOnHatching] {
        self.hatchings.get(&ind_h).map_or(&[], |h| &h.points)
    }

    /// Trim(Curve): adds a hatching and trims it.
    pub fn trim_curve(&mut self, curve: Geom2dAdaptorCurve) -> Result<i32> {
        let ind_h = self.add_hatching(curve);
        self.trim(ind_h)?;
        Ok(ind_h)
    }

    /// Trims a hatching by every element.
    pub fn trim(&mut self, ind_h: i32) -> Result<()> {
        self.change_hatching(ind_h)?.clear_points();
        let mut all_ok = true;
        for ind_e in 1..=self.nb_elements {
            if self.elements.map.contains_key(&ind_e) {
                let ok = self.trim_by(ind_h, ind_e)?;
                all_ok = all_ok && ok;
            }
        }
        let h = self.change_hatching(ind_h)?;
        h.trim_done = true;
        if !all_ok {
            h.status = ErrorStatus::TrimFailure;
            return Ok(());
        }
        let mut points = std::mem::take(&mut h.points);
        for p in &mut points {
            let ok = self.global_transition(p)?;
            all_ok = all_ok && ok;
        }
        let h = self.change_hatching(ind_h)?;
        h.points = points;
        h.status = if all_ok { ErrorStatus::NoProblem } else { ErrorStatus::TransitionFailure };
        Ok(())
    }

    fn trim_by(&mut self, ind_h: i32, ind_e: i32) -> Result<bool> {
        let (conf2d, conf3d) = (self.confusion_2d, self.confusion_3d);
        let element = self.elements.map.get(&ind_e).ok_or(Error::NoSuchObject("Geom2dHatch_Hatcher: no such element"))?;
        let inter = self.intersector.intersect(&self.hatching(ind_h)?.curve, &element.curve)?;
        if !inter.is_done() {
            return Ok(false);
        }
        let hatching = self.change_hatching(ind_h)?;
        let mut add = |pnt: &IntersectionPoint, seg_beg: bool, seg_end: bool| -> Result<()> {
            let mut e = PointOnElement::new(pnt)?;
            e.p.index = ind_e;
            e.p.seg_beg = seg_beg;
            e.p.seg_end = seg_end;
            let mut h = PointOnHatching::new(pnt);
            h.p.index = ind_h;
            h.add_point(&e, conf2d);
            hatching.add_point(h, conf2d);
            Ok(())
        };
        for p in inter.points() {
            add(p, false, false)?;
        }
        for seg in inter.segments() {
            let first = if seg.has_first_point() { Some(seg.first_point()?) } else { None };
            let last = if seg.has_last_point() { Some(seg.last_point()?) } else { None };
            if let (Some(p1), Some(p2)) = (first, last) {
                let decided = |t: TypeTrans| t != TypeTrans::Touch && t != TypeTrans::Undecided;
                let (t1h, t1e) = (p1.transition_of_first(), p1.transition_of_second());
                let (t2h, t2e) = (p2.transition_of_first(), p2.transition_of_second());
                let (y1h, y1e) = (t1h.transition_type(), t1e.transition_type());
                let (y2h, y2e) = (t2h.transition_type(), t2e.transition_type());
                let is_conf2d = (p1.param_on_first() - p2.param_on_first()).abs() <= conf2d;
                let is_conf3d = !is_conf2d
                    && decided(y1h)
                    && decided(y1e)
                    && decided(y2h)
                    && decided(y2e)
                    && y1h == y2h
                    && y1e == y2e
                    && p1.value().distance(p2.value()) <= conf3d;
                if is_conf2d || is_conf3d {
                    // A segment that short counts as one point.
                    let place = |a: Position, b: Position| match a {
                        Position::Middle => position_of(b),
                        _ => position_of(a),
                    };
                    let position = place(t1e.position_on_curve(), t2e.position_on_curve());
                    let state = |t: TypeTrans| if t == TypeTrans::In { State::Out } else { State::In };
                    let e = PointOnElement {
                        p: HatchPoint {
                            index: ind_e,
                            param: (p1.param_on_second() + p2.param_on_second()) / 2.0,
                            position,
                            before: state(y1h),
                            after: state(y2h),
                            ..HatchPoint::default()
                        },
                        kind: if position == Orientation::Internal {
                            IntersectionType::True
                        } else {
                            IntersectionType::Touch
                        },
                    };
                    let mut h = PointOnHatching {
                        p: HatchPoint {
                            index: ind_h,
                            param: (p1.param_on_first() + p2.param_on_first()) / 2.0,
                            position: place(t1h.position_on_curve(), t2h.position_on_curve()),
                            ..HatchPoint::default()
                        },
                        points: Vec::new(),
                    };
                    h.add_point(&e, conf2d);
                    hatching.add_point(h, conf2d);
                    continue;
                }
            }
            let mut add = |pnt: &IntersectionPoint, seg_beg: bool| -> Result<()> {
                let mut e = PointOnElement::new(pnt)?;
                e.p.index = ind_e;
                e.p.seg_beg = seg_beg;
                e.p.seg_end = !seg_beg;
                let mut h = PointOnHatching::new(pnt);
                h.p.index = ind_h;
                h.add_point(&e, conf2d);
                hatching.add_point(h, conf2d);
                Ok(())
            };
            if let Some(p) = first {
                add(p, true)?;
            }
            if let Some(p) = last {
                add(p, false)?;
            }
        }
        Ok(true)
    }

    /// GlobalTransition(Point): the states on both sides of a point, from all elements that pass there.
    fn global_transition(&self, point: &mut PointOnHatching) -> Result<bool> {
        let curve_h = &self.hatching(point.p.index)?.curve;
        let (t2d, n2d, curvature) = Intersector::local_geometry(curve_h, point.p.param)?;
        let tangent = Dir::new(t2d.x(), t2d.y(), 0.0)?;
        let normal = if curvature < precision::confusion() {
            Dir::new(-t2d.y(), t2d.x(), 0.0)?
        } else {
            Dir::new(n2d.x(), n2d.y(), 0.0)?
        };
        let mut complex = CurveTransition::default();
        complex.reset_full(tangent, normal, curvature);

        let (mut seg_beg, mut seg_end) = (false, false);
        for e in &point.points {
            seg_beg = seg_beg || e.p.seg_beg;
            seg_end = seg_end || e.p.seg_end;
            let element =
                self.elements.map.get(&e.p.index).ok_or(Error::NoSuchObject("Geom2dHatch_Hatcher: no such element"))?;
            let to_reverse = element.orientation == Orientation::Reversed;
            let (t2d, n2d, curvature) = Intersector::local_geometry(&element.curve, e.p.param)?;

            let sided = |a: Orientation, b: Orientation| if to_reverse { b } else { a };
            let local = match element.orientation {
                Orientation::Internal => Orientation::Internal,
                Orientation::External => Orientation::External,
                _ => {
                    let inside = e.kind == IntersectionType::Tangent && e.p.position == Orientation::Internal;
                    match e.p.before {
                        State::In if inside => sided(Orientation::Internal, Orientation::External),
                        State::Out if inside => sided(Orientation::External, Orientation::Internal),
                        State::In => sided(Orientation::Reversed, Orientation::Forward),
                        State::Out => sided(Orientation::Forward, Orientation::Reversed),
                        _ => Orientation::External,
                    }
                }
            };
            let along = match e.p.position {
                Orientation::Internal => Orientation::Internal,
                Orientation::Reversed => sided(Orientation::Reversed, Orientation::Forward),
                Orientation::Forward => sided(Orientation::Forward, Orientation::Reversed),
                Orientation::External => Orientation::Forward,
            };
            let tangent = if to_reverse {
                Dir::new(-t2d.x(), -t2d.y(), 0.0)?
            } else {
                Dir::new(t2d.x(), t2d.y(), 0.0)?
            };
            let normal = Dir::new(n2d.x(), n2d.y(), 0.0)?;
            complex.compare(precision::angular(), &tangent, &normal, curvature, local, along);
        }

        let (before, after) = (complex.state_before(), complex.state_after());
        let known = |s: State| s == State::In || s == State::Out;
        if !known(before) || !known(after) {
            return Ok(false);
        }
        point.p.before = before;
        point.p.after = after;
        point.p.seg_beg = seg_beg;
        point.p.seg_end = seg_end;
        Ok(true)
    }

    /// Computes the domains of a hatching: the pieces between its points that lie inside.
    pub fn compute_domains(&mut self, ind_h: i32) -> Result<()> {
        let h = self.change_hatching(ind_h)?;
        h.clear_domains();
        if !h.trim_done {
            self.trim(ind_h)?;
        }
        let h = self.hatching(ind_h)?;
        if h.status != ErrorStatus::NoProblem {
            return Ok(());
        }
        if h.points.is_empty() {
            let inside = self.elements.classify(&h.classification_point()?, 0.0000001)? == State::In;
            let h = self.change_hatching(ind_h)?;
            if inside {
                h.domains.push(Domain::default());
            }
            h.is_done = true;
            return Ok(());
        }
        let (keep_points, keep_segments) = (self.keep_points, self.keep_segments);
        let h = self.change_hatching(ind_h)?;
        let (is_done, status) = domains_between(&h.points, keep_points, keep_segments, &mut h.domains);
        h.is_done = is_done;
        h.status = status;
        Ok(())
    }
}

/// The loop of ComputeDomains(IndH) over the points of a hatching: whether it is done, and its status.
fn domains_between(
    pts: &[PointOnHatching],
    points: bool,
    segments: bool,
    domains: &mut Vec<Domain>,
) -> (bool, ErrorStatus) {
    let mut status = ErrorStatus::NoProblem;
    let nb_pnt = pts.len();
    // The point where the current piece begins; `Some(None)` is the start of the hatching.
    let mut sav: Option<Option<usize>> = None;
    let mut nb_opened_segments = 0;
    for (i, cur) in pts.iter().enumerate() {
        // A piece ends here but none was begun: done with what is there, a failure when there is nothing.
        let parity = if domains.is_empty() { (false, ErrorStatus::IncoherentParity) } else { (true, status) };
        let (first_point, last_point) = (i == 0, i + 1 == nb_pnt);
        let (mut before, mut after) = (cur.p.before, cur.p.after);
        let (seg_beg, seg_end) = (cur.p.seg_beg, cur.p.seg_end);
        let known = |s: State| if s == State::Unknown { State::In } else { s };
        let from = |s: Option<usize>| s.map(|k| pts[k].clone());

        if first_point {
            sav = None;
            nb_opened_segments = 0;
            if seg_end && seg_beg {
                after = known(after);
                before = known(before);
                if segments {
                    sav = Some(None);
                }
            } else if seg_end {
                after = known(after);
                if segments {
                    sav = Some(None);
                }
            } else {
                if seg_beg {
                    before = known(before);
                }
                if before == State::In {
                    sav = Some(None);
                }
            }
        }
        if last_point {
            if seg_end {
                after = known(after);
            }
            if seg_beg {
                before = known(before);
            }
        }

        let mut to_append = None;
        let piece = |s: Option<usize>| Domain { first_point: from(s), second_point: Some(cur.clone()) };
        let alone = || Domain { first_point: Some(cur.clone()), second_point: Some(cur.clone()) };
        if seg_end && seg_beg {
            if before != State::In && after != State::In {
                return (false, ErrorStatus::IncompatibleStates);
            }
            if points {
                if segments {
                    let Some(s) = sav else { return parity };
                    to_append = Some(piece(s));
                    sav = Some(Some(i));
                } else {
                    if sav.is_some() && !(before == State::In && after == State::In) {
                        return parity;
                    }
                    to_append = Some(alone());
                    sav = None;
                }
            }
        } else if seg_end {
            if segments {
                if after == State::Out {
                    let Some(s) = sav else { return parity };
                    to_append = Some(piece(s));
                } else if points {
                    to_append = Some(piece(sav.flatten()));
                    sav = Some(Some(i));
                }
            } else if after == State::In {
                sav = Some(Some(i));
            }
            nb_opened_segments -= 1;
        } else if seg_beg {
            if segments {
                if before == State::Out {
                    sav = Some(Some(i));
                } else if points {
                    let Some(s) = sav else { return parity };
                    to_append = Some(piece(s));
                    sav = Some(Some(i));
                }
            } else if before == State::In {
                let Some(s) = sav else { return parity };
                to_append = Some(piece(s));
                sav = Some(Some(i));
            }
            nb_opened_segments += 1;
        } else {
            if before == State::Out && after == State::Out && nb_pnt == 2 {
                if first_point {
                    after = State::In;
                } else {
                    before = State::In;
                }
            }
            match (before, after) {
                (State::Out, State::Out) => {
                    if sav.is_some() {
                        return parity;
                    }
                    if points {
                        to_append = Some(alone());
                        sav = Some(Some(i));
                    }
                }
                (State::Out, State::In) => sav = Some(Some(i)),
                (State::In, State::Out) => {
                    let Some(s) = sav else { return parity };
                    to_append = Some(piece(s));
                    sav = None;
                }
                (State::In, State::In) => {
                    if points {
                        if nb_opened_segments == 0 {
                            let Some(s) = sav else {
                                // The only failure that does not end the loop.
                                status = parity.1;
                                continue;
                            };
                            to_append = Some(piece(s));
                            sav = Some(Some(i));
                        } else if segments {
                            let Some(s) = sav else { return parity };
                            to_append = Some(piece(s));
                            sav = Some(Some(i));
                        } else {
                            if sav.is_some() {
                                return parity;
                            }
                            to_append = Some(alone());
                            sav = None;
                        }
                    }
                }
                _ => return (false, ErrorStatus::IncompatibleStates),
            }
        }
        domains.extend(to_append);

        if last_point {
            let open = if seg_beg { segments } else { after == State::In };
            if open {
                let Some(s) = sav else { return parity };
                domains.push(Domain { first_point: from(s), second_point: None });
            }
        }
    }
    (true, status)
}
