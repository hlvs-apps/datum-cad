// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep_EdgeInterferenceTool`, `HLRBRep_EdgeIList`, `HLRBRep_VertexList`, `HLRBRep_AreaLimit` and
//! `HLRBRep_EdgeBuilder`, with `TopCnx_EdgeFaceTransition`: from the interferences along an edge to its parts.

use super::data::HlrData;
use crate::hlralgo::{Interference, Intersection};
use crate::Result;
use occt_classify::top_trans::CurveTransition;
use occt_gp::{Dir, Dir2d};
use occt_topo::top_abs::{Orientation, State};

/// TopCnx_EdgeFaceTransition: the transition of an edge at a point where it meets several borders of a face.
#[derive(Clone, Debug, Default)]
struct EdgeFaceTransition {
    curve: CurveTransition,
    nb_bound_forward: i32,
    nb_bound_reversed: i32,
}

impl EdgeFaceTransition {
    fn new(tgt: Dir, norm: Dir, curv: f64) -> Self {
        let mut t = Self::default();
        t.curve.reset_full(tgt, norm, curv);
        t
    }
    #[allow(clippy::too_many_arguments)]
    fn add_interference(&mut self, tole: f64, tang: &Dir, norm: &Dir, curv: f64, i: &Interference) {
        self.curve.compare(tole, tang, norm, curv, i.transition, i.orientation);
        match i.boundary_transition {
            Orientation::Forward => self.nb_bound_forward += 1,
            Orientation::Reversed => self.nb_bound_reversed += 1,
            _ => {}
        }
    }
    fn transition(&self) -> Orientation {
        match (self.curve.state_before(), self.curve.state_after()) {
            (State::In, State::Out) => Orientation::Reversed,
            (State::Out, State::In) => Orientation::Forward,
            (State::Out, State::Out) => Orientation::External,
            _ => Orientation::Internal,
        }
    }
    fn boundary_transition(&self) -> Orientation {
        match self.nb_bound_forward.cmp(&self.nb_bound_reversed) {
            std::cmp::Ordering::Greater => Orientation::Forward,
            std::cmp::Ordering::Less => Orientation::Reversed,
            std::cmp::Ordering::Equal => Orientation::External,
        }
    }
}

/// HLRBRep_EdgeInterferenceTool: the two ends of the edge that is being hidden.
#[derive(Clone, Copy, Debug, Default)]
pub struct EdgeInterferenceTool {
    inter: [Intersection; 2],
}

fn flat(d: &Dir2d) -> Result<Dir> {
    Ok(Dir::new(d.x(), d.y(), 0.0)?)
}

impl EdgeInterferenceTool {
    /// LoadEdge()
    pub fn new(ds: &HlrData) -> Self {
        let ed = &ds.edges[ds.edge()];
        let (p1, t1, p2, t2) = ed.status.bounds();
        let end = |parameter, tolerance, index| Intersection { parameter, tolerance, index, ..Default::default() };
        EdgeInterferenceTool { inter: [end(p1, t1, ed.v_sta), end(p2, t2, ed.v_end)] }
    }
}

/// SameInterferences(I1, I2): do both lie on one vertex?
fn same_interferences(i1: &Interference, i2: &Interference) -> bool {
    let (ind1, ind2) = (i1.intersection.index, i2.intersection.index);
    ind1 != 0 && ind2 != 0 && ind1 == ind2
}

/// HLRBRep_EdgeIList::AddInterference(IL, I, T)
pub fn add_interference(il: &mut Vec<Interference>, i: Interference) {
    let p = i.intersection.parameter;
    let at = il.iter().position(|x| p < x.intersection.parameter).unwrap_or(il.len());
    il.insert(at, i);
}

/// HLRBRep_EdgeIList::ProcessComplex(IL, T): the interferences on one vertex become one.
pub fn process_complex(il: &mut Vec<Interference>, ds: &mut HlrData) -> Result<()> {
    const TOL_ANG: f64 = 0.0001;
    let mut it1 = 0;
    while it1 < il.len() {
        occt_parallel::tick();
        if it1 + 1 < il.len() && same_interferences(&il[it1], &il[it1 + 1]) {
            let (t, n, c) = ds.local_le_geometry_2d(il[it1].intersection.parameter)?;
            let mut trans = EdgeFaceTransition::new(flat(&t)?, flat(&n)?, c);
            let mut add = |i: &Interference| -> Result<()> {
                let (fe, param) = i.boundary.value_2d();
                let (t, n, c) = ds.local_fe_geometry_2d(fe as usize, param)?;
                trans.add_interference(TOL_ANG, &flat(&t)?, &flat(&n)?, c, i);
                Ok(())
            };
            add(&il[it1])?;
            while it1 + 1 < il.len() && same_interferences(&il[it1], &il[it1 + 1]) {
                occt_parallel::tick();
                add(&il[it1 + 1])?;
                il.remove(it1 + 1);
            }
            il[it1].transition = trans.transition();
            il[it1].boundary_transition = trans.boundary_transition();
        }
        it1 += 1;
    }
    Ok(())
}

/// HLRBRep_AreaLimit: a point on the edge with the state of the face and of the edge on both sides of it.
#[derive(Clone, Copy, Debug)]
struct AreaLimit {
    vertex: Intersection,
    state_before: State,
    state_after: State,
    edge_before: State,
    edge_after: State,
}

fn around(o: Orientation) -> (State, State) {
    match o {
        Orientation::Forward => (State::Out, State::In),
        Orientation::Reversed => (State::In, State::Out),
        Orientation::Internal => (State::In, State::In),
        Orientation::External => (State::Out, State::Out),
    }
}

/// HLRBRep_VertexList(T, IL): the ends of the edge and its interferences in the order of their parameters, an end and
/// an interference on it as one.
fn limits_of(tool: &EdgeInterferenceTool, il: &[Interference]) -> Vec<AreaLimit> {
    let mut limits = Vec::new();
    let (mut i, mut cur) = (0, 0);
    loop {
        occt_parallel::tick();
        let mut from_interf = il.get(i);
        let mut from_edge = tool.inter.get(cur);
        if let (Some(k), Some(v)) = (from_interf, from_edge) {
            let end = if cur == 0 { Orientation::Forward } else { Orientation::Reversed };
            let same = k.intersection.index == v.index || k.intersection.orientation == end;
            if !same {
                if v.parameter < k.intersection.parameter {
                    from_interf = None;
                } else {
                    from_edge = None;
                }
            }
        }
        let vertex = match (from_edge, from_interf) {
            (Some(v), _) => *v,
            (None, Some(k)) => k.intersection,
            (None, None) => return limits,
        };
        let mut l = AreaLimit {
            vertex,
            state_before: State::Unknown,
            state_after: State::Unknown,
            edge_before: State::Unknown,
            edge_after: State::Unknown,
        };
        if from_edge.is_some() {
            (l.edge_before, l.edge_after) = around(if cur == 0 { Orientation::Forward } else { Orientation::Reversed });
            cur += 1;
        }
        if let Some(k) = from_interf {
            (l.state_before, l.state_after) = around(k.transition);
            if matches!(k.boundary_transition, Orientation::Forward | Orientation::Internal) {
                l.state_after = State::On;
            }
            if matches!(k.boundary_transition, Orientation::Reversed | Orientation::Internal) {
                l.state_before = State::On;
            }
            i += 1;
        }
        limits.push(l);
    }
}

/// A part of an edge: its ends with their tolerances.
pub type Part = (f64, f32, f64, f32);

/// HLRBRep_EdgeBuilder
pub struct EdgeBuilder {
    limits: Vec<AreaLimit>,
    left: Option<usize>,
    right: Option<usize>,
    to_build: State,
    /// 1: the left end, 2: the right end, 3: none.
    current: i32,
}

impl EdgeBuilder {
    /// HLRBRep_EdgeBuilder(VList). The list of an edge is never periodic, and holds its two ends at least.
    pub fn new(tool: &EdgeInterferenceTool, il: &[Interference]) -> Self {
        let mut limits = limits_of(tool, il);
        let first = |s: &dyn Fn(&AreaLimit) -> [State; 2]| {
            limits.iter().flat_map(s).find(|s| *s != State::Unknown).unwrap_or(State::Unknown)
        };
        let mut stat = first(&|l| [l.state_before, l.state_after]);
        let mut estat = first(&|l| [l.edge_before, l.edge_after]);
        if estat == State::Unknown {
            estat = State::In;
        }
        let spread = |stat: &mut State, before: &mut State, after: &mut State| {
            if *before == State::Unknown {
                *before = *stat;
            } else {
                *stat = *after;
            }
            if *after == State::Unknown {
                *after = *stat;
            }
        };
        for l in &mut limits {
            spread(&mut stat, &mut l.state_before, &mut l.state_after);
            spread(&mut estat, &mut l.edge_before, &mut l.edge_after);
        }
        EdgeBuilder { limits, left: None, right: None, to_build: State::Unknown, current: 3 }
    }

    fn next_area(&mut self) {
        self.left = self.right;
        self.right = self.right.map(|r| r + 1).filter(|r| *r < self.limits.len());
    }
    /// HasArea(): the area before the first limit does not count.
    fn has_area(&self) -> bool {
        !(self.left.is_none() && self.right.is_none()) && self.right != Some(0)
    }
    fn area_state(&self) -> State {
        match (self.left, self.right) {
            (_, Some(r)) => self.limits[r].state_before,
            (Some(l), None) => self.limits[l].state_after,
            (None, None) => State::Unknown,
        }
    }
    fn area_edge_state(&self) -> State {
        match (self.left, self.right) {
            (_, Some(r)) => self.limits[r].edge_before,
            (Some(l), None) => self.limits[l].edge_after,
            (None, None) => State::Unknown,
        }
    }
    fn wanted(&self) -> bool {
        self.area_state() == self.to_build && self.area_edge_state() == State::In
    }
    fn start_edge(&mut self) {
        self.current = if self.left.is_none() { 2 } else { 1 };
    }

    /// Builds(ToBuild)
    fn builds(&mut self, to_build: State) {
        self.to_build = to_build;
        self.left = None;
        self.right = (!self.limits.is_empty()).then_some(0);
        loop {
            occt_parallel::tick();
            if self.wanted() {
                return self.start_edge();
            }
            self.next_area();
            if !self.has_area() {
                break;
            }
        }
        self.current = 3;
    }

    /// NextEdge()
    fn next_edge(&mut self) {
        while self.area_state() == self.to_build {
            occt_parallel::tick();
            self.next_area();
        }
        while self.has_area() {
            occt_parallel::tick();
            if self.wanted() {
                return self.start_edge();
            }
            self.next_area();
        }
    }

    /// NextVertex()
    fn next_vertex(&mut self) {
        if self.current == 1 {
            self.current = if self.right.is_none() { 3 } else { 2 };
        } else {
            self.next_area();
            self.current = if self.wanted() { 2 } else { 3 };
        }
    }

    /// The parts of the edge in the given state that have two ends and some length: Builds, then the loop over
    /// MoreEdges and MoreVertices as HLRBRep_Hider::Hide writes it out four times.
    pub fn parts(&mut self, to_build: State) -> Vec<Part> {
        let mut parts = Vec::new();
        self.builds(to_build);
        while self.has_area() {
            occt_parallel::tick();
            let (mut start, mut end) = (None, None);
            while self.current < 3 {
                occt_parallel::tick();
                let Some(at) = (if self.current == 1 { self.left } else { self.right }) else { break };
                let l = &self.limits[at];
                // Orientation(): INTERNAL where nothing changes.
                if l.state_before != l.state_after || l.edge_before != l.edge_after {
                    let v = Some((l.vertex.parameter, l.vertex.tolerance));
                    if self.current == 1 {
                        start = v;
                    } else {
                        end = v;
                    }
                }
                self.next_vertex();
            }
            if let (Some((p1, tol1)), Some((p2, tol2))) = (start, end) {
                if p2 - p1 > 1.0e-7 {
                    parts.push((p1, tol1, p2, tol2));
                }
            }
            self.next_edge();
        }
        parts
    }
}
