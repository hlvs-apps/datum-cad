// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeAnalysis_FreeBounds and ShapeAnalysis_BoxBndTree: the free edges of a body, chained to wires.

use occt_bnd::BndBox;
use occt_extrema2::ubtree::{Selector, UBTree, UBTreeFiller};
use occt_sewing::sewing::Sewing;

use crate::prelude::*;
use crate::shape_analysis::edge::ShapeAnalysisEdge;
use crate::shape_analysis::find_bounds;
use crate::shape_analysis::shell::ShapeAnalysisShell;
use crate::shape_analysis::wire::ShapeAnalysisWire;
use crate::shape_extend::explorer::{compound_from_seq, seq_from_compound};
use crate::Result;

/// ShapeAnalysis_FreeBounds.
#[derive(Clone, Debug, Default)]
pub struct FreeBounds {
    wires: Compound,
    edges: Compound,
    tolerance: f64,
    shared: bool,
    split_closed: bool,
    split_open: bool,
}

/// ShapeAnalysis_BoxBndTreeSelector: the wire that continues the current one best.
struct BoxBndTreeSelector {
    f_box: BndBox,
    l_box: BndBox,
    /// Bounds of each wire, from 1.
    bounds: Vec<(Vertex, Vertex)>,
    shared: bool,
    nb: i32,
    f_vertex: Vertex,
    l_vertex: Vertex,
    f_pnt: Pnt,
    l_pnt: Pnt,
    /// The wires that are used up.
    list: Vec<bool>,
    tol: f64,
    min3d: f64,
    /// 0: the first (at the start of the wire), 1: the last (at its end).
    indices: [i32; 2],
    status: i32,
    stop: bool,
}

impl BoxBndTreeSelector {
    fn new(wires: &[Shape], shared: bool) -> Self {
        BoxBndTreeSelector {
            f_box: BndBox::new(),
            l_box: BndBox::new(),
            bounds: wires.iter().map(find_bounds).collect(),
            shared,
            nb: 0,
            f_vertex: Vertex::default(),
            l_vertex: Vertex::default(),
            f_pnt: Pnt::new(0., 0., 0.),
            l_pnt: Pnt::new(0., 0., 0.),
            list: vec![false; wires.len() + 1],
            tol: 1e-7,
            min3d: 1e-7,
            indices: [0; 2],
            status: 0,
            stop: false,
        }
    }
    fn last_check_status(&self, s: Status) -> bool {
        decode_status(self.status, s)
    }
    fn load_list(&mut self, i: usize) {
        self.list[i] = true;
    }
}

impl Selector<BndBox> for BoxBndTreeSelector {
    type Error = crate::Error;
    fn reject(&mut self, b: &BndBox) -> bool {
        let fch = self.f_box.is_out(b);
        let lch = self.l_box.is_out(b);
        fch && lch
    }

    fn accept(&mut self, obj: i32) -> std::result::Result<bool, Self::Error> {
        if self.list[obj as usize] {
            return Ok(false);
        }
        const FIRST: usize = 0;
        const LAST: usize = 1;
        let (v1, v2) = self.bounds[obj as usize - 1].clone();
        if self.shared {
            let found = if self.l_vertex.is_same(&v1) {
                Some((Status::Done1, LAST))
            } else if self.l_vertex.is_same(&v2) {
                Some((Status::Done2, LAST))
            } else if self.f_vertex.is_same(&v2) {
                Some((Status::Done3, FIRST))
            } else if self.f_vertex.is_same(&v1) {
                Some((Status::Done4, FIRST))
            } else {
                None
            };
            let Some((status, at)) = found else {
                self.status = encode_status(Status::Fail2);
                self.stop = false;
                return Ok(false);
            };
            self.status = encode_status(status);
            self.indices[at] = obj;
            self.nb = obj;
            if self.indices[LAST] != 0 {
                self.stop = true;
            }
            return Ok(true);
        }
        if v1.is_null() || v2.is_null() {
            return Err(crate::Error::OutOfRange("BRep_Tool::Pnt: a null vertex"));
        }
        let (p1, p2) = (bt::pnt(&v1), bt::pnt(&v2));
        let tailhead = p1.distance(&self.l_pnt);
        let tailtail = p2.distance(&self.l_pnt);
        let headhead = p1.distance(&self.f_pnt);
        let headtail = p2.distance(&self.f_pnt);
        let (mut dm1, mut dm2) = (tailhead, headtail);
        let (mut res1, mut res2) = (0, 0);
        if tailhead > tailtail {
            res1 = 1;
            dm1 = tailtail;
        }
        if headtail > headhead {
            res2 = 1;
            dm2 = headhead;
        }
        let mut result = res1;
        let min3d = if dm2 < dm1 { dm2 } else { dm1 };
        if min3d > self.min3d {
            return Ok(false);
        }
        let (min_ind, max_ind) = if dm1 > dm2 { (FIRST, LAST) } else { (LAST, FIRST) };
        self.indices[min_ind] = obj;
        if (min3d - self.min3d) > precision::REAL_SMALL {
            self.indices[max_ind] = 0;
        }
        self.min3d = min3d;
        if min3d > self.tol {
            self.status = encode_status(Status::Fail2);
            return Ok(false);
        }
        let an_obj = if self.indices[LAST] != 0 { self.indices[LAST] } else { self.indices[FIRST] };
        self.nb = an_obj;
        if min3d == 0. && min_ind == LAST {
            self.stop = true;
        }
        if dm1 > dm2 {
            result = res2 + 2;
        }
        if an_obj == obj {
            self.status = encode_status([Status::Done1, Status::Done2, Status::Done3, Status::Done4][result]);
        }
        Ok(true)
    }

    fn stop(&self) -> bool {
        self.stop
    }
}

impl FreeBounds {
    pub fn new() -> Self {
        Self::default()
    }

    /// ShapeAnalysis_FreeBounds(shape, toler, splitclosed, splitopen): edges closer than `toler` count as one.
    pub fn from_shape_toler(shape: &Shape, toler: f64, split_closed: bool, split_open: bool) -> Result<Self> {
        let mut fb = FreeBounds { tolerance: toler, split_closed, split_open, ..Default::default() };
        let mut sew = Sewing::new(toler, false, false, true, false);
        for s in TIter::of(shape) {
            sew.add(&s)?;
        }
        sew.perform()?;
        let mut edges = Vec::new();
        for i in 1..=sew.nb_free_edges() {
            let e = sew.free_edge(i)?;
            if !bt::degenerated(&e) {
                edges.push(e.into_shape());
            }
        }
        let wires = Self::connect_edges_to_wires(&mut edges, toler, false)?;
        Self::dispatch_wires(&wires, &mut fb.wires, &mut fb.edges);
        fb.split_own_wires()?;
        Ok(fb)
    }

    /// ShapeAnalysis_FreeBounds(shape, splitclosed, splitopen, checkinternaledges): edges used once are free.
    pub fn from_shape_shared(shape: &Shape, split_closed: bool, split_open: bool, check_internal_edges: bool) -> Result<Self> {
        let mut fb = FreeBounds { shared: true, split_closed, split_open, ..Default::default() };
        let tmp_shell = Builder.make_shell();
        for f in Explorer::find(shape, ShapeEnum::Face) {
            let _ = Builder.add(&tmp_shell, &f);
        }
        let mut sas = ShapeAnalysisShell::new();
        sas.check_oriented_shells(tmp_shell.as_shape(), true, check_internal_edges);
        if sas.has_free_edges() {
            let mut edges = seq_from_compound(sas.free_edges().as_shape(), false);
            let wires = Self::connect_edges_to_wires(&mut edges, CONFUSION, true)?;
            Self::dispatch_wires(&wires, &mut fb.wires, &mut fb.edges);
            fb.split_own_wires()?;
        }
        Ok(fb)
    }

    pub fn get_closed_wires(&self) -> &Compound {
        &self.wires
    }

    pub fn get_open_wires(&self) -> &Compound {
        &self.edges
    }

    /// ConnectEdgesToWires: edges that had to be turned are turned in `edges` too.
    pub fn connect_edges_to_wires(edges: &mut [Shape], toler: f64, shared: bool) -> Result<Vec<Shape>> {
        let mut iwires = Vec::new();
        let mut edge_indices = Vec::new();
        for (i, e) in edges.iter().enumerate() {
            if matches!(e.orientation(), Orientation::Internal | Orientation::External) {
                continue;
            }
            let w = Builder.make_wire();
            let _ = Builder.add(&w, e);
            iwires.push(w.into_shape());
            edge_indices.push(i);
        }
        let wires = Self::connect_wires_to_wires(&mut iwires, toler, shared)?;
        for (w, &i) in iwires.iter().zip(&edge_indices) {
            if w.orientation() == Orientation::Reversed {
                edges[i].reverse();
            }
        }
        Ok(wires)
    }

    pub fn connect_wires_to_wires(iwires: &mut [Shape], toler: f64, shared: bool) -> Result<Vec<Shape>> {
        Ok(Self::connect_wires_to_wires_map(iwires, toler, shared, &mut IndexedDataMapOfShape::new())?)
    }

    /// ConnectWiresToWires; `vertices` says which vertex took the place of which.
    pub fn connect_wires_to_wires_map(iwires: &mut [Shape], toler: f64, shared: bool, vertices: &mut IndexedDataMapOfShape<Shape>) -> Result<Vec<Shape>> {
        let mut owires = Vec::new();
        if iwires.is_empty() {
            return Ok(owires);
        }
        let tolerance = if toler < CONFUSION { CONFUSION } else { toler };
        let n = iwires.len();
        let mut sel = BoxBndTreeSelector::new(iwires, shared);
        let mut sewd = None;
        for i in 1..=n {
            let (wd, _) = WireData::from_wire(&as_w(&iwires[i - 1]), true, true);
            if wd.nb_edges() > 0 {
                if sewd.is_none() {
                    sewd = Some(wd);
                    sel.load_list(i);
                }
            } else {
                if wd.nb_non_manifold_edges() > 0 {
                    owires.push(wd.wire().into_shape());
                }
                sel.load_list(i);
            }
        }
        let Some(sewd) = sewd else { return Ok(owires) };
        let mut saw = ShapeAnalysisWire::new();
        saw.load(sewd);
        saw.set_precision(tolerance);

        let mut tree = UBTree::default();
        let mut filler = UBTreeFiller::default();
        for i in 1..=n {
            if sel.list[i] {
                continue;
            }
            let (v1, v2) = &sel.bounds[i - 1];
            let mut b = BndBox::new();
            b.set(&point_of(v1)?);
            b.add_pnt(&point_of(v2)?);
            b.set_gap(tolerance);
            filler.add(i as i32, b);
        }
        filler.fill(&mut tree);

        let sae = ShapeAnalysisEdge::new();
        loop {
            occt_parallel::tick();
            sel.stop = false;
            let Some(sewd) = saw.wire_data_mut() else { break };
            let vf = sae.first_vertex(&sewd.edge(1));
            let vl = sae.last_vertex(&sewd.edge(sewd.nb_edges()));
            let (pf, pl) = (point_of(&vf)?, point_of(&vl)?);
            let point_box = |p: &Pnt| {
                let mut b = BndBox::new();
                b.set(p);
                b.set_gap(tolerance);
                b
            };
            sel.f_box = point_box(&pf);
            sel.l_box = point_box(&pl);
            sel.indices = [0; 2];
            if shared {
                (sel.f_vertex, sel.l_vertex) = (vf, vl);
            } else {
                (sel.f_pnt, sel.l_pnt) = (pf, pl);
                (sel.tol, sel.min3d) = (tolerance, tolerance);
                sel.status = encode_status(Status::Ok);
            }
            let nsel = tree.select(&mut sel).unwrap_or(0);
            if nsel != 0 && !sel.last_check_status(Status::Fail) {
                let lwire = sel.nb as usize;
                let tail = sel.last_check_status(Status::Done1) || sel.last_check_status(Status::Done2);
                let direct = sel.last_check_status(Status::Done1) || sel.last_check_status(Status::Done3);
                sel.load_list(lwire);
                if !direct {
                    iwires[lwire - 1].reverse();
                }
                let (wd, _) = WireData::from_wire(&as_w(&iwires[lwire - 1]), true, true);
                if wd.nb_edges() > 0 {
                    sewd.add_wire_data(&wd, if tail { 0 } else { 1 });
                }
                continue;
            }
            // Nothing fits any more: the ends that meet get one vertex, and the wire is done.
            for i in 1..=saw.nb_edges() {
                if !saw.check_connected_edge(i, 0.)? {
                    continue;
                }
                let same = saw.last_check_status(Status::Done1);
                let nb = saw.nb_edges();
                let Some(sewd) = saw.wire_data_mut() else { break };
                let n2 = i;
                let n1 = if n2 > 1 { n2 - 1 } else { nb };
                let (e1, e2) = (sewd.edge(n1), sewd.edge(n2));
                let vprev = sae.last_vertex(&e1);
                let vfol = sae.first_vertex(&e2);
                let v = if same { vprev.clone() } else { ShapeBuildVertex.combine_vertex(&vprev, &vfol, 1.0001)? };
                bind(vertices, &vprev, v.as_shape().clone());
                bind(vertices, &vfol, v.as_shape().clone());
                let null = Shape::default();
                if nb < 2 {
                    sewd.set(&ShapeBuildEdge.copy_replace_vertices(&e2, &v, &v), n2);
                } else {
                    sewd.set(&ShapeBuildEdge.copy_replace_vertices(&e2, &v, &null), n2);
                    if !same {
                        sewd.set(&ShapeBuildEdge.copy_replace_vertices(&e1, &null, &v), n1);
                    }
                }
            }
            let wire = saw.wire_data().map(|w| w.wire()).unwrap_or_default();
            if !saw.check_connected_edge(1, 0.)? && saw.last_check_status(Status::Ok) {
                wire.set_closed(true);
            }
            owires.push(wire.into_shape());
            let mut found = false;
            if let Some(sewd) = saw.wire_data_mut() {
                sewd.clear();
                for i in 1..=n {
                    if sel.list[i] {
                        continue;
                    }
                    sewd.add_wire(&as_w(&iwires[i - 1]), 0);
                    sel.load_list(i);
                    if sewd.nb_edges() > 0 {
                        found = true;
                        break;
                    }
                    sewd.clear();
                }
            }
            if !found {
                break;
            }
        }
        Ok(owires)
    }

    /// SplitWires: the closed parts of each wire, and what is left of it.
    pub fn split_wires(wires: &[Shape], toler: f64, shared: bool) -> Result<(Vec<Shape>, Vec<Shape>)> {
        let (mut closed, mut open) = (Vec::new(), Vec::new());
        for w in wires {
            let (c, o) = split_wire(&as_w(w), toler, shared)?;
            closed.extend(c);
            open.extend(o);
        }
        Ok((closed, open))
    }

    /// DispatchWires: closed wires into one compound, open ones into the other.
    pub fn dispatch_wires(wires: &[Shape], closed: &mut Compound, open: &mut Compound) {
        for c in [&mut *closed, &mut *open] {
            if c.is_null() {
                *c = Builder.make_compound();
            }
        }
        for w in wires {
            let _ = Builder.add(if w.closed() { closed } else { open }, w);
        }
    }

    fn split_own_wires(&mut self) -> Result<()> {
        if !self.split_closed && !self.split_open {
            return Ok(());
        }
        let closedwires = seq_from_compound(&self.wires, false);
        let openwires = seq_from_compound(&self.edges, false);
        let split = |w: &[Shape]| Self::split_wires(w, self.tolerance, self.shared);
        let (mut closed, mut open) = if self.split_closed { split(&closedwires)? } else { (closedwires, Vec::new()) };
        let (c, o) = if self.split_open { split(&openwires)? } else { (Vec::new(), openwires) };
        closed.extend(c);
        open.extend(o);
        self.wires = compound_from_seq(&closed);
        self.edges = compound_from_seq(&open);
        Ok(())
    }
}

fn split_wire(wire: &Wire, toler: f64, shared: bool) -> Result<(Vec<Shape>, Vec<Shape>)> {
    let mut closed = Vec::new();
    let tolerance = if toler < CONFUSION { CONFUSION } else { toler };
    let sae = ShapeAnalysisEdge::new();
    let (sewd, _) = WireData::from_wire(wire, true, true);
    let nbedges = sewd.nb_edges();
    let first: Vec<Vertex> = (1..=nbedges).map(|i| sae.first_vertex(&sewd.edge(i))).collect();
    let last: Vec<Vertex> = (1..=nbedges).map(|i| sae.last_vertex(&sewd.edge(i))).collect();
    let points = |vertices: &[Vertex]| if shared { Ok(vec![]) } else { vertices.iter().map(point_of).collect::<Result<Vec<_>>>() };
    let (first_points, last_points) = (points(&first)?, points(&last)?);
    // Does edge `j` start where edge `i` ends?
    let follows = |i: i32, j: i32| {
        let (i, j) = (i as usize - 1, j as usize - 1);
        if shared {
            last[i].is_same(&first[j])
        } else {
            last_points[i].is_equal(&first_points[j], tolerance)
        }
    };
    // The edges of the chain that is being built.
    let mut ces: Vec<i32> = Vec::new();
    // 0: not looked at, 1: in the chain, 2: in a closed wire, 3: left over.
    let mut statuses = vec![0u8; nbedges as usize + 1];
    for i in 1..=nbedges {
        if statuses[i as usize] != 0 {
            continue;
        }
        ces.push(i);
        statuses[i as usize] = 1;
        let mut search_backward = true;
        while let Some(&end) = ces.last() {
            occt_parallel::tick();
            if search_backward {
                search_backward = false;
                if let Some(j) = ces.iter().rposition(|&k| follows(end, k)) {
                    let w = Builder.make_wire();
                    for k in ces.drain(j..) {
                        let _ = Builder.add(&w, &sewd.edge(k));
                        statuses[k as usize] = 2;
                    }
                    w.set_closed(true);
                    closed.push(w.into_shape());
                    if ces.is_empty() {
                        break;
                    }
                }
            }
            let Some(&end) = ces.last() else { break };
            if let Some(j) = (1..=nbedges).find(|&j| statuses[j as usize] == 0 && follows(end, j)) {
                ces.push(j);
                statuses[j as usize] = 1;
                search_backward = true;
                continue;
            }
            statuses[end as usize] = 3;
            ces.pop();
        }
    }
    let mut edges: Vec<Shape> = (1..=nbedges).filter(|&i| statuses[i as usize] != 2).map(|i| sewd.edge(i).into_shape()).collect();
    let open = FreeBounds::connect_edges_to_wires(&mut edges, toler, shared)?;
    Ok((closed, open))
}
