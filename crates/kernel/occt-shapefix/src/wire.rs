// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! ShapeFix_Wire: order, connections, curves, seams, singular points, crossings and gaps of the edges of a wire.
//! The gaps are filled in `wire_gaps`.

use occt_geom::GeomAdaptorCurve;
use occt_shapeanalysis::prelude::*;
use occt_shapeanalysis::shape_analysis::{HSurfaceAnalysis, ShapeAnalysisCurve, ShapeAnalysisEdge, ShapeAnalysisWire, TransferParameters, WireOrder};

use crate::edge::ShapeFixEdge;
use crate::intersection_tool::ShapeFixIntersectionTool;
use crate::root::ShapeFixRoot;
use crate::Result;

/// The modes: -1 leaves the choice to the tool, 0 never, 1 always.
#[derive(Clone, Debug)]
pub struct WireModes {
    /// ModifyTopologyMode: edges may be added and removed.
    pub modify_topology: bool,
    pub modify_geometry: bool,
    pub modify_remove_loop: i32,
    pub closed_wire: bool,
    pub preference_pcurve: bool,
    pub fix_gaps_by_ranges: bool,
    pub fix_reversed_2d: i32,
    pub fix_remove_pcurve: i32,
    pub fix_remove_curve3d: i32,
    pub fix_add_pcurve: i32,
    pub fix_add_curve3d: i32,
    pub fix_seam: i32,
    pub fix_shifted: i32,
    pub fix_same_parameter: i32,
    pub fix_vertex_tolerance: i32,
    pub fix_notched_edges: i32,
    pub fix_self_intersecting_edge: i32,
    pub fix_intersecting_edges: i32,
    pub fix_non_adjacent_intersecting_edges: i32,
    pub fix_tails: i32,
    pub fix_reorder: i32,
    pub fix_small: i32,
    pub fix_connected: i32,
    pub fix_edge_curves: i32,
    pub fix_degenerated: i32,
    pub fix_self_intersection: i32,
    pub fix_lacking: i32,
    pub fix_gaps3d: i32,
    pub fix_gaps2d: i32,
}

impl Default for WireModes {
    fn default() -> Self {
        WireModes {
            modify_topology: false,
            modify_geometry: true,
            modify_remove_loop: -1,
            closed_wire: true,
            preference_pcurve: true,
            fix_gaps_by_ranges: false,
            fix_reversed_2d: -1,
            fix_remove_pcurve: -1,
            fix_remove_curve3d: -1,
            fix_add_pcurve: -1,
            fix_add_curve3d: -1,
            fix_seam: -1,
            fix_shifted: -1,
            fix_same_parameter: -1,
            fix_vertex_tolerance: -1,
            fix_notched_edges: -1,
            fix_self_intersecting_edge: -1,
            fix_intersecting_edges: -1,
            fix_non_adjacent_intersecting_edges: -1,
            fix_tails: 0,
            fix_reorder: -1,
            fix_small: -1,
            fix_connected: -1,
            fix_edge_curves: -1,
            fix_degenerated: -1,
            fix_self_intersection: -1,
            fix_lacking: -1,
            fix_gaps3d: -1,
            fix_gaps2d: -1,
        }
    }
}

/// The statuses of the single steps.
#[derive(Clone, Copy, Debug, Default)]
pub struct WireStatuses {
    pub last_fix: i32,
    pub reorder: i32,
    pub small: i32,
    pub connected: i32,
    pub edge_curves: i32,
    pub degenerated: i32,
    pub self_intersection: i32,
    pub lacking: i32,
    pub closed: i32,
    pub gaps3d: i32,
    pub gaps2d: i32,
    pub notches: i32,
    pub tails: i32,
}

pub struct ShapeFixWire {
    pub root: ShapeFixRoot,
    pub modes: WireModes,
    pub statuses: WireStatuses,
    pub(crate) fix_edge: ShapeFixEdge,
    pub(crate) analyzer: ShapeAnalysisWire,
    /// The wire that was given, for the messages. None when a list of edges was given.
    pub(crate) shape: Option<Wire>,
    removed_segment: bool,
    /// The surfaces of the faces whose wires go round the poles as far as the sectors of the face there do. OCCT has none.
    pub by_sectors: Vec<HSurface>,
    /// What `turn_at_poles` leaves for the edges without length.
    pub(crate) long_at_pole: Vec<(Edge, Edge)>,
    pub(crate) max_tail_angle_sine: f64,
    pub(crate) max_tail_width: f64,
}

impl Default for ShapeFixWire {
    fn default() -> Self {
        ShapeFixWire {
            root: ShapeFixRoot::new(),
            modes: WireModes::default(),
            statuses: WireStatuses::default(),
            fix_edge: ShapeFixEdge::new(),
            analyzer: ShapeAnalysisWire::new(),
            shape: None,
            removed_segment: false,
            by_sectors: Vec::new(),
            long_at_pole: Vec::new(),
            max_tail_angle_sine: 0.,
            max_tail_width: -1.,
        }
    }
}

const OK: i32 = 0;

fn enc(s: Status) -> i32 {
    encode_status(s)
}

/// Adds DONE`d` or FAIL`f` when the tool that ran last says so.
fn pass_on(status: &mut i32, last: i32, done: Status, fail: Status) {
    if decode_status(last, Status::Done) {
        *status |= enc(done);
    }
    if decode_status(last, Status::Fail) {
        *status |= enc(fail);
    }
}

/// Whether the surface of a face, or the one it is cut from, is one of those. The surfaces are compared as the faces hold
/// them: with its location a face gives a new copy every time.
pub(crate) fn is_one_of(face: &Face, all: &[HSurface]) -> bool {
    if all.is_empty() {
        return false;
    }
    let Some(surface) = bt::surface(face).0 else { return false };
    let whole = match &*surface {
        Surface::RectangularTrimmed(t) => t.basis_surface(),
        _ => &surface,
    };
    all.iter().any(|s| std::sync::Arc::ptr_eq(s, whole) || std::sync::Arc::ptr_eq(s, &surface))
}

/// What a tool has to know of the surface of a face, with all its poles if the face goes by sectors.
pub(crate) fn analysis_of(surface: &HSurface, by_sectors: bool) -> Result<HSurfaceAnalysis> {
    let surf = HSurfaceAnalysis::from_surface(surface)?;
    if by_sectors {
        surf.borrow_mut().count_inner_poles();
    }
    Ok(surf)
}

impl ShapeFixWire {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn from_wire_face(wire: &Wire, face: &Face, prec: f64) -> Result<Self> {
        let mut s = Self::default();
        s.root.set_max_tolerance(prec);
        s.init(wire, face, prec)?;
        Ok(s)
    }

    pub fn init(&mut self, wire: &Wire, face: &Face, prec: f64) -> Result<()> {
        self.load(wire);
        self.set_face(face)?;
        self.set_precision(prec);
        Ok(())
    }

    pub fn load(&mut self, wire: &Wire) {
        self.statuses = WireStatuses::default();
        self.long_at_pole.clear();
        let w = match self.root.context() {
            Some(c) => as_w(&c.apply(wire)),
            None => wire.clone(),
        };
        self.analyzer.load_wire(&w);
        self.shape = Some(wire.clone());
    }

    /// Whether the face that the tool works on is one of `by_sectors`.
    pub(crate) fn goes_by_sectors(&self) -> bool {
        !self.by_sectors.is_empty() && is_one_of(&self.face(), &self.by_sectors)
    }

    pub fn load_wire_data(&mut self, sbwd: WireData) {
        self.statuses = WireStatuses::default();
        self.analyzer.load(sbwd);
        self.shape = None;
        if self.root.context().is_some() {
            self.update_wire();
        }
    }

    pub fn set_face(&mut self, face: &Face) -> Result<()> {
        Ok(self.analyzer.set_face(face)?)
    }

    /// SetFace(face, surfaceAnalysis).
    pub fn set_face_analysis(&mut self, face: &Face, surf: &HSurfaceAnalysis) -> Result<()> {
        self.analyzer.set_face(face)?;
        self.analyzer.set_surface_analysis(surf);
        Ok(())
    }

    pub fn set_context(&mut self, context: Option<HReShape>) {
        self.root.set_context(context);
    }

    pub(crate) fn context(&self) -> Option<HReShape> {
        self.root.context().cloned()
    }

    pub fn set_precision(&mut self, prec: f64) {
        self.root.set_precision(prec);
        self.analyzer.set_precision(prec);
    }

    pub fn set_max_tail_angle(&mut self, angle: f64) {
        let s = angle.sin();
        self.max_tail_angle_sine = if s >= 0. { s } else { 0. };
    }

    pub fn set_max_tail_width(&mut self, width: f64) {
        self.max_tail_width = width;
    }

    pub fn clear_modes(&mut self) {
        self.modes = WireModes::default();
    }

    pub fn is_loaded(&self) -> bool {
        self.analyzer.is_loaded()
    }

    pub fn is_ready(&self) -> bool {
        self.analyzer.is_ready()
    }

    pub fn nb_edges(&self) -> i32 {
        self.analyzer.nb_edges()
    }

    pub fn analyzer(&self) -> &ShapeAnalysisWire {
        &self.analyzer
    }

    pub fn analyzer_mut(&mut self) -> &mut ShapeAnalysisWire {
        &mut self.analyzer
    }

    pub fn wire_data(&mut self) -> &mut WireData {
        self.analyzer.data()
    }

    /// Wire: the wire as it is now.
    pub fn wire(&self) -> Wire {
        self.analyzer.wire_data().map(|w| w.wire()).unwrap_or_default()
    }

    pub fn wire_api_make(&self) -> Wire {
        self.analyzer.wire_data().map(|w| w.wire_api_make()).unwrap_or_default()
    }

    pub fn face(&self) -> Face {
        self.analyzer.face().clone()
    }

    pub fn fix_edge_tool(&mut self) -> &mut ShapeFixEdge {
        &mut self.fix_edge
    }

    pub fn last_fix_status(&self, s: Status) -> bool {
        decode_status(self.statuses.last_fix, s)
    }

    /// StatusRemovedSegment: a common piece of two edges was taken out.
    pub fn status_removed_segment(&self) -> bool {
        self.removed_segment
    }

    pub(crate) fn surface(&self) -> Option<HSurfaceAnalysis> {
        self.analyzer.surface().cloned()
    }

    fn need_fix(flag: i32, need: bool) -> bool {
        ShapeFixRoot::need_fix(flag, need)
    }

    pub fn perform(&mut self) -> Result<bool> {
        self.statuses = WireStatuses::default();
        if !self.is_loaded() {
            return Ok(false);
        }
        if let Some(c) = self.context() {
            self.fix_edge.set_context(Some(c));
        }
        let mut fixed = false;
        let mut sawo = WireOrder::new();
        let closed_mode = self.modes.closed_wire;
        let topo_mode = self.modes.modify_topology;
        let mut reorder_ok = !self.analyzer.check_order_with(&mut sawo, closed_mode, true, false)?;
        if Self::need_fix(self.modes.fix_reorder, !reorder_ok) {
            fixed |= self.fix_reorder(false)?;
            reorder_ok = !decode_status(self.statuses.reorder, Status::Fail);
        }
        if Self::need_fix(self.modes.fix_small, topo_mode) && self.fix_small(!topo_mode || !reorder_ok, self.root.min_tolerance())? {
            fixed = true;
            if Self::need_fix(self.modes.fix_reorder, !reorder_ok) {
                self.fix_reorder(false)?;
                reorder_ok = !decode_status(self.statuses.reorder, Status::Fail);
            }
        }
        if Self::need_fix(self.modes.fix_connected, reorder_ok) {
            fixed |= self.fix_connected(-1.)?;
        }
        if Self::need_fix(self.modes.fix_edge_curves, true) {
            let sav = self.modes.fix_shifted;
            // Edges that are out of order cannot be shifted to each other.
            if sav == -1 && !reorder_ok {
                self.modes.fix_shifted = 0;
            }
            fixed |= self.fix_edge_curves()?;
            self.modes.fix_shifted = sav;
        }
        if Self::need_fix(self.modes.fix_degenerated, true) {
            fixed |= self.fix_degenerated()?;
        }
        if self.modes.fix_tails <= 0 && Self::need_fix(self.modes.fix_notched_edges, reorder_ok) {
            fixed |= self.fix_notched_edges()?;
            if fixed {
                self.fix_shifted()?;
            }
        }
        if self.modes.fix_tails != 0 && self.fix_tails()? {
            fixed = true;
            self.fix_shifted()?;
        }
        if Self::need_fix(self.modes.fix_self_intersection, closed_mode) {
            let sav = self.modes.fix_intersecting_edges;
            if sav == -1 && !reorder_ok {
                self.modes.fix_intersecting_edges = 0;
            }
            fixed |= self.fix_self_intersection()?;
            self.fix_reorder(false)?;
            self.modes.fix_intersecting_edges = sav;
        }
        if Self::need_fix(self.modes.fix_lacking, reorder_ok) {
            fixed |= self.fix_lacking(false)?;
        }
        let face = self.face();
        for i in 1..=self.nb_edges() {
            let e = self.analyzer.edge(i);
            fixed |= self.fix_edge.fix_vertex_tolerance_face(&e, &face)?;
        }
        if self.root.context().is_some() {
            self.update_wire();
        }
        Ok(fixed)
    }

    pub fn fix_reorder(&mut self, mode_both: bool) -> Result<bool> {
        self.statuses.reorder = OK;
        if !self.is_loaded() {
            return Ok(false);
        }
        let mut sawo = WireOrder::new();
        let both = mode_both
            && self.surface().is_some_and(|s| {
                let s = s.borrow();
                s.surface().is_u_periodic() && s.surface().is_v_periodic()
            });
        self.analyzer.check_order_with(&mut sawo, self.modes.closed_wire, true, both)?;
        self.fix_reorder_with(&sawo);
        if self.last_fix_status(Status::Fail) {
            self.statuses.reorder |= enc(if self.last_fix_status(Status::Fail1) { Status::Fail1 } else { Status::Fail2 });
        }
        if !self.last_fix_status(Status::Done) {
            return Ok(false);
        }
        self.statuses.reorder |= enc(Status::Done1);
        let st = sawo.status();
        if st == 2 || st == -2 {
            self.statuses.reorder |= enc(Status::Done2);
        }
        if st < 0 {
            self.statuses.reorder |= enc(Status::Done3);
        }
        if st == 3 {
            self.statuses.reorder |= enc(Status::Done5);
        }
        Ok(true)
    }

    /// FixReorder(wi).
    pub fn fix_reorder_with(&mut self, wi: &WireOrder) -> bool {
        self.statuses.last_fix = OK;
        if !self.is_loaded() {
            return false;
        }
        let status = wi.status();
        if status == 0 {
            return false;
        }
        if status <= -10 {
            self.statuses.last_fix |= enc(Status::Fail1);
            return false;
        }
        let nb = self.nb_edges();
        if nb != wi.nb_edges() {
            self.statuses.last_fix |= enc(Status::Fail2);
            return false;
        }
        if (1..=nb).any(|i| wi.ordered(i) == 0) {
            self.statuses.last_fix |= enc(Status::Fail3);
            return false;
        }
        let edges: Vec<Edge> = (1..=nb).map(|i| self.analyzer.edge(wi.ordered(i))).collect();
        for (i, e) in edges.iter().enumerate() {
            self.wire_data().set(e, i as i32 + 1);
        }
        self.statuses.last_fix |= enc(Status::Done1);
        true
    }

    pub fn fix_small(&mut self, lockvtx: bool, precsmall: f64) -> Result<bool> {
        self.statuses.small = OK;
        if !self.is_loaded() {
            return Ok(false);
        }
        for i in (1..=self.nb_edges()).rev() {
            self.fix_small_edge(i, lockvtx, precsmall)?;
            self.statuses.small |= self.statuses.last_fix;
        }
        Ok(decode_status(self.statuses.small, Status::Done))
    }

    /// FixSmall(num, lockvtx, precsmall): removes the edge when it is shorter.
    pub fn fix_small_edge(&mut self, num: i32, lockvtx: bool, precsmall: f64) -> Result<bool> {
        self.statuses.last_fix = OK;
        if !self.is_loaded() || self.nb_edges() <= 1 {
            return Ok(false);
        }
        let n = if num > 0 { num } else { self.nb_edges() };
        self.analyzer.check_small_edge(n, precsmall)?;
        if self.analyzer.last_check_status(Status::Fail) {
            self.statuses.last_fix |= enc(Status::Fail1);
        }
        if !self.analyzer.last_check_status(Status::Done) {
            return Ok(false);
        }
        if self.analyzer.last_check_status(Status::Done2) {
            if lockvtx || !self.modes.modify_topology {
                self.statuses.last_fix |= enc(Status::Fail2);
                return Ok(false);
            }
            self.statuses.last_fix |= enc(Status::Done2);
        } else {
            self.statuses.last_fix |= enc(Status::Done1);
        }
        if let Some(c) = self.context() {
            c.remove(&self.analyzer.edge(n));
        }
        self.root.warn(&self.analyzer.edge(n), "FixAdvWire.FixSmall.MSG0");
        self.wire_data().remove(n);
        if self.last_fix_status(Status::Done2) {
            let mut sav = self.statuses.last_fix;
            self.fix_connected_edge(if n <= self.nb_edges() { n } else { 1 }, precsmall, true)?;
            if self.last_fix_status(Status::Fail) {
                sav |= enc(Status::Fail3);
            }
            self.statuses.last_fix = sav;
        }
        Ok(true)
    }

    /// FixConnected(prec): below 0 the largest tolerance counts.
    pub fn fix_connected(&mut self, prec: f64) -> Result<bool> {
        self.statuses.connected = OK;
        if !self.is_loaded() {
            return Ok(false);
        }
        let stop = if self.modes.closed_wire { 0 } else { 1 };
        for i in (stop + 1..=self.nb_edges()).rev() {
            self.fix_connected_edge(i, prec, false)?;
            self.statuses.connected |= self.statuses.last_fix;
            let Some(c) = self.context() else { continue };
            if i - 1 <= stop {
                continue;
            }
            // The edge that is looked at next may have been replaced.
            let next = if i - 1 > 1 { i - 2 } else { self.nb_edges() };
            if next == i || next == i - 1 {
                continue;
            }
            let prev = self.analyzer.edge(next);
            let refresh = c.apply(&prev);
            if refresh.is_null() || refresh.is_same(&prev) || refresh.shape_type() != ShapeEnum::Edge {
                continue;
            }
            self.wire_data().set(&as_e(&refresh), next);
        }
        if self.root.context().is_some() {
            self.update_wire();
        }
        Ok(decode_status(self.statuses.connected, Status::Done))
    }

    /// FixConnected(num, prec): the edge starts in the vertex the one before it ends in.
    pub fn fix_connected_edge(&mut self, num: i32, prec: f64, update_wire: bool) -> Result<bool> {
        self.statuses.last_fix = OK;
        if !self.is_loaded() || self.nb_edges() <= 0 {
            return Ok(false);
        }
        self.analyzer.check_connected_edge(num, if prec < 0. { self.root.max_tolerance() } else { prec })?;
        if self.analyzer.last_check_status(Status::Fail) {
            self.statuses.last_fix |= enc(Status::Fail1);
        }
        if !self.analyzer.last_check_status(Status::Done) {
            return Ok(false);
        }
        let nb = self.nb_edges();
        let n2 = if num > 0 { num } else { nb };
        let n1 = if n2 > 1 { n2 - 1 } else { nb };
        let (e1, e2) = (self.analyzer.edge(n1), self.analyzer.edge(n2));
        let sae = ShapeAnalysisEdge::new();
        let v1 = sae.last_vertex(&e1);
        let v2 = sae.first_vertex(&e2);
        let ctx = self.context();
        let same_place = self.analyzer.last_check_status(Status::Done1);
        let v;
        if same_place {
            self.statuses.last_fix |= enc(Status::Done1);
            let (keep, old) = if v2.is_same(&sae.last_vertex(&e2)) { (&v2, &v1) } else { (&v1, &v2) };
            v = keep.clone();
            if let Some(c) = &ctx {
                c.replace(old, &v.oriented(old.orientation()));
            }
        } else {
            self.statuses.last_fix |= enc(if self.analyzer.last_check_status(Status::Done2) { Status::Done2 } else { Status::Done3 });
            v = ShapeBuildVertex.combine_vertex(&v1, &v2, 1.0001)?;
            if let Some(c) = &ctx {
                c.replace(&v1, &v.oriented(v1.orientation()));
                c.replace(&v2, &v.oriented(v2.orientation()));
            }
        }
        let sbe = ShapeBuildEdge;
        let b = Builder;
        let null = Shape::default();
        let topo = self.modes.modify_topology;
        let (fwd, rev) = (v.oriented(Orientation::Forward), v.oriented(Orientation::Reversed));
        if nb < 2 {
            if e2.free() && topo {
                b.remove(&e2, &sae.first_vertex(&e2))?;
                b.remove(&e2, &sae.last_vertex(&e2))?;
                b.add(&e2, &fwd)?;
                b.add(&e2, &rev)?;
            } else {
                let tmp = sbe.copy_replace_vertices(&e2, &v, &v);
                self.wire_data().set(&tmp, n2);
                if let Some(c) = &ctx {
                    c.replace(&e2, &tmp);
                }
            }
        } else if e2.free() && e1.free() && topo {
            b.remove(&e2, &sae.first_vertex(&e2))?;
            b.add(&e2, &fwd)?;
            if !same_place || sae.first_vertex(&e2).is_same(&sae.last_vertex(&e2)) {
                b.remove(&e1, &sae.last_vertex(&e1))?;
                b.add(&e1, &rev)?;
            }
        } else {
            let tmp2 = sbe.copy_replace_vertices(&e2, &v, &null);
            self.wire_data().set(&tmp2, n2);
            if let Some(c) = &ctx {
                c.replace(&e2, &tmp2);
            }
            if !same_place || sae.first_vertex(&e2).is_same(&sae.last_vertex(&e2)) {
                let tmp1 = sbe.copy_replace_vertices(&e1, &null, &v);
                self.wire_data().set(&tmp1, n1);
                if let Some(c) = &ctx {
                    c.replace(&e1, &tmp1);
                }
            }
        }
        if update_wire && ctx.is_some() {
            self.update_wire();
        }
        Ok(true)
    }

    pub fn fix_edge_curves(&mut self) -> Result<bool> {
        self.statuses.edge_curves = OK;
        if !self.is_loaded() {
            return Ok(false);
        }
        let is_ready = self.is_ready();
        let mut nb = self.nb_edges();
        let face = self.face();
        let mut st = OK;
        macro_rules! edge_status {
            ($d:ident, $f:ident) => {
                pass_on(&mut st, self.fix_edge.status_flags(), Status::$d, Status::$f)
            };
        }
        if is_ready && Self::need_fix(self.modes.fix_reversed_2d, true) {
            for i in 1..=nb {
                self.fix_edge.fix_reversed_2d_face(&self.analyzer.edge(i), &face)?;
                edge_status!(Done1, Fail1);
            }
        }
        if is_ready && Self::need_fix(self.modes.fix_remove_pcurve, false) {
            for i in 1..=nb {
                self.fix_edge.fix_remove_pcurve_face(&self.analyzer.edge(i), &face)?;
                edge_status!(Done2, Fail2);
            }
        }
        if let (true, true, Some(surf)) = (is_ready, Self::need_fix(self.modes.fix_add_pcurve, true), self.surface()) {
            let mut overdegen = 0;
            let mut i = 1;
            while i <= nb {
                occt_parallel::tick();
                let is_seam = self.wire_data().is_seam(i);
                self.fix_edge.fix_add_pcurve_face_sas(&self.analyzer.edge(i), &face, is_seam, &surf, self.root.precision())?;
                edge_status!(Done3, Fail3);
                if !is_seam && self.fix_edge.status(Status::Done2) {
                    if self.split_over_singularity(i, &face, &surf)? {
                        nb = self.nb_edges();
                        continue;
                    }
                    overdegen = i;
                }
                i += 1;
            }
            if overdegen != 0 && surf.borrow_mut().is_u_closed(self.root.precision())? {
                let (suf, sul, _, _) = surf.borrow().bounds();
                let range = (sul - suf).abs();
                let sae = ShapeAnalysisEdge::new();
                let mut x = 0.;
                let mut all = true;
                for k in 1..=nb {
                    let (Some(c), cf, cl) = sae.pcurve_face(&self.analyzer.edge(k), &face, true) else {
                        all = false;
                        break;
                    };
                    x += c.value(cl)?.x() - c.value(cf)?.x();
                }
                if all && (x.abs() - range).abs() < 0.1 * range {
                    // The wire goes round the pole: the pcurve is laid on the other side.
                    let e = self.analyzer.edge(overdegen);
                    ShapeBuildEdge.remove_pcurve_face(&e, &face);
                    self.fix_edge.projector_mut().set_adjust_over_degen_mode(0);
                    let is_seam = self.wire_data().is_seam(overdegen);
                    self.fix_edge.fix_add_pcurve_face_sas(&e, &face, is_seam, &surf, self.root.precision())?;
                }
            }
        }
        if is_ready && Self::need_fix(self.modes.fix_remove_curve3d, false) {
            for i in 1..=nb {
                self.fix_edge.fix_remove_curve3d(&self.analyzer.edge(i))?;
                edge_status!(Done4, Fail4);
            }
        }
        if Self::need_fix(self.modes.fix_add_curve3d, true) {
            let mut i = 1;
            while i <= nb {
                occt_parallel::tick();
                self.fix_edge.fix_add_curve3d(&self.analyzer.edge(i))?;
                if self.fix_edge.status(Status::Done) {
                    st |= enc(Status::Done5);
                }
                if self.fix_edge.status(Status::Fail) {
                    let (c, _, _, first, last) = bt::curve_on_surface_first(&self.analyzer.edge(i));
                    if c.is_none() || (last - first).abs() < P_CONFUSION {
                        // An edge without any curve is taken out.
                        self.root.warn(&self.analyzer.edge(i), "FixWire.FixCurve3d.Removed");
                        self.wire_data().remove(i);
                        i -= 1;
                        nb -= 1;
                        st |= enc(Status::Done5);
                        if i == nb {
                            self.fix_closed(self.root.precision())?;
                        } else {
                            self.fix_connected_edge(i + 1, self.root.precision(), true)?;
                        }
                    }
                    st |= enc(Status::Fail5);
                }
                i += 1;
            }
        }
        if is_ready && Self::need_fix(self.modes.fix_seam, false) {
            for i in 1..=nb {
                self.fix_seam(i)?;
                pass_on(&mut st, self.statuses.last_fix, Status::Done6, Status::Fail6);
            }
        }
        if is_ready && Self::need_fix(self.modes.fix_shifted, true) {
            self.fix_shifted()?;
            pass_on(&mut st, self.statuses.last_fix, Status::Done7, Status::Fail7);
        }
        if is_ready && Self::need_fix(self.modes.fix_same_parameter, true) {
            let sae = ShapeAnalysisEdge::new();
            for i in 1..=nb {
                let e = self.analyzer.edge(i);
                let (_, first, last) = curve3d(&e);
                if let (Some(c2d), fp2d, lp2d) = sae.pcurve_face(&e, &face, false) {
                    if (first - fp2d).abs() > P_CONFUSION || (last - lp2d).abs() > P_CONFUSION {
                        Builder.same_range(&e, false)?;
                    } else if !ShapeAnalysisEdge::check_pcurve_range(first, last, &c2d) {
                        ShapeBuildEdge.remove_pcurve_face(&e, &face);
                        if let Some(surf) = self.surface() {
                            let is_seam = self.wire_data().is_seam(i);
                            self.fix_edge.fix_add_pcurve_face_sas(&e, &face, is_seam, &surf, self.root.precision())?;
                            edge_status!(Done3, Fail3);
                        }
                    }
                }
                self.fix_edge.fix_same_parameter_face(&e, &face, 0.)?;
                edge_status!(Done8, Fail8);
            }
        }
        if Self::need_fix(self.modes.fix_vertex_tolerance, true) {
            for i in 1..=nb {
                self.fix_edge.fix_vertex_tolerance_face(&self.analyzer.edge(i), &face)?;
                edge_status!(Done8, Fail8);
            }
            if self.root.context().is_some() {
                self.update_wire();
            }
        }
        self.statuses.edge_curves = st;
        Ok(decode_status(st, Status::Done))
    }

    /// An edge that runs through a singular point of the surface is split there, for each side has a pcurve of its own.
    fn split_over_singularity(&mut self, i: i32, face: &Face, surf: &HSurfaceAnalysis) -> Result<bool> {
        let Some(ctx) = self.context() else { return Ok(false) };
        let sbe = ShapeBuildEdge;
        let b_ = Builder;
        let whole = self.analyzer.edge(i);
        let (Some(c), mut a, mut b) = curve3d(&whole) else { return Ok(false) };
        let min_tol = self.root.min_tolerance();
        let gac = GeomAdaptorCurve::with_bounds(&c, a, b)?;
        let mut seq: Vec<f64> = Vec::new();
        {
            let mut s = surf.borrow_mut();
            for j in 1..=s.nb_singularities(min_tol)? {
                let Some((preci, p3d, ..)) = s.singularity(j)? else { continue };
                let (dist, _, split) = ShapeAnalysisCurve::new().project_adaptor(&gac, &p3d, min_tol, true)?;
                let near = if preci < min_tol { min_tol } else { preci };
                if dist >= near || split - a <= P_CONFUSION || b - split <= P_CONFUSION {
                    continue;
                }
                match seq.iter().position(|&x| split < x + P_CONFUSION) {
                    Some(k) if split < seq[k] - P_CONFUSION => seq.insert(k, split),
                    Some(_) => {}
                    None => seq.push(split),
                }
            }
        }
        if seq.is_empty() {
            return Ok(false);
        }
        let is_fwd = whole.orientation() == Orientation::Forward;
        let e = whole.oriented(Orientation::Forward);
        let sae = ShapeAnalysisEdge::new();
        let same_parameter = bt::same_parameter(&whole);
        if same_parameter {
            sbe.remove_pcurve_face(&e, face);
        } else if let (Some(c2d), _, _) = sae.pcurve_face(&e, face, true) {
            if !matches!(&*c2d, Curve2d::Trimmed(_)) {
                sbe.remove_pcurve_face(&e, face);
            }
        }
        let mut v1 = sae.first_vertex(&e);
        let mut v2 = sae.last_vertex(&e);
        let mut sw = WireData::new();
        for k in 0..=seq.len() {
            let split = seq.get(k).copied().unwrap_or(b);
            let v;
            if k < seq.len() {
                v = b_.make_vertex(&c.value(split)?, bt::tolerance_edge(&e));
                let dist = point_of(&v1)?.distance(&point_of(&v)?);
                let tol1 = tol_of(&v1)?;
                if dist < tol1 * 1.01 {
                    b_.update_vertex_tol(&v1, if dist < tol1 { tol1 } else { dist })?;
                    a = split;
                    v1 = v;
                    continue;
                }
                let dist = point_of(&v2)?.distance(&point_of(&v)?);
                let tol2 = tol_of(&v2)?;
                if dist < tol2 * 1.01 {
                    b_.update_vertex_tol(&v, if dist < tol2 { tol2 } else { dist })?;
                    b = split;
                    v2 = v;
                    continue;
                }
            } else {
                v = v2.clone();
            }
            let edge = sbe.copy_replace_vertices(&e, &v1, &v);
            if same_parameter {
                b_.range(&edge, a, split, false)?;
            } else {
                TransferParameters::from_edge_face(&e, face).transfer_range(&edge, a, split, false);
            }
            sw.add_edge(&edge, 0);
            a = split;
            v1 = v;
        }
        if !is_fwd {
            sw.reverse();
        }
        ctx.replace(&whole, &sw.wire());
        self.update_wire();
        Ok(true)
    }

    pub fn fix_degenerated(&mut self) -> Result<bool> {
        self.statuses.degenerated = OK;
        if !self.is_ready() {
            return Ok(false);
        }
        // Two edges that became degenerated beside each other are one.
        let mut lastcoded: Option<bool> = None;
        let mut prevcoded = false;
        let stop = if self.modes.closed_wire { 0 } else { 1 };
        let mut i = self.nb_edges();
        while i > stop {
            occt_parallel::tick();
            self.fix_degenerated_edge(i)?;
            self.statuses.degenerated |= self.statuses.last_fix;
            let coded = self.last_fix_status(Status::Done2);
            let last = *lastcoded.get_or_insert(coded);
            if coded && (prevcoded || (i == 1 && last)) && self.nb_edges() > 1 {
                self.wire_data().remove(i);
                if !prevcoded {
                    i = self.nb_edges();
                }
                Builder.degenerated(&self.analyzer.edge(i), false)?;
                i += 1;
                prevcoded = false;
            } else {
                prevcoded = coded;
            }
            i -= 1;
        }
        Ok(decode_status(self.statuses.degenerated, Status::Done))
    }

    pub fn fix_self_intersection(&mut self) -> Result<bool> {
        self.statuses.self_intersection = OK;
        if !self.is_ready() {
            return Ok(false);
        }
        let mut nb = self.nb_edges();
        let start = if self.modes.closed_wire { 1 } else { 2 };
        if Self::need_fix(self.modes.fix_self_intersecting_edge, true) {
            let split_loops = self.modes.modify_remove_loop == 1;
            let mut num = 1;
            // Each split takes a loop out; the limit is far above what an edge can hold.
            let mut left = 100 * nb + 1000;
            while num <= nb && left > 0 && self.modes.modify_remove_loop <= 1 {
                occt_parallel::tick();
                self.fix_self_intersecting_edge(num)?;
                self.statuses.self_intersection |= self.statuses.last_fix;
                if split_loops {
                    if nb < self.nb_edges() {
                        num -= 1;
                    }
                    nb = self.nb_edges();
                }
                num += 1;
                left -= 1;
            }
            if split_loops {
                self.fix_closed(self.root.precision())?;
            }
        }
        if Self::need_fix(self.modes.fix_intersecting_edges, true) {
            let mut num = start;
            while nb > 1 && num <= nb {
                occt_parallel::tick();
                self.fix_intersecting_edges_adj(num)?;
                for (s, d) in [(Status::Fail1, Status::Fail1), (Status::Fail2, Status::Fail2)] {
                    if self.last_fix_status(s) {
                        self.statuses.self_intersection |= enc(d);
                    }
                }
                if !self.last_fix_status(Status::Done) {
                    num += 1;
                    continue;
                }
                for s in [Status::Done1, Status::Done2, Status::Done6] {
                    if self.last_fix_status(s) {
                        self.statuses.self_intersection |= enc(s);
                    }
                }
                if nb < 3 {
                    if self.last_fix_status(Status::Done7) {
                        self.fix_intersecting_edges_adj(num)?;
                    }
                    num += 1;
                    continue;
                }
                let (d3, d4) = (self.last_fix_status(Status::Done3), self.last_fix_status(Status::Done4));
                if d4 {
                    self.wire_data().remove(num);
                }
                if d3 {
                    self.wire_data().remove(if num > 1 { num - 1 } else { nb + num - 1 });
                }
                if d4 || d3 {
                    self.statuses.self_intersection |= enc(Status::Done3);
                    num = start;
                    nb = self.nb_edges();
                } else {
                    self.fix_intersecting_edges_adj(num)?;
                }
                num += 1;
            }
            if self.root.context().is_some() {
                self.update_wire();
            }
        }
        if Self::need_fix(self.modes.fix_non_adjacent_intersecting_edges, true) {
            let itool = ShapeFixIntersectionTool::new(self.context(), self.root.precision(), 1.0);
            let (mut nb_split, mut nb_cut, mut nb_removed) = (0, 0, 0);
            let face = self.face();
            if itool.fix_self_intersect_wire(self.analyzer.data(), &face, &mut nb_split, &mut nb_cut, &mut nb_removed)? {
                self.statuses.self_intersection |= enc(Status::Done5);
            }
            if nb_split > 0 || nb_removed > 0 {
                if nb_removed > 0 {
                    self.removed_segment = true;
                }
                self.analyzer.clear_statuses();
                if self.root.context().is_some() {
                    self.update_wire();
                }
                self.shape = None;
            }
        }
        Ok(decode_status(self.statuses.self_intersection, Status::Done))
    }

    pub fn fix_lacking(&mut self, force: bool) -> Result<bool> {
        self.statuses.lacking = OK;
        if !self.is_ready() {
            return Ok(false);
        }
        let mut i = if self.modes.closed_wire { 1 } else { 2 };
        while i <= self.nb_edges() {
            occt_parallel::tick();
            self.fix_lacking_edge(i, force)?;
            self.statuses.lacking |= self.statuses.last_fix;
            i += 1;
        }
        Ok(decode_status(self.statuses.lacking, Status::Done))
    }

    pub fn fix_closed(&mut self, prec: f64) -> Result<bool> {
        self.statuses.closed = OK;
        if !self.is_loaded() || self.nb_edges() < 1 {
            return Ok(false);
        }
        let mut st = OK;
        self.fix_connected_edge(1, prec, true)?;
        pass_on(&mut st, self.statuses.last_fix, Status::Done1, Status::Fail1);
        self.fix_degenerated_edge(1)?;
        pass_on(&mut st, self.statuses.last_fix, Status::Done2, Status::Fail2);
        self.fix_lacking_edge(1, false)?;
        pass_on(&mut st, self.statuses.last_fix, Status::Done3, Status::Fail3);
        self.statuses.closed = st;
        Ok(decode_status(st, Status::Done))
    }

    /// FixSeam: the two pcurves of a seam change places when they are the wrong way round.
    pub fn fix_seam(&mut self, num: i32) -> Result<bool> {
        self.statuses.last_fix = OK;
        if !self.is_ready() {
            return Ok(false);
        }
        let Some((c1, c2, cf, cl)) = self.analyzer.check_seam_curves(num) else { return Ok(false) };
        let e = self.analyzer.edge(if num > 0 { num } else { self.nb_edges() });
        let face = self.face();
        Builder.update_edge_pcurves_face(&e, Some(c2), Some(c1), &face, 0.)?;
        Builder.range_face(&e, &face, cf, cl)?;
        self.statuses.last_fix |= enc(Status::Done1);
        Ok(true)
    }
}
