// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep_EdgeData`, `HLRBRep_FaceData` and `HLRBRep_FaceIterator`.

use super::curve::HlrCurve;
use super::surface::HlrSurface;
use crate::hlralgo::{EdgeStatus, EdgesBlock, MinMaxIndices, WiresBlock};
use crate::Result;
use occt_topo::brep::tool as brep_tool;
use occt_topo::top_abs::Orientation;
use occt_topo::{Edge, Face};

/// HLRBRep_EdgeData
#[derive(Clone)]
pub struct EdgeData {
    pub selected: bool,
    pub used: bool,
    /// Smooth (G1) between its two faces.
    pub rg1_line: bool,
    /// Smooth (G2) between its two faces.
    pub rgn_line: bool,
    /// Seen as a point.
    pub vertical: bool,
    /// An outline inside a face, of which only an approximation is known.
    pub outline: bool,
    pub simple: bool,
    pub out_lv_sta: bool,
    pub out_lv_end: bool,
    pub cut_at_sta: bool,
    pub cut_at_end: bool,
    pub ver_at_sta: bool,
    pub ver_at_end: bool,
    pub auto_intersection_done: bool,
    pub hide_count: i32,
    /// The numbers of the vertices; 0 for none.
    pub v_sta: i32,
    pub v_end: i32,
    pub min_max: MinMaxIndices,
    pub status: EdgeStatus,
    pub geometry: HlrCurve,
    pub tolerance: f32,
}

impl Default for EdgeData {
    fn default() -> Self {
        EdgeData {
            selected: true,
            used: false,
            rg1_line: false,
            rgn_line: false,
            vertical: false,
            outline: false,
            simple: false,
            out_lv_sta: false,
            out_lv_end: false,
            cut_at_sta: false,
            cut_at_end: false,
            ver_at_sta: false,
            ver_at_end: false,
            auto_intersection_done: false,
            hide_count: 0,
            v_sta: 0,
            v_end: 0,
            min_max: MinMaxIndices::default(),
            status: EdgeStatus::default(),
            geometry: HlrCurve::default(),
            tolerance: 0.0,
        }
    }
}

/// One end of an edge, as HLRBRep_EdgeData::Set takes it.
pub struct EdgeEnd {
    pub vertex: i32,
    pub out_l: bool,
    pub cut: bool,
    pub parameter: f64,
    pub tolerance: f32,
}

impl EdgeData {
    /// Set(Reg1, RegN, EG, ...)
    pub fn new(rg1: bool, rgn: bool, e: &Edge, sta: EdgeEnd, end: EdgeEnd) -> Result<EdgeData> {
        let mut geometry = HlrCurve::default();
        geometry.set_edge(e)?;
        let resolution = |t: f32| -> Result<f32> { Ok(geometry.curve().resolution(t as f64)? as f32) };
        let (ts, te) = (resolution(sta.tolerance)?, resolution(end.tolerance)?);
        Ok(EdgeData {
            rg1_line: rg1,
            rgn_line: rgn,
            tolerance: brep_tool::tolerance_edge(e) as f32,
            v_sta: sta.vertex,
            v_end: end.vertex,
            out_lv_sta: sta.out_l,
            out_lv_end: end.out_l,
            cut_at_sta: sta.cut,
            cut_at_end: end.cut,
            status: EdgeStatus::new(sta.parameter, ts, end.parameter, te),
            geometry,
            ..EdgeData::default()
        })
    }
}

/// HLRBRep_FaceData. The elementary kinds of its surface are asked of the geometry.
#[derive(Clone)]
pub struct FaceData {
    pub selected: bool,
    pub back: bool,
    /// Seen as a line.
    pub side: bool,
    pub closed: bool,
    pub hiding: bool,
    pub simple: bool,
    pub cut: bool,
    pub with_out_l: bool,
    pub orientation: Orientation,
    pub wires: WiresBlock,
    pub geometry: HlrSurface,
    pub size: f64,
    /// The greatest length of its box, on the page and along the line of sight.
    pub extent: f64,
    pub tolerance: f32,
}

impl FaceData {
    /// Set(FG, Or, Cl, NW), with the wires given.
    pub fn new(f: &Face, orientation: Orientation, closed: bool, wires: WiresBlock) -> Result<FaceData> {
        Ok(FaceData {
            selected: true,
            back: false,
            side: false,
            closed,
            hiding: false,
            simple: false,
            cut: false,
            with_out_l: false,
            orientation,
            wires,
            geometry: HlrSurface::new(f)?,
            size: 0.0,
            extent: 0.0,
            tolerance: brep_tool::tolerance_face(f) as f32,
        })
    }
}

/// HLRBRep_FaceIterator: where an iteration over the edges of a face stands. The face is given with every question.
#[derive(Clone, Copy, Debug, Default)]
pub struct FaceIterator {
    i_wire: usize,
    nb_wires: usize,
    i_edge: usize,
    nb_edges: usize,
}

impl FaceIterator {
    /// InitEdge(fd)
    pub fn new(fd: &FaceData) -> Self {
        let mut it = FaceIterator { i_wire: 0, nb_wires: fd.wires.nb_wires(), i_edge: 0, nb_edges: 0 };
        it.next_edge(fd);
        it
    }
    pub fn more_edge(&self) -> bool {
        self.i_wire <= self.nb_wires
    }
    /// NextEdge(). OCCT stops at the first edge of a wire that has none, and reads an edge that is not there; such a
    /// wire is passed over here.
    pub fn next_edge(&mut self, fd: &FaceData) {
        self.i_edge += 1;
        while self.i_edge > self.nb_edges {
            occt_parallel::tick();
            self.i_wire += 1;
            if self.i_wire > self.nb_wires {
                break;
            }
            self.i_edge = 1;
            self.nb_edges = fd.wires.wire(self.i_wire).nb_edges();
        }
    }
    pub fn beginning_of_wire(&self) -> bool {
        self.i_edge == 1
    }
    pub fn end_of_wire(&self) -> bool {
        self.i_edge == self.nb_edges
    }
    pub fn skip_wire(&mut self, fd: &FaceData) {
        self.i_edge = self.nb_edges;
        self.next_edge(fd);
    }
    /// The number of the wire in the face.
    pub fn wire_index(&self) -> usize {
        self.i_wire
    }
    pub fn wire<'a>(&self, fd: &'a FaceData) -> &'a EdgesBlock {
        fd.wires.wire(self.i_wire)
    }
    pub fn edge(&self, fd: &FaceData) -> usize {
        self.wire(fd).edge(self.i_edge) as usize
    }
    pub fn orientation(&self, fd: &FaceData) -> Orientation {
        self.wire(fd).orientation(self.i_edge)
    }
    pub fn out_line(&self, fd: &FaceData) -> bool {
        self.wire(fd).out_line(self.i_edge)
    }
    pub fn internal(&self, fd: &FaceData) -> bool {
        self.wire(fd).internal(self.i_edge)
    }
    pub fn double(&self, fd: &FaceData) -> bool {
        self.wire(fd).is_double(self.i_edge)
    }
    pub fn iso_line(&self, fd: &FaceData) -> bool {
        self.wire(fd).iso_line(self.i_edge)
    }
}
