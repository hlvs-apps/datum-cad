// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep_HLRToShape`: the seen or hidden parts of the edges of one kind, as a compound of edges.

use super::algo::Algo;
use super::data::HlrData;
use super::edge_data::{EdgeData, FaceIterator};
use super::make_edge::{make_edge, make_edge_3d};
use crate::hlralgo::EdgeIterator;
use crate::Result;
use occt_topo::{Builder, Explorer, Shape, ShapeEnum};

/// HLRBRep_TypeOfResultingEdge
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum TypeOfResultingEdge {
    IsoLine,
    OutLine,
    /// Smooth (G1) edges.
    Rg1Line,
    /// Edges of continuity G2 and more.
    RgNLine,
    Sharp,
}
use TypeOfResultingEdge as Kind;

struct Drawing {
    typ: Kind,
    visible: bool,
    in_3d: bool,
    result: Shape,
    added: bool,
}

/// CompoundOfEdges(S, type, visible, In3d), and by it VCompound (Sharp, seen), OutLineHCompound (OutLine, hidden) and
/// all the others. With a shape: the edges of a shape of the drawing, or of a part of one. None when there are none.
pub fn compound_of_edges(algo: &mut Algo, s: Option<&Shape>, typ: Kind, visible: bool, in_3d: bool) -> Result<Option<Shape>> {
    let Some(ds) = algo.data_structure() else { return Ok(None) };
    let (mut edges, mut faces) = ((1, ds.nb_edges()), (1, ds.nb_faces()));
    let mut part = None;
    if let Some(s) = s.filter(|s| !s.is_null()) {
        match algo.index(s) {
            0 => part = Some(s),
            i => {
                let b = algo.shape_bounds(i)?;
                (edges, faces) = (b.edges, b.faces);
            }
        }
    }
    let Some(ds) = algo.data_mut() else { return Ok(None) };
    ds.set_scaled(true);
    let result = Builder.make_compound().into_shape();
    let mut d = Drawing { typ, visible, in_3d, result, added: false };
    let drawn = d.draw(ds, part, edges, faces);
    ds.set_scaled(false);
    drawn?;
    Ok(d.added.then_some(d.result))
}

impl Drawing {
    /// InternalCompound(typ, visible, S, In3d) between the two calls of Scaled.
    fn draw(&mut self, ds: &mut HlrData, part: Option<&Shape>, edges: (usize, usize), faces: (usize, usize)) -> Result<()> {
        for ed in &mut ds.edges[edges.0..=edges.1] {
            if ed.selected && !ed.vertical {
                ed.used = false;
                ed.hide_count = 0;
            } else {
                ed.used = true;
            }
        }
        let numbers = |all: (usize, usize), map: &occt_topo::IndexedMapOfShape, t: ShapeEnum, avoid: ShapeEnum| match part {
            Some(s) => Explorer::new(s, t, avoid).map(|x| map.find_index(&x)).filter(|i| *i != 0).collect::<Vec<_>>(),
            None => (all.0..=all.1).collect(),
        };
        for i in numbers(faces, &ds.face_map, ShapeEnum::Face, ShapeEnum::Shape) {
            self.draw_face(ds, i)?;
        }
        if self.typ >= Kind::Rg1Line {
            for i in numbers(edges, &ds.edge_map, ShapeEnum::Edge, ShapeEnum::Face) {
                if !ds.edges[i].used {
                    self.draw_edge(&ds.edges[i], false)?;
                    ds.edges[i].used = true;
                }
            }
        }
        Ok(())
    }

    /// DrawFace(visible, typ, iface, DS, Result, added, In3d)
    fn draw_face(&mut self, ds: &mut HlrData, iface: usize) -> Result<()> {
        let HlrData { edges, faces, .. } = ds;
        let Some(Some(fd)) = faces.get(iface) else { return Ok(()) };
        let mut it = FaceIterator::new(fd);
        while it.more_edge() {
            occt_parallel::tick();
            let ed = &mut edges[it.edge(fd)];
            if !ed.used {
                let to_draw = match self.typ {
                    Kind::IsoLine => it.iso_line(fd),
                    Kind::OutLine => it.internal(fd) || (self.in_3d && it.out_line(fd)),
                    Kind::Rg1Line => ed.rg1_line && !ed.rgn_line && !it.out_line(fd),
                    Kind::RgNLine => ed.rgn_line && !it.out_line(fd),
                    Kind::Sharp => !it.iso_line(fd) && !it.internal(fd) && (!ed.rg1_line || it.out_line(fd)),
                };
                if to_draw {
                    self.draw_edge(ed, true)?;
                    ed.used = true;
                } else if matches!(self.typ, Kind::Sharp | Kind::OutLine) && ed.rg1_line && !it.out_line(fd) && ed.hide_count <= 0 {
                    // A smooth edge may be the outline of its other face.
                    ed.hide_count += 1;
                } else {
                    ed.used = true;
                }
            }
            it.next_edge(fd);
        }
        Ok(())
    }

    /// DrawEdge(visible, inFace, typ, ed, Result, added, In3d)
    fn draw_edge(&mut self, ed: &EdgeData, in_face: bool) -> Result<()> {
        let to_draw = in_face
            || match self.typ {
                Kind::Rg1Line => ed.rg1_line && !ed.rgn_line,
                Kind::RgNLine => ed.rgn_line,
                _ => !ed.rg1_line,
            };
        if !to_draw {
            return Ok(());
        }
        let mut it = EdgeIterator::new();
        if self.visible {
            it.init_visible(&ed.status);
            while it.more_visible() {
                occt_parallel::tick();
                let (sta, _, end, _) = it.visible(&ed.status);
                self.add_part(ed, sta, end)?;
                it.next_visible();
            }
        } else {
            it.init_hidden(&ed.status);
            while it.more_hidden() {
                occt_parallel::tick();
                let (sta, _, end, _) = it.hidden();
                self.add_part(ed, sta, end)?;
                it.next_hidden(&ed.status);
            }
        }
        Ok(())
    }

    fn add_part(&mut self, ed: &EdgeData, sta: f64, end: f64) -> Result<()> {
        let e = if self.in_3d { Some(make_edge_3d(&ed.geometry, sta, end)?) } else { make_edge(&ed.geometry, sta, end)? };
        if let Some(e) = e {
            Builder.add(&self.result, &e)?;
            self.added = true;
        }
        Ok(())
    }
}
