// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Port of `HLRBRep_PolyHLRToShape` and `HLRBRep_BiPnt2D`: the segments of a HLRBRep_PolyAlgo as compounds of edges.

use super::hlr_to_shape::TypeOfResultingEdge as Kind;
use super::poly_algo::PolyAlgo;
use crate::hlralgo::poly_data::BiPoint;
use crate::hlralgo::EdgeIterator;
use crate::{Error, Result};
use occt_brepbuilder2::make_edge2d::MakeEdge2d;
use occt_gp::{Pnt2d, XY};
use occt_topo::{Builder, Explorer, MapOfShape, Shape, ShapeEnum};

/// HLRBRep_BiPnt2D: a part of a segment in the plane.
struct BiPnt2d {
    p: [Pnt2d; 2],
    shape: Shape,
    flags: i32,
}

/// HLRBRep_PolyHLRToShape
pub struct PolyHlrToShape {
    visible: Vec<BiPnt2d>,
    /// None when nothing was hidden: every compound is then of all segments.
    hidden: Option<Vec<BiPnt2d>>,
}

/// The ends of a segment on the drawing.
fn on_drawing(a: &PolyAlgo, bp: &BiPoint) -> [XY; 2] {
    let t = a.projector().transformation();
    bp.pnt.map(|mut p| {
        t.transforms(&mut p);
        XY::new(p.x(), p.y())
    })
}

impl PolyHlrToShape {
    /// Update(A): hides the segments.
    pub fn new(a: &PolyAlgo) -> Self {
        let (mut visible, mut hidden) = (Vec::new(), Vec::new());
        let mut it = EdgeIterator::new();
        for (shell, bp) in a.segments() {
            let status = a.hide(shell, bp);
            let [sta, end] = on_drawing(a, bp);
            let d = end - sta;
            if d.modulus() <= 1.0e-10 {
                continue;
            }
            let part = |(p1, _, p2, _): (f64, f32, f64, f32)| BiPnt2d {
                p: [p1, p2].map(|p| Pnt2d::from_xy(sta + d * p)),
                shape: a.shape_of(bp).clone(),
                flags: bp.flags,
            };
            it.init_visible(&status);
            while it.more_visible() {
                occt_parallel::tick();
                visible.push(part(it.visible(&status)));
                it.next_visible();
            }
            it.init_hidden(&status);
            while it.more_hidden() {
                occt_parallel::tick();
                hidden.push(part(it.hidden()));
                it.next_hidden(&status);
            }
        }
        PolyHlrToShape { visible, hidden: Some(hidden) }
    }

    /// Show(): takes all segments as they are.
    pub fn shown(a: &PolyAlgo) -> Self {
        let whole = |bp: &BiPoint| BiPnt2d { p: on_drawing(a, bp).map(Pnt2d::from_xy), shape: a.shape_of(bp).clone(), flags: bp.flags };
        PolyHlrToShape { visible: a.segments().map(|(_, bp)| whole(bp)).collect(), hidden: None }
    }

    /// InternalCompound(typ, visible, S), and by it VCompound (Sharp, seen), OutLineHCompound (OutLine, hidden) and the
    /// others. There are no iso lines here. With a shape: only what lies on its edges and faces. None when there is
    /// nothing.
    pub fn compound(&self, s: Option<&Shape>, typ: Kind, visible: bool) -> Result<Option<Shape>> {
        let mut map = MapOfShape::new();
        if let Some(s) = s {
            for t in [ShapeEnum::Edge, ShapeEnum::Face] {
                Explorer::find(s, t).for_each(|x| {
                    map.add(&x);
                });
            }
        }
        let result = Builder.make_compound().into_shape();
        let mut added = false;
        let list = if visible { &self.visible } else { self.hidden.as_ref().unwrap_or(&self.visible) };
        for bp in list {
            let is = |flag: i32| bp.flags & flag != 0;
            let (reg1, regn, outl, intl) =
                (is(BiPoint::RG1_LINE), is(BiPoint::RGN_LINE), is(BiPoint::OUT_LINE), is(BiPoint::INT_LINE));
            let to_draw = match typ {
                Kind::IsoLine => false,
                Kind::OutLine => intl,
                Kind::Rg1Line => reg1 && !regn && !outl,
                Kind::RgNLine => regn && !outl,
                Kind::Sharp => !intl && (!reg1 || outl),
            };
            if to_draw && (s.is_none() || map.contains(&bp.shape)) && bp.p[0].square_distance(&bp.p[1]) > 1.0e-20 {
                let e = MakeEdge2d::from_points(&bp.p[0], &bp.p[1])?.edge.ok_or(Error::NotDone("BRepLib_MakeEdge2d"))?;
                Builder.add(&result, &e)?;
                added = true;
            }
        }
        Ok(added.then_some(result))
    }
}
