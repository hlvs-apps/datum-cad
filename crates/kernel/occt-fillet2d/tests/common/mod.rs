// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What the comparisons with OCCT share.

use occt_brepadaptor::BRepAdaptorSurface;
use occt_brepbuilder::make_face::{plane, MakeFace};
use occt_topo::topods::{Edge, Face};
use occt_topo::{Builder, Explorer, Orientation, ShapeEnum};

/// `made`, which comes from the face `first`, as OCCT makes it: all edges of the face in one wire. The port leaves
/// every wire its own (DEPARTURES.md). A face that nothing was done to is not touched.
pub fn in_one_wire(made: &Face, first: &Face) -> Face {
    let wires = Explorer::find(first, ShapeEnum::Wire);
    let closed = wires.more() && wires.current().closed();
    if made.is_same(first) || Explorer::find(made, ShapeEnum::Wire).count() < 2 {
        return made.clone();
    }
    let wire = Builder.make_wire();
    for e in Explorer::find(&made.oriented(Orientation::Forward), ShapeEnum::Edge) {
        Builder.add(&wire, &Edge::from_shape_unchecked(e)).unwrap();
    }
    wire.set_closed(closed);
    let on = plane(&BRepAdaptorSurface::new(first, true).unwrap().plane().unwrap());
    let face = MakeFace::surface_wire(&on, &wire, false).unwrap();
    face.face_result().unwrap().oriented(made.orientation())
}
