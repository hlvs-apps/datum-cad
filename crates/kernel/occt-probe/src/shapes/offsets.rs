// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Outlines and bodies made larger, smaller or hollow.

use super::{each, outlines, turned_right_side_out};
use crate::Outcome;
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_offset::api::make_offset::MakeWireOffset;
use occt_offset::{JoinType, MakeOffsetShape, MakeThickSolid, OffsetMode};
use occt_topo::{Face, Shape, ShapeEnum, Wire};

/// How far the result may be off, as datum asks for it.
const TOLERANCE: f64 = 1e-3;

pub fn outline(s: Shape, by: f64) -> Outcome<Shape> {
    let mut m = MakeWireOffset::from_face(&Face::try_from(s)?, JoinType::Arc, false);
    m.perform(by, 0.0)?;
    if !m.is_done() {
        return Err(m.error().map_or("offset: not done".into(), |e| format!("offset: not done: {e}")).into());
    }
    let mut wires = each(m.shape(), ShapeEnum::Wire);
    match (wires.pop(), wires.len()) {
        // The plane that the edges have pcurves on, as datum takes it (BRepBuilderAPI_MakeFace with OnlyPlane).
        (Some(w), 0) => {
            let (_, face) = make_face_wire(&Wire::try_from(w)?, true)?;
            Ok(face.ok_or("offset: no face")?.into_shape())
        }
        (_, others) => Err(format!("offset: {others} wires besides the last").into()),
    }
}

pub fn hollow_open_at_the_top(s: &Shape, wall: f64) -> Outcome<Shape> {
    let mut top: Option<(f64, Shape)> = None;
    for f in each(s, ShapeEnum::Face) {
        let z = occt_gprop::surface_properties(&f, false)?.centre_of_mass().z();
        if top.as_ref().is_none_or(|t| z > t.0) {
            top = Some((z, f));
        }
    }
    let top = Face::try_from(top.ok_or("shell: no faces")?.1)?;
    let mut m = MakeThickSolid::new();
    m.make_thick_solid_by_join(s, &[top], -wall, TOLERANCE, OffsetMode::Skin, false, false, JoinType::Arc, false);
    if !m.is_done() {
        return Err("shell: not done".into());
    }
    Ok(m.shape().clone())
}

pub fn grown(s: &Shape, by: f64) -> Outcome<Shape> {
    let mut m = MakeOffsetShape::new();
    m.perform_by_join(s, by, TOLERANCE, OffsetMode::Skin, false, false, JoinType::Arc, false);
    if !m.is_done() {
        return Err("offset shape: not done".into());
    }
    Ok(m.shape().clone())
}

pub fn thickened(s: &Shape, by: f64) -> Outcome<Shape> {
    let mut m = MakeThickSolid::new();
    m.make_thick_solid_by_simple(s, by);
    if !m.is_done() {
        return Err("thicken: not done".into());
    }
    turned_right_side_out(m.shape().clone())
}
