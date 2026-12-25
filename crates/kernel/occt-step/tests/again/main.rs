// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Bodies whose size is known by formula, written to a file and read again.

mod balls_on_boxes;
mod bodies;
mod conics_and_patches;
mod spline_tubes;
mod touching;
mod turned_circles;

use occt_step::error::Result;
use occt_topo::{Explorer, Shape, ShapeEnum};

struct Again {
    shape: Shape,
    solids: Vec<Shape>,
}

fn read_step(text: &[u8]) -> Result<Again> {
    let shape = occt_step::for_datum::import_step("again.stp", text.to_vec(), &mut |s, _| Ok(s.clone()))?;
    let solids = Explorer::new(&shape, ShapeEnum::Solid, ShapeEnum::Shape).collect();
    Ok(Again { shape, solids })
}

fn write_step(shape: &Shape, name: &str) -> Result<String> {
    Ok(String::from_utf8(occt_step::for_datum::write_step(shape, name)?).unwrap())
}
