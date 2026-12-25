// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `write_bench FILE...`: how long the writer takes for shapes in `.brep` files (compare `oracle/step_write_bench.cpp`).

use std::time::{Duration, Instant};

use occt_step::destep::{Parameters, StepModelType};
use occt_step::step_control::Writer;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let (mut transfer, mut text, mut size, mut nb) = (Duration::ZERO, Duration::ZERO, 0, 0);
    for path in std::env::args().skip(1) {
        let shape = occt_topo::brep_tools::read(&std::fs::read_to_string(&path)?).map_err(|e| format!("{path}: {e:?}"))?.shape;
        let start = Instant::now();
        let mut writer = Writer::default();
        writer.transfer(&shape, StepModelType::AsIs, &Parameters::from_static())?;
        transfer += start.elapsed();
        let start = Instant::now();
        size += writer.write_text()?.0.len();
        text += start.elapsed();
        nb += 1;
    }
    println!("{nb} shapes, {size} bytes: transfer {transfer:.1?}, text {text:.1?}");
    Ok(())
}
