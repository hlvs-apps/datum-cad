// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `read_bench FILE...`: how long the reader takes for files, with and without the healing (compare
//! `oracle/step_read_bench.cpp`).

use std::time::{Duration, Instant};

use occt_step::destep::Parameters;
use occt_step::step_control::Reader;
use occt_step::transfer::ShapeOperations;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let (mut text, mut times, mut nb) = (Duration::ZERO, [Duration::ZERO; 2], 0);
    for path in std::env::args().skip(1) {
        let bytes = std::fs::read(&path)?;
        for (is_raw, time) in [false, true].into_iter().zip(&mut times) {
            let bytes = bytes.clone();
            let start = Instant::now();
            let mut reader = Reader::default();
            reader.read(&path, bytes, Parameters::from_static())?;
            if is_raw {
                reader.actor.operations = ShapeOperations::default();
            } else {
                text += start.elapsed();
            }
            let start = Instant::now();
            reader.transfer_roots()?;
            *time += start.elapsed();
        }
        nb += 1;
    }
    println!("{nb} files: text {text:.1?}, transfer {:.1?}, transfer without healing {:.1?}", times[0], times[1]);
    Ok(())
}
