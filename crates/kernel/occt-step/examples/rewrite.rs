// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Reads STEP files and writes them again, as `oracle/step_rewrite.cpp` does with OCCT:
//! `rewrite [--tidy] OUT_FOLDER FILE...`.

use std::time::Instant;

use occt_step::destep::Parameters;
use occt_step::step_data::{StepModel, StepWriter};
use occt_step::step_file::step_file_read;
use occt_step::step_tidy::clean_duplicates;

fn main() {
    let tidy = std::env::args().nth(1).is_some_and(|a| a == "--tidy");
    let mut args = std::env::args().skip(1 + usize::from(tidy));
    let out = args.next().expect("a folder for the results");
    for (i, file) in args.enumerate() {
        let mut model = StepModel::new(Parameters::from_static());
        let t0 = Instant::now();
        let read = std::fs::read(&file).map_err(|e| e.to_string());
        let read = read.and_then(|text| step_file_read(text, &mut model).map_err(|e| e.to_string()));
        if tidy && read.is_ok() {
            clean_duplicates(&mut model);
        }
        let t1 = Instant::now();
        if read.is_ok() {
            let mut w = StepWriter::new(&model);
            let text = match w.send_model() {
                Ok(()) => w.finish().0,
                Err(e) => format!("RAISED {e}\n").into_bytes(),
            };
            std::fs::write(format!("{out}/{i}.stp"), text).expect("write");
        } else if let Err(e) = &read {
            eprintln!("{file}: {e}");
        }
        let (a, b) = (t1 - t0, t1.elapsed());
        let (nb, fails) = (model.nb_entities(), model.global_check.nb_fails());
        println!("{i} {} {nb} {fails} {:.4} {:.4}", u8::from(read.is_err()), a.as_secs_f64(), b.as_secs_f64());
    }
}
