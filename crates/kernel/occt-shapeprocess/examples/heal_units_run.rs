// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! heal_units_run <group> <folder for the answers> <in.brep> ...: what the port answers to the questions of
//! `oracle/heal_units.cpp`, one text and one B-rep file for each body.

#[path = "../tests/units/mod.rs"]
mod units;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    for file in &args[2..] {
        let name = std::path::Path::new(file).file_stem().unwrap().to_string_lossy().to_string();
        let text = std::fs::read_to_string(file).unwrap();
        let group = args[0].clone();
        let n = name.clone();
        let r = std::panic::catch_unwind(move || {
            let s = occt_shapediff::read_text(&text).ok()?;
            let mut said = String::new();
            let made = units::run(&group, &s, &n, &mut said);
            Some((said, made.map(|m| occt_shapediff::brep_write::write(&m)).unwrap_or_default()))
        });
        let (said, made) = match r {
            Ok(Some(x)) => x,
            Ok(None) => ("INPUT".into(), String::new()),
            Err(_) => ("PANIC".into(), String::new()),
        };
        std::fs::write(format!("{}/{name}.txt", args[1]), said + "\n").unwrap();
        std::fs::write(format!("{}/{name}.brep", args[1]), made).unwrap();
    }
}
