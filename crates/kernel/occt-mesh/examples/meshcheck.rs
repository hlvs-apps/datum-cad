// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! What oracle/meshcheck.cpp does, by the port, and what the meshes measure:
//!
//!   meshcheck hash <specs> <file.brep> ...       the lines of oracle/meshcheck.cpp
//!   meshcheck dump <spec> <file.brep>            everything, one thing a line
//!   meshcheck onmesh <specs> <file.brep> ...     the same
//!   meshcheck box <specs> <file.brep> ...        the same
//!   meshcheck text <specs> <file.brep> ...       the lines of oracle/meshcheck.cpp
//!   meshcheck measure <specs> <file.brep> ...    file, spec, status, faces without triangles, sides of triangles that
//!                                                have no partner, volume, surface, triangles, and the seconds
//!
//! `measure` runs the port as it is, the others without what DEPARTURES.md lists, unless DEPARTURES is set.

#[path = "../tests/common/mod.rs"]
mod common;
#[path = "../tests/common/check.rs"]
mod check;

fn read(file: &str) -> occt_topo::Shape {
    let text = std::fs::read_to_string(file).unwrap_or_else(|e| panic!("{file}: {e}"));
    occt_topo::brep_tools::read(&text).unwrap_or_else(|e| panic!("{file}: {e}")).shape
}

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let as_occt = a[0] != "measure" && std::env::var_os("DEPARTURES").is_none();
    occt_mesh::AS_OCCT.store(as_occt, std::sync::atomic::Ordering::Relaxed);
    if a[0] == "dump" {
        let mut s = read(&a[2]);
        println!("status {}", check::run(&mut s, &a[1]));
        for (i, f) in common::faces(&s).enumerate() {
            print!("face {i}\n{}", common::face(&f).0);
        }
        for e in common::free_edges(&s) {
            print!("free\n{}", common::free_edge(&e));
        }
        return;
    }
    for file in &a[2..] {
        let stem = std::path::Path::new(file).file_stem().unwrap().to_string_lossy();
        for spec in a[1].split(',') {
            let mut s = read(file);
            let start = std::time::Instant::now();
            let status = check::run(&mut s, spec);
            let seconds = start.elapsed().as_secs_f64();
            if a[0] == "text" {
                let t = occt_brepbuilder::brep_write::write_with(&s, true, true);
                if std::env::var_os("SHOW").is_some() {
                    print!("{t}");
                }
                println!("{stem}\t{spec}\t{status}\t {}:{}", t.len(), common::hash(&format!("{t}\n")));
            } else if a[0] == "box" {
                let mut b = occt_bnd::BndBox::new();
                occt_bnd::brep_bnd_lib::add(&s, &mut b, true).unwrap();
                let (x1, y1, z1, x2, y2, z2) = b.get().unwrap_or_default();
                let v: String = [x1, y1, z1, x2, y2, z2].iter().map(|v| format!(" {:016x}", v.to_bits())).collect();
                println!("{stem}\t{spec}\t{status}\t{v}");
            } else if a[0] == "onmesh" {
                let mut line = String::new();
                for f in common::faces(&s) {
                    let made = match occt_topo::brep::tool::triangulation(&f).0 {
                        Some(t) => occt_brepbuilder::make_shape_on_mesh(&t.read()),
                        None => Ok(None),
                    };
                    let t = match made {
                        Ok(Some(c)) => occt_brepbuilder::brep_write::write_with(&c, false, false),
                        Ok(None) => "not done".into(),
                        Err(_) => "raised".into(),
                    };
                    line += &format!(" {}", common::hash(&format!("{t}\n")));
                }
                println!("{stem}\t{spec}\t{status}\t{line}");
            } else if a[0] == "measure" {
                let m = check::measure(&s);
                println!(
                    "{stem}\t{spec}\t{status}\t{}\t{}\t{:.17e}\t{:.17e}\t{}\t{seconds:.4}",
                    m.bare, m.open_sides, m.volume, m.surface, m.triangles
                );
            } else {
                let parts: String = common::parts(&s).iter().map(|(h, n)| format!(" {n}:{h}")).collect();
                println!("{stem}\t{spec}\t{status}\t{parts}");
            }
        }
    }
}
