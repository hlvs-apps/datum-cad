// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! boxes <file.brep>...: the boxes of BRepBndLib round bodies, and how long each takes.
use occt_bnd::{BndBox, BndObb};
use occt_brepbnd::{add, add_obb, add_optimal};

fn main() {
    for f in std::env::args().skip(1) {
        let s = occt_topo::brep_tools::read(&std::fs::read_to_string(&f).unwrap()).unwrap().shape;
        let timed = |what: &str, make: &dyn Fn() -> String| {
            let start = std::time::Instant::now();
            let r = make();
            println!("{f}, {what}: {:.2} s {r}", start.elapsed().as_secs_f64());
        };
        timed("add", &|| {
            let mut b = BndBox::new();
            format!("{:?} {:?}", add(&s, &mut b, false), b.raw())
        });
        for tolerance in [false, true] {
            timed(&format!("optimal, tolerance {tolerance}"), &|| {
                let mut b = BndBox::new();
                format!("{:?} {:?}", add_optimal(&s, &mut b, false, tolerance), b.raw())
            });
        }
        for optimal in [false, true] {
            timed(&format!("turned, optimal {optimal}"), &|| {
                let mut b = BndObb::new();
                format!("{:?} {:?} {:?}", add_obb(&s, &mut b, false, optimal, false), b.center(), b.half_sizes())
            });
        }
    }
}
