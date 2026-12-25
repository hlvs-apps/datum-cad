// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! heal_time <unify|shape> <in.brep> ...: the CPU time of ShapeUpgrade_UnifySameDomain or ShapeFix_Shape over the bodies, and
//! each that takes longer than 0.3 s.

use occt_shapefix::ShapeFixShape;
use occt_shapeupgrade::UnifySameDomain;

/// CPU time of this thread in seconds, from /proc/self/schedstat.
fn cpu() -> f64 {
    let s = std::fs::read_to_string("/proc/self/schedstat").unwrap_or_default();
    s.split(' ').next().and_then(|x| x.parse::<f64>().ok()).unwrap_or(0.) / 1e9
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let mut total = 0.;
    for f in &args[1..] {
        let Ok(s) = occt_shapediff::read_text(&std::fs::read_to_string(f).unwrap()) else { continue };
        let a = cpu();
        if args[0] == "unify" {
            let _ = UnifySameDomain::from_shape(s, true, true, false).build();
        } else {
            let mut q = ShapeFixShape::new();
            q.init(&s);
            let _ = q.perform();
        }
        let t = cpu() - a;
        total += t;
        if t > 0.3 {
            println!("{f} {t:.2}");
        }
    }
    println!("total {total:.2}");
}
