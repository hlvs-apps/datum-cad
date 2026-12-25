// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! selfcheck <file.brep>...: what BRepCheck_Analyzer and the self check of BOPAlgo_ArgumentAnalyzer say of bodies.
use occt_bop::ArgumentAnalyzer;
use occt_topo::{top_exp, IndexedMapOfShape};

fn main() {
    for f in std::env::args().skip(1) {
        let s = occt_topo::brep_tools::read(&std::fs::read_to_string(&f).unwrap()).unwrap().shape;
        let mut m = IndexedMapOfShape::new();
        top_exp::map_shapes_all(&s, &mut m, true, true);
        let start = std::time::Instant::now();
        let mut a = ArgumentAnalyzer::new();
        a.set_shape1(s.clone());
        a.self_inter_mode = true;
        a.perform();
        let took = start.elapsed().as_secs_f64();
        let valid = occt_check::Analyzer::new(&s, true).and_then(|a| a.is_valid_shape());
        let found: Vec<String> = a
            .check_result()
            .iter()
            .map(|r| format!("{}{:?}", r.status as i32, r.faulty[0].iter().map(|s| m.find_index(s)).collect::<Vec<_>>()))
            .collect();
        println!("{f}: {took:.2} s, valid {valid:?}, failure {:?}: {}", a.failure(), found.join(" "));
    }
}
