// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The limit of work: the same count with any number of threads, and a kernel that works on after a stop.

use occt_parallel::work::{limited, used, TooMuchWork};
use occt_bop::{Bop, Operation};
use occt_bopds::bopalgo::Options;
use occt_gp::{Ax2, Dir, Pnt};
use occt_gprop::volume_properties;
use occt_prim::api::{MakeBox, MakeOneAxis};
use occt_topo::brep::tool as bt;
use occt_topo::top_abs::ShapeEnum;
use occt_topo::top_exp::Explorer;
use occt_topo::topods::{Shape, Vertex};

fn block(a: [f64; 3], b: [f64; 3]) -> Shape {
    let (a, b) = (Pnt::new(a[0], a[1], a[2]), Pnt::new(b[0], b[1], b[2]));
    MakeBox::from_corners(&a, &b).solid().unwrap().into_shape()
}

fn cylinder(o: [f64; 3], d: [f64; 3], r: f64, h: f64) -> Shape {
    let ax = Ax2::from_pnt_dir(Pnt::new(o[0], o[1], o[2]), Dir::new(d[0], d[1], d[2]).unwrap());
    MakeOneAxis::cylinder_axes(ax, r, h).solid().unwrap().into_shape()
}

/// The faces' edge counts, then the exact place and tolerance of every vertex, then the exact volume.
fn fingerprint(s: &Shape) -> Vec<u64> {
    let mut out = Vec::new();
    for f in Explorer::new(s, ShapeEnum::Face, ShapeEnum::Shape) {
        out.push(Explorer::new(&f, ShapeEnum::Edge, ShapeEnum::Shape).count() as u64);
    }
    for v in Explorer::new(s, ShapeEnum::Vertex, ShapeEnum::Shape) {
        let v = Vertex::from_shape_unchecked(v.clone());
        let p = bt::pnt(&v);
        out.extend([p.x(), p.y(), p.z(), bt::tolerance_vertex(&v)].map(f64::to_bits));
    }
    out.push(volume_properties(s, false, false).unwrap().mass().to_bits());
    out
}

fn run(op: Operation, arg: &Shape, tools: &[Shape], parallel: bool) -> Vec<u64> {
    let mut bop = Bop::new();
    bop.set_run_parallel(parallel);
    bop.set_operation(op);
    bop.add_argument(arg.clone());
    for t in tools {
        bop.add_tool(t.clone());
    }
    bop.perform();
    assert!(!bop.has_errors());
    fingerprint(bop.shape())
}

fn plate_with_holes() -> Vec<u64> {
    let plate = block([0.0, 0.0, 0.0], [60.0, 40.0, 8.0]);
    let mut tools = vec![cylinder([0.0, 20.0, 4.0], [1.0, 0.0, 0.1], 2.5, 60.0)];
    for i in 0..6 {
        tools.push(cylinder([8.0 + 9.0 * i as f64, 20.0, -1.0], [0.0, 0.1 * i as f64, 1.0], 3.0, 12.0));
    }
    run(Operation::Cut, &plate, &tools, true)
}

/// One test, because the number of threads belongs to the whole program.
#[test]
fn the_limit_is_the_same_with_any_number_of_threads() {
    occt_parallel::set_threads(1);
    let (right, work) = limited(u64::MAX, || (plate_with_holes(), used())).unwrap();
    assert!(work > 10_000, "{work}");
    for threads in [1, 3, 24] {
        occt_parallel::set_threads(threads);
        for part in 0..12 {
            let limit = work * part / 12;
            assert_eq!(limited(limit, plate_with_holes), Err(TooMuchWork { limit }), "{threads} threads");
            if part % 4 == 0 {
                assert_eq!(plate_with_holes(), right, "after a stop at {limit}, {threads} threads");
            }
        }
        assert_eq!(limited(work - 1, plate_with_holes), Err(TooMuchWork { limit: work - 1 }), "{threads} threads");
        assert_eq!(limited(work, plate_with_holes).as_ref(), Ok(&right), "{threads} threads");
    }
    occt_parallel::set_threads(0);
}
