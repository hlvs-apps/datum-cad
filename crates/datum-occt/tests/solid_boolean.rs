//! The booleans a part is built with (`GeometryBackend::construct`, `src/boolean.cpp`) leave out
//! what they know the answer of, and build what the kernel builds, byte for byte: the same faces in
//! the same order, the same tolerances, the same history.

use datum_core::geom::{lower, BooleanOp, GeometryBackend, Handle};
use datum_core::pipeline::compile;
#[cfg(not(feature = "rust-kernel"))]
use datum_occt::boolean_witnesses;
use datum_occt::{outer_shells_known, OcctBackend};

/// How often at least a boolean of a part does without the kernel's classifier. The C++ side counts that; with the Rust
/// kernel a part is cut as anything else is, so nothing is counted.
const SHORTCUTS: u64 = if cfg!(feature = "rust-kernel") { 0 } else { 1 };

fn backend() -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    b.set_parallel_lowering(false);
    b
}

/// The same steps on two backends: one cuts as a part is cut, one asks the kernel for everything
/// (`cut`, `intersect`, `fuse_many` of shapes nothing is known of).
struct Pair {
    part: OcctBackend,
    kernel: OcctBackend,
}

impl Pair {
    fn new() -> Pair {
        Pair {
            part: backend(),
            kernel: backend(),
        }
    }

    /// The solid `expression` builds, on both.
    fn solid(&mut self, expression: &str) -> [Handle; 2] {
        let r = compile(&format!("fn main() {{ process fdm; emit {expression}; }}"));
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let design = r.design.expect("a design");
        [&mut self.part, &mut self.kernel].map(|b| lower(&design, b).expect("lowered"))
    }

    fn moved(&mut self, h: [Handle; 2], by: [f64; 3]) -> [Handle; 2] {
        let [x, y, z] = by;
        [
            self.part.translate(h[0], x, y, z).expect("move"),
            self.kernel.translate(h[1], x, y, z).expect("move"),
        ]
    }

    /// The boolean on both, compared; how many times the part's did without the classifier.
    fn step(&mut self, op: BooleanOp, parts: &[[Handle; 2]], what: &str) -> ([Handle; 2], u64) {
        let of = |k: usize| parts.iter().map(|p| p[k]).collect::<Vec<_>>();
        let before = outer_shells_known();
        let part = self.part.construct(op, &of(0)).expect(what);
        let known = outer_shells_known() - before;
        let (a, b) = (of(1)[0], of(1)[1]);
        let before = outer_shells_known();
        let kernel = match op {
            BooleanOp::Cut => self.kernel.cut(a, b),
            BooleanOp::Intersect => self.kernel.intersect(a, b),
            BooleanOp::Fuse => self.kernel.fuse_many(&of(1)),
        }
        .expect(what);
        assert_eq!(outer_shells_known(), before, "{what}: the kernel alone");
        assert_eq!(
            self.part.exact_brep_bytes(part).expect("bytes"),
            self.kernel.exact_brep_bytes(kernel).expect("bytes"),
            "{what}"
        );
        assert_eq!(
            format!("{:?}", self.part.face_history(part)),
            format!("{:?}", self.kernel.face_history(kernel)).as_str(),
            "{what}"
        );
        ([part, kernel], known)
    }
}

// Value: protects=a part cut, welded and clipped with threads, balls, groups of tools and tools that split it, pierce it or miss most of it is the kernel's own result byte for byte, and its shells are told apart without the kernel's classifier; fails_when=the solids, their order, a tolerance or the history differ, or the shortcut is not taken; why_new=the kernel used to do all of it; seam=SolidBoolean; no_claim=none
#[test]
fn a_part_is_built_as_the_kernel_builds_it() {
    let p = &mut Pair::new();
    let mut body = p.solid("box(60mm, 40mm, 12mm)");
    let thread = p.solid("cylinder(8mm, 14mm, datum_z())");
    let mut steps = 0;
    for k in 0..3 {
        let at = p.moved(thread, [10.0 + 18.0 * f64::from(k), 12.0, -1.0]);
        let (next, known) = p.step(BooleanOp::Cut, &[body, at], "a hole");
        body = next;
        steps += known;
    }
    assert!(steps >= SHORTCUTS * 3, "{steps} without the classifier");
    let ridge = p.solid("printed_thread(8mm, 1.25mm, 9mm)");
    let ridge = p.moved(ridge, [30.0, 30.0, 11.0]);
    let ball = p.solid("sphere(9mm)");
    let ball = p.moved(ball, [5.0, 35.0, 12.0]);
    let (welded, known) = p.step(BooleanOp::Fuse, &[body, ridge, ball], "a weld");
    assert!(known >= SHORTCUTS, "the weld");
    let group = p.solid("union(box(3mm, 50mm, 3mm), move(box(3mm, 50mm, 3mm), 20mm, 0mm, 0mm))");
    let group = p.moved(group, [15.0, -5.0, 10.0]);
    let (grooved, _) = p.step(BooleanOp::Cut, &[welded, group], "two grooves in one cut");
    let slot = p.solid("box(4mm, 60mm, 40mm)");
    let slot = p.moved(slot, [40.0, -10.0, -10.0]);
    let (split, known) = p.step(BooleanOp::Cut, &[grooved, slot], "a cut into two pieces");
    assert!(known >= SHORTCUTS, "the pieces");
    let window = p.solid("box(50mm, 60mm, 9mm)");
    let window = p.moved(window, [-3.0, -5.0, 2.0]);
    p.step(BooleanOp::Intersect, &[split, window], "a clip");
}

// Value: protects=a shell that is a hole in a solid is left to the kernel: a tool wholly inside the body, a weld that closes a cavity, a part put into one; fails_when=a cavity is taken for a solid of its own or lost; why_new=new; seam=SolidBoolean (OuterShells); no_claim=none
#[test]
fn a_cavity_is_the_kernels_to_find() {
    let p = &mut Pair::new();
    let block = p.solid("box(20mm, 20mm, 20mm)");
    let core = p.solid("sphere(8mm)");
    let core = p.moved(core, [10.0, 10.0, 10.0]);
    let (hollow, _) = p.step(BooleanOp::Cut, &[block, core], "a cavity");
    let hole = p.solid("cylinder(2mm, 6mm, datum_z())");
    let hole = p.moved(hole, [3.0, 3.0, -1.0]);
    p.step(BooleanOp::Cut, &[hollow, hole], "a hole beside a cavity");
    let vent = p.solid("cylinder(2mm, 12mm, datum_z())");
    let vent = p.moved(vent, [10.0, 10.0, -1.0]);
    p.step(BooleanOp::Cut, &[hollow, vent], "a cavity opened");
    let pearl = p.solid("sphere(3mm)");
    let pearl = p.moved(pearl, [10.0, 10.0, 10.0]);
    p.step(
        BooleanOp::Fuse,
        &[hollow, pearl],
        "a ball loose in the cavity",
    );
    let cup = p.solid("cut(box(20mm, 20mm, 20mm), move(box(10mm, 10mm, 20mm), 5mm, 5mm, 5mm))");
    let lid = p.solid("box(20mm, 20mm, 3mm)");
    let lid = p.moved(lid, [0.0, 0.0, 19.0]);
    p.step(BooleanOp::Fuse, &[cup, lid], "a lid on a cup");
}

// Value: protects=the check of a boolean's faces does not ask the kernel's slow point classifier about a body with threads when the doubt is settled by a face that lies on another; fails_when=parts that touch flat on flat cost a classification of every other part; why_new=it did, a second per face in a printed machine; seam=require_faces (BooleanOperand::touches); no_claim=none
// (It counts the questions of the C++ side's check, which the Rust kernel has not.)
#[cfg(not(feature = "rust-kernel"))]
#[test]
fn parts_that_touch_do_not_ask_for_witnesses() {
    let p = &mut Pair::new();
    let screw = p.solid("printed_thread(8mm, 1.25mm, 9mm)");
    let block = p.solid("box(9.3mm, 7.1mm, 3.7mm)");
    // (The two blocks meet as well as two sums of the same lengths do.)
    for off in [1e-9, -1e-9] {
        let low = p.moved(block, [1.1, 0.2, 0.7]);
        let high = p.moved(block, [2.3, 0.6, 0.7 + 3.7 + off]);
        p.step(BooleanOp::Fuse, &[screw, low, high], "a stack on a screw");
    }
    assert_eq!(boolean_witnesses(), 0);
}
