//! Booleans of cones that used to run for ever inside the kernel (`src/cone_crossing.cpp`).
//!
//! Two cones that are parallel along one line cross in curves that OCCT cuts there, and rounding
//! left a piece between two angles a last digit apart. The answer they are held against is that of
//! the same cones begun at another angle, which moves the cut to where rounding does no harm.
//!
//! Not on macOS: a library there cannot be given another function this way.
#![cfg(not(target_os = "macos"))]

use std::sync::mpsc;
use std::time::Duration;

use datum_core::geom::{GeometryBackend, GeometryResult, Handle};
use datum_occt::{cone_crossings_end, OcctBackend};

fn backend() -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    b
}

/// `work` on a thread of its own: a boolean that does not come back fails the test, and does not
/// stop the run. It takes a tenth of a second.
fn ends<T: Send + 'static>(what: String, work: impl FnOnce() -> T + Send + 'static) -> T {
    let (done, wait) = mpsc::channel();
    std::thread::spawn(move || done.send(work()));
    wait.recv_timeout(Duration::from_secs(300))
        .unwrap_or_else(|e| panic!("{what} does not come back: {e}"))
}

/// A cone of 45 degrees, its diameters in mm, turned about an axis through its foot.
#[derive(Clone, Copy, Debug)]
struct Cone {
    base: f64,
    top: f64,
    axis: [f64; 3],
    degrees: f64,
}

impl Cone {
    /// Its surface begins at the angle `start` about its own axis.
    fn build(self, b: &mut OcctBackend, start: f64) -> GeometryResult<Handle> {
        let [x, y, z] = self.axis;
        let cone = b.cone(self.base, self.top, (self.base - self.top) / 2.0)?;
        let cone = b.rotate(cone, 0.0, 0.0, 1.0, start)?;
        b.rotate(cone, x, y, z, self.degrees.to_radians())
    }
}

/// The volumes of the two solids, their difference, what they share and both together.
fn volumes(a: Cone, c: Cone, at: [f64; 3], start: [f64; 2]) -> GeometryResult<[f64; 5]> {
    let b = &mut backend();
    let a = a.build(b, start[0])?;
    let c = c.build(b, start[1])?;
    let c = b.translate(c, at[0], at[1], at[2])?;
    let made = [a, c, b.cut(a, c)?, b.intersect(a, c)?, b.fuse(a, c)?];
    let mut out = [0.0; 5];
    for (v, h) in out.iter_mut().zip(made) {
        *v = b.volume(h)?;
    }
    Ok(out)
}

const X60: ([f64; 3], f64) = ([1.0, 0.0, 0.0], 60.0);
const Y270: ([f64; 3], f64) = ([0.0, 1.0, 0.0], 270.0);

fn cone(base: f64, top: f64, (axis, degrees): ([f64; 3], f64)) -> Cone {
    Cone {
        base,
        top,
        axis,
        degrees,
    }
}

// Value: protects=a cut, a common and a fuse of two cones that are parallel along one line come back, with the volumes of the same solids whose cones begin at another angle; fails_when=the kernel's libraries call their own constructor again, or a piece without length is left in a crossing, or a piece with length is left out; why_new=such a boolean never came back and every command that needed it hung; seam=cone_crossings_end; no_claim=macOS, where a library cannot be given another function this way
#[test]
fn cones_that_are_parallel_along_a_line_are_cut() {
    assert!(
        cone_crossings_end(),
        "the kernel does not take the crossings of cones from src/cone_crossing.cpp"
    );
    let mut state = 0x9E37_79B9_7F4A_7C15_u64;
    let mut pick = |n: u64| {
        state ^= state << 13;
        state ^= state >> 7;
        state ^= state << 17;
        ((state >> 33) % n) as f64
    };
    let mut crossed = 0;
    for k in 0..40 {
        let (one, other) = if k % 2 == 0 { (X60, Y270) } else { (Y270, X60) };
        let mut some = |turn| {
            let base = 4.0 + 2.0 * pick(11);
            cone(base, 2.0 * pick(base as u64 / 2), turn)
        };
        let (a, c) = (some(one), some(other));
        let at = [0; 3].map(|_| 0.5 * pick(25) - 6.0);
        let what = format!("{a:?} and {c:?} at {at:?}");
        let (plain, turned) = ends(what.clone(), move || {
            let turned = volumes(a, c, at, [0.7, 1.9]);
            (volumes(a, c, at, [0.0, 0.0]), turned)
        });
        let [va, vc, cut, common, fuse] = plain.clone().expect(&what);
        let near = |x: f64, y: f64| (x - y).abs() <= 1e-6 * (va + vc);
        assert!(near(cut + common, va), "{what}: {plain:?}");
        assert!(near(fuse + common, va + vc), "{what}: {plain:?}");
        for (x, y) in plain.iter().flatten().zip(turned.iter().flatten()) {
            assert!(
                near(*x, *y),
                "{what}: {plain:?}, begun elsewhere {turned:?}"
            );
        }
        assert!(turned.is_ok(), "{what}: {turned:?}");
        crossed += usize::from(common > 1e-3 && cut > 1e-3);
    }
    assert!(crossed >= 14, "only {crossed} pairs cross");
}

// Value: protects=the chain of the bug report comes back: a ball with a turned thread on it, cut by a bent hexagonal bar; fails_when=its cones cross in a piece without length again; why_new=it ran for an hour and more; seam=none; no_claim=none
#[test]
fn a_ball_with_a_thread_is_cut_by_a_bent_bar() {
    use datum_core::geom::lower;
    use datum_core::pipeline::compile;

    fn solid(b: &mut OcctBackend, expression: &str, at: [f64; 3]) -> Handle {
        let r = compile(&format!("fn main() {{ process fdm; emit {expression}; }}"));
        assert!(r.accepted(), "{:?}", r.diagnostics);
        let h = lower(&r.design.expect("a design"), b).expect("lowered");
        b.translate(h, at[0], at[1], at[2]).expect("moved")
    }
    let [body, bar, cut, common] = ends("the cut".into(), || {
        let b = &mut backend();
        let ball = solid(b, "sphere(7.38mm)", [-3.0, 1.0, -5.0]);
        let thread = "rotate(printed_thread(10mm, 1.5mm, 8.494mm), 1, 0, 0, 45deg)";
        let thread = solid(b, thread, [4.0, 1.0, -2.5]);
        let bar = "sweep(regular_profile(6, 2mm), arc_path(11mm, 112deg))";
        let bar = solid(b, bar, [-2.0, -1.0, -1.5]);
        let body = b.fuse_many(&[ball, thread]).expect("fuse");
        let cut = b.cut(body, bar).expect("cut");
        let common = b.intersect(body, bar).expect("common");
        [body, bar, cut, common].map(|h| b.volume(h).expect("volume"))
    });
    assert!(common > 1.0 && common < bar, "{common} of {bar}");
    assert!(
        (cut + common - body).abs() < 1e-4 * body,
        "{cut} + {common} is not {body}"
    );
}
