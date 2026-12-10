//! Parallel lowering (`datum_core::geom::parallel`) against the real kernel. A lowering
//! that hands independent sub-trees to worker backends and adopts their shapes must be
//! INVISIBLE in every result, by the standard of the geometry memo's and the geometry
//! cache's gates (`tests/geom_memo.rs`, `tests/geom_cache.rs`): the same placements in the
//! same order (each shape's volume, bounding box and centroid to the bit), the same warnings
//! and untraced parts, byte-identical STEP and STL files — on every example (its design and
//! its assembly check view), on a design built to have many jobs, with the persistent
//! geometry cache cold and warm, and with one worker or many. (A worker builds afresh what
//! the walk might have copied from its memo, and the reverse: the B-rep data structure of a
//! copy and of a build differ as they do with the memo on and off, never the geometry.)
//! Plus the STEP product import that keeps the file's other products from the same
//! transfer: each kept exactly — byte for byte — as its own import reads it.

mod common;

use std::path::{Path, PathBuf};
use std::time::Duration;

use datum_core::geom::{lower_with_placements_with_warnings, GeometryBackend, Handle};
use datum_core::ir::Design;
use datum_core::pipeline::{compile, compile_path};
use datum_occt::OcctBackend;

/// The lowering tests run one at a time: the workers of all lowerings in a process share
/// one limit (rayon's thread count), so another test's workers would leave a small pool's
/// lowering none (it would then be serial — the same result, but nothing compared).
fn one_at_a_time() -> std::sync::MutexGuard<'static, ()> {
    static LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
    LOCK.lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner)
}

fn backend(parallel: bool) -> OcctBackend {
    let mut b = OcctBackend::new();
    b.set_parallel_lowering(parallel);
    b.set_geom_cache_dir(None);
    b.set_lowering_memo(false);
    b
}

fn bits(v: &[f64]) -> Vec<u64> {
    v.iter().map(|x| x.to_bits()).collect()
}

/// A shape's volume, bounding box and centroid, each as bits (or the error text).
fn measure(b: &mut OcctBackend, h: Handle) -> String {
    let v = b.volume(h).map(|v| bits(&[v]));
    let bb = b.measure_bbox(h).map(|bb| {
        bits(&[
            bb.min[0], bb.min[1], bb.min[2], bb.max[0], bb.max[1], bb.max[2],
        ])
    });
    let c = b.centroid(h).map(|c| bits(&c));
    format!("{v:?} {bb:?} {c:?}")
}

/// Everything a lowering hands its callers, and the files its result exports to.
#[derive(Debug, PartialEq)]
struct Observed {
    /// The root, every placement in order, the warnings and untraced parts — or the error
    /// diagnostics — one line each.
    lowering: Vec<String>,
    step: Option<Vec<u8>>,
    stl: Option<Vec<u8>>,
}

impl Observed {
    /// What differs from `serial`, for the failure message (empty = nothing).
    fn diff(&self, serial: &Observed) -> String {
        let mut out = String::new();
        if self.lowering.len() != serial.lowering.len() {
            out += &format!(
                "{} lowering lines vs {}; ",
                self.lowering.len(),
                serial.lowering.len()
            );
        }
        for (a, b) in self.lowering.iter().zip(&serial.lowering) {
            if a != b {
                out += &format!("`{a}` vs `{b}`; ");
            }
        }
        if self.step != serial.step {
            out += "STEP bytes; ";
        }
        if self.stl != serial.stl {
            out += "STL bytes; ";
        }
        out
    }
}

/// Lower `design` on `b` and record what it hands out; the files go to `dir`.
fn observe(design: &Design, b: &mut OcctBackend, dir: &Path) -> Observed {
    let (lowering, root) = match lower_with_placements_with_warnings(design, b) {
        Ok(l) => {
            let mut lines = vec![format!("root {}", measure(b, l.handle))];
            for &(id, h) in &l.placements {
                lines.push(format!("{id:?} {}", measure(b, h)));
            }
            for w in &l.warnings {
                lines.push(format!("warning {:?} {:?} {}", w.code, w.span, w.message));
            }
            lines.push(format!("untraced {:?}", l.untraced));
            (lines, Some(l.handle))
        }
        Err(diags) => (
            diags
                .iter()
                .map(|d| format!("error {:?} {:?} {}", d.code, d.span, d.message))
                .collect(),
            None,
        ),
    };
    let (step, stl) = match root {
        Some(h) => {
            std::fs::create_dir_all(dir).expect("mode dir");
            // The same file NAME in every mode: it is pinned into the STEP header.
            let (step_path, stl_path) = (dir.join("part.step"), dir.join("part.stl"));
            let step = b
                .write_step(h, &step_path)
                .ok()
                .and_then(|_| std::fs::read(&step_path).ok());
            let stl = b
                .write_stl(h, &stl_path, 0.1)
                .ok()
                .and_then(|_| std::fs::read(&stl_path).ok());
            (step, stl)
        }
        None => (None, None),
    };
    Observed {
        lowering,
        step,
        stl,
    }
}

/// [`observe`] on a parallel backend, and the jobs its lowering adopted.
fn observe_parallel(design: &Design, b: &mut OcctBackend, dir: &Path) -> (Observed, u64) {
    let before = datum_core::geom::parallel::jobs_adopted();
    let seen = observe(design, b, dir);
    (seen, datum_core::geom::parallel::jobs_adopted() - before)
}

/// Parts of every kind of job: two parts with the same content (one group), a moved one,
/// parts sharing a sub-tree (never a job), a lone primitive (too light for one), a part
/// with a fillet on its own edges and one with a warning (a cut that removes nothing).
const MANY_JOBS: &str = "
fn part(x: Length) -> Solid {
    return move(cut(box(10mm, 10mm, 10mm), cylinder(4mm, 30mm, datum_z())), x, 0mm, 0mm);
}
fn slotted(y: Length) -> Solid {
    let body = cut(box(12mm, 6mm, 4mm), move(box(8mm, 2mm, 10mm), 2mm, 2mm, -1mm));
    return move(fillet(body, 0.5mm), 0mm, y, 0mm);
}
fn main() {
    let shared = cylinder(2mm, 40mm, datum_z());
    let a = part(0mm);
    let b = part(20mm);
    let c = move(part(40mm), 0mm, 25mm, 0mm);
    let d = cut(box(5mm, 5mm, 5mm), shared);
    let e = move(cut(box(6mm, 6mm, 6mm), shared), 0mm, -20mm, 0mm);
    let f = slotted(40mm);
    let g = move(cut_opt(box(3mm, 3mm, 3mm), move(box(1mm, 1mm, 1mm), 50mm, 0mm, 0mm)), 60mm, 0mm, 0mm);
    let plain = move(box(1mm, 1mm, 1mm), 80mm, 0mm, 0mm);
    emit union(a, b, c, d, e, f, g, plain);
}
";

fn many_jobs() -> Design {
    let r = compile(MANY_JOBS);
    assert!(r.accepted(), "{:#?}", r.diagnostics);
    r.design.expect("an evaluated design")
}

// Value: protects=a lowering whose parts are built on worker backends and adopted by the walk hands out what the serial walk does — placements in walk order, the warning a job raised in its place, every shape's measurements to the bit, the same STEP / STL bytes; fails_when=an adopted job's handles, placements or warnings land elsewhere than the walk would record them, a job reads a shape from outside its sub-tree, or a worker builds differently; why_new=parallel lowering is new; seam=GeometryBackend::lowering_fork / arena_export / arena_import; no_claim=a backend other than OCCT.
#[test]
fn a_parallel_lowering_is_the_serial_one() {
    let _alone = one_at_a_time();
    let design = many_jobs();
    let dir = common::scratch("parallel_many");
    let serial = observe(&design, &mut backend(false), &dir.join("serial"));
    let (parallel, jobs) = observe_parallel(&design, &mut backend(true), &dir.join("parallel"));
    let _ = std::fs::remove_dir_all(&dir);
    assert!(
        jobs >= 3,
        "the design's parts were lowered as jobs ({jobs})"
    );
    assert!(
        serial.lowering.iter().any(|l| l.starts_with("warning")),
        "the fixture raises a warning: {:?}",
        serial.lowering
    );
    assert!(serial.step.is_some() && serial.stl.is_some());
    assert!(parallel == serial, "{}", parallel.diff(&serial));
}

// Value: protects=the parallel result does not depend on how many workers ran (one worker for every job, or one per group) — the jobs are planned from the IR and adopted in walk order; fails_when=a result depends on which worker lowered which group or when it finished; why_new=parallel lowering is new; seam=rayon's thread count (the worker limit); no_claim=none.
#[test]
fn the_number_of_workers_changes_nothing() {
    let _alone = one_at_a_time();
    let design = many_jobs();
    let dir = common::scratch("parallel_threads");
    let serial = observe(&design, &mut backend(false), &dir.join("serial"));
    for threads in [1, 2, 8] {
        let pool = rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .expect("a pool");
        let out = dir.join(format!("t{threads}"));
        let (seen, jobs) = pool.install(|| observe_parallel(&design, &mut backend(true), &out));
        assert!(jobs >= 3, "{threads} threads: jobs adopted ({jobs})");
        assert!(seen == serial, "{threads} threads: {}", seen.diff(&serial));
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=workers share the persistent geometry cache like any lowering: a cold parallel lowering stores what it builds and a warm one reads it back, each exactly the serial lowering through its own cache (cold and warm); fails_when=a worker's cache keys or store rule differ from the walk's, or a read-back adopted from a worker differs from a build; why_new=parallel lowering is new; seam=GeometryBackend::lowering_fork (the worker's cache settings); no_claim=cache eviction.
#[test]
fn a_parallel_lowering_through_the_cache_is_the_serial_one() {
    let _alone = one_at_a_time();
    let design = many_jobs();
    let dir = common::scratch("parallel_cache");
    let cached = |parallel: bool, cache: &Path| {
        let mut b = backend(parallel);
        b.set_geom_cache_dir(Some(cache.to_path_buf()));
        b.set_geom_cache_min_build(Duration::ZERO);
        b
    };
    let (serial_cache, parallel_cache) = (dir.join("cache-s"), dir.join("cache-p"));
    let serial_cold = observe(&design, &mut cached(false, &serial_cache), &dir.join("s1"));
    let serial_warm = observe(&design, &mut cached(false, &serial_cache), &dir.join("s2"));
    let (cold, cold_jobs) =
        observe_parallel(&design, &mut cached(true, &parallel_cache), &dir.join("p1"));
    let mut warm_backend = cached(true, &parallel_cache);
    let (warm, _) = observe_parallel(&design, &mut warm_backend, &dir.join("p2"));
    let hits = warm_backend.geom_cache_stats().hits;
    let _ = std::fs::remove_dir_all(&dir);
    assert!(cold_jobs >= 3, "cold: jobs adopted ({cold_jobs})");
    assert!(cold == serial_cold, "cold: {}", cold.diff(&serial_cold));
    assert!(warm == serial_warm, "warm: {}", warm.diff(&serial_warm));
    // The walk itself reads the root union back from the cache warm (nothing left to job).
    assert!(hits >= 1, "the warm lowering read the cache ({hits} hits)");
}

/// Every example: each `.datum` file (recursively) and each sub-directory (as a module).
fn example_paths() -> Vec<PathBuf> {
    fn walk(dir: &Path, out: &mut Vec<PathBuf>) {
        let mut entries: Vec<PathBuf> = std::fs::read_dir(dir)
            .expect("read examples/")
            .map(|e| e.expect("dir entry").path())
            .collect();
        entries.sort();
        for p in entries {
            let probe = p
                .file_name()
                .and_then(|n| n.to_str())
                .is_some_and(|n| n.starts_with("_p5p3_probe_"));
            if p.is_dir() {
                out.push(p.clone());
                walk(&p, out);
            } else if p.extension().and_then(|e| e.to_str()) == Some("datum") && !probe {
                out.push(p);
            }
        }
    }
    let mut out = Vec::new();
    walk(
        &PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../../examples"),
        &mut out,
    );
    out
}

// Value: protects=every example's design and assembly check view (screwed parts turned into their envelopes after the walk, printed threads as cylinders) lower in parallel exactly as serially; fails_when=a real design has a job the planner wrongly thinks closed (a shared node, a sub-shape reference from outside, a kind reading another part) or the check view's substitution reads a placement an adopted job recorded differently; why_new=parallel lowering is new; seam=none; no_claim=designs outside examples/.
#[test]
fn every_example_lowers_in_parallel_exactly_as_serially() {
    use std::sync::atomic::{AtomicUsize, Ordering};
    use std::sync::Mutex;
    let _alone = one_at_a_time();
    let base = common::scratch("parallel_examples");
    let paths = example_paths();
    let failures: Mutex<Vec<String>> = Mutex::new(Vec::new());
    let (compared, jobs, byte_checked) = (
        AtomicUsize::new(0),
        AtomicUsize::new(0),
        AtomicUsize::new(0),
    );
    let next = AtomicUsize::new(0);
    let workers = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .clamp(1, 6);
    std::thread::scope(|s| {
        for _ in 0..workers {
            s.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(path) = paths.get(i) else { break };
                let Some(design) = compile_path(path).design else {
                    continue;
                };
                let check = datum_core::mechanism::check_view(&design);
                for (view, d) in [("design", &design), ("check", &check)] {
                    let dir = base.join(format!("{i}-{view}"));
                    let mut serial = observe(d, &mut backend(false), &dir.join("serial"));
                    let again = observe(d, &mut backend(false), &dir.join("again"));
                    let (mut parallel, n) =
                        observe_parallel(d, &mut backend(true), &dir.join("parallel"));
                    // Where the export is not byte-deterministic at all, only the lowering
                    // is compared (as the memo and cache gates do).
                    for (s, a, p) in [
                        (&mut serial.step, &again.step, &mut parallel.step),
                        (&mut serial.stl, &again.stl, &mut parallel.stl),
                    ] {
                        if s != a {
                            *s = None;
                            *p = None;
                        } else if s.is_some() {
                            byte_checked.fetch_add(1, Ordering::Relaxed);
                        }
                    }
                    compared.fetch_add(1, Ordering::Relaxed);
                    jobs.fetch_add(n as usize, Ordering::Relaxed);
                    if parallel != serial {
                        failures.lock().expect("failures").push(format!(
                            "{}: {view}: {}",
                            path.display(),
                            parallel.diff(&serial)
                        ));
                    }
                }
            });
        }
    });
    let _ = std::fs::remove_dir_all(&base);
    let failures = failures.into_inner().expect("failures");
    let (compared, jobs) = (compared.into_inner(), jobs.into_inner());
    let byte_checked = byte_checked.into_inner();
    eprintln!(
        "parallel lowering: {compared} lowerings compared ({byte_checked} byte-checked \
         exports), {jobs} jobs adopted"
    );
    assert!(compared >= 80, "only {compared} lowerings compared");
    assert!(
        byte_checked >= 60,
        "only {byte_checked} byte-checked exports"
    );
    assert!(jobs >= 10, "only {jobs} jobs adopted across the examples");
    assert!(failures.is_empty(), "{failures:#?}");
}

// Value: protects=an import of one STEP product that also keeps the file's other products (one transfer instead of one per product) keeps each exactly as its own import reads it — the same exact B-rep bytes and file hash, served as a cache hit — and leaves an absent one to its own import's error; fails_when=the other products are found differently (another walk, another location), kept when their own import would not cache them, or keyed under another snapshot; why_new=the multi-product transfer is new; seam=GeometryBackend::import_step_product_among; no_claim=STEP files with external references (never cached either way).
#[test]
fn one_transfer_keeps_the_other_products_as_their_own_imports_read_them() {
    let dir = common::scratch("products");
    let path = common::nested_step(&dir, 3, 2, true);
    let cache = dir.join("cache");
    let mut first = OcctBackend::new();
    first.set_geom_cache_dir(Some(cache.clone()));
    first
        .import_step_product_among(
            &path,
            "L2",
            &["L1".to_string(), "leaf".to_string(), "absent".to_string()],
        )
        .expect("L2 with the others");
    let mut warm = OcctBackend::new();
    warm.set_geom_cache_dir(Some(cache.clone()));
    let mut own = OcctBackend::new();
    own.set_geom_cache_dir(None);
    for product in ["L1", "leaf", "L2"] {
        let hits = warm.geom_cache_stats().hits;
        let (w, w_hash) = warm.import_step_product(&path, product).expect("kept");
        assert_eq!(
            warm.geom_cache_stats().hits,
            hits + 1,
            "{product} is read back, not transferred"
        );
        let (o, o_hash) = own.import_step_product(&path, product).expect("own import");
        assert_eq!(
            warm.exact_brep_bytes(w).expect("bytes"),
            own.exact_brep_bytes(o).expect("bytes"),
            "{product}"
        );
        assert_eq!(w_hash, o_hash, "{product}");
    }
    let err = warm
        .import_step_product(&path, "absent")
        .expect_err("an absent product");
    assert!(err.message.contains("no product named"), "{}", err.message);
    let _ = std::fs::remove_dir_all(&dir);
}
