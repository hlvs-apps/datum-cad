//! The search for a path with turns, when no part leaves along a mate axis.

#![cfg(feature = "occt")]

use std::path::{Path, PathBuf};
use std::process::Command;

fn fixture(filename: &str) -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests/fixtures/rigid_paths")
        .join(filename)
}

fn assemble(source: &Path, expected: i32) -> String {
    assemble_and_warn(source, expected).0
}

/// The report, and what `datum` warned of.
fn assemble_and_warn(source: &Path, expected: i32) -> (String, String) {
    let output = Command::new(env!("CARGO_BIN_EXE_datum"))
        .env("DATUM_GATE_CACHE", "off")
        .arg("assembly")
        .arg(source)
        .output()
        .unwrap();
    let out = String::from_utf8_lossy(&output.stdout);
    let err = String::from_utf8_lossy(&output.stderr);
    assert!(output.status.code() == Some(expected), "{out}\n{err}");
    (out.into_owned(), err.into_owned())
}

#[test]
fn turns_a_key_to_pass_a_narrow_slot() {
    let out = assemble(&fixture("key.datum"), 0);
    assert!(
        out.contains("ORDERED: a collision-free insertion order"),
        "{out}"
    );
    assert!(out.contains("Guide `key` through these poses"), "{out}");
    assert!(out.contains("90.000000°"), "{out}");
}

#[test]
fn turns_an_assembled_cartridge_to_pass_a_narrow_slot() {
    let out = assemble(&fixture("cartridge.datum"), 0);
    assert!(
        out.contains("ORDERED: a collision-free insertion order"),
        "{out}"
    );
    assert!(out.contains("Pre-assemble `capsule`, `pin`"), "{out}");
    assert!(
        out.contains(
            "Guide the pre-assembled group (`capsule` with 1 more part(s)) as one unit through \
             these poses"
        ),
        "{out}"
    );
}

#[test]
fn opens_and_restores_a_pivoting_gate_to_mount_the_key() {
    // The independent slide-off check for the tiny pin remains indeterminate.
    let out = assemble(&fixture("latched_gate.datum"), 3);
    assert!(
        out.contains("ORDERED: a collision-free insertion order"),
        "{out}"
    );
    let path = out
        .lines()
        .find(|line| line.contains("Guide `key` through these poses"))
        .unwrap();
    assert!(
        path.contains("to move `wing`") && path.contains("joint 1 at -90.000000°"),
        "{path}"
    );
    assert!(path.matches("joint 1 at 0.000000°").count() >= 2, "{path}");
}

// Value: protects=the pose grid behind the quick seed poses: a shaft with two bends is left only
// by a chain of poses (up, across, up) and needs most of the work limit; fails_when=the grid
// search, its limit or the mesh-judged interval splitting stops it short (NO-ORDER);
// why_new=every other fixture is solved by a seed pose; seam=none; no_claim=the shortest path.
#[test]
fn follows_a_shaft_with_two_bends() {
    let out = assemble(&fixture("zigzag.datum"), 0);
    let path = out
        .lines()
        .find(|line| line.contains("Guide `key` through these poses"))
        .unwrap_or_else(|| panic!("{out}"));
    assert!(path.matches(" → ").count() >= 3, "{path}");
}

// Value: protects=a part with no way out stays a determinate failure: the path search is
// bounded, so finding nothing is no reason to call the order unverified (exit 3 can be waved
// through with `--allow-indeterminate`); fails_when=a fruitless search turns NO-ORDER into
// INDETERMINATE; why_new=it did when the path search was first added; seam=none; no_claim=a
// proof that no path exists.
#[test]
fn a_sealed_key_is_still_a_determinate_failure() {
    let out = assemble(&fixture("sealed.datum"), 1);
    let verdict = out
        .lines()
        .find(|line| line.starts_with("NO-ORDER: "))
        .unwrap_or_else(|| panic!("{out}"));
    assert!(
        verdict.contains("parts #1 are trapped") && verdict.contains("a path with turns"),
        "{verdict}"
    );
}

// Value: protects=the spring-mounting search reaches the same path search: a key behind a slot
// is turned in on a machine that also closes a spring; fails_when=the widened retry is not run,
// forgets the first pass's dead ends, or drops the path on the way to the instructions;
// why_new=the located fixtures have no spring and take another solver; seam=none; no_claim=a
// path past the installed coil.
#[test]
fn turns_a_key_in_beside_a_mounted_spring() {
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("spring_key.datum");
    std::fs::write(
        &path,
        r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let post = move(box(8mm, 24mm, 32mm), 40mm, 0mm, 4mm);
    let pin = move(cylinder(13mm, 34mm, datum_z()), 12mm, 12mm, 4mm);
    let floor = move(box(12.5mm, 12mm, 1mm), -12mm, 6mm, 3mm);
    let roof = move(box(12mm, 12mm, 1mm), -12mm, 6mm, 6.5mm);
    let left = move(box(1mm, 12mm, 4mm), -12mm, 6mm, 3mm);
    let right = move(box(1mm, 12mm, 4mm), -1mm, 6mm, 3mm);
    let back = move(box(12mm, 1mm, 4mm), -12mm, 6mm, 3mm);
    let face_a = move(box(5.2mm, 1mm, 4mm), -12mm, 17mm, 3mm);
    let face_b = move(box(5.2mm, 1mm, 4mm), -5.2mm, 17mm, 3mm);
    let base = fuse(box(48mm, 24mm, 4mm), post, pin, floor, roof, left, right, back, face_a, face_b);
    let key = move(box(4mm, 1mm, 1mm), -8mm, 11.5mm, 4.6mm);
    let hole = move(cylinder(13.6mm, 5mm, datum_z()), 12mm, 12mm, 0mm);
    let cap = cut(box(48mm, 24mm, 4mm), hole);
    let marker = cylinder(1mm, 1mm, datum_z());
    let deck = move(marker, 44mm, 12mm, 36mm);
    let top = move(marker, 44mm, 12mm, 0mm);
    let spot = move(marker, -6mm, 12mm, 4mm);
    glue(provide(base.key, Seat { d: 1mm }, spot), provide(key.seat, Seat { d: 1mm }, spot));
    glue(provide(base.deck, Seat { d: 1mm }, deck), provide(cap.deck, Seat { d: 1mm }, top));
    let a = provide(base.spring_seat, Seat { d: 18mm }, pin);
    let b = provide(cap.spring_seat, Seat { d: 18mm }, hole);
    let rod = provide(base.spring_guide, Seat { d: 13mm }, pin);
    let coil = compression_spring(2mm, 16mm, 38mm, 6, spring_wire_dh);
    spring(a, b, coil, spring_rod(rod, 0.7mm));
    emit assembly(base, key, cap);
}
"#,
    )
    .unwrap();
    let out = assemble(&path, 0);
    assert!(out.contains("Guide `key` through these poses"), "{out}");
    assert!(
        out.contains("Release the preload hold on spring #0"),
        "{out}"
    );
}

// Value: protects=the printed instructions carry every certified motion: a key that goes into
// its housing on the bench by a path with bends has that path in its own step; fails_when=only
// parts outside a pre-assembled group print theirs ("Bond `key` to `case`" and no word of how,
// with exit 0); why_new=all four reviews of the path search found it; seam=none; no_claim=the
// group's own way in (the cartridge covers it).
#[test]
fn a_key_brought_into_its_housing_on_the_bench_has_its_path_printed() {
    let out = assemble(&fixture("bench_key.datum"), 0);
    assert!(out.contains("Pre-assemble `case`, `key`"), "{out}");
    assert!(out.contains("Guide `key` through these poses"), "{out}");
}

// Value: protects=a bolt is an obstacle only while both parts it clamps are in: the key goes in
// before the lid, whose bolts hang over its way later; fails_when=a withdrawn lid leaves its
// bolts behind (NO-ORDER, exit 1); why_new=no path fixture had hardware; seam=none;
// no_claim=hardware that moves with a group.
#[test]
fn a_lid_that_is_out_took_its_bolts_along() {
    let out = assemble(&fixture("bolted_lid.datum"), 0);
    assert!(out.contains("Guide `key` through these poses"), "{out}");
}

// Value: protects=a printed screw's tilted way out end to end: lead, lean, rise, leave, and the
// step that says so; fails_when=the tilt search or its instruction is lost; why_new=only its
// interval proof had a test; seam=none; no_claim=the shortest lean.
#[test]
fn a_screw_leans_out_of_its_collar() {
    let out = assemble(&fixture("tilted_screw.datum"), 0);
    assert!(out.contains("Bring `bolt` in tilted"), "{out}");
}

// Value: protects=no order without the spring's own step: the keeper of an extension spring's
// hooks is no seat of it, yet the spring goes on with it; fails_when=the path search slides the
// keeper in and prints ORDERED, exit 0, with no word of hooking the spring on; why_new=it did;
// seam=none; no_claim=a supported way to mount this design.
#[test]
fn a_hook_keeper_does_not_slide_in_without_its_spring() {
    let out = assemble(&fixture("hook_keeper.datum"), 3);
    assert!(!out.contains("ORDERED: a collision-free"), "{out}");
}

// Value: protects=the bench steps of a group meet the bolts already put in there: a cover that
// would slide into a bolt's head goes on before the bolt, which comes down through the cover's
// hole; where that hole is too narrow for the head and its tool there is no order;
// fails_when=only the group's parts are checked (the bolt first, then "Bond `c` to `a`" through
// its head, exit 0); why_new=it did; seam=none; no_claim=a bolt that needs a path with turns.
#[test]
fn a_cover_does_not_slide_into_a_bolt_on_the_bench() {
    let dir = tempfile::tempdir().unwrap();
    // With a spring the group is put together by the spring mounting search.
    for name in ["bench_bolt.datum", "bench_bolt_spring.datum"] {
        let out = assemble(&fixture(name), 0);
        let at = |what: &str| {
            out.find(what)
                .unwrap_or_else(|| panic!("no `{what}`: {out}"))
        };
        assert!(
            at("Bond `c` to `a`") < at("Put in 1 x ISO 4762 M3x6"),
            "{out}"
        );
        assert!(
            at("Put in 1 x ISO 4762 M3x6") < at("Guide the pre-assembled group"),
            "{out}"
        );
        let source = std::fs::read_to_string(fixture(name)).unwrap();
        let narrow = source.replace(
            "move(cylinder(9.4mm, 20mm, z), 0mm, 0mm, 0mm)",
            "move(cylinder(4.0mm, 20mm, z), 0mm, 0mm, 0mm)",
        );
        assert_ne!(source, narrow, "{name}");
        let path = dir.path().join(name);
        std::fs::write(&path, narrow).unwrap();
        let out = assemble(&path, 1);
        assert!(!out.contains("ORDERED: a collision-free"), "{out}");
    }
}

// Value: protects=a bolt between two parts of a group that only the bench gives access to: it goes
// in there, before the group goes into a frame whose roof covers its head, with a warning that
// names the frame; fails_when=the bolt is judged in the finished machine (OBSTRUCTED, NO-ORDER,
// exit 1), or nobody is told that the frame has to come off to loosen it; why_new=it was;
// seam=none; no_claim=how the bolt is loosened.
#[test]
fn a_bolt_under_the_frames_roof_goes_in_on_the_bench() {
    let dir = tempfile::tempdir().unwrap();
    let source = std::fs::read_to_string(fixture("bench_bolt.datum")).unwrap();
    let closed = source.replace(
        "cut(frame0, move(cylinder(9.6mm, 20mm, z), 0mm, 0mm, 5mm))",
        "frame0",
    );
    assert_ne!(source, closed);
    let path = dir.path().join("closed.datum");
    std::fs::write(&path, closed).unwrap();
    let (out, err) = assemble_and_warn(&path, 0);
    let at = |what: &str| {
        out.find(what)
            .unwrap_or_else(|| panic!("no `{what}`: {out}"))
    };
    at("ORDERED: a collision-free");
    at("`frame` (part #0) covers it in its final place: REACHABLE");
    assert!(
        at("Put in 1 x ISO 4762 M3x6") < at("Guide the pre-assembled group"),
        "{out}"
    );
    assert_eq!(err.matches("[W0369]").count(), 1, "{err}");
    assert!(
        err.contains("the bolt `M3x6` is covered by `frame` (part #0)"),
        "{err}"
    );
}

// Value: protects=bolts that hold a part to a `reference(…)`, which is not mounted: they go in where
// the part stands in the end, past what is in by then and into the reference, so a roof over their
// heads is no order (exit 1), and with holes in that roof they come after the part that is guided in;
// fails_when=they are put in on the bench, where the reference is not (ORDERED, exit 0, for bolts that
// nobody can drive), or the order says no word of them; why_new=it was so; seam=none; no_claim=a bolt
// between two parts that are mounted (it may go in on the bench, the test above).
#[test]
fn a_bolt_into_a_reference_goes_in_where_its_part_stays() {
    let source = std::fs::read_to_string(fixture("bolted_key.datum")).unwrap();
    let with = |changes: &[(&str, &str)], code: i32| {
        let dir = tempfile::tempdir().unwrap();
        let path = dir.path().join("key.datum");
        let changed = changes.iter().fold(source.clone(), |s, (from, to)| {
            assert_eq!(s.matches(from).count(), 1, "{from}");
            s.replace(from, to)
        });
        std::fs::write(&path, changed).unwrap();
        assemble(&path, code)
    };
    let roof = "move(box(60mm, 60mm, 5mm), -60mm, 10mm, 12.5mm)";
    let above = "cylinder(10mm, 9mm, datum_z())";
    let open = format!(
        "cut({roof}, fuse(move({above}, -36mm, 40mm, 10mm), move({above}, -24mm, 40mm, 10mm)))"
    );
    let closed = with(&[], 1);
    assert_eq!(
        closed.matches("OBSTRUCTED: fastener").count(),
        2,
        "{closed}"
    );
    assert!(!closed.contains("ORDERED: a collision-free"), "{closed}");
    let after_the_key = |out: &str| {
        let at = |what: &str| {
            out.find(what)
                .unwrap_or_else(|| panic!("no `{what}`: {out}"))
        };
        at("ORDERED: a collision-free");
        assert!(
            at("Guide `key` through") < at("Put in 2 x ISO 4762 M3x8"),
            "{out}"
        );
    };
    after_the_key(&with(&[(roof, &open)], 0));
    // The same without the spring, which has a search of its own.
    let spring = "    spring(a, b, coil, spring_rod(rod, 0.7mm));\n";
    let closed = with(&[(spring, "")], 1);
    assert_eq!(
        closed.matches("OBSTRUCTED: fastener").count(),
        2,
        "{closed}"
    );
    assert!(closed.contains("NO-ORDER"), "{closed}");
    after_the_key(&with(&[(spring, ""), (roof, &open)], 0));
    // The reference itself has to have the hole, whatever else is in.
    let tapped = "reference(cut(move(box(20mm, 8mm, 3.5mm), -40mm, 36mm, 0mm), taps))";
    let solid = "reference(move(box(20mm, 8mm, 3.5mm), -40mm, 36mm, 0mm))";
    for spring in [(spring, ""), (spring, spring)] {
        let out = with(&[(roof, &open), (tapped, solid), spring], 1);
        assert!(
            out.contains("NO-ORDER")
                && out.contains("`field` (part #3) has no hole for its shank there"),
            "{out}"
        );
    }
}

// Value: protects=what stops the search with springs is said once, with the spring it is at;
// fails_when=the message of the deepest stall is wrapped into the same words again ("spring #0 at …:
// mounting search: spring #0 at …: mounting search: …"); why_new=it was; seam=none; no_claim=which
// stall it is.
#[test]
fn a_stall_of_the_search_with_springs_names_its_spring_once() {
    let said = assemble(&fixture("bolted_key.datum"), 1);
    let what = "spring #0 at 32.000000 mm: mounting search: ";
    let named = said.lines().filter(|l| l.contains(what));
    let named: Vec<&str> = named.collect();
    assert!(!named.is_empty(), "{said}");
    for line in named {
        assert_eq!(line.matches("spring #0 at").count(), 1, "{line}");
    }
}

// Value: protects=the nut of a bought part (a lamp, `reference(…)`) on a single part that comes in
// turned: it goes on before that is guided in, in both searches; fails_when=a part on its own is taken
// for one without hardware (ORDERED, and no word of the nut); why_new=the bolts above wait for their
// part; seam=none; no_claim=the way in of the lamp.
#[test]
fn a_part_comes_in_turned_with_the_nut_of_a_bought_part() {
    let source = std::fs::read_to_string(fixture("nut_key.datum")).unwrap();
    let spring = "    spring(a, b, coil, spring_rod(rod, 0.7mm));\n";
    assert_eq!(source.matches(spring).count(), 1);
    let dir = tempfile::tempdir().unwrap();
    let path = dir.path().join("key.datum");
    for source in [source.replace(spring, ""), source] {
        std::fs::write(&path, source).unwrap();
        let out = assemble(&path, 0);
        let at = |what: &str| {
            out.find(what)
                .unwrap_or_else(|| panic!("no `{what}`: {out}"))
        };
        at("ORDERED: a collision-free");
        let steps = [
            "Take `key` on its own",
            "Turn the nut `lamp nut` onto `lamp`",
            "Guide `key`",
        ];
        assert!(steps.map(at).is_sorted(), "{out}");
    }
}

// Value: protects=two parts stuck at once: the order they are listed in does not decide whether
// the one that can leave is found; fails_when=they share one work limit and the first spends it;
// why_new=it did; seam=none; no_claim=more than two at once (they share the same total).
#[test]
fn the_order_of_stuck_parts_does_not_decide_the_verdict() {
    let dir = tempfile::tempdir().unwrap();
    let small_first = std::fs::read_to_string(fixture("stuck_pair.datum")).unwrap();
    let key_first = small_first.replace("(frame, small, key)", "(frame, key, small)");
    assert_ne!(small_first, key_first);
    for src in [small_first, key_first] {
        let path = dir.path().join("pair.datum");
        std::fs::write(&path, &src).unwrap();
        let out = assemble(&path, 0);
        assert!(out.contains("Guide `key` through these poses"), "{out}");
    }
}
