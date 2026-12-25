//! A `rail_along` carriage (or its track) threaded in TOGETHER with what it carries, on the kernel:
//! what a roof on the track keeps on the carriage is put on it on the bench, and the lot goes in as
//! one unit, every part and bolt of it swept along the way.
use datum_core::assembly::{build_graph, solve};
use datum_core::insertion::{solve_order_with_search, InsertionOrder, OrderSearch};
use datum_occt::OcctBackend;

/// A channel along +X (x 0 .. `l`, open at x = 0, a wall across it at the other end) with a T-slot
/// in its floor, in that at x = `hx` = 20.85 a carriage: a block up to z = 10. On it a plate
/// (z 10 .. 12) whose pin sits 7.8 mm deep in the block. Under the `ROOF` at z = 19.5 it does not
/// come off. The capitals are filled in by [`machine`].
const MACHINE: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let l = LONG;
    let path = point_path([(0mm, 0mm, 0mm), (l / 2.0, 0mm, 0mm), (l, 0mm, 0mm)], (0, 0, 1));
    let hx = rolling_stations(path, (11.75mm, 14.0mm, 0mm), 3.14159265358979mm, 2.0mm, l - 2.0mm)[STATION];
    let z = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let side = rotate(m, 1, 0, 0, -90deg);
    let body = fuse(move(box(l, 28mm, 8mm), 0mm, -14mm, -8mm),
                    move(box(l, 4mm, 28mm), 0mm, 14mm, -8mm), move(box(l, 4mm, 28mm), 0mm, -18mm, -8mm));
    let groove = fuse(move(box(l + 10mm, 4.5mm, 4.5mm), -5mm, -2.25mm, -6.25mm),
                      move(box(l + 10mm, 3.4mm, 5mm), -5mm, -1.7mm, -4mm) FLOOR);
    let track = fuse(cut(body, groove), END ROOF);
    let block = fuse(move(box(20mm, 21mm, 9mm), -10mm, -12mm, 1mm),
                     move(box(6mm, 4mm, 4mm), -3mm, -2mm, -6mm),
                     move(box(6mm, 2.4mm, 5.5mm), -3mm, -1.2mm, -4mm) BLOCK);
    let holes = fuse(move(box(3.4mm, 3.4mm, 9mm), -1.7mm, -9.7mm, 3mm), move(box(2.4mm, 2.4mm, 10mm), 4.8mm, -9.2mm, 1.8mm) HOLES);
    let carriage = move(cut(block, holes), hx, 0mm, 0mm);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, on_path(m, path, hx)), path, RANGE);
    let flat = fuse(move(box(12mm, 6mm, 2mm), -4mm, -11mm, 10mm), PIN);
    let plate = LOOKS(move(cut(flat, move(box(3.4mm, 3.4mm, 9mm), -1.7mm, -9.7mm, 5mm)), hx, 0mm, LIFT));
    FASTEN(provide(carriage.top, Seat { d: 3mm }, move(cylinder(3mm, 1mm, z), hx, -8mm, 10mm)),
           provide(plate.foot, Seat { d: 3mm }, move(cylinder(3mm, 1mm, z), hx, -8mm, 10mm)) WITH);
    MORE
    let demo = assembly(ORDER);
    emit demo;
}
"#;

/// What stands for a capital of [`MACHINE`] where a test says nothing else.
const PLAIN: [(&str, &str); 15] = [
    ("LONG", "44mm"),
    ("STATION", "6"),
    ("LOOKS", ""),
    ("LIFT", "0mm"),
    ("FLOOR", ""),
    (
        "END",
        "move(box(4mm, 28.4mm, 20mm), l - 3mm, -14.2mm, -0.2mm)",
    ),
    ("ROOF", ""),
    ("BLOCK", ""),
    ("HOLES", ""),
    ("RANGE", "18mm, 30mm"),
    ("PIN", "move(box(2mm, 2mm, 8mm), 5mm, -9mm, 2.2mm)"),
    ("FASTEN", "glue"),
    ("WITH", ""),
    ("MORE", ""),
    ("ORDER", "track, carriage, plate"),
];

/// The plate bolted down instead: the bolt's head stands up to z = 15.
const BOLTED: [(&str, &str); 2] = [("FASTEN", "bolt"), ("WITH", ", cap_screw(M3, 6)")];

/// The roof from x = 15 on, and what hangs from it (each of a solid of its own).
fn roof(more: &str) -> String {
    format!(", move(box(l - 20mm, 36mm, 3mm), 15mm, -18mm, 19.5mm){more}")
}

/// `src` with `set`, and what is [`PLAIN`].
fn filled(src: &str, set: &[(&str, &str)]) -> String {
    let all = set.iter().chain(&PLAIN);
    all.fold(src.to_string(), |src, (at, what)| src.replace(at, what))
}

/// [`MACHINE`] with `set`.
fn machine(set: &[(&str, &str)]) -> String {
    filled(MACHINE, set)
}

/// [`MACHINE`] without the plate.
fn no_plate() -> String {
    let at = |what: &str| MACHINE.find(what).expect("a line of it");
    format!(
        "{}{}",
        &MACHINE[..at("    let flat =")],
        &MACHINE[at("    MORE")..]
    )
}

/// The insertion order of `src`'s assembly and its mounting instructions, on the view the
/// commands search (printed threads as cylinders).
fn mounted_by(src: &str, search: OrderSearch) -> (InsertionOrder, String) {
    let compiled = datum_core::pipeline::compile(src);
    assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
    let d = datum_core::mechanism::check_view(&compiled.design.expect("design"));
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let order = solve_order_with_search(&d, &graph, &solved, &mut OcctBackend::new(), &[], search);
    let text = datum_core::mounting::instructions(&d, &graph, &solved, &order).render();
    (order, text)
}

fn mounted(set: &[(&str, &str)]) -> (InsertionOrder, String) {
    mounted_by(&machine(set), OrderSearch::Pruned)
}

/// The same without the plate.
fn plateless(set: &[(&str, &str)]) -> (InsertionOrder, String) {
    mounted_by(&filled(&no_plate(), set), OrderSearch::Pruned)
}

/// The members put together on the bench, by group.
fn benches(order: &InsertionOrder) -> Vec<Vec<usize>> {
    let members = order.subassemblies.iter().map(|s| s.members.clone());
    members.collect()
}

/// The threaded members and the end each goes in at.
fn threaded(order: &InsertionOrder) -> Vec<(usize, f64)> {
    let ends = order.threadings.iter().map(|(&m, t)| (m, t.entry));
    ends.collect()
}

#[test]
fn a_carriage_is_threaded_in_with_what_the_roof_keeps_on_it() {
    // Value: protects=a carriage whose load a roof on the track keeps on it is put together on the
    // bench and threaded in as one unit, by either search, and the instructions say so;
    // fails_when=a carriage is only threaded once it is bare (a false E0737), the unit is
    // named after another part than the threaded one, or its bench steps come after it;
    // why_new=every threaded carriage was bare; seam=none
    let src = machine(&[("ROOF", &roof(""))]);
    let (order, text) = mounted_by(&src, OrderSearch::Pruned);
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(order.order, [0, 1, 2]);
    assert_eq!(benches(&order), [[1, 2]]);
    assert_eq!(threaded(&order), [(1, 0.0)]);
    let want = "1. Place `track` (the base).
2. Pre-assemble `carriage`, `plate` on their own (they go in together later): start with `carriage`.
3. Bond `plate` to `carriage` with adhesive, moving down (−Z).
4. Allow the group's adhesive joints to cure. Thread `carriage` and `plate` as one unit onto its guide \
on `track` (`carriage` travels along its path from s = 18mm to s = 30mm), in at the start of its path \
(s = 0mm) and along the path to its seat at s = 20.85mm.
";
    assert_eq!(text, want);
    assert_eq!(mounted_by(&src, OrderSearch::Exhaustive).0, order);
    // Without the roof the plate comes off first, as ever, and the bare carriage is threaded.
    let (order, _) = mounted(&[]);
    assert!(
        order.is_ordered() && benches(&order).is_empty(),
        "{order:#?}"
    );
    assert_eq!(order.order, [0, 1, 2]);
    assert_eq!(threaded(&order), [(1, 0.0)]);
}

#[test]
fn a_track_is_threaded_over_its_carriage_with_a_load_of_its_own() {
    // Value: protects=the mirror: the track of a fixed carriage takes along what the carriage keeps
    // in it (a key in a pocket of the floor, under the block); fails_when=only a carriage takes a
    // load along, or the bench knows no way round the corner of the track's own roof;
    // why_new=as a carriage's load; seam=none
    let (order, text) = mounted(&[
        ("ORDER", "carriage, track, plate, key"),
        ("ROOF", &roof("")),
        ("FLOOR", ", move(box(4mm, 3mm, 3mm), hx - 2mm, 4mm, -2.5mm)"),
        (
            "MORE",
            r#"let key = move(box(3.8mm, 2.8mm, 3mm), hx - 1.9mm, 4.1mm, -2.4mm);
    let under = move(m, hx, 5.5mm, -2.4mm);
    glue(provide(track.key, Seat { d: 1mm }, under), provide(key.track, Seat { d: 1mm }, under));"#,
        ),
    ]);
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(order.order, [0, 2, 1, 3]);
    assert_eq!(benches(&order), [[1, 3]]);
    assert_eq!(threaded(&order), [(1, 0.0)]);
    let line = "Thread `track` and `key` as one unit over `carriage` as its track (`carriage` \
         travels along its path from s = 18mm to s = 30mm), the start of its path (s = 0mm) first, \
         until `carriage` is at its seat at s = 20.85mm.";
    assert!(text.contains(line), "{text}");
}

#[test]
fn a_blocked_unit_never_proves_that_there_is_no_order() {
    // Value: protects=every part of a unit is swept past the standing ones, and nothing in its way
    // is a proof that it cannot be mounted: a plate that meets a low arch could go on behind it,
    // one that meets a bump be held higher on the way (each machine mounts with it drawn there),
    // and a carriage walled in by its own track set down in a loading pocket between the walls;
    // fails_when=only the carriage's own body is swept (the plate passes through the arch), or a
    // collision reads as "no order" (E0737) for a machine that can be mounted; why_new=as a
    // carriage's load; seam=none; no_claim=finding those ways
    // (A low arch over the mouth, an open stretch, then the roof.)
    let arch = [
        ("ROOF", ", move(box(30mm, 36mm, 3mm), 26mm, -18mm, 19.5mm), move(box(4mm, 36mm, 8.6mm), 1mm, -18mm, 11.2mm)"),
        ("LONG", "60mm"),
        ("RANGE", "15mm, 35mm"),
        ("STATION", "9"),
    ];
    // (A bump on the wall under a tongue of the plate.)
    let over = roof(", move(box(3mm, 1.6mm, 3mm), 6mm, -14.1mm, 7.5mm)");
    let bump = [
        ("ROOF", over.as_str()),
        ("PIN", "move(box(2mm, 2mm, 8mm), 5mm, -9mm, 2.2mm), move(box(4mm, 3mm, 1mm), 0mm, -13.7mm, 10mm)"),
    ];
    for (set, mounts) in [(&arch[..], ("STATION", "5")), (&bump, ("LIFT", "1mm"))] {
        let (order, _) = mounted(&[set, &BOLTED].concat());
        assert!(order.is_indeterminate(), "{order:#?}");
        for why in [
            "the carriage #1 (with #2 on it)'s run out along its path at s = 0.0000mm runs into part #0 (`track` and `plate` collide",
            "be held elsewhere on the way or be mounted at another step is not searched",
        ] {
            assert!(order.detail.contains(why), "{}", order.detail);
        }
        let (order, _) = mounted(&[&[mounts], set].concat());
        assert!(order.is_ordered(), "{order:#?}");
    }
    // A wall across the mouth too, that the carriage itself runs into, and a pocket in the floor
    // it could be let down in.
    let walls = "move(box(4mm, 28.4mm, 20mm), l - 3mm, -14.2mm, -0.2mm), move(box(4mm, 28.4mm, 20mm), 0mm, -14.2mm, -0.2mm)";
    let (order, _) = mounted(&[
        ("END", walls),
        ("FLOOR", ", move(box(8mm, 5mm, 14mm), 26mm, -2.5mm, -6.3mm)"),
    ]);
    let why = "the carriage #1 has no way out along its path: its guide itself closes both ends; whether \
               it goes in anywhere between (a loading pocket, an open top) is not searched";
    assert!(
        order.is_indeterminate() && order.detail.contains(why),
        "{order:#?}"
    );
}

#[test]
fn a_separate_part_in_a_carriages_way_never_proves_that_there_is_no_order() {
    // Value: protects=a carriage that only a part of its own keeps in, one that could be mounted
    // after the threading, is not called impossible to mount: an end stop under an arm of the
    // carriage (set once the carriage has run past it), a base with a wall at each end of the track
    // (the track set down on it with the carriage in); fails_when=a collision with any part
    // that is fixed to the track reads as "no order" (E0737); why_new=every wall of the tests was
    // the track's own; seam=none; no_claim=finding those orders
    let stopped = |station: &str| {
        plateless(&[
            ("STATION", station),
            ("BLOCK", ", move(box(11mm, 4mm, 1.5mm), -19.5mm, -8mm, 7.5mm)"),
            ("FLOOR", ", move(box(2.4mm, 4.4mm, 3mm), 1.8mm, 4.3mm, -2.2mm)"),
            (
                "MORE",
                r#"let stop = fuse(move(box(2mm, 20mm, 7mm), 2mm, -10mm, 0mm), move(box(2mm, 4mm, 2.3mm), 2mm, 4.5mm, -2mm));
    let foot = move(m, 3mm, -4mm, 0mm);
    glue(provide(track.stop, Seat { d: 1mm }, foot), provide(stop.foot, Seat { d: 1mm }, foot));"#,
            ),
            ("ORDER", "track, carriage, stop"),
        ])
        .0
    };
    let order = stopped("8");
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(order.order, [0, 1, 2]);
    let (walled, _) = plateless(&[
        ("END", "move(box(4mm, 4mm, 4mm), 10mm, -18mm, -8mm)"),
        (
            "MORE",
            r#"let end = move(box(2mm, 30mm, 24mm), -3mm, -15mm, -14mm);
    let base = fuse(move(box(l + 6mm, 30mm, 5mm), -3mm, -15mm, -14mm), end, move(end, l + 4mm, 0mm, 0mm));
    let foot = move(m, 10mm, 0mm, -8mm);
    glue(provide(base.track, Seat { d: 1mm }, foot), provide(track.foot, Seat { d: 1mm }, foot));"#,
        ),
        ("ORDER", "base, track, carriage"),
    ]);
    for (order, hit) in [
        (stopped("6"), "`carriage` and `stop` collide"),
        (walled, "`base` and `carriage` collide"),
    ] {
        assert!(order.is_indeterminate(), "{order:#?}");
        assert!(
            order.detail.contains(hit) && order.detail.contains("mounted at another step"),
            "{}",
            order.detail
        );
    }
}

/// A rib over the way in, from `z` up, that meets the plate (or what is on it) alone.
fn rib(z: &str) -> String {
    format!(", move(box(3mm, 3mm, 8mm), 6mm, -9.5mm, {z})")
}

#[test]
fn what_is_fixed_to_a_carriage_is_in_the_way_though_it_is_never_mounted() {
    // Value: protects=environment geometry (a bought servo, `reference(…)` or an import) that is
    // fixed to a carriage is swept on its way in with the bolts that hold it, whichever of the two
    // goes over the other, and one that does not pass is named; what only lies on it is no obstacle;
    // fails_when=it is left out with the rest of the environment, or where the carriage is
    // the side that stands (the ground, a track laid on a base): the machine reads ORDERED although
    // the servo cannot pass, or it is taken for a proof that nothing can be done; why_new=every
    // environment part of the threading tests was joined to nothing; seam=none; no_claim=how it gets
    // on the carriage
    // (Drawn 1 mm under the track: a sliding contact all along the run takes long to certify.)
    const BASE: &str = "let base = move(box(80mm, 60mm, 4mm), -10mm, -30mm, -13mm);
    let on = move(m, 30mm, 10mm, -9mm);
    rest(provide(base.t, Seat { d: 1mm }, on), provide(track.b, Seat { d: 1mm }, on));";
    // (A bushing on a rod of the track goes where the carriage does.)
    const ROD: &str = "let rod = move(rotate(m, 0, 1, 0, 90deg), hx, -10mm, 11mm);
    slide(provide(track.rod, Seat { d: 1mm }, rod), provide(plate.bore, Seat { d: 1.2mm }, rod), -5mm, 5mm);";
    // The plate a reference on a bare carriage, under a rib that meets it, or its bolt's head; the
    // track over the carriage.
    const HEAD: &str = "ISO 4762 M3x6";
    for (z, hit, more, order, swept) in [
        ("11.5mm", "plate", "", "track, carriage, plate", (0, 2)),
        ("11.5mm", "plate", ROD, "track, carriage, plate", (0, 2)),
        ("11.5mm", "plate", "", "carriage, track, plate", (2, 2)),
        ("14mm", HEAD, BASE, "base, track, carriage, plate", (1, 3)),
    ] {
        let rib = rib(z);
        let set = [
            ("ROOF", rib.as_str()),
            ("LOOKS", "reference"),
            ("MORE", more),
            ("ORDER", order),
            BOLTED[0],
            BOLTED[1],
        ];
        let (order, _) = mounted(&set);
        assert!(order.is_indeterminate(), "{order:#?}");
        let (into, env) = swept;
        for why in [
            format!("runs into part #{into} (`track` and `{hit}` collide"),
            format!("part #{env} is environment geometry, never mounted"),
        ] {
            assert!(order.detail.contains(&why), "{}", order.detail);
        }
    }
    // Lying on the carriage it is put on once the machine stands.
    let (order, text) = mounted(&[
        ("ROOF", &rib("11.5mm")),
        ("LOOKS", "reference"),
        ("FASTEN", "rest"),
    ]);
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(threaded(&order), [(1, 0.0)]);
    assert!(!text.contains("plate"), "{text}");
    // Low enough, it goes along, and the step says so.
    let (order, text) = mounted(&[("ROOF", &rib("12.5mm")), ("LOOKS", "reference")]);
    assert!(order.is_ordered(), "{order:#?}");
    let line =
        "and along the path to its seat at s = 20.85mm. The way in was checked with `plate` in \
         place: put it there first (whether it goes in afterwards is not checked).";
    assert!(text.contains(line), "{text}");
}

#[test]
fn what_is_fixed_to_the_track_is_in_the_way_though_it_is_never_mounted() {
    // Value: protects=a bought arch on the track is in the way of a loaded carriage that is run under
    // it: one too low for the plate is named, one that lets it pass changes nothing but that the
    // instructions say it was there; fails_when=what is rigidly fixed to the side that stands is left
    // out with the field (ORDERED through the arch, #67); why_new=the bought parts above hang on the carriage; seam=none
    let arched = |z: &str| {
        let more = format!(
            r#"let arch = reference(move(box(3mm, 3mm, 8mm), 6mm, -9.5mm, {z}));
    let hung = move(m, 7mm, -8mm, {z});
    glue(provide(track.arch, Seat {{ d: 1mm }}, hung), provide(arch.track, Seat {{ d: 1mm }}, hung));"#
        );
        mounted(&[
            ("ROOF", &roof("")),
            ("MORE", &more),
            ("ORDER", "track, carriage, plate, arch"),
        ])
    };
    let (order, _) = arched("11.5mm");
    assert!(
        order.is_indeterminate()
            && order.detail.contains("`plate` and `arch` collide")
            && order.detail.contains("part #3 is environment geometry"),
        "{order:#?}"
    );
    let (order, text) = arched("12.5mm");
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(threaded(&order), [(1, 0.0)]);
    let said = "1. Place `track` (the base). Every way in was checked with `arch` in place: put it there first";
    assert!(text.starts_with(said), "{text}");
}

#[test]
fn a_bought_part_of_a_unit_goes_along() {
    // Value: protects=environment geometry on a unit is swept with it, and ties what is fastened to it
    // to the unit; fails_when=a servo passes through an arch over the mouth, the horn glued to it is
    // left behind, goes on through the servo, or no step says that it is glued to it; why_new=as
    // a bare carriage's; seam=none
    let servo = |arch: &str, body: &str| {
        let arch = roof(&format!(", move(box(6mm, 10mm, 7.4mm), 4mm, {arch})"));
        plateless(&[
            ("ROOF", &arch),
            (
                "HOLES",
                ", move(box(2.4mm, 2.4mm, 9mm), -1.2mm, 1.8mm, 4mm)",
            ),
            (
                "MORE",
                r#"let bore = move(box(2.4mm, 2.4mm, 9mm), hx - 1.2mm, 1.8mm, 4mm);
    let servo = reference(cut(BODY, bore));
    let foot = move(m, hx + 2mm, 5mm, 10mm);
    attach(provide(carriage.servo, Seat { d: 1mm }, foot), provide(servo.foot, Seat { d: 1mm }, foot));
    let horn = fuse(move(box(2mm, 2mm, 8mm), hx - 1mm, 2mm, 4.2mm), move(box(4mm, 1mm, 0.3mm), hx - 2mm, 2.5mm, 12mm));
    let on = move(m, hx, 3mm, 12mm);
    glue(provide(servo.horn, Seat { d: 1mm }, on), provide(horn.foot, Seat { d: 1mm }, on));"#,
            ),
            ("BODY", body),
            ("ORDER", "track, carriage, servo, horn"),
        ])
    };
    let block = "move(box(6mm, 6mm, 2mm), hx - 3mm, 0mm, 10mm)";
    // (Beside the horn, which it does not meet.)
    let (order, _) = servo("4.5mm, 11.5mm", block);
    assert!(
        order.is_indeterminate()
            && order.detail.contains("`track` and `servo` collide")
            && order.detail.contains("part #2 is environment geometry"),
        "{order:#?}"
    );
    // The servo reaches over the horn, which cannot go on once it is there.
    let over = "fuse(move(box(6mm, 6mm, 2mm), hx - 3mm, 0mm, 10mm), move(box(6mm, 1mm, 1.1mm), hx - 3mm, 5mm, 12mm), move(box(6mm, 6mm, 0.6mm), hx - 3mm, 0mm, 12.5mm))";
    let (order, _) = servo("-1mm, 13.5mm", over);
    assert!(
        order.is_indeterminate() && order.detail.contains("#3 could not be shown to go onto it"),
        "{order:#?}"
    );
    let (order, text) = servo("-1mm, 12.4mm", block);
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(benches(&order), [[1, 3]]);
    assert!(
        text.contains(
            "start with `carriage`. The way in was checked with `servo` in place: put it there first"
        ) && text.contains("Bond `horn` to `servo` with adhesive, moving down")
            && text.contains("Allow the group's adhesive joints to cure. Thread `carriage` and `horn` as one unit onto its guide")
            && !text.contains("nothing fastens"),
        "{text}"
    );
}

#[test]
fn a_bought_part_goes_onto_the_unit_with_what_it_hangs_on() {
    // Value: protects=a part that goes onto a unit on the bench takes the bought part on it along;
    // fails_when=only the part itself is swept, and a tag that reaches under the block goes through
    // it; or the steps say to put the tag on the block, before the plate it hangs on is there;
    // why_new=the servo above hangs on the block, which stays; seam=none; no_claim=a way round
    // a corner (undecided)
    let tagged = |foot: &str| {
        let more = format!(
            r#"let tag = reference(fuse(move(box(4mm, 1.2mm, 11.7mm), hx - 2mm, -13.6mm, 0.3mm),
        move(box(4mm, 2.6mm, 1mm), hx - 2mm, -13.6mm, 11mm){foot}));
    let hang = move(m, hx, -11mm, 11.5mm);
    attach(provide(plate.tag, Seat {{ d: 1mm }}, hang), provide(tag.plate, Seat {{ d: 1mm }}, hang));"#
        );
        mounted(&[
            ("ROOF", &roof("")),
            ("MORE", &more),
            ("ORDER", "track, carriage, plate, tag"),
        ])
    };
    let (order, text) = tagged("");
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(benches(&order), [[1, 2]]);
    let line = "start with `carriage`. The way in was checked with `tag` (on `plate`) in place";
    assert!(text.contains(line), "{text}");
    let (order, _) = tagged(", move(box(4mm, 3.6mm, 0.5mm), hx - 2mm, -13.6mm, 0.3mm)");
    assert!(
        order.is_indeterminate() && order.detail.contains("#2 could not be shown to go onto it"),
        "{order:#?}"
    );
}

#[test]
fn what_fastens_a_bought_part_is_in_the_way_on_the_bench() {
    // Value: protects=the nut of a bought lamp is on the unit with it: a plate whose cap would have to
    // pass it does not go on, nor one that carries lamp and nut past a lip of the block;
    // fails_when=only the lamp's own body is there, and a unit that cannot be put together is ordered;
    // why_new=the servo and the tag above are fastened by nothing that takes room; seam=none
    const PANEL: (&str, &str) = (
        "fn main() {",
        "struct Panel { d: Length, t: Length }\nfn main() {",
    );
    let half = ", move(box(l - 20mm, 14mm, 3mm), 15mm, -18mm, 19.5mm)";
    let lamp = |on: &str, body: &str, at: &str, fixed: &str| {
        format!(
            "let lamp = reference(fuse({body}));
    let at = {at};
    let nut = cut(extrude(regular_profile(6, 8mm), 2mm, z), move(cylinder(5mm, 4mm, z), 0mm, 0mm, -1mm));
    {fixed}(provide({on}.lamp, Panel {{ d: 5mm, t: 2mm }}, at), provide(lamp.flange, Panel {{ d: 5mm, t: 2mm }}, at){});",
            if fixed == "panel_mount" { ", nut" } else { "" }
        )
    };
    // On the block, under the plate's cap.
    let under = |fixed: &str| {
        let body = "move(cylinder(5.8mm, 1.5mm, z), hx, 3.5mm, 12.5mm), move(cylinder(4.8mm, 5mm, z), hx, 3.5mm, 13.5mm)";
        let at = "move(rotate(m, 1, 0, 0, 180deg), hx, 3.5mm, 14mm)";
        mounted(&[
            PANEL,
            ("ROOF", half),
            ("BLOCK", ", move(box(6mm, 8.2mm, 2mm), -3mm, 0mm, 14mm), move(box(6mm, 1mm, 7mm), -3mm, 8mm, 9mm)"),
            ("HOLES", ", move(cylinder(5mm, 9mm, z), 0mm, 3.5mm, 11mm)"),
            ("PIN", "move(box(2mm, 2mm, 8mm), 5mm, -9mm, 2.2mm), move(box(2.5mm, 2.5mm, 9mm), 3mm, -7mm, 10mm), \
                cut(move(box(11.6mm, 15.5mm, 5mm), -5.8mm, -5mm, 14.3mm), fuse(move(box(6.4mm, 9.4mm, 2.5mm), -3.2mm, -0.2mm, 14mm), \
                move(box(9.8mm, 10.7mm, 2.8mm), -4.9mm, -1.5mm, 15.8mm)))"),
            ("MORE", &lamp("carriage", body, at, fixed)),
            ("ORDER", "track, carriage, plate, lamp"),
        ])
        .0
    };
    // On the plate, under two lips of the block.
    let over = |fixed: &str| {
        let body = "move(cylinder(5.8mm, 1.5mm, z), hx, 3.5mm, 16mm), move(cylinder(4.8mm, 5mm, z), hx, 3.5mm, 11.5mm)";
        mounted(&[
            PANEL,
            ("ROOF", half),
            ("BLOCK", ", move(box(1mm, 9mm, 6.5mm), -5.9mm, 0mm, 9mm), move(box(1mm, 9mm, 6.5mm), 4.9mm, 0mm, 9mm), \
                move(box(2.5mm, 9mm, 1mm), -5.9mm, 0mm, 14.5mm), move(box(2.5mm, 9mm, 1mm), 3.4mm, 0mm, 14.5mm)"),
            ("PIN", "move(box(2mm, 2mm, 8mm), 5mm, -9mm, 2.2mm), move(box(4mm, 2mm, 6mm), -3mm, -7mm, 10mm), \
                cut(move(box(6mm, 14mm, 2mm), -3mm, -7mm, 14mm), move(cylinder(5mm, 9mm, z), 0mm, 3.5mm, 11mm))"),
            ("MORE", &lamp("plate", body, "move(m, hx, 3.5mm, 16mm)", fixed)),
            ("ORDER", "track, carriage, plate, lamp"),
        ])
        .0
    };
    for (nut, none) in [
        (under("panel_mount"), under("glue")),
        (over("panel_mount"), over("glue")),
    ] {
        assert!(
            nut.is_indeterminate() && nut.detail.contains("#2 could not be shown to go onto it"),
            "{nut:#?}"
        );
        assert!(none.is_ordered(), "{none:#?}");
        assert_eq!(benches(&none), [[1, 2]]);
    }
}

#[test]
fn a_bought_part_on_a_track_of_the_unit_is_in_the_way_on_the_bench() {
    // Value: protects=a second carriage goes onto the track of a unit past the bought arch that is on
    // it; fails_when=the arch is nowhere once the unit is put together: a carriage too tall for it
    // is threaded through it; why_new=a bought part was in the way on a carriage alone; seam=none
    let arched = |tall: &str| {
        let more = format!(
            r#"let key = move(box(3.8mm, 2.8mm, 3mm), hx - 1.9mm, 4.1mm, -2.4mm);
    let under = move(m, hx, 5.5mm, -2.4mm);
    glue(provide(track.key, Seat {{ d: 1mm }}, under), provide(key.track, Seat {{ d: 1mm }}, under));
    let two = move(fuse(move(box(6mm, 21mm, {tall}), -3mm, -12mm, 1mm), move(box(6mm, 4mm, 4mm), -3mm, -2mm, -6mm), move(box(6mm, 2.4mm, 5.5mm), -3mm, -1.2mm, -4mm)), hx + 26mm, 0mm, 0mm);
    rail_along(track, provide(two.rail, Seat {{ d: 4mm }}, on_path(m, path, hx + 26mm)), path, 44mm, 49mm);
    let arch = reference(fuse(move(box(3mm, 35.8mm, 3mm), 2mm, -17.9mm, 20mm), move(box(3mm, 20mm, 9mm), 2mm, -10mm, 12.8mm)));
    let foot = move(m, 3.5mm, 16mm, 20mm);
    glue(provide(track.arch, Seat {{ d: 1mm }}, foot), provide(arch.foot, Seat {{ d: 1mm }}, foot));"#
        );
        mounted(&[
            ("LONG", "60mm"),
            ("RANGE", "19mm, 30mm"),
            ("FLOOR", ", move(box(4mm, 3mm, 3mm), hx - 2mm, 4mm, -2.5mm)"),
            ("PIN", "move(box(1mm, 1mm, 1mm), 0mm, -11mm, 10.5mm)"),
            ("MORE", &more),
            ("ORDER", "carriage, track, plate, two, arch, key"),
        ])
    };
    let (order, text) = arched("11mm");
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(benches(&order), [[1, 3, 5]]);
    assert!(
        text.contains("The way in was checked with `arch` in place"),
        "{text}"
    );
    let (order, _) = arched("14mm");
    assert!(order.is_indeterminate(), "{order:#?}");
}

#[test]
fn a_bought_part_that_rides_on_the_unit_is_in_the_way_on_the_bench() {
    // Value: protects=a bought slider on a guide of the block is there when the plate goes on, as the
    // steps say; fails_when=only what is fixed to the unit counts: the plate goes down through the
    // slider's head, and a unit that no order builds is ordered; why_new=every bought part above is
    // fastened; seam=none
    let slider = |head: &str| {
        let more = format!(
            r#"let rp = point_path([(hx - 8mm, 5mm, 10mm), (hx, 5mm, 10mm), (hx + 8mm, 5mm, 10mm)], (0, 0, 1));
    let slider = reference(fuse(move(box(4mm, 3.4mm, 1.4mm), hx - 2mm, 3.8mm, 5.3mm), move(box(4mm, 1.2mm, 8mm), hx - 2mm, 4.9mm, 6mm), move(box(4mm, {head}), hx - 2mm, 6.1mm - {}, 13mm)));
    rail_along(carriage, provide(slider.rail, Seat {{ d: 2mm }}, on_path(m, rp, 8mm)), rp, 6mm, 10mm);"#,
            head.split(',').next().unwrap_or_default()
        );
        mounted(&[
            ("ROOF", &roof("")),
            ("HOLES", ", move(box(40mm, 1.8mm, 6mm), -20mm, 4.6mm, 6.5mm), move(box(40mm, 4mm, 2mm), -20mm, 3.5mm, 5mm)"),
            ("PIN", "move(box(2mm, 2mm, 8mm), 5mm, -9mm, 2.2mm), move(box(12mm, 9mm, 2mm), -6mm, -6mm, 10.5mm)"),
            ("MORE", &more),
            ("ORDER", "track, carriage, plate, slider"),
        ])
        .0
    };
    // (Its head over the plate, and beside it.)
    let over = slider("9mm, 2mm");
    assert!(
        over.is_indeterminate() && over.detail.contains("#2 could not be shown to go onto it"),
        "{over:#?}"
    );
    let beside = slider("2.5mm, 2mm");
    assert!(beside.is_ordered(), "{beside:#?}");
    assert_eq!(benches(&beside), [[1, 2]]);
}

#[test]
fn the_bolts_of_a_unit_and_of_what_stands_are_in_the_way() {
    // Value: protects=the bolts that hold a unit together go in with it, and those between two
    // standing parts stand in its way; fails_when=the hardware is left out of the sweep: the
    // bolt's head goes through a rib over the track, or the carriage through a bolt in the floor,
    // and the machine reads ORDERED; or a head is looked for on the highest point of what it
    // clamps, beside its place (in the roof, or over the rib it cannot pass); why_new=no threading
    // ever met a bolt; seam=none; no_claim=the bolts beside a straight withdrawal
    let rib = |from: &str, to: &str| {
        roof(&format!(
            ", move(box(3mm, 1mm, {to} - {from}), 6mm, -8.5mm, {from})"
        ))
    };
    let over = |z: &str| mounted(&[("ROOF", &rib(z, "20mm")), BOLTED[0], BOLTED[1]]);
    let (order, text) = over("15.6mm");
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(benches(&order), [[1, 2]]);
    let bolted = "3. Place `plate` on `carriage`, moving down (−Z).
4. Put in 1 x ISO 4762 M3x6 and tighten: it holds `plate` to `carriage`";
    assert!(text.contains(bolted), "{text}");
    let (order, _) = over("14mm");
    assert!(
        order.is_indeterminate() && order.detail.contains("`track` and `ISO 4762 M3x6` collide"),
        "{order:#?}"
    );
    // A wall on the plate beside the head, up to z = 18: the head stands no higher for it.
    let walled = |rib: &str| {
        let pin = "move(box(2mm, 2mm, 8mm), 5mm, -9mm, 2.2mm), move(box(2mm, 1mm, 6mm), -4mm, -11mm, 12mm)";
        mounted(&[("ROOF", rib), ("PIN", pin), BOLTED[0], BOLTED[1]])
    };
    let (order, _) = walled(&rib("15.6mm", "20mm"));
    assert!(order.is_ordered(), "{order:#?}");
    let (order, _) = walled(&rib("13mm", "14.5mm"));
    assert!(
        order.is_indeterminate() && order.detail.contains("`track` and `ISO 4762 M3x6` collide"),
        "{order:#?}"
    );
    // A strap whose head lies in a counterbore under the carriage, its lug beside the block.
    let (order, _) = mounted(&[
        (
            "FLOOR",
            ", move(box(18.4mm, 9.6mm, 7mm), hx - 20.2mm, 3.8mm, -6.2mm), move(cylinder(2.5mm, 12mm, z), hx - 15mm, 7mm, -16mm)",
        ),
        (
            "MORE",
            r#"let strap = cut(fuse(move(box(18mm, 9mm, 6mm), hx - 20mm, 4mm, -6.2mm), move(box(18mm, 3mm, 8mm), hx - 20mm, 10mm, -0.2mm)),
                    fuse(move(cylinder(3.4mm, 12mm, z), hx - 15mm, 7mm, -9mm), move(cylinder(6mm, 6mm, z), hx - 15mm, 7mm, -4.2mm)));
    let shank = move(cylinder(3mm, 1mm, z), hx - 15mm, 7mm, -6.2mm);
    bolt(provide(track.strap, Seat { d: 3mm }, shank), provide(strap.track, Seat { d: 3mm }, shank), cap_screw(M3, 6));"#,
        ),
        ("ORDER", "track, carriage, plate, strap"),
    ]);
    assert!(order.is_ordered(), "{order:#?}");
    // A bare carriage, and a strap in the floor half under its block, bolted down in its way: the
    // bolt goes in once the carriage is past it.
    let strapped = |tongue: &str| {
        mounted(&[
            ("BLOCK", tongue),
            (
                "FLOOR",
                ", move(box(18.4mm, 6.4mm, 3mm), hx - 20.2mm, 3.8mm, -2.2mm), move(cylinder(3.4mm, 12mm, z), hx - 15mm, 7mm, -9mm)",
            ),
            (
                "MORE",
                r#"let strap = cut(move(box(18mm, 6mm, 2mm), hx - 20mm, 4mm, -2.2mm), move(cylinder(3.4mm, 12mm, z), hx - 15mm, 7mm, -9mm));
    let shank = move(cylinder(3mm, 1mm, z), hx - 15mm, 7mm, -2.2mm);
    bolt(provide(track.strap, Seat { d: 3mm }, shank), provide(strap.track, Seat { d: 3mm }, shank), cap_screw(M3, 6));"#,
            ),
            ("ORDER", "track, carriage, plate, strap"),
        ])
    };
    let (order, text) = strapped("");
    assert!(order.is_ordered(), "{order:#?}");
    let past = order.order.iter().position(|&m| m == 1).expect("in it");
    assert!(order.hardware[0].after > past, "{order:#?}");
    let held = "3. Thread `carriage`";
    assert!(
        text.contains(held) && text.contains("4. Put in 1 x ISO 4762 M3x6"),
        "{text}"
    );
    // With a tongue of the block over it then, it has to be in before.
    let (order, _) = strapped(", move(box(9mm, 6mm, 3mm), -18mm, 4mm, 6mm)");
    assert!(
        order.is_indeterminate()
            && order
                .detail
                .contains("`carriage` and `ISO 4762 M3x6` collide"),
        "{order:#?}"
    );
}

#[test]
fn a_unit_goes_together_on_the_bench_or_is_undecided() {
    // Value: protects=a unit is only threaded where its parts were shown to go together with
    // nothing else there: a second carriage onto its own track on the first one along its path;
    // a plate whose pin has a head in the block never goes on, and that is said; fails_when=the
    // bench is assumed, a carriage of the unit is left hanging, or the plate's own fault is
    // reported as the way in's; why_new=as a carriage's load; seam=none
    let slot = ", move(sweep(circle_profile(3mm), arc), 0mm - hx, 0mm, 0mm), \
        move(sweep(polygon_profile([(-0.9mm, 0mm), (0.9mm, 0mm), (0.9mm, 5mm), (-0.9mm, 5mm)]), arc), 0mm - hx, 0mm, 0mm)";
    // (From the block's left face round to its middle.)
    let rider = r#"let button = fuse(move(cylinder(2.6mm, 2mm, z), 0mm, 0mm, -1mm), move(box(1.2mm, 4.5mm, 2mm), -0.6mm, 0mm, -1mm), move(box(3mm, 2mm, 3mm), -1.5mm, 3.3mm, -1.5mm));
    let rider = on_path(button, arc, 6mm);
    rail_along(carriage, provide(rider.rail, Seat { d: 2mm }, on_path(m, arc, 6mm)), arc, 4mm, 8mm);"#;
    let src = machine(&[
        ("ROOF", &roof("")),
        ("HOLES", slot),
        ("MORE", rider),
        ("ORDER", "track, carriage, plate, rider"),
    ])
    .replace(
        "    let z = datum_z();",
        "    let z = datum_z();\n    let arc = segment_path((hx - 4mm, 9mm, 7mm), -90deg, [path_turn(14mm, -45deg)]);",
    );
    let (order, text) = mounted_by(&src, OrderSearch::Pruned);
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(benches(&order), [[1, 3, 2]]);
    assert_eq!(threaded(&order), [(1, 0.0), (3, 0.0)]);
    for want in [
        "3. Thread `rider` onto its guide on `carriage` (it travels along its path from s = 4mm to \
         s = 8mm), in at the start of its path (s = 0mm)",
        "5. Allow the group's adhesive joints to cure. Thread `carriage`, `rider` and `plate` as \
         one unit onto its guide on `track`",
        "Keep `rider` in place on the way: nothing fastens it to the others.",
    ] {
        assert!(text.contains(want), "no {want:?} in\n{text}");
    }
    let head = "fuse(move(box(2mm, 2mm, 8mm), 5mm, -9mm, 2.2mm), move(cylinder(3mm, 1mm, z), 6mm, -8mm, 2.2mm))";
    let (order, _) = mounted(&[
        ("ROOF", &roof("")),
        ("HOLES", ", move(cylinder(3.6mm, 2mm, z), 6mm, -8mm, 1.8mm)"),
        ("PIN", head),
        BOLTED[0],
        BOLTED[1],
    ]);
    assert!(order.is_indeterminate(), "{order:#?}");
    let why = "the carriage #1 (with #2 on it) comes out along its path at s = 0.0000mm, but #2 \
               could not be shown to go onto it on the bench";
    assert!(order.detail.contains(why), "{}", order.detail);
}

#[test]
fn a_unit_of_a_bench_way_that_only_seems_clear_is_undecided() {
    // Value: protects=a part of a unit is shown to go on continuously, on both legs of its way: a
    // thin key sealed in a housing whose walls lie between two samples; fails_when=the samples
    // alone decide: a unit that cannot be put together is ordered; why_new=as a carriage's load;
    // seam=none
    // (The channel keeps the key in the machine, whatever its samples say. Glued in, it would be
    // searched for a way with turns as well, which takes long.)
    let sealed = |inside: &str| {
        plateless(&[
            ("ROOF", &roof("")),
            ("HOLES", ", move(box(3.2mm, 0.6mm, 4mm), -1.6mm, 3.2mm, 6.9mm)"),
            (
                "BLOCK",
                &format!(", cut(move(box(5.6mm, 5.2mm, 9mm), -2.8mm, 0.9mm, 9.5mm), move(box(3.6mm, 4.6mm, 9mm), -1.8mm, 1.2mm, {inside}))"),
            ),
            (
                "MORE",
                r#"let key = move(box(3mm, 0.4mm, 4mm), hx - 1.5mm, 3.3mm, 7mm);
    let foot = move(m, hx, 3.5mm, 7mm);
    panel_mount(provide(carriage.key, Seat { d: 1mm }, foot), provide(key.foot, Seat { d: 1mm }, foot));"#,
            ),
            ("ORDER", "track, carriage, key"),
        ])
        .0
    };
    let order = sealed("9mm");
    let why = "#2 could not be shown to go onto it on the bench";
    assert!(
        order.is_indeterminate() && order.detail.contains(why),
        "{order:#?}"
    );
    assert!(sealed("10.5mm").is_ordered());
}

#[test]
fn a_part_of_a_unit_goes_onto_the_one_that_holds_it() {
    // Value: protects=the bench steps of a unit read as they are done: the plate, then what is
    // glued on top of it, although the plate could be pulled out from under that first;
    // fails_when=the parts are taken off in their written order: "Pre-assemble `carriage`, `lid`,
    // `plate`", the lid on nothing; why_new=as a carriage's load; seam=none
    // (Two cheeks on the block keep them in under the roof.)
    let (order, _) = mounted(&[
        ("ROOF", &roof("")),
        ("BLOCK", ", move(box(1mm, 21mm, 8mm), -5.5mm, -12mm, 9.5mm), move(box(1mm, 21mm, 8mm), 8.5mm, -12mm, 9.5mm)"),
        ("PIN", "move(box(1mm, 1mm, 1mm), 0mm, -11mm, 10.5mm)"),
        (
            "MORE",
            r#"let lid = move(box(12mm, 6mm, 1mm), hx - 4mm, -11mm, 12mm);
    let on = move(m, hx, -8mm, 12mm);
    glue(provide(plate.lid, Seat { d: 1mm }, on), provide(lid.foot, Seat { d: 1mm }, on));"#,
        ),
        ("ORDER", "track, carriage, plate, lid"),
    ]);
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(benches(&order), [[1, 2, 3]]);
}

#[test]
fn a_printed_screw_of_a_unit_goes_in_on_the_bench() {
    // Value: protects=a unit held together by a printed screw is threaded in as one: on the bench
    // the engaged thread is no obstacle; fails_when=the screw is swept against the whole hole part
    // and the unit undecided; why_new=every fastener of the units was a bolt; seam=none
    let src = machine(&[
        ("ROOF", &roof("")),
        ("HOLES", ", hole"),
        (
            "MORE",
            r#"let screwed = fuse(move(cylinder(9mm, 3mm, z), 0mm, 0mm, -3mm), thread);
    screw(hole, thread);"#,
        ),
        ("ORDER", "track, carriage, plate, screwed"),
    ])
    .replace(
        "    let holes = ",
        "    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 7mm), 1, 0, 0, 180deg), -4mm, 3mm, 10mm);
    let thread = printed_thread(6mm, 1mm, 5mm);
    let holes = ",
    );
    let (order, text) = mounted_by(&src, OrderSearch::Pruned);
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(benches(&order), [[1, 3, 2]]);
    assert!(
        text.contains("Screw `screwed` into `carriage` (M6 x 1"),
        "{text}"
    );
}

#[test]
fn a_part_lifted_out_of_the_way_is_not_threaded_where_it_hangs() {
    // Value: protects=a unit is put together where the solved pose has it: with a part of it lifted
    // aside, to let a key out from under it, neither that nor its run is known; fails_when=the
    // run is certified with the plate in the air and the machine reads ORDERED; why_new=every unit
    // stood in its seat; seam=none; no_claim=setting the plate down again first
    let (order, _) = mounted(&[
        ("ROOF", ", move(box(l - 20mm, 36mm, 3mm), 15mm, -18mm, 18.6mm)"),
        ("FLOOR", ", move(box(4.4mm, 3.4mm, 2mm), hx - 2.2mm, 9.8mm, -0.9mm)"),
        ("FASTEN", "rest"),
        (
            "PIN",
            "move(box(2mm, 2mm, 8mm), 5mm, -9mm, 2.2mm), move(box(2mm, 24.5mm, 1mm), 0mm, -11mm, 11mm), move(box(2mm, 4mm, 11.7mm), 0mm, 9.5mm, 0.3mm)",
        ),
        (
            "MORE",
            r#"let key = fuse(move(box(4mm, 3mm, 1mm), hx - 2mm, 10mm, -0.8mm), move(box(1.5mm, 3mm, 3.5mm), hx - 2mm, 10mm, -0.5mm));
    let foot = move(m, hx, 11.5mm, -0.8mm);
    glue(provide(track.key, Seat { d: 1mm }, foot), provide(key.foot, Seat { d: 1mm }, foot));"#,
        ),
        ("ORDER", "track, carriage, plate, key"),
    ]);
    assert!(
        order.is_indeterminate() && order.detail.contains("a part was moved aside"),
        "{order:#?}"
    );
    assert_eq!(order.blocked, [1, 2], "{}", order.detail);
}

#[test]
fn a_carriage_on_a_closed_path_is_undecided() {
    // Value: protects=a carriage whose path has no end is no proof that it cannot be mounted: its
    // ring is closed round it in two halves; fails_when=it reads "no order" (E0737); why_new=no
    // test asked for the order on a closed path; seam=none; no_claim=finding that way
    const RING: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let z = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let path = closed_point_path([(40mm * cos(i * 15deg), 40mm * sin(i * 15deg), 0mm) for i in 0..24], (0, 0, 1));
    let ring = cut(move(cylinder(100mm, 8mm, z), 0mm, 0mm, -8mm), move(cylinder(60mm, 10mm, z), 0mm, 0mm, -9mm));
    let groove = cut(move(cylinder(88mm, 4mm, z), 0mm, 0mm, -6mm), move(cylinder(72mm, 5mm, z), 0mm, 0mm, -6.5mm));
    let neck = cut(move(cylinder(83mm, 6mm, z), 0mm, 0mm, -4mm), move(cylinder(77mm, 7mm, z), 0mm, 0mm, -4.5mm));
    let full = cut(ring, fuse(groove, neck));
    let front = intersect(full, move(box(120mm, 60mm, 20mm), -60mm, 0mm, -10mm));
    let back = intersect(full, move(box(120mm, 60mm, 20mm), -60mm, -60mm, -10mm));
    let home = path_length(path) * 0.25;
    let shoe = fuse(move(box(5mm, 3mm, 3mm), -2.5mm, -5.5mm, -1.5mm), move(box(2mm, 5mm, 3mm), -1mm, -4mm, -1.5mm), move(box(8mm, 4mm, 6mm), -4mm, 1mm, -3mm));
    let carriage = on_path(shoe, path, home);
    rail_along(front, provide(carriage.rail, Seat { d: 4mm }, on_path(m, path, home)), path, 10mm, 240mm);
    let a = move(rotate(m, 1, 0, 0, -90deg), 46mm, 0mm, -4mm);
    glue(provide(front.a, Seat { d: 1mm }, a), provide(back.a, Seat { d: 1mm }, a));
    emit assembly(front, carriage, back);
}
"#;
    let (order, _) = mounted_by(RING, OrderSearch::Pruned);
    let why = "the carriage #1 has no way out along its path: that is closed";
    assert!(
        order.is_indeterminate() && order.detail.contains(why),
        "{order:#?}"
    );
}

#[test]
fn a_carriage_that_also_rests_on_its_track_is_threaded() {
    // Value: protects=a `rest` on the track holds nothing: the sweep alone says whether the
    // carriage comes out past what it slides on; fails_when=it counts as a tie and the machine reads
    // "no order" (E0737), or it excuses a shoulder in the way (ORDERED); why_new=every threaded
    // carriage was joined by `rail_along`s alone; seam=none
    let resting = |more: &str| {
        plateless(&[
            ("ROOF", more),
            ("BLOCK", ", move(box(4mm, 2.5mm, 2mm), -2mm, 8.5mm, 0mm)"),
            (
                "MORE",
                r#"let sole = move(m, hx, 10mm, 0mm);
    rest(provide(track.floor, Seat { d: 1mm }, sole), provide(carriage.sole, Seat { d: 1mm }, sole));"#,
            ),
            ("ORDER", "track, carriage"),
        ])
        .0
    };
    let order = resting("");
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(threaded(&order), [(1, 0.0)]);
    let order = resting(", move(box(2mm, 2mm, 1mm), 3mm, 10mm, -0.2mm)");
    assert!(order.is_indeterminate(), "{order:#?}");
}

#[test]
fn a_unit_held_to_the_track_is_not_threaded_off_it() {
    // Value: protects=a carriage held to the standing track by anything but its rail_along (its
    // plate, glued into a pocket of the wall) is not run along its path, alone or loaded;
    // fails_when=the plate is taken for a part of the unit, or for one that stands, and the
    // glued machine is threaded; why_new=as a carriage's load; seam=none
    let (order, _) = mounted(&[
        ("ROOF", &roof("")),
        (
            "FLOOR",
            ", move(box(4.4mm, 2mm, 2.4mm), hx - 2.2mm, -15mm, 9.8mm)",
        ),
        (
            "PIN",
            "move(box(2mm, 2mm, 8mm), 5mm, -9mm, 2.2mm), move(box(4mm, 4mm, 2mm), -2mm, -14.9mm, 10mm)",
        ),
        BOLTED[0],
        BOLTED[1],
        (
            "MORE",
            "glue(provide(track.tie, Seat { d: 1mm }, move(side, hx, -14.9mm, 11mm)), provide(plate.tie, Seat { d: 1mm }, move(side, hx, -14.9mm, 11mm)));",
        ),
    ]);
    assert!(order.has_no_order(), "{order:#?}");
    // A rod it slides on holds nothing fast: it is not led along its path, which proves nothing.
    let (order, _) = plateless(&[
        (
            "MORE",
            "let rod = move(rotate(m, 0, 1, 0, 90deg), hx, 6mm, 5mm);
    slide(provide(track.rod, Seat { d: 1mm }, rod), provide(carriage.bore, Seat { d: 1.2mm }, rod), -5mm, 5mm);",
        ),
        ("ORDER", "track, carriage"),
    ]);
    let why = "#1 is not run along its path: a slide joins it to #0 as well";
    assert!(
        order.is_indeterminate() && order.detail.contains(why),
        "{order:#?}"
    );
}

#[test]
fn a_part_a_carriage_was_run_out_from_under_is_undecided() {
    // Value: protects=a bare carriage is threaded before a loaded one: a rider it leaves behind in
    // the guide, stuck there on its own, may well go in on the carriage; fails_when=the machine
    // reads "no order" (E0737) although the two go in as one unit; why_new=every second carriage of
    // the tests came out alone; seam=none; no_claim=finding that order
    // (An arc of a channel with a roof, the rider wide over the carriage it slides on.)
    const ARC: &str = r#"
struct Seat { d: Length }
fn at(x: Length, y0: Length, y1: Length) -> Profile { return polygon_profile([(-x, y0), (x, y0), (x, y1), (-x, y1)]); }
fn main() {
    process fdm;
    let m = cylinder(1mm, 1mm, datum_z());
    let path = segment_path((40mm, 0mm, 0mm), 90deg, [path_turn(40mm, 90deg)]);
    let home = 31.4mm;
    let hollow = fuse(sweep(at(10mm, 0mm, 14mm), path), sweep(at(2.25mm, -6.25mm, -1.75mm), path), sweep(at(1.7mm, -4mm, 1mm), path));
    let track = fuse(cut(sweep(at(12mm, -8mm, 17mm), path), hollow), move(box(3mm, 24mm, 25mm), -2.9mm, 28mm, -8mm));
    let block = sub_path(path, home - 9.5mm, home + 9.5mm);
    let key = sub_path(path, home - 3.5mm, home + 3.5mm);
    let slot = fuse(sweep(at(3mm, 2.5mm, 5mm), block), sweep(at(1.5mm, 4mm, 8mm), block));
    let carriage = fuse(cut(sweep(at(9mm, 1mm, 7mm), block), slot), sweep(at(2mm, -6mm, -2mm), key), sweep(at(1.2mm, -4mm, 1.5mm), key));
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, on_path(m, path, home)), path, 25mm, 40mm);
    let foot = sub_path(path, home - 2mm, home + 2mm);
    let rider = fuse(sweep(at(2.7mm, 2.8mm, 4.7mm), foot), sweep(at(1.2mm, 4mm, 7.5mm), foot), sweep(at(9.7mm, 7.3mm, 13mm), sub_path(path, home - 5.5mm, home + 5.5mm)));
    rail_along(carriage, provide(rider.rail, Seat { d: 4mm }, on_path(m, path, home)), block, 8mm, 11mm);
    emit assembly(track, carriage, rider);
}
"#;
    let (order, _) = mounted_by(ARC, OrderSearch::Pruned);
    let why =
        "#2 was held by #1, which was threaded out without it; whether the two go in together, \
               as one unit, is not searched";
    assert!(
        order.is_indeterminate() && order.detail.contains(why),
        "{order:#?}"
    );
}

/// [`MACHINE`] with a rack on its left wall and, for the plate, a pinion on a post of the block that
/// the rack rolls, the roof 3.5 mm over it.
fn with_a_pinion(gear: &str, set: &[(&str, &str)]) -> (InsertionOrder, String) {
    let src = no_plate()
        .replace("    let track = fuse(", "    let rack = rack_along(path, 1.0mm, 20deg, 6.0mm, (11.75mm, 14.0mm), (-1, 0), 2.0mm, l - 2.0mm);\n    let track = fuse(rack, ")
        .replace("BLOCK", "BLOCK, move(cylinder(3mm, 8mm, z), 0mm, 5.25mm, 9.5mm)");
    let pinion = r#"    let gear = move(rotate(spur_gear(1.0mm, 12, 20deg, 4.0mm), 0, 0, 1, 15deg), 0mm, 5.25mm, 12mm);
    let pinion = move(cut(GEAR, move(cylinder(3.6mm, 8mm, z), 0mm, 5.25mm, 11mm)), hx, 0mm, 0mm);
    pivot(provide(carriage.post, Seat { d: 3mm }, move(cylinder(3mm, 5.5mm, z), hx, 5.25mm, 12mm)),
          provide(pinion.bore, Seat { d: 3.6mm }, move(cylinder(3.6mm, 4mm, z), hx, 5.25mm, 12mm)));
    rack_drive(rack, pinion);
"#;
    let src = src
        .replace("    MORE", &format!("{pinion}    MORE"))
        .replace("GEAR", gear);
    let src = filled(
        &src,
        &[set, &[("ORDER", "track, carriage, pinion")]].concat(),
    );
    mounted_by(&src, OrderSearch::Pruned)
}

#[test]
fn a_pinion_of_the_unit_turns_on_the_way_past_the_track_and_the_unit_itself() {
    // Value: protects=the pinion on a loaded carriage is swept as the rack rolls it: past the
    // standing parts, and, further round than the range ever takes it, past its own carriage;
    // fails_when=only the carriage's own body is swept (the pinion passes through a rib, the unit
    // goes in at the wrong end), or the flag on the pinion through the peg on the block, or that
    // reads as a proof (E0737) although the pinion only lies on its post and could be lifted past;
    // why_new=as a carriage's load; seam=none; no_claim=the poses (threading's own tests)
    // Open at both ends, the near one behind a rib that only the pinion's teeth meet.
    let rib = roof(", move(box(3mm, 3mm, 8mm), 2mm, -1.5mm, 12mm)");
    let open = [
        ("LONG", "32mm"),
        ("STATION", "4"),
        ("RANGE", "13mm, 17mm"),
        ("END", "move(box(4mm, 4mm, 4mm), 10mm, -18mm, -8mm)"),
    ];
    let (order, text) = with_a_pinion("gear", &[&[("ROOF", rib.as_str())], &open[..]].concat());
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(benches(&order), [[1, 2]]);
    assert_eq!(threaded(&order), [(1, 32.0)]);
    assert!(
        text.contains("Keep `pinion` in place on the way: nothing fastens it to the others."),
        "{text}"
    );
    // A flag under the teeth meets a peg on the block once the pinion has turned some 160 degrees.
    let flag = "fuse(gear, move(box(2mm, 6mm, 0.6mm), -1mm, 7.65mm, 10.3mm), move(box(2mm, 2.6mm, 2.4mm), -1mm, 7.65mm, 10.3mm))";
    let peg = ", move(cylinder(1mm, 1.4mm, z), 0mm, -2.65mm, 9.4mm)";
    let (order, _) = with_a_pinion(
        flag,
        &[&[("BLOCK", peg), ("ROOF", &roof(""))], &open[..]].concat(),
    );
    assert!(
        order.is_indeterminate() && order.detail.contains("`carriage` and `pinion` collide"),
        "{order:#?}"
    );
}
