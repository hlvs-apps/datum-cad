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

/// A rib over the way in at `x`, from `z` up, that meets the plate (or what is on it) alone.
fn rib(x: &str, z: &str) -> String {
    format!(", move(box(3mm, 3mm, 8mm), {x}, -9.5mm, {z})")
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
    // The plate a reference on a bare carriage, under a rib that meets it, or its bolt's head; the
    // way in walled at the start, too; the track over the carriage.
    for (wall, x, z, hit, more, order, swept) in [
        (
            "l - 3mm",
            "6mm",
            "11.5mm",
            "plate",
            "",
            "track, carriage, plate",
            (0, 2),
        ),
        (
            "0mm",
            "36mm",
            "14mm",
            "ISO 4762 M3x6",
            "",
            "track, carriage, plate",
            (0, 2),
        ),
        (
            "l - 3mm",
            "6mm",
            "11.5mm",
            "plate",
            "",
            "carriage, track, plate",
            (2, 2),
        ),
        (
            "l - 3mm",
            "6mm",
            "14mm",
            "ISO 4762 M3x6",
            BASE,
            "base, track, carriage, plate",
            (1, 3),
        ),
    ] {
        let end = format!("move(box(4mm, 28.4mm, 20mm), {wall}, -14.2mm, -0.2mm)");
        let rib = rib(x, z);
        let set = [
            ("ROOF", rib.as_str()),
            ("END", &end),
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
        ("ROOF", &rib("6mm", "11.5mm")),
        ("LOOKS", "reference"),
        ("FASTEN", "rest"),
    ]);
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(threaded(&order), [(1, 0.0)]);
    assert!(!text.contains("plate"), "{text}");
    // Low enough, it goes along, and the step says so.
    let (order, text) = mounted(&[("ROOF", &rib("6mm", "12.5mm")), ("LOOKS", "reference")]);
    assert!(order.is_ordered(), "{order:#?}");
    let line =
        "and along the path to its seat at s = 20.85mm. The way in was checked with `plate` in \
         place: put it there first (whether it goes in afterwards is not checked).";
    assert!(text.contains(line), "{text}");
}

#[test]
fn what_is_fixed_to_a_carriage_goes_along_its_straight_way_out_too() {
    // Value: protects=a carriage that also holds to its track by something else, so it is never
    // led along its path, but that a straight guide lets out: what is fixed to it is swept that
    // way with its bolts, whichever of the two is drawn off; fails_when=it is left out (the servo
    // passes through the rib), or the machine is undecided although the servo is in nobody's way, or
    // although it is fastened to the track and stands; why_new=as the run's; seam=none
    const GLUE: &str = "let tie = move(m, hx - 8mm, 5mm, 1mm);
    glue(provide(track.tie, Seat { d: 1mm }, tie), provide(carriage.tie, Seat { d: 1mm }, tie));";
    let end = "move(box(4mm, 28.4mm, 20mm), 0mm, -14.2mm, -0.2mm)";
    let straight = |z: &str, more: &str, order: &str| {
        mounted(&[
            ("END", end),
            ("ROOF", &rib("36mm", z)),
            ("LOOKS", "reference"),
            ("ORDER", order),
            ("MORE", &format!("{GLUE}{more}")),
            BOLTED[0],
            BOLTED[1],
        ])
        .0
    };
    let held = r#"
    let up = move(m, hx, -8mm, 12mm);
    attach(provide(track.roof, Seat { d: 1mm }, up), provide(plate.top, Seat { d: 1mm }, up));"#;
    const CARRIAGE: &str = "track, carriage, plate";
    for order in [
        straight("15.5mm", "", CARRIAGE),
        straight("11.5mm", held, CARRIAGE),
    ] {
        assert!(
            order.is_ordered() && order.threadings.is_empty(),
            "{order:#?}"
        );
    }
    // The plate, its bolt's head alone, and with the track drawn off the carriage instead.
    for (z, order) in [
        ("11.5mm", CARRIAGE),
        ("14mm", CARRIAGE),
        ("11.5mm", "carriage, track, plate"),
    ] {
        let order = straight(z, "", order);
        let why = "#1 has a straight way out, but not shown clear with #2 in place (environment \
                   geometry, never mounted";
        assert!(
            order.is_indeterminate() && order.detail.contains(why),
            "{order:#?}"
        );
    }
}

#[test]
fn a_bought_part_of_a_unit_goes_along() {
    // Value: protects=environment geometry on a unit is swept with it, and ties what is fastened to it
    // to the unit; fails_when=a servo passes through an arch over the mouth, the horn glued to it is
    // left behind, or the step says that nothing fastens the horn; why_new=as a bare carriage's;
    // seam=none
    let servo = |arch: &str| {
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
    let servo = reference(cut(move(box(6mm, 6mm, 2mm), hx - 3mm, 0mm, 10mm), bore));
    let foot = move(m, hx + 2mm, 5mm, 10mm);
    attach(provide(carriage.servo, Seat { d: 1mm }, foot), provide(servo.foot, Seat { d: 1mm }, foot));
    let horn = fuse(move(box(2mm, 2mm, 8mm), hx - 1mm, 2mm, 4.2mm), move(box(4mm, 1mm, 0.3mm), hx - 2mm, 2.5mm, 12mm));
    let on = move(m, hx, 3mm, 12mm);
    glue(provide(servo.horn, Seat { d: 1mm }, on), provide(horn.foot, Seat { d: 1mm }, on));"#,
            ),
            ("ORDER", "track, carriage, servo, horn"),
        ])
    };
    // (Beside the horn, which it does not meet.)
    let (order, _) = servo("4.5mm, 11.5mm");
    assert!(
        order.is_indeterminate()
            && order.detail.contains("`track` and `servo` collide")
            && order.detail.contains("part #2 is environment geometry"),
        "{order:#?}"
    );
    let (order, text) = servo("-1mm, 12.4mm");
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(benches(&order), [[1, 3]]);
    assert!(
        text.contains("Thread `carriage` and `horn` as one unit onto its guide")
            && text.contains("The way in was checked with `servo` in place")
            && !text.contains("nothing fastens"),
        "{text}"
    );
}

#[test]
fn the_bolts_of_a_unit_and_of_what_stands_are_in_the_way() {
    // Value: protects=the bolts that hold a unit together go in with it, and those between two
    // standing parts stand in its way; fails_when=the hardware is left out of the sweep: the
    // bolt's head goes through a rib over the track, or the carriage through a bolt in the floor,
    // and the machine reads ORDERED; why_new=no threading ever met a bolt; seam=none;
    // no_claim=the bolts beside a straight withdrawal
    let over = |z: &str| {
        let rib = roof(&format!(
            ", move(box(3mm, 1mm, 20mm - {z}), 6mm, -8.5mm, {z})"
        ));
        mounted(&[("ROOF", &rib), BOLTED[0], BOLTED[1]])
    };
    let (order, text) = over("15.6mm");
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(benches(&order), [[1, 2]]);
    assert!(text.contains("3. Bolt `plate` to `carriage`"), "{text}");
    let (order, _) = over("14mm");
    assert!(
        order.is_indeterminate() && order.detail.contains("`track` and `ISO 4762 M3x6` collide"),
        "{order:#?}"
    );
    // A bare carriage, and a strap in the floor half under its block, bolted down in its way.
    let (order, _) = mounted(&[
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
    ]);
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
    // Value: protects=a part of a unit is shown to go on continuously, on both legs of its way,
    // and with what is fixed to it: a thin key sealed in a housing whose walls lie between two
    // samples, a rider whose camera does not pass the bars over its slot; fails_when=the samples
    // alone decide, or the camera is left out: a unit that cannot be put together is ordered;
    // why_new=as a carriage's load; seam=none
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
    let undecided = |order: &InsertionOrder, what: &str| {
        let why = format!("{what} could not be shown to go onto it on the bench");
        assert!(
            order.is_indeterminate() && order.detail.contains(&why),
            "{order:#?}"
        );
    };
    undecided(&sealed("9mm"), "#2");
    assert!(sealed("10.5mm").is_ordered());
    let rider = |high: &str| {
        let post = |x: &str| {
            format!(", cut(move(box(1mm, 7mm, 6mm), {x}, 1mm, 9.5mm), move(box(3mm, 4mm, 4mm), {x} - 1mm, 2.5mm, 8.5mm))")
        };
        plateless(&[
            ("ROOF", &roof("")),
            ("HOLES", ", move(box(24mm, 3mm, 3.2mm), -12mm, 3mm, 7mm)"),
            ("BLOCK", &format!("{}{}", post("-9.5mm"), post("8.5mm"))),
            (
                "MORE",
                &format!(
                    r#"let slot = point_path([(hx - 10mm, 4.5mm, 7mm), (hx, 4.5mm, 7mm), (hx + 10mm, 4.5mm, 7mm)], (0, 0, 1));
    let rider = move(box(6mm, 2.6mm, 4mm), hx - 3mm, 3.2mm, 7.2mm);
    rail_along(carriage, provide(rider.rail, Seat {{ d: 1mm }}, on_path(m, slot, 10mm)), slot, 8mm, 12mm);
    let camera = reference(move(box(2mm, 2mm, {high}), hx - 1mm, 3.5mm, 11.2mm));
    let on = move(m, hx, 4.5mm, 11.2mm);
    attach(provide(rider.on, Seat {{ d: 1mm }}, on), provide(camera.foot, Seat {{ d: 1mm }}, on));"#
                ),
            ),
            ("ORDER", "track, carriage, rider, camera"),
        ])
        .0
    };
    let order = rider("2mm");
    let why = "`carriage` and `camera` collide";
    assert!(
        order.is_indeterminate() && order.detail.contains(why),
        "{order:#?}"
    );
    assert!(rider("0.5mm").is_ordered());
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
fn a_gate_is_raised_as_far_as_what_is_on_the_carriage_needs() {
    // Value: protects=a maneuver that lets a carriage out makes room for what is fixed to it too;
    // fails_when=the gate is raised past the block alone, and the bought plate on it is met only
    // after that; why_new=no maneuver freed a carriage with a load; seam=none
    // (Glued to the track, so not led along its path. The gate stands against the block between
    // ribs, under a lid whose foot the block holds down.)
    let ribs = |x: &str, y: &str| format!(", move(box(1.2mm, 1mm, 15mm), {x}, {y}, 2mm)");
    let guide = format!(
        "{}{}, move(box(3mm, 2mm, 4mm), 50mm, 12.4mm, 1mm), move(box(1mm, 4mm, 7mm), 40mm, 10mm, 3mm)",
        ribs("53.2mm", "13.4mm"),
        ribs("53.2mm", "-14.4mm")
    );
    let (order, _) = mounted(&[
        ("END", "move(box(4mm, 28.4mm, 20mm), 0mm, -14.2mm, -0.2mm)"),
        ("LONG", "60mm"),
        ("STATION", "12"),
        ("RANGE", "30mm, 45mm"),
        ("ROOF", &guide),
        ("LOOKS", "reference"),
        (
            "MORE",
            r#"let tie = move(m, hx - 8mm, 5mm, 1mm);
    glue(provide(track.tie, Seat { d: 1mm }, tie), provide(carriage.tie, Seat { d: 1mm }, tie));
    let gate = move(box(3mm, 27.6mm, 3mm), 50mm, -13.8mm, 5mm);
    let sill = move(m, 51.5mm, 13mm, 5mm);
    rest(provide(track.sill, Seat { d: 1mm }, sill), provide(gate.foot, Seat { d: 1mm }, sill));
    let lid = fuse(move(box(16mm, 27.6mm, 2mm), 41.5mm, -13.8mm, 17.5mm), move(box(2mm, 4mm, 17.5mm), 42mm, 9.5mm, 0.2mm), move(box(2mm, 6mm, 0.6mm), 42mm, 4mm, 0.2mm));
    let on = move(m, 48mm, 0mm, 17.5mm);
    glue(provide(track.lid, Seat { d: 1mm }, on), provide(lid.foot, Seat { d: 1mm }, on));"#,
        ),
        ("ORDER", "track, carriage, plate, gate, lid"),
    ]);
    assert!(order.is_ordered(), "{order:#?}");
    let raised: Vec<f64> = order.maneuvers.iter().map(|m| m.distance).collect();
    assert_eq!(raised, [8.0], "{order:#?}");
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
