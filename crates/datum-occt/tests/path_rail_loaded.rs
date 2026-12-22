//! A `rail_along` carriage (or its track) threaded in TOGETHER with what it carries, on the kernel:
//! what a roof on the track keeps on the carriage is put on it on the bench, and the lot goes in as
//! one unit, every part and bolt of it swept along the way.
use datum_core::assembly::{build_graph, solve};
use datum_core::insertion::{solve_order_with_search, InsertionOrder, OrderSearch};
use datum_occt::OcctBackend;

/// A channel along +X (x 0 .. 120, open at x = 0, a wall across x = 117) with a keyhole groove in
/// its floor, in that at x = `hx` = 39.7 a carriage: a block up to z = 10. On it a plate (z 10 .. 12)
/// whose pin sits 7.8 mm deep in the block. Under the `ROOF` at z = 19.5 it does not come off. The
/// capitals are filled in by [`machine`].
const MACHINE: &str = r#"
struct Seat { d: Length }
fn main() {
    process fdm;
    let path = point_path([(0mm, 0mm, 0mm), (60mm, 0mm, 0mm), (120mm, 0mm, 0mm)], (0, 0, 1));
    let hx = rolling_stations(path, (11.75mm, 14.0mm, 0mm), 3.14159265358979mm, 2.0mm, 118.0mm)[STATION];
    let z = datum_z();
    let m = cylinder(1mm, 1mm, z);
    let side = rotate(m, 1, 0, 0, -90deg);
    let body = fuse(move(box(120mm, 28mm, 8mm), 0mm, -14mm, -8mm),
                    move(box(120mm, 4mm, 28mm), 0mm, 14mm, -8mm), move(box(120mm, 4mm, 28mm), 0mm, -18mm, -8mm));
    let groove = fuse(move(rotate(cylinder(4.5mm, 130mm, z), 0, 1, 0, 90deg), -5mm, 0mm, -4mm),
                      move(box(130mm, 3.4mm, 5mm), -5mm, -1.7mm, -4mm) FLOOR);
    let track = fuse(cut(body, groove), END ROOF);
    let block = fuse(move(box(20mm, 21mm, 9mm), -10mm, -12mm, 1mm),
                     move(rotate(cylinder(4mm, 6mm, z), 0, 1, 0, 90deg), -3mm, 0mm, -4mm),
                     move(box(6mm, 2.4mm, 5.5mm), -3mm, -1.2mm, -4mm) BLOCK);
    let holes = fuse(move(cylinder(3.4mm, 9mm, z), 0mm, -8mm, 3mm), move(cylinder(2.4mm, 10mm, z), 6mm, -8mm, 1.8mm) HOLES);
    let carriage = move(cut(block, holes), hx, 0mm, 0mm);
    rail_along(track, provide(carriage.rail, Seat { d: 4mm }, on_path(m, path, hx)), path, RANGE);
    let flat = fuse(move(box(12mm, 6mm, 2mm), -4mm, -11mm, 10mm), PIN);
    let plate = LOOKS(move(cut(flat, move(cylinder(3.4mm, 9mm, z), 0mm, -8mm, 5mm)), hx, 0mm, LIFT));
    FASTEN(provide(carriage.top, Seat { d: 3mm }, move(cylinder(3mm, 1mm, z), hx, -8mm, 10mm)),
           provide(plate.foot, Seat { d: 3mm }, move(cylinder(3mm, 1mm, z), hx, -8mm, 10mm)) WITH);
    MORE
    let demo = assembly(ORDER);
    emit demo;
}
"#;

/// What stands for a capital of [`MACHINE`] where a test says nothing else.
const PLAIN: [(&str, &str); 14] = [
    ("STATION", "12"),
    ("LOOKS", ""),
    ("LIFT", "0mm"),
    ("FLOOR", ""),
    (
        "END",
        "move(box(4mm, 28.4mm, 20mm), 117mm, -14.2mm, -0.2mm)",
    ),
    ("ROOF", ""),
    ("BLOCK", ""),
    ("HOLES", ""),
    ("RANGE", "30mm, 80mm"),
    ("PIN", "move(cylinder(2mm, 8mm, z), 6mm, -8mm, 2.2mm)"),
    ("FASTEN", "glue"),
    ("WITH", ""),
    ("MORE", ""),
    ("ORDER", "track, carriage, plate"),
];

/// The plate bolted down instead: the bolt's head stands up to z = 15.
const BOLTED: [(&str, &str); 2] = [("FASTEN", "bolt"), ("WITH", ", cap_screw(M3, 6)")];

/// The roof over x = 15 .. 115, and what hangs from it (each of a solid of its own).
fn roof(more: &str) -> String {
    format!(", move(box(100mm, 36mm, 3mm), 15mm, -18mm, 19.5mm){more}")
}

/// [`MACHINE`] with `set`.
fn machine(set: &[(&str, &str)]) -> String {
    let all = set.iter().chain(&PLAIN);
    all.fold(MACHINE.to_string(), |src, (at, what)| src.replace(at, what))
}

/// The insertion order of `src`'s assembly and its mounting instructions.
fn mounted_by(src: &str, search: OrderSearch) -> (InsertionOrder, String) {
    let compiled = datum_core::pipeline::compile(src);
    assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
    let d = compiled.design.expect("design");
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let order = solve_order_with_search(&d, &graph, &solved, &mut OcctBackend::new(), &[], search);
    let text = datum_core::mounting::instructions(&d, &graph, &solved, &order).render();
    (order, text)
}

fn mounted(set: &[(&str, &str)]) -> (InsertionOrder, String) {
    mounted_by(&machine(set), OrderSearch::Pruned)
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
on `track` (`carriage` travels along its path from s = 30mm to s = 80mm), in at the start of its path \
(s = 0mm) and along the path to its seat at s = 39.7mm.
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
         travels along its path from s = 30mm to s = 80mm), the start of its path (s = 0mm) first, \
         until `carriage` is at its seat at s = 39.7mm.";
    assert!(text.contains(line), "{text}");
}

#[test]
fn a_blocked_unit_is_no_order_only_where_its_carriage_runs_into_its_own_track() {
    // Value: protects=every part of a unit is swept past the standing ones, and a definite E0737
    // only where nothing else could be done: a plate that meets a low arch could go on behind it,
    // one that meets a bump be held higher on the way (each machine mounts with it drawn there);
    // fails_when=only the carriage's own body is swept (the plate passes through the arch), or a
    // collision that needs a carried part reads as "no order", or the carriage's own does not;
    // why_new=as a carriage's load; seam=none; no_claim=finding those ways
    // (A low arch over the mouth, an open stretch, then the roof.)
    let arch = [
        ("ROOF", ", move(box(80mm, 36mm, 3mm), 34mm, -18mm, 19.5mm), move(box(6mm, 36mm, 8.6mm), 4mm, -18mm, 11.2mm)"),
        ("RANGE", "20mm, 80mm"),
    ];
    // (A bump on the wall under a tongue of the plate.)
    let over = roof(", move(box(3mm, 1.6mm, 3mm), 20mm, -14.1mm, 7.5mm)");
    let bump = [
        ("ROOF", over.as_str()),
        ("PIN", "move(cylinder(2mm, 8mm, z), 6mm, -8mm, 2.2mm), move(box(4mm, 3mm, 1mm), 0mm, -13.7mm, 10mm)"),
    ];
    for (set, mounts) in [(arch, ("STATION", "6")), (bump, ("LIFT", "1mm"))] {
        let (order, _) = mounted(&[&set[..], &BOLTED].concat());
        assert!(order.is_indeterminate(), "{order:#?}");
        for why in [
            "the carriage #1 (with #2 on it)'s run out along its path at s = 0.0000mm runs into part #0 (`track` and `plate` collide",
            "be held elsewhere on the way or be mounted at another step is not searched",
        ] {
            assert!(order.detail.contains(why), "{}", order.detail);
        }
        let (order, _) = mounted(&[&[mounts], &set[..]].concat());
        assert!(order.is_ordered(), "{order:#?}");
    }
    // A wall across the mouth too, that the carriage itself runs into.
    let walls = "move(box(4mm, 28.4mm, 20mm), 117mm, -14.2mm, -0.2mm), move(box(4mm, 28.4mm, 20mm), 0mm, -14.2mm, -0.2mm)";
    let (order, _) = mounted(&[("ROOF", &roof("")), ("END", walls), BOLTED[0], BOLTED[1]]);
    assert!(order.has_no_order(), "{order:#?}");
}

#[test]
fn what_hangs_on_a_threaded_part_is_in_its_way_though_it_is_never_mounted() {
    // Value: protects=environment geometry (a bought servo, `reference(…)` or an import) on the
    // carriage goes along on the way in, bare or loaded, with the bolts that hold it, and one that
    // does not pass is named; what stands is no obstacle; fails_when=it is left out with the
    // rest of the environment: the machine reads ORDERED although the servo cannot pass the way
    // in, or it is taken for a proof that nothing can be done; why_new=every environment part of
    // the threading tests was joined to nothing; seam=none; no_claim=how it gets on the carriage
    let undecided = |order: &InsertionOrder, hit: &str, k: usize| {
        assert!(order.is_indeterminate(), "{order:#?}");
        for why in [
            format!("runs into part #0 (`track` and `{hit}` collide"),
            format!("part #{k} is environment geometry, never mounted"),
        ] {
            assert!(order.detail.contains(&why), "{}", order.detail);
        }
    };
    // The plate a reference on a bare carriage, under a rib that meets it, or its bolt's head; the
    // way in walled at the start, too (the carriage could leave such a guide straight as well).
    for (wall, x, z, hit) in [
        ("117mm", "20mm", "11.5mm", "plate"),
        ("117mm", "20mm", "14mm", "ISO 4762 M3x6"),
        ("0mm", "100mm", "11.5mm", "plate"),
    ] {
        let end = format!("move(box(4mm, 28.4mm, 20mm), {wall}, -14.2mm, -0.2mm)");
        let rib = format!(", move(box(3mm, 3mm, 8mm), {x}, -9.5mm, {z})");
        let set = [
            ("ROOF", rib.as_str()),
            ("END", &end),
            ("LOOKS", "reference"),
            BOLTED[0],
            BOLTED[1],
        ];
        undecided(&mounted(&set).0, hit, 2);
    }
    // Glued to the track as well it is not threaded: undecided still, for a straight guide lets it
    // out, and only what is on it was not swept.
    let glue = "let tie = move(m, hx - 8mm, 5mm, 1mm);
    glue(provide(track.tie, Seat { d: 1mm }, tie), provide(carriage.tie, Seat { d: 1mm }, tie));";
    let end = "move(box(4mm, 28.4mm, 20mm), 0mm, -14.2mm, -0.2mm)";
    let (order, _) = mounted(&[("END", end), ("LOOKS", "reference"), ("MORE", glue)]);
    assert!(
        order.is_indeterminate() && order.detail.contains("#1 has a straight way out, but"),
        "{order:#?}"
    );
    // Beside the plate of a unit: too high for an arch, low enough, or held to the track as well.
    let arch = roof(", move(box(6mm, 18mm, 7.4mm), 4mm, -4mm, 12.4mm)");
    let servo = |high: &str, more: &str| {
        let servo = format!(
            r#"let servo = reference(move(box(4mm, 4mm, {high}), hx - 2mm, 1mm, 10mm));
    let foot = move(m, hx, 3mm, 10mm);
    attach(provide(carriage.servo, Seat {{ d: 1mm }}, foot), provide(servo.foot, Seat {{ d: 1mm }}, foot));{more}"#
        );
        let order = ("ORDER", "track, carriage, plate, servo");
        mounted(&[
            ("ROOF", &arch),
            ("MORE", &servo),
            order,
            BOLTED[0],
            BOLTED[1],
        ])
        .0
    };
    let held = r#"
    let up = move(m, hx, 3mm, 17mm);
    attach(provide(track.roof, Seat { d: 1mm }, up), provide(servo.top, Seat { d: 1mm }, up));"#;
    undecided(&servo("7mm", ""), "servo", 3);
    for order in [servo("2mm", ""), servo("7mm", held)] {
        assert!(order.is_ordered(), "{order:#?}");
        assert_eq!(order.order, [0, 1, 2]);
        assert_eq!(benches(&order), [[1, 2]]);
    }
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
            ", move(box(3mm, 1mm, 20mm - {z}), 20mm, -8.5mm, {z})"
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
            ", move(box(20.4mm, 6.4mm, 3mm), hx - 22.2mm, 3.8mm, -2.2mm), move(cylinder(3.4mm, 12mm, z), hx - 17mm, 7mm, -9mm)",
        ),
        (
            "MORE",
            r#"let strap = cut(move(box(20mm, 6mm, 2mm), hx - 22mm, 4mm, -2.2mm), move(cylinder(3.4mm, 12mm, z), hx - 17mm, 7mm, -9mm));
    let shank = move(cylinder(3mm, 1mm, z), hx - 17mm, 7mm, -2.2mm);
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
    let head = "fuse(move(cylinder(2mm, 8mm, z), 6mm, -8mm, 2.2mm), move(cylinder(3mm, 1mm, z), 6mm, -8mm, 2.2mm))";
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
            "move(cylinder(2mm, 8mm, z), 6mm, -8mm, 2.2mm), move(box(4mm, 4mm, 2mm), -2mm, -14.9mm, 10mm)",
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
    let src = MACHINE
        .replace("    let track = fuse(", "    let rack = rack_along(path, 1.0mm, 20deg, 6.0mm, (11.75mm, 14.0mm), (-1, 0), 2.0mm, 118.0mm);\n    let track = fuse(rack, ")
        .replace("BLOCK", "BLOCK, move(cylinder(3mm, 8mm, z), 0mm, 5.25mm, 9.5mm)");
    let (head, tail) = (
        src.find("    let flat =").expect("the plate"),
        src.find("    MORE").expect("its end"),
    );
    let pinion = r#"    let gear = move(rotate(spur_gear(1.0mm, 12, 20deg, 4.0mm), 0, 0, 1, 15deg), 0mm, 5.25mm, 12mm);
    let pinion = move(cut(GEAR, move(cylinder(3.6mm, 8mm, z), 0mm, 5.25mm, 11mm)), hx, 0mm, 0mm);
    pivot(provide(carriage.post, Seat { d: 3mm }, move(cylinder(3mm, 5.5mm, z), hx, 5.25mm, 12mm)),
          provide(pinion.bore, Seat { d: 3.6mm }, move(cylinder(3.6mm, 4mm, z), hx, 5.25mm, 12mm)));
    rack_drive(rack, pinion);
"#;
    let src = format!("{}{pinion}{}", &src[..head], &src[tail..]).replace("GEAR", gear);
    let src = set
        .iter()
        .chain(&PLAIN)
        .chain(&[("plate", "pinion")])
        .fold(src, |src, (at, what)| src.replace(at, what));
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
    let rib = roof(", move(box(3mm, 3mm, 8mm), 20mm, -1.5mm, 12mm)");
    let open = ("END", "move(box(4mm, 4mm, 4mm), 50mm, -18mm, -8mm)");
    let (order, text) = with_a_pinion("gear", &[("ROOF", &rib), open]);
    assert!(order.is_ordered(), "{order:#?}");
    assert_eq!(benches(&order), [[1, 2]]);
    assert_eq!(threaded(&order), [(1, 120.0)]);
    assert!(
        text.contains("Keep `pinion` in place on the way: nothing fastens it to the others."),
        "{text}"
    );
    // A flag under the teeth meets a peg on the block once the pinion has turned some 160 degrees.
    let flag = "fuse(gear, move(box(2mm, 6mm, 0.6mm), -1mm, 7.65mm, 10.3mm), move(box(2mm, 2.6mm, 2.4mm), -1mm, 7.65mm, 10.3mm))";
    let peg = ", move(cylinder(1mm, 1.4mm, z), 0mm, -2.65mm, 9.4mm)";
    let (order, _) = with_a_pinion(
        flag,
        &[
            ("RANGE", "34mm, 46mm"),
            ("BLOCK", peg),
            ("ROOF", &roof("")),
            open,
        ],
    );
    assert!(
        order.is_indeterminate() && order.detail.contains("`carriage` and `pinion` collide"),
        "{order:#?}"
    );
}
