//! What a link of a ride's chain carries, put onto it on the bench, on the kernel: `stand_in_chain`
//! with a pill in a pocket of one of its links.

mod common;

use datum_core::assembly::{build_graph, solve};
use datum_core::insertion::{solve_order, InsertionOrder, OrderOutcome};
use datum_core::pipeline::{compile, compile_path, CompileResult};
use datum_occt::OcctBackend;

/// The example with `lines` before its track and `carried` among its members. The lines find the bar of
/// the ball link `link` as `raw` and make the link of it.
fn chain(link: &str, lines: &str, carried: &str) -> String {
    let made = format!("let ({link}, {link}r, {link}f) = ball_link(j, pitch);");
    let raw = made.replacen(link, "raw", 1);
    let helpers = "fn turn(s: Solid, by: Angle) -> Solid {
    return move(rotate(move(s, -13mm, 0mm, 0mm), 0, 0, 1, by), 13mm, 0mm, 0mm);
}

fn main() {";
    let lines = format!(
        "    let m = cylinder(1mm, 1mm, datum_z());
    let top = j.mover_top + 4mm;
{lines}
    let track = base("
    );
    let members = "b5, a6, b7);\n    chain.material";
    let edits = [
        ("fn main() {", helpers.to_string()),
        (made.as_str(), raw),
        ("    let track = base(", lines),
        (members, members.replace("b7)", &format!("b7, {carried})"))),
    ];
    let example = include_str!("../../../examples/stand_in_chain.datum").to_string();
    edits.into_iter().fold(example, |src, (from, to)| {
        assert!(src.contains(from), "the example changed: {from}");
        src.replacen(from, &to, 1)
    })
}

/// A pill of 7 x 4 x 4 mm on `link`, with 0.5 mm of play in the pocket of a block that is `long`: 12 mm
/// reach out of the block at one end, 8 mm do not. Pill and block are turned about +Z; the mate of the
/// two is along that, and says nothing of where the pocket is open.
fn pill(link: &str, long: &str, turned: &str) -> String {
    format!(
        "    let hull = turn(move(box(12mm, 8mm, 8mm), 7mm, -4mm, top - 0.5mm), {turned});
    let {link} = fuse(raw, cut(hull, turn(move(box({long}, 5mm, 5mm), 8.5mm, -2.5mm, top + 1mm), {turned})));
    let pill = turn(move(box(7mm, 4mm, 4mm), 9mm, -2mm, top + 1mm), {turned});
    let foot = move(m, 13mm, 0mm, top + 1mm);
    glue(provide({link}.pill, Seat {{ d: 1mm }}, foot), provide(pill.link, Seat {{ d: 1mm }}, foot));"
    )
}

fn order(compiled: CompileResult) -> InsertionOrder {
    assert!(compiled.accepted(), "{:?}", compiled.diagnostics);
    let design = compiled.design.expect("a design");
    let d = datum_core::mechanism::check_view(&design);
    let g = build_graph(&d);
    solve_order(&d, &g, &solve(&d, &g), &mut OcctBackend::new())
}

// Value: protects=a part goes onto its link along the pocket it sits in, at whatever angle the link stands
// in the track and the pocket in the link, and one that is shut in has no order; fails_when=only the mate's
// axis and the world's are tried (NO-ORDER on a link that lies along neither); why_new=the pod of
// bought_parts.rs is on a link along +X and its mate says where it is open; seam=none
#[test]
fn a_part_goes_onto_a_link_that_stands_at_any_angle() {
    std::thread::scope(|s| {
        for (link, turned) in [
            ("b1", "0deg"),
            ("b5", "0deg"),
            ("b3", "30deg"),
            ("b1", "71deg"),
        ] {
            s.spawn(move || {
                let found = order(compile(&chain(link, &pill(link, "12mm", turned), "pill")));
                assert!(found.is_ordered(), "{link} {turned}: {}", found.detail);
            });
        }
        s.spawn(|| {
            let found = order(compile(&chain("b1", &pill("b1", "8mm", "0deg"), "pill")));
            assert_eq!(found.outcome, OrderOutcome::Blocked, "{}", found.detail);
            let why =
                "`pill` (part #10) cannot be put onto its link `b1` (part #3): no way was found";
            assert!(found.detail.contains(why), "{}", found.detail);
        });
    });
}

// Value: protects=a link that is not decided does not hide one that cannot be put together, whichever is
// looked at first; fails_when=the links after an undecided one are not looked at (INDETERMINATE for a pill
// that is shut in); why_new=one stuck link says enough, and was taken for that; seam=none
#[test]
fn an_undecided_link_hides_no_impossible_one() {
    let dir = common::scratch("undecided_link");
    // An open tray: a sheet the kernel cannot tell the volume of.
    let at = |i: usize| [0, 1, 2].map(|k| if i >> k & 1 == 1 { 4.0 } else { 0.0 });
    let sides = [
        [0, 2, 3, 1],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let mut stl = "solid tray\n".to_string();
    for [a, b, c, d] in sides {
        for corners in [[a, b, c], [a, c, d]] {
            let corners = corners.map(|i| at(i).map(|x| x.to_string()).join(" "));
            let corners = corners.map(|p| format!("vertex {p}\n")).concat();
            stl += &format!("facet normal 0 0 0\nouter loop\n{corners}endloop\nendfacet\n");
        }
    }
    std::fs::write(dir.join("tray.stl"), stl + "endsolid tray\n").expect("write the STL");
    let on_b7 = "
    let tray = move(open, 9mm, -2mm, top - 0.02mm);
    let under = move(m, 11mm, 0mm, top);
    glue(provide(b7.tray, Seat { d: 1mm }, under), provide(tray.link, Seat { d: 1mm }, under));";
    let found = |long: &str| {
        let lines = pill("b3", long, "0deg") + on_b7;
        let src = chain("b3", &lines, "pill, tray");
        let path = dir.join(format!("{long}.datum"));
        std::fs::write(&path, format!("import_geometry open \"tray.stl\";\n{src}")).expect("write");
        order(compile_path(&path))
    };
    let undecided = found("12mm");
    let why =
        "insertion order is indeterminate: `tray` (part #11) is not shown to go onto its link `b7`";
    assert_eq!(undecided.outcome, OrderOutcome::Indeterminate);
    assert!(undecided.detail.contains(why), "{}", undecided.detail);
    let shut = found("8mm");
    assert_eq!(shut.outcome, OrderOutcome::Blocked, "{}", shut.detail);
    let why = "`pill` (part #10) cannot be put onto its link `b3` (part #5)";
    assert!(shut.detail.contains(why), "{}", shut.detail);
    let _ = std::fs::remove_dir_all(&dir);
}
