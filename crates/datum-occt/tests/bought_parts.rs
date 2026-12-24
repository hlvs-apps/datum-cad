//! What is bought and fixed to a part (`reference(…)`) in the insertion order, on the kernel: it goes
//! where that part goes and is in the way wherever that is.
//!
//! Every machine is asked three times: with the bought body as a part of its own glued on (`Own`),
//! as one piece with the part it sits on (`Fused`), and as `reference(…)` (`Bought`). How much room
//! there is over the body is known in numbers, so the fused machine's verdict is too; the bought one
//! goes together where one of the other two does.
use datum_core::assembly::{build_graph, solve};
use datum_core::insertion::{solve_order_with_search, InsertionOrder, OrderOutcome, OrderSearch};
use datum_occt::OcctBackend;

/// The insertion order of `src` and its mounting instructions, on the view the commands search.
fn mounted_by(src: &str, search: OrderSearch) -> (InsertionOrder, String) {
    let compiled = datum_core::pipeline::compile(src);
    assert!(compiled.accepted(), "{:?}\n{src}", compiled.diagnostics);
    let d = datum_core::mechanism::check_view(&compiled.design.expect("design"));
    let graph = build_graph(&d);
    let solved = solve(&d, &graph);
    let order = solve_order_with_search(&d, &graph, &solved, &mut OcctBackend::new(), &[], search);
    let text = datum_core::mounting::instructions(&d, &graph, &solved, &order).render();
    (order, text)
}

fn ordered(src: &str) -> bool {
    let (order, _) = mounted_by(src, OrderSearch::Pruned);
    let decided = order.outcome != OrderOutcome::Indeterminate;
    assert!(decided, "{}\n{src}", order.detail);
    order.is_ordered()
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum As {
    Own,
    Fused,
    Bought(&'static str),
}

/// A machine: its parts, the one the body is fixed to, the body, the glue lines between the parts and
/// that of the body (a marker each).
struct Machine {
    parts: Vec<(&'static str, String)>,
    on: &'static str,
    body: String,
    glued: Vec<([&'static str; 2], String)>,
    foot: String,
}

fn cuboid([w, d, h]: [f64; 3], [x, y, z]: [f64; 3]) -> String {
    format!("move(box({w:.4}mm, {d:.4}mm, {h:.4}mm), {x:.4}mm, {y:.4}mm, {z:.4}mm)")
}

/// A marker whose axis is along `z`, or along `x`.
fn mark(along: &str, [x, y, z]: [f64; 3]) -> String {
    let marker = match along {
        "x" => "rotate(cylinder(1mm, 1mm, datum_z()), 0, 1, 0, 90deg)",
        _ => "cylinder(1mm, 1mm, datum_z())",
    };
    format!("move({marker}, {x:.4}mm, {y:.4}mm, {z:.4}mm)")
}

impl Machine {
    fn ground(&self, turned: bool) -> &'static str {
        let at = if turned { self.parts.len() - 1 } else { 0 };
        self.parts[at].0
    }

    /// `turned`: the members the other way round, so another one is the ground. `hinged`: a lever
    /// beside it makes it a mechanism, which is searched round corners as well.
    fn source(&self, how: As, turned: bool, hinged: bool) -> String {
        let mut lines = Vec::new();
        for (name, solid) in &self.parts {
            let whole = match how == As::Fused && *name == self.on {
                true => format!("fuse({solid}, {})", self.body),
                false => solid.clone(),
            };
            lines.push(format!("let {name} = {whole};"));
        }
        let mut members: Vec<&str> = self.parts.iter().map(|p| p.0).collect();
        if turned {
            members.reverse();
        }
        let mut joins: Vec<(&str, [&str; 2], &str)> = Vec::new();
        for (pair, at) in &self.glued {
            joins.push(("glue", *pair, at));
        }
        match how {
            As::Fused => {}
            As::Own => {
                lines.push(format!("let servo = {};", self.body));
                joins.push(("glue", [self.on, "servo"], &self.foot));
            }
            As::Bought(by) => {
                lines.push(format!("let servo = reference({});", self.body));
                joins.push((by, [self.on, "servo"], &self.foot));
            }
        }
        if how != As::Fused {
            members.push("servo");
        }
        for (i, (kind, [a, b], at)) in joins.into_iter().enumerate() {
            lines.push(format!("let k{i} = {at};"));
            lines.push(format!(
                "{kind}(provide({a}.k{i}, Seat {{ d: 1mm }}, k{i}), provide({b}.k{i}, Seat {{ d: 1mm }}, k{i}));"
            ));
        }
        if hinged {
            lines.push(
                "let axle = move(cylinder(4mm, 6mm, datum_z()), 305mm, 3mm, 0mm);
    let bore = move(cylinder(4.4mm, 5mm, datum_z()), 305mm, 3mm, -1mm);
    let lever = cut(move(box(10mm, 6mm, 3mm), 300mm, 0mm, 0mm), bore);
    pivot(provide(axle.pin, Seat { d: 4mm }, axle), provide(lever.bore, Seat { d: 4.4mm }, bore));"
                    .to_string(),
            );
            members.extend(["axle", "lever"]);
        }
        format!(
            "struct Seat {{ d: Length }}\nfn main() {{\n    process fdm;\n    {}\n    emit assembly({});\n}}\n",
            lines.join("\n    "),
            members.join(", ")
        )
    }
}

/// Deterministic numbers for the machines below.
struct Draw(u64);

impl Draw {
    fn between(&mut self, lo: f64, hi: f64) -> f64 {
        self.0 = self
            .0
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        lo + (hi - lo) * ((self.0 >> 33) as f64 / (1u64 << 31) as f64)
    }

    fn one_of<T: Copy>(&mut self, all: &[T]) -> T {
        all[(self.between(0.0, all.len() as f64) as usize).min(all.len() - 1)]
    }
}

/// A sled behind a mouth `room` over it and the body, in a chamber that is closed all round.
fn tunnel(draw: &mut Draw, room: f64) -> Machine {
    let (high, body) = (draw.between(4.0, 8.0), draw.between(6.0, 16.0));
    let (long, wide) = (draw.between(6.0, 16.0), draw.between(6.0, 16.0));
    let mouth = high + body + room;
    let inside = mouth.max(high + body) + draw.between(1.0, 6.0);
    let (x, y) = (
        54.5 + draw.between(0.0, 20.0 - long),
        10.0 + draw.between(0.0, 20.0 - wide),
    );
    Machine {
        parts: vec![
            (
                "housing",
                format!(
                    "cut({}, fuse({}, {}))",
                    cuboid([80.0, 40.0, inside + 11.0], [0.0; 3]),
                    cuboid([41.0, 30.0, mouth], [-1.0, 5.0, 5.0]),
                    cuboid([35.0, 30.0, inside], [40.0, 5.0, 5.0])
                ),
            ),
            ("sled", cuboid([20.0, 20.0, high], [54.5, 10.0, 5.0])),
        ],
        on: "sled",
        body: cuboid([long, wide, body], [x, y, 5.0 + high]),
        glued: vec![(
            ["housing", "sled"],
            mark("x", [74.5, 20.0, 5.0 + high / 2.0]),
        )],
        foot: mark("z", [x + long / 2.0, y + wide / 2.0, 5.0 + high]),
    }
}

/// A lid with the body under it, through a collar that is `room` wider than the body.
fn lid(draw: &mut Draw, room: f64) -> Machine {
    let (side, deep) = (draw.between(8.0, 20.0), draw.between(5.0, 12.0));
    let mouth = side + room;
    Machine {
        parts: vec![
            (
                "pot",
                format!(
                    "cut({}, fuse({}, {}))",
                    cuboid([40.0; 3], [0.0; 3]),
                    cuboid([34.0, 34.0, 30.0], [3.0; 3]),
                    cuboid(
                        [mouth, mouth, 10.0],
                        [20.0 - mouth / 2.0, 20.0 - mouth / 2.0, 32.0]
                    )
                ),
            ),
            (
                "lid",
                format!(
                    "fuse({}, {})",
                    cuboid([40.0, 40.0, 4.0], [0.0, 0.0, 40.05]),
                    cuboid([3.0, 3.0, 8.0], [18.5, 18.5, 32.05])
                ),
            ),
        ],
        on: "lid",
        body: cuboid(
            [side, side, deep],
            [20.0 - side / 2.0, 20.0 - side / 2.0, 32.05 - deep],
        ),
        glued: vec![(["pot", "lid"], mark("z", [2.0, 2.0, 40.025]))],
        foot: mark("z", [20.0, 20.0, 32.05]),
    }
}

/// A portal pushed along slots in the base over the body, which sits in a pocket of the base under a
/// bar: `room` over it. The portal comes last.
fn portal(draw: &mut Draw, room: f64) -> Machine {
    let (high, long, wide) = (
        draw.between(6.0, 16.0),
        draw.between(6.0, 16.0),
        draw.between(6.0, 20.0),
    );
    let (x, y, top) = (draw.between(20.0, 40.0), 15.0, 12.0 + high + room);
    let slot = |y: f64| {
        format!(
            "{}, {}",
            cuboid([81.0, 4.0, 4.0], [-1.0, y, 4.0]),
            cuboid([81.0, 2.0, 9.0], [-1.0, y + 1.0, 5.0])
        )
    };
    let foot = |y: f64| {
        format!(
            "{}, {}",
            cuboid([8.0, 3.4, 3.4], [70.9, y + 0.3, 4.3]),
            cuboid([8.0, 1.6, top - 0.3], [70.9, y + 1.2, 4.3])
        )
    };
    let pocket = cuboid([long + 0.4, wide + 0.4, 4.0], [x - 0.2, y - 0.2, 9.0]);
    Machine {
        parts: vec![
            (
                "base",
                format!(
                    "fuse(cut({}, fuse({}, {}, {pocket})), {})",
                    cuboid([100.0, 50.0, 12.0], [0.0; 3]),
                    slot(4.0),
                    slot(42.0),
                    cuboid([5.0, 40.0, top + 4.0], [79.0, 5.0, 0.0])
                ),
            ),
            (
                "portal",
                format!(
                    "fuse({}, {}, {})",
                    foot(4.0),
                    foot(42.0),
                    cuboid([8.0, 40.0, 4.0], [70.9, 5.0, top])
                ),
            ),
        ],
        on: "base",
        body: cuboid([long, wide, high + 3.0], [x, y, 9.0]),
        glued: vec![(["base", "portal"], mark("x", [78.95, 24.0, top + 2.0]))],
        foot: mark("z", [x + long / 2.0, y + wide / 2.0, 9.0]),
    }
}

// Value: protects=a bought body fixed to a part goes along with it and is in the way wherever that is:
// a sled under a portal, a lid through a collar, a portal over the part that carries it, whichever of
// them is the ground, glued or attached, in a mechanism or not; fails_when=one of the ways a part takes
// looks at own parts alone (ORDERED through a servo that does not pass, #67), or the body is judged
// against the part it sits on (NO-ORDER where it passes); why_new=reference geometry was looked at on
// runs along a path only; seam=none; no_claim=what the body touches on its own part
#[test]
fn a_bought_body_passes_where_a_fused_one_or_a_part_of_its_own_does() {
    let mut draw = Draw(67);
    type Made = fn(&mut Draw, f64) -> Machine;
    let kinds: [(&str, Made); 3] = [("tunnel", tunnel), ("lid", lid), ("portal", portal)];
    let mut cases = Vec::new();
    for round in 0..4 {
        for (kind, machine) in kinds {
            let room = if round % 2 == 0 { -1.0 } else { 1.0 } * draw.one_of(&[0.5, 1.0, 2.5]);
            let (turned, hinged) = (draw.one_of(&[true, false]), draw.one_of(&[true, false]));
            let made = machine(&mut draw, room);
            // (What is attached to the ground part is the place the machine stands in.)
            let by = match made.ground(turned) == made.on {
                true => "glue",
                false => draw.one_of(&["glue", "attach"]),
            };
            let ask = move |how| made.source(how, turned, hinged);
            cases.push((
                format!("{kind} {room} {by} {turned} {hinged}"),
                room,
                by,
                ask,
            ));
        }
    }
    std::thread::scope(|s| {
        for (what, room, by, ask) in &cases {
            s.spawn(move || {
                let fused = ordered(&ask(As::Fused));
                assert_eq!(fused, *room > 0.0, "{what}");
                let want = fused || ordered(&ask(As::Own));
                assert_eq!(
                    ordered(&ask(As::Bought(by))),
                    want,
                    "{what}\n{}",
                    ask(As::Bought(by))
                );
            });
        }
    });
}

// Value: protects=what is attached to the ground part (the field, a string drawn for one pose) and
// what only rests on a part (a workpiece) is no obstacle; fails_when=the field a machine stands in
// keeps its parts out; why_new=the search with springs alone had a test of it; seam=none
#[test]
fn the_place_a_machine_stands_in_is_no_obstacle() {
    let low = tunnel(&mut Draw(1), -2.0);
    assert!(!ordered(&low.source(As::Bought("glue"), true, false)));
    assert!(ordered(&low.source(As::Bought("attach"), true, false)));
    assert!(ordered(&low.source(As::Bought("rest"), false, true)));
}

/// A machine in words of its own, with `BODY` for how the bought body is written: `reference(` or not.
fn written(main: &str, bought: bool) -> String {
    let main = main.replace("BODY", if bought { "reference" } else { "" });
    format!("struct Seat {{ d: Length }}\nfn main() {{\n    process fdm;\n    let z = datum_z();\n    let m = cylinder(1mm, 1mm, z);\n{main}}}\n")
}

/// Both searches on `main`, as a bought body and as a part of its own: ordered or not, all alike.
fn agreed(main: &str) -> (InsertionOrder, String) {
    let own = ordered(&written(main, false));
    let bought = written(main, true);
    let (order, text) = mounted_by(&bought, OrderSearch::Pruned);
    let (reference, _) = mounted_by(&bought, OrderSearch::Exhaustive);
    assert_eq!(
        order, reference,
        "the pruned search diverged from the reference"
    );
    assert!(!order.is_indeterminate(), "{}", order.detail);
    assert_eq!(order.is_ordered(), own, "{}\n{bought}", order.detail);
    (order, text)
}

// Value: protects=a bought body that keeps another part out, but could go on after it, does: the
// machine is ordered and the instructions have a step for the body, after that part; fails_when=it is
// on its part from the start whatever happens (NO-ORDER, although the same body as a part of its own
// is ordered), or its step is not told; why_new=a bought body had no step; seam=none
#[test]
fn a_bought_body_that_can_go_on_later_does() {
    // A cover pushed in along the base, too low for the body, which stands free behind it.
    let (order, text) = agreed(
        "    let rail = move(box(60mm, 4mm, 20mm), 0mm, 0mm, 4mm);
    let base = fuse(box(60mm, 40mm, 4mm), rail, move(rail, 0mm, 36mm, 0mm), move(box(4mm, 40mm, 20mm), 56mm, 0mm, 4mm),
                    move(box(60mm, 6mm, 3mm), 0mm, 0mm, 20mm), move(box(60mm, 6mm, 3mm), 0mm, 34mm, 20mm));
    let cover = fuse(move(box(15mm, 31mm, 3mm), 40.9mm, 4.5mm, 14mm), move(box(15mm, 3mm, 9.9mm), 40.9mm, 4.5mm, 4.1mm));
    let back = move(rotate(m, 0, 1, 0, 90deg), 55.95mm, 20mm, 15mm);
    glue(provide(base.back, Seat { d: 1mm }, back), provide(cover.back, Seat { d: 1mm }, back));
    let servo = BODY(move(box(12mm, 12mm, 14mm), 12mm, 14mm, 4mm));
    let foot = move(m, 18mm, 20mm, 4mm);
    glue(provide(base.servo, Seat { d: 1mm }, foot), provide(servo.foot, Seat { d: 1mm }, foot));
    emit assembly(base, cover, servo);
",
    );
    assert_eq!(order.order, [0, 1, 2]);
    let at = |what: &str| {
        text.find(what)
            .unwrap_or_else(|| panic!("no {what}: {text}"))
    };
    assert!(at("Bond `cover`") < at("Bond `servo` to `base`"), "{text}");
}

// Value: protects=a bolt goes in past the bought body on the part it is screwed into, with room for its
// tool; fails_when=the body is no obstacle to hardware (ORDERED under an arm over the head);
// why_new=as above; seam=none; no_claim=a bolt into the bought body itself (cli_rigid_paths)
#[test]
fn a_bolt_goes_in_past_a_bought_body() {
    // The body's foot is caught in a chamber of the base: it stays whatever comes.
    let with_the_arm_at = |y: &str| {
        let main = "    let neck = move(box(6.4mm, 10.4mm, 8mm), 23.8mm, 14.8mm, 4mm);
    let chamber = move(box(12.4mm, 14.4mm, 3.4mm), 20.8mm, 12.8mm, 2.8mm);
    let tap = move(cylinder(2.5mm, 9mm, z), 10mm, 20mm, 1mm);
    let base = cut(box(40mm, 40mm, 10mm), fuse(neck, chamber, tap));
    let plate = cut(move(box(20mm, 40mm, 4mm), 0mm, 0mm, 10mm), move(cylinder(3.4mm, 6mm, z), 10mm, 20mm, 9mm));
    let head = move(cylinder(3mm, 1mm, z), 10mm, 20mm, 10mm);
    bolt(provide(base.tap, Seat { d: 3mm }, head), provide(plate.hole, Seat { d: 3mm }, head), cap_screw(M3, 8));
    let servo = BODY(fuse(move(box(12mm, 14mm, 3mm), 21mm, 13mm, 3mm), move(box(6mm, 10mm, 26mm), 24mm, 15mm, 4mm),
                          move(box(28mm, 6mm, 4mm), 2mm, ARM, 26mm)));
    let foot = move(m, 27mm, 20mm, 3mm);
    glue(provide(base.servo, Seat { d: 1mm }, foot), provide(servo.foot, Seat { d: 1mm }, foot));
    emit assembly(base, plate, servo);
";
        let src = written(&main.replace("ARM", y), true);
        let (order, _) = mounted_by(&src, OrderSearch::Pruned);
        let (reference, _) = mounted_by(&src, OrderSearch::Exhaustive);
        assert_eq!(order, reference);
        order
    };
    // (Caught, it is no part that could be put in: the machine is ordered with it on the base.)
    let beside = with_the_arm_at("26mm");
    assert!(beside.is_ordered(), "{}", beside.detail);
    let over = with_the_arm_at("17mm");
    assert_eq!(over.outcome, OrderOutcome::Blocked, "{}", over.detail);
    let why = "`servo` (part #2) is in the way of its tool";
    assert!(over.detail.contains(why), "{}", over.detail);
}

// Value: protects=a part moved aside so that it comes out takes the bought body on it along: a board
// that is lifted off its rest under a roof; fails_when=the maneuver moves the board out from under the
// body, or sweeps the board alone; why_new=as above; seam=none
#[test]
fn a_board_is_lifted_with_the_bought_body_on_it() {
    // The body lies in a pocket of the board, `top` high; the board has to rise 3 mm, the roof is at 23.
    let board = |top: &str| {
        let main = "    let ledge = cut(move(box(40mm, 30mm, 10mm), 10mm, 5mm, 4mm), move(cylinder(5mm, 4mm, z), 30mm, 20mm, 10.5mm));
    let post = move(box(4mm, 4mm, 19mm), 0mm, 0mm, 4mm);
    let frame = fuse(box(60mm, 40mm, 4mm), ledge, post, move(post, 56mm, 0mm, 0mm), move(post, 0mm, 36mm, 0mm),
                     move(post, 56mm, 36mm, 0mm), move(box(60mm, 40mm, 4mm), 0mm, 0mm, 23mm));
    let flat = cut(move(box(30mm, 20mm, 4mm), 15mm, 10mm, 14mm), move(box(8.4mm, 8.4mm, 2mm), 25.8mm, 15.8mm, 16.5mm));
    let board = fuse(flat, move(cylinder(4mm, 3mm, z), 30mm, 20mm, 11mm));
    let seat = move(cylinder(1mm, 0.2mm, z), 30mm, 20mm, 14mm);
    rest(provide(frame.seat, Seat { d: 1mm }, seat), provide(board.foot, Seat { d: 1mm }, seat));
    let servo = BODY(move(box(8mm, 8mm, TOP - 16.5mm), 26mm, 16mm, 16.5mm));
    let foot = move(m, 30mm, 20mm, 16.5mm);
    glue(provide(board.servo, Seat { d: 1mm }, foot), provide(servo.foot, Seat { d: 1mm }, foot));
    emit assembly(frame, board, servo);
";
        agreed_pruned(&main.replace("TOP", top))
    };
    let low = board("19.5mm");
    assert!(low.is_ordered(), "{}", low.detail);
    assert_eq!(low.maneuvers.len(), 1, "{low:#?}");
    assert_eq!(low.order, [0, 1]);
    let high = board("22mm");
    assert_eq!(high.outcome, OrderOutcome::Blocked, "{}", high.detail);
}

/// [`agreed`] without the exhaustive search, which takes a part out along straight ways only.
fn agreed_pruned(main: &str) -> InsertionOrder {
    let own = ordered(&written(main, false));
    let (order, _) = mounted_by(&written(main, true), OrderSearch::Pruned);
    assert_eq!(order.is_ordered(), own, "{}", order.detail);
    order
}

// Value: protects=what a link of a ride's chain carries is put onto it on the bench: a pill in a room of
// its link goes in where the mouth is high enough for it and is no order where it is not, a bought hat
// on it counts, and a bought cap that shuts it in goes on after it; fails_when=what a link carries
// simply goes along with it (ORDERED for a pill that is shut in on all sides, #76); why_new=only a
// link with a bolt on it was put together; seam=none; no_claim=how a bought body gets into its own part
#[test]
fn what_a_link_carries_is_put_onto_it() {
    let chain = include_str!("../../../examples/stand_in_chain.datum");
    let edited = |edits: &[(&str, &str)]| {
        edits.iter().fold(chain.to_string(), |src, (from, to)| {
            assert!(src.contains(from), "the example changed: {from}");
            src.replacen(from, to, 1)
        })
    };
    // On the bar of `b3` a room of 8 x 6 x 7 mm, open to one side as far up as the mouth.
    let link = "fn pod_link(j: Joint, pitch: Length, mouth: Length, lid: Length, turn: Angle) -> (Solid, Solid, Solid) {
    let (bar, rear, front) = ball_link(j, pitch);
    let top = j.mover_top + 4mm;
    let room = fuse(move(box(8mm, 6mm, 7mm), 9mm, -3mm, top + 1mm), move(box(8mm, 6mm, mouth), 9mm, -1mm, top + 1mm));
    let walls = cut(move(box(10mm, 8mm, 8mm + lid), 8mm, -4mm, top), room);
    let link = fuse(bar, walls);
    provide(link.pill, Seat { d: 1mm }, move(rotate(cylinder(1mm, 1mm, datum_z()), 1, 0, 0, turn), 13mm, 0mm, top + 2mm));
    provide(link.cap, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 8.5mm, -3.5mm, top + 8mm));
    return (link, rear, front);
}

fn main() {";
    let pod = |mouth: &str, lid: &str, turn: &str, more: &str, on_it: &str| {
        let made = format!("let (b3, b3r, b3f) = pod_link(j, pitch, {mouth}, {lid}, {turn});");
        // (What sits in a dent of the pill, 1 mm deep, comes out with it alone.)
        let dent = match more.contains("hat") {
            true => "move(box(4.2mm, 4.2mm, 2mm), 10.9mm, -2.1mm, top + 5.05mm)",
            false => "move(box(1mm, 1mm, 1mm), 9mm, -3mm, top + 5.5mm)",
        };
        let more = format!(
            "    let top = j.mover_top + 4mm;
    let pill = cut(move(box(7.6mm, 5.6mm, 5mm), 9.2mm, -2.8mm, top + 1.05mm), {dent});
    glue(b3.pill, provide(pill.pill, Seat {{ d: 1mm }}, move(rotate(cylinder(1mm, 1mm, datum_z()), 1, 0, 0, {turn}), 13mm, 0mm, top + 2mm)));
{more}
    let track = base("
        );
        let carried = format!("assembly(track, post, a0, b1, a2, b3, {on_it}, a4");
        let src = edited(&[
            ("fn main() {", link),
            ("let (b3, b3r, b3f) = ball_link(j, pitch);", &made),
            ("    let track = base(", &more),
            ("assembly(track, post, a0, b1, a2, b3, a4", &carried),
        ]);
        mounted_by(&src, OrderSearch::Pruned)
    };
    let hat = "    let hat = reference(move(box(4mm, 4mm, 2mm), 11mm, -2mm, top + 5.05mm));
    let on = move(cylinder(1mm, 1mm, datum_z()), 13mm, 0mm, top + 5.05mm);
    glue(provide(pill.hat, Seat { d: 1mm }, on), provide(hat.pill, Seat { d: 1mm }, on));";
    let cap = "    let cap = reference(move(box(10mm, 8mm, 1mm), 8mm, -4mm, top + 8mm));
    attach(b3.cap, provide(cap.link, Seat { d: 1mm }, move(cylinder(1mm, 1mm, datum_z()), 8.5mm, -3.5mm, top + 8mm)));";
    std::thread::scope(|s| {
        s.spawn(|| {
            let (order, _) = pod("5.6mm", "1mm", "90deg", "", "pill");
            assert!(order.is_ordered(), "{}", order.detail);
        });
        for (mouth, more, on_it) in [("4mm", "", "pill"), ("5.6mm", hat, "pill, hat")] {
            s.spawn(move || {
                let (order, _) = pod(mouth, "1mm", "90deg", more, on_it);
                assert_eq!(order.outcome, OrderOutcome::Blocked, "{}", order.detail);
                let why = "`pill` (part #6) cannot be put onto its link `b3` (part #5)";
                assert!(order.detail.contains(why), "{}", order.detail);
            });
        }
        s.spawn(|| {
            let (order, _) = pod("4mm", "0mm", "0deg", cap, "pill, cap");
            assert!(order.is_ordered(), "{}", order.detail);
            let at = |m: usize| order.order.iter().position(|&x| x == m);
            assert!(at(6).is_some() && at(6) < at(7), "{:?}", order.order);
        });
    });
}
