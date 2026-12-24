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
/// that of the body (a marker each), and whether the ground part is bought as well.
struct Machine {
    bought_ground: bool,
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
            let whole = match self.bought_ground && *name == self.ground(turned) {
                true => format!("reference({whole})"),
                false => whole,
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
        bought_ground: false,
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
        bought_ground: false,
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
        bought_ground: false,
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
// them is the ground, own or bought, glued, attached or nested, in a mechanism or not; fails_when=one of the ways a part takes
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
            let mut made = machine(&mut draw, room);
            made.bought_ground = draw.one_of(&[true, false]);
            // (What is attached to the ground part is the place the machine stands in.)
            let by = match made.ground(turned) == made.on {
                true => draw.one_of(&["glue", "nest"]),
                false => draw.one_of(&["glue", "attach", "nest"]),
            };
            let what = format!(
                "{kind} {room} {by} {turned} {hinged} {}",
                made.bought_ground
            );
            let ask = move |how| made.source(how, turned, hinged);
            cases.push((what, room, by, ask));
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

// Value: protects=a bought body that sits over a boss of its part goes along with it like one in a pocket of
// it, and one the ground part sits in is named as what may be the place; fails_when=the body with the pocket
// is taken to be on nothing (ORDERED through a collar that is too narrow, #67); why_new=only the second operand
// of a `nest` counted; seam=none
#[test]
fn a_bought_body_is_on_its_part_whichever_of_the_two_has_the_pocket() {
    let over = |machine: &Machine, turned: bool| {
        let nested = machine.source(As::Bought("nest"), turned, false);
        let [lid, servo] =
            ["lid", "servo"].map(|n| format!("provide({n}.k1, Seat {{ d: 1mm }}, k1)"));
        let from = format!("nest({lid}, {servo})");
        assert!(nested.contains(&from), "{nested}");
        nested.replace(&from, &format!("nest({servo}, {lid})"))
    };
    let mut draw = Draw(3);
    for room in [-1.5, 1.5] {
        let found = ordered(&over(&lid(&mut draw, room), false));
        assert_eq!(found, room > 0.0, "{room}");
    }
    let wide = over(&lid(&mut draw, -1.5), true);
    let (order, _) = mounted_by(&wide, OrderSearch::Pruned);
    assert!(order.is_indeterminate(), "{}", order.detail);
    let why = "only without `servo`";
    assert!(order.detail.contains(why), "{}", order.detail);
}

// Value: protects=a bought motor held on the ground part by its own tapped holes is no field: where a part
// does not pass it the order is undecided and names it, where one does the machine is ordered; the table a
// machine is screwed onto goes on last; and a bought panel that the ground part goes through is no wall
// without a word either; fails_when=what the ground part goes into is left out without a word (ORDERED
// through the motor or the panel), or is on the machine from the start (NO-ORDER for a cover under it);
// why_new=the first operand of a bolt has the thread, so a motor cannot be fixed any other way; seam=none;
// no_claim=which of the two a design means
#[test]
fn what_the_ground_part_is_screwed_to_is_not_left_out_without_a_word() {
    // The motor stands on a bracket, screwed on from below. A hood goes over it, whose opening is
    // smaller than the motor or not.
    let hooded = |opening: &str| {
        let main = "    let bores = fuse(move(cylinder(3.4mm, 7mm, z), 40mm, 30mm, -1mm), move(cylinder(3.4mm, 7mm, z), 60mm, 30mm, -1mm));
    let bracket = cut(box(100mm, 60mm, 5mm), bores);
    let taps = fuse(move(cylinder(2.5mm, 7mm, z), 40mm, 30mm, 4mm), move(cylinder(2.5mm, 7mm, z), 60mm, 30mm, 4mm));
    let motor = BODY(cut(fuse(move(cylinder(12mm, 6mm, z), 50mm, 30mm, 11mm), move(box(30mm, 30mm, 20mm), 35mm, 15mm, 17mm),
                              move(box(28mm, 12mm, 6mm), 36mm, 24mm, 5mm)), taps));
    let room = fuse(move(box(40mm, 40mm, 30mm), 30mm, 10mm, 16.5mm), move(cylinder(OPENING, 10mm, z), 50mm, 30mm, 10mm));
    let hood = fuse(cut(move(box(60mm, 50mm, 45mm), 20mm, 5mm, 11.5mm), room), move(box(5mm, 5mm, 6.5mm), 22mm, 7mm, 5mm));
    let leg = move(m, 24mm, 9mm, 5mm);
    glue(provide(bracket.leg, Seat { d: 1mm }, leg), provide(hood.leg, Seat { d: 1mm }, leg));
    let down = rotate(cylinder(3mm, 1mm, z), 1, 0, 0, 180deg);
    let a = move(down, 40mm, 30mm, 5mm);
    let b = move(down, 60mm, 30mm, 5mm);
    bolt(provide(motor.a, Seat { d: 3mm }, a), provide(bracket.a, Seat { d: 3mm }, a), cap_screw(M3, 8));
    bolt(provide(motor.b, Seat { d: 3mm }, b), provide(bracket.b, Seat { d: 3mm }, b), cap_screw(M3, 8));
    emit assembly(bracket, motor, hood);
";
        mounted_by(
            &written(&main.replace("OPENING", opening), true),
            OrderSearch::Pruned,
        )
    };
    let (order, _) = hooded("14mm");
    assert!(order.is_indeterminate(), "{}", order.detail);
    let why = "there is one only without `motor` (part #1), which the ground part is screwed to";
    assert!(order.detail.contains(why), "{}", order.detail);
    let (order, text) = hooded("44mm");
    assert!(order.is_ordered(), "{}", order.detail);
    let said = "1. Place `bracket` (the base). Every way in was checked with `motor` in place";
    assert!(text.starts_with(said), "{text}");
    // The machine stands on a table, screwed to it from above, with a cover inside its rim below.
    let stands = "    let rim = cut(box(60mm, 40mm, 10mm), move(box(40mm, 30mm, 6mm), 15mm, 5mm, -1mm));
    let base = move(cut(rim, move(cylinder(3.4mm, 12mm, z), 7mm, 20mm, -1mm)), 0mm, 0mm, 6mm);
    let cover = move(box(38mm, 28mm, 4mm), 16mm, 6mm, 7mm);
    let under = move(m, 35mm, 20mm, 11mm);
    glue(provide(base.under, Seat { d: 1mm }, under), provide(cover.top, Seat { d: 1mm }, under));
    let table = BODY(cut(move(box(100mm, 80mm, 6mm), -20mm, -20mm, 0mm), move(cylinder(2.5mm, 6mm, z), 7mm, 20mm, 1mm)));
    let foot = move(cylinder(3mm, 1mm, z), 7mm, 20mm, 6mm);
    bolt(provide(table.foot, Seat { d: 3mm }, foot), provide(base.foot, Seat { d: 3mm }, foot), cap_screw(M3, 12));
    emit assembly(base, cover, table);
";
    let (order, text) = mounted_by(&written(stands, true), OrderSearch::Pruned);
    assert_eq!(order.order, [0, 1, 2], "{}", order.detail);
    assert!(text.contains("3. Place `table` on `base`"), "{text}");
    // The neck of the ground part goes through a panel, under a closed hood with a smaller opening.
    let through = "    let base = fuse(box(100mm, 60mm, 5mm), move(cylinder(20mm, 6mm, z), 50mm, 30mm, 5mm), move(cylinder(8mm, 12mm, z), 50mm, 30mm, 11mm));
    let panel = BODY(cut(move(box(30mm, 30mm, 4mm), 35mm, 15mm, 11mm), move(cylinder(8.4mm, 6mm, z), 50mm, 30mm, 10mm)));
    let room = fuse(move(box(40mm, 40mm, 25mm), 30mm, 10mm, 9.5mm), move(cylinder(22mm, 10mm, z), 50mm, 30mm, 3mm));
    let hood = fuse(cut(move(box(60mm, 50mm, 40mm), 20mm, 5mm, 7mm), room), move(box(5mm, 5mm, 2mm), 22mm, 7mm, 5mm));
    let at = move(cylinder(8mm, 1mm, z), 50mm, 30mm, 11mm);
    panel_mount(provide(panel.h, Panel { d: 8mm, t: 4mm }, at), provide(base.h, Panel { d: 8mm, t: 4mm }, at));
    let leg = move(m, 24mm, 9mm, 5mm);
    glue(provide(base.leg, Seat { d: 1mm }, leg), provide(hood.leg, Seat { d: 1mm }, leg));
    emit assembly(base, panel, hood);
";
    let through = format!(
        "struct Panel {{ d: Length, t: Length }}\n{}",
        written(through, true)
    );
    let (order, _) = mounted_by(&through, OrderSearch::Pruned);
    assert!(order.is_indeterminate(), "{}", order.detail);
    let why = "there is one only without `panel` (part #1), which the ground part";
    assert!(order.detail.contains(why), "{}", order.detail);
}

// Value: protects=two parts that are fixed to a bought block on the ground part, and to nothing else, are no
// unit that could go in as one: the block stays; fails_when=the bought block unites them (ORDERED, with a
// path for the pair that nothing holds together); why_new=a bought body was in no state of the search;
// seam=none; no_claim=a pair that is fastened together (cli_rigid_paths)
#[test]
fn a_bought_block_on_the_ground_makes_no_unit_of_two_parts() {
    let cartridge = include_str!("../../datum-cli/tests/fixtures/rigid_paths/cartridge.datum");
    let begin = cartridge.find("    let hole").expect("the frame ends");
    let main = cartridge.find("fn main() {").expect("the design");
    let parts = "    let hole = move(cylinder(1.25mm, 8mm, datum_z()), 0mm, 0mm, 0mm);
    let capsule = cut(move(box(5mm, 2mm, 3.1mm), -2.5mm, -1mm, 1.2mm), hole);
    let pin = move(cylinder(1.1mm, 3.1mm, datum_z()), 0mm, 0mm, 1.2mm);
    let marker = cylinder(1mm, 1mm, datum_z());
    let block = BODY(move(box(1mm, 1mm, 0.15mm), -0.5mm, -0.5mm, 1.02mm));
    let low = move(marker, 0mm, 0mm, 1.02mm);
    let high = move(marker, 0mm, 0mm, 1.2mm);
    glue(provide(frame.seat, Seat { d: 1mm }, low), provide(block.seat, Seat { d: 1mm }, low));
    glue(provide(block.a, Seat { d: 1mm }, high), provide(capsule.a, Seat { d: 1mm }, high));
    glue(provide(block.b, Seat { d: 1mm }, high), provide(pin.b, Seat { d: 1mm }, high));
    emit assembly(frame, capsule, pin, block);
";
    let frame = cartridge[main..begin].replacen("fn main() {\n    process fdm;\n", "", 1);
    let (order, _) = mounted_by(&written(&(frame + parts), true), OrderSearch::Pruned);
    assert_eq!(order.outcome, OrderOutcome::Blocked, "{}", order.detail);
}

// Value: protects=a part that hangs on a bought one goes on after the part that carries that, and the step
// of the carrier says that the bought one was on it when its way in was checked; fails_when=the carrier
// counts as a part nothing hangs on (the horn is mounted in mid-air), or nothing says that the servo comes
// first; why_new=nobody is told to mount a bought part; seam=none
#[test]
fn a_part_on_a_bought_one_goes_on_after_what_carries_both() {
    let main = "    let base = box(80mm, 40mm, 5mm);
    let plate = move(box(30mm, 30mm, 5mm), 5mm, 5mm, 5mm);
    let servo = BODY(move(box(10mm, 10mm, 20mm), 15mm, 15mm, 10mm));
    let horn = move(box(30mm, 6mm, 3mm), 5mm, 17mm, 30mm);
    let a = move(m, 20mm, 20mm, 5mm);
    glue(provide(base.a, Seat { d: 1mm }, a), provide(plate.a, Seat { d: 1mm }, a));
    let b = move(m, 20mm, 20mm, 10mm);
    glue(provide(plate.b, Seat { d: 1mm }, b), provide(servo.b, Seat { d: 1mm }, b));
    let c = move(m, 20mm, 20mm, 30mm);
    glue(provide(servo.c, Seat { d: 1mm }, c), provide(horn.c, Seat { d: 1mm }, c));
    emit assembly(base, plate, horn, servo);
";
    let (order, text) = agreed(main);
    assert_eq!(order.order, [0, 1, 2], "{}", order.detail);
    let said = "moving down (−Z). The way in was checked with `servo` in place: put it there first";
    let step = text.lines().find(|l| l.contains("Bond `plate`"));
    assert!(step.is_some_and(|l| l.contains(said)), "{text}");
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
    let (order, text) = agreed_with_itself(&bought);
    assert!(!order.is_indeterminate(), "{}", order.detail);
    assert_eq!(order.is_ordered(), own, "{}\n{bought}", order.detail);
    (order, text)
}

/// Both searches on `src`, alike.
fn agreed_with_itself(src: &str) -> (InsertionOrder, String) {
    let (order, text) = mounted_by(src, OrderSearch::Pruned);
    let (reference, _) = mounted_by(src, OrderSearch::Exhaustive);
    assert_eq!(
        order, reference,
        "the pruned search diverged from the reference"
    );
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
        main.replace("TOP", top)
    };
    // (What is nested in the board goes along as what is glued to it does.)
    let nested = board("19.5mm").replace("glue(provide(board.servo", "nest(provide(board.servo");
    let (nested, _) = mounted_by(&written(&nested, true), OrderSearch::Pruned);
    assert!(nested.is_ordered(), "{}", nested.detail);
    assert_eq!(
        (nested.maneuvers.len(), &nested.order[..]),
        (1, &[0, 1][..])
    );
    let board = |top: &str| agreed_pruned(&board(top));
    let low = board("19.5mm");
    assert!(low.is_ordered(), "{}", low.detail);
    assert_eq!(low.maneuvers.len(), 1, "{low:#?}");
    assert_eq!(low.order, [0, 1]);
    let high = board("22mm");
    assert_eq!(high.outcome, OrderOutcome::Blocked, "{}", high.detail);
}

// Value: protects=a bought body that was moved aside with its part and turns out to go on later goes on
// where that stands, and is moved home with it; fails_when=the step puts it at its final place while the
// board still stands 3 mm higher, and the last step moves the board alone; why_new=a body was set apart
// before any part was moved; seam=none
#[test]
fn a_bought_body_set_apart_on_a_lifted_board_is_lowered_with_it() {
    // The board has to rise for the key under it, whose bump is in a dent of the board; it leaves through
    // the front, which is too low for the body, and that through the roof.
    let main = "    let walls = fuse(move(box(4mm, 60mm, 40mm), 0mm, 0mm, 0mm), move(box(4mm, 60mm, 40mm), 76mm, 0mm, 0mm), move(box(80mm, 4mm, 40mm), 0mm, 56mm, 0mm),
                     move(box(80mm, 60mm, 4mm), 0mm, 0mm, 36mm), move(box(80mm, 4mm, 14mm), 0mm, 0mm, 26mm));
    let slot = fuse(move(box(10mm, 9mm, 12mm), 72mm, 17.5mm, 8.5mm), move(box(42mm, 4mm, 6mm), 19mm, 20mm, 10mm));
    let holes = fuse(move(box(12mm, 12mm, 10mm), 34mm, 24mm, 33mm), move(cylinder(5mm, 5mm, z), 40mm, 30mm, 10.5mm), slot);
    let frame = cut(fuse(box(80mm, 60mm, 4mm), move(box(40mm, 30mm, 10mm), 20mm, 15mm, 4mm), walls), holes);
    let key = fuse(move(box(36mm, 3.6mm, 3.6mm), 22mm, 20.2mm, 10.2mm), move(box(3mm, 3mm, 4.3mm), 30mm, 20.5mm, 12.8mm));
    let board = cut(fuse(move(box(30mm, 20mm, 5mm), 25mm, 19mm, 14mm), move(cylinder(4mm, 4mm, z), 40mm, 30mm, 11mm)), move(box(4mm, 4mm, 3.6mm), 29.5mm, 20mm, 13.9mm));
    let servo = BODY(move(box(8mm, 8mm, 10mm), 36mm, 26mm, 19mm));
    let a = move(m, 50mm, 22mm, 10.1mm);
    glue(provide(frame.a, Seat { d: 1mm }, a), provide(key.a, Seat { d: 1mm }, a));
    let b = move(m, 40mm, 30mm, 14mm);
    rest(provide(frame.b, Seat { d: 1mm }, b), provide(board.b, Seat { d: 1mm }, b));
    let c = move(m, 40mm, 30mm, 19mm);
    glue(provide(board.c, Seat { d: 1mm }, c), provide(servo.c, Seat { d: 1mm }, c));
    emit assembly(frame, key, board, servo);
";
    let (order, text) = mounted_by(&written(main, true), OrderSearch::Pruned);
    assert_eq!(order.order, [0, 2, 3, 1], "{}", order.detail);
    let moved: Vec<&[usize]> = order.maneuvers.iter().map(|mv| &mv.members[..]).collect();
    assert_eq!(moved, [[2, 3]], "{text}");
    let says = |part: &str, what: &str| {
        let line = text.lines().find(|l| l.contains(part));
        assert!(line.is_some_and(|l| l.contains(what)), "{what}: {text}");
    };
    says("Bond `servo`", "It goes in 3 mm above its final place");
    says("Move ", "`board`, `servo` together 3 mm down");
}

// Value: protects=bought bodies that are bolted to each other come apart where a part between them needs
// it, their bolts taken out first and put in last, as own ones do; and a bolt that becomes one to put in
// has to reach its thread; fails_when=two bought bodies with their bolts are one lump for good (NO-ORDER for
// a shim between them), or they are taken apart past bolts nobody looked at (ORDERED with one that is too
// short); why_new=a bought body was set apart with all that is fixed to it; seam=none
#[test]
fn bought_bodies_come_apart_past_their_own_bolts() {
    let bolts = |a: &str, b: &str, at: &[[&str; 3]], length: u32| -> String {
        let bolt = |(i, [x, y, z]): (usize, &[&str; 3])| {
            format!(
                "    let s{i} = move(cylinder(3mm, 1mm, z), {x}, {y}, {z});
    bolt(provide({a}.s{i}, Seat {{ d: 3mm }}, s{i}), provide({b}.s{i}, Seat {{ d: 3mm }}, s{i}), cap_screw(M3, {length}));\n"
            )
        };
        at.iter().enumerate().map(bolt).collect()
    };
    let shim = "    let plate = move(box(60mm, 60mm, 6mm), -30mm, -30mm, 0mm);
    let taps = fuse(move(cylinder(2.5mm, 12mm, z), 15mm, 15mm, 15mm), move(cylinder(2.5mm, 12mm, z), -15mm, -15mm, 15mm));
    let low = BODY(cut(move(box(40mm, 40mm, 20mm), -20mm, -20mm, 6mm), taps));
    let shim = move(box(20mm, 20mm, 3mm), -10mm, -10mm, 26mm);
    let holes = fuse(move(cylinder(3.4mm, 12mm, z), 15mm, 15mm, 25mm), move(cylinder(3.4mm, 12mm, z), -15mm, -15mm, 25mm));
    let high = BODY(cut(move(box(40mm, 40mm, 7mm), -20mm, -20mm, 26mm), fuse(move(box(20.4mm, 20.4mm, 3.2mm), -10.2mm, -10.2mm, 25.9mm), holes)));
    let a = move(m, 0mm, 0mm, 6mm);
    glue(provide(plate.a, Seat { d: 1mm }, a), provide(low.a, Seat { d: 1mm }, a));
    let b = move(m, 0mm, 0mm, 26mm);
    glue(provide(low.b, Seat { d: 1mm }, b), provide(shim.b, Seat { d: 1mm }, b));
";
    let at = [["15mm", "15mm", "26mm"], ["-15mm", "-15mm", "26mm"]];
    let shim = format!(
        "{shim}{}    emit assembly(plate, low, shim, high);\n",
        bolts("low", "high", &at, 12)
    );
    let (order, text) = agreed(&shim);
    assert_eq!(order.order, [0, 1, 2, 3], "{}", order.detail);
    assert!(
        text.contains("5. Put in 2 x ISO 4762 M3x12 and tighten"),
        "{text}"
    );
    // The cover of `a_bought_body_that_can_go_on_later_does`, the body behind it of two pieces: the upper
    // one alone is too high for the cover.
    let covered = |length: u32| {
        let main = "    let rail = move(box(60mm, 4mm, 20mm), 0mm, 0mm, 4mm);
    let base = fuse(box(60mm, 40mm, 4mm), rail, move(rail, 0mm, 36mm, 0mm), move(box(4mm, 40mm, 20mm), 56mm, 0mm, 4mm),
                    move(box(60mm, 6mm, 3mm), 0mm, 0mm, 20mm), move(box(60mm, 6mm, 3mm), 0mm, 34mm, 20mm));
    let cover = fuse(move(box(15mm, 31mm, 3mm), 40.9mm, 4.5mm, 14mm), move(box(15mm, 3mm, 9.9mm), 40.9mm, 4.5mm, 4.1mm));
    let back = move(rotate(m, 0, 1, 0, 90deg), 55.95mm, 20mm, 15mm);
    glue(provide(base.back, Seat { d: 1mm }, back), provide(cover.back, Seat { d: 1mm }, back));
    let servo = BODY(cut(move(box(12mm, 12mm, 6mm), 12mm, 14mm, 4mm), move(cylinder(2.5mm, 8mm, z), 18mm, 20mm, 4.5mm)));
    let head = BODY(cut(move(box(12mm, 12mm, 8mm), 12mm, 14mm, 10mm), fuse(move(cylinder(3.4mm, 20mm, z), 18mm, 20mm, 5mm), move(cylinder(6.5mm, 10mm, z), 18mm, 20mm, 17mm))));
    let foot = move(m, 14mm, 16mm, 4mm);
    glue(provide(base.servo, Seat { d: 1mm }, foot), provide(servo.foot, Seat { d: 1mm }, foot));
";
        let bolt = bolts("servo", "head", &[["18mm", "20mm", "10mm"]], length);
        format!("{main}{bolt}    emit assembly(base, cover, servo, head);\n")
    };
    let (order, text) = mounted_by(&written(&covered(12), true), OrderSearch::Pruned);
    assert!(order.is_ordered(), "{}", order.detail);
    let step = order.hardware.iter().find(|h| h.members == [2, 3]);
    assert!(
        step.is_some_and(|h| (h.engaged - 5.0).abs() < 1e-4),
        "{order:?}"
    );
    assert!(
        text.contains("Put in 1 x ISO 4762 M3x12 and tighten"),
        "{text}"
    );
    let (order, _) = mounted_by(&written(&covered(6), true), OrderSearch::Pruned);
    assert_eq!(order.outcome, OrderOutcome::Blocked, "{}", order.detail);
    let why = "`ISO 4762 M3x6` does not reach its thread";
    assert!(order.detail.contains(why), "{}", order.detail);
}

// Value: protects=bought bodies that go on in a step of their own are led as far as the last of them has to
// go; fails_when=the way of the first one is measured with the first one alone, so that the others stop
// inside the machine before what they do not pass (a wide foot far below a slot); why_new=a way was as long
// as the body that is on its part from the start needs; seam=none; no_claim=how long a way is
#[test]
fn a_bought_pair_is_led_out_as_far_as_its_second_body_reaches() {
    let mut draw = Draw(11);
    for low in [
        -20.0,
        draw.between(-70.0, -45.0),
        draw.between(-100.0, -70.0),
    ] {
        // The rod hangs in the head, caught there, and its foot far below the base. Up it does not get
        // through the slot; to the open side of that it does.
        let main = format!(
            "    let slot = move(box(5mm, 40mm, 30mm), -2.5mm, -37.5mm, -7mm);
    let base = cut(move(box(60mm, 60mm, 5mm), -30mm, -30mm, -5mm), slot);
    let post = cut(move(box(20mm, 20mm, 20mm), -10mm, -10mm, 0mm), slot);
    let head = BODY(cut(move(box(20mm, 20mm, 10mm), -10mm, -10mm, 20mm), fuse(move(cylinder(8mm, 4mm, z), 0mm, 0mm, 23mm), move(cylinder(4.4mm, 5mm, z), 0mm, 0mm, 19mm))));
    let rod = BODY(fuse(move(cylinder(7.6mm, 3.4mm, z), 0mm, 0mm, 23.3mm), move(cylinder(4mm, {:.4}mm, z), 0mm, 0mm, {low:.4}mm), move(box(12mm, 12mm, 2mm), -6mm, -6mm, {low:.4}mm)));
    let a = move(m, 9mm, 9mm, 0mm);
    glue(provide(base.a, Seat {{ d: 1mm }}, a), provide(post.a, Seat {{ d: 1mm }}, a));
    let b = move(m, 9mm, 9mm, 20mm);
    glue(provide(post.b, Seat {{ d: 1mm }}, b), provide(head.b, Seat {{ d: 1mm }}, b));
    let c = move(rotate(m, 1, 0, 0, 90deg), 0mm, 0mm, 23.3mm);
    glue(provide(head.c, Seat {{ d: 1mm }}, c), provide(rod.c, Seat {{ d: 1mm }}, c));
    emit assembly(base, post, head, rod);
",
            24.0 - low
        );
        let (order, _) = agreed_with_itself(&written(&main, true));
        assert!(order.is_ordered(), "{low}: {}", order.detail);
        let out = order.withdrawals[2].expect("the way of the head");
        assert!(out[1] < -0.99, "{low}: {out:?}");
    }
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
