//! Mechanism assemblies with the real kernel (`datum assembly` / `datum export`): the printed
//! screw's thread zone, retention of a hub on its pin, the motion sweep, the mounting
//! instructions written from the verified order, and the grouped export.

use std::process::Command;

fn scratch(name: &str) -> std::path::PathBuf {
    let dir =
        std::env::temp_dir().join(format!("datum_cli_mechanism_{name}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// A link turning on the shoulder of a printed M6 screw screwed into a block.
fn pivot_demo(thread_len: &str) -> String {
    format!(
        r#"
struct Axle {{ d: Length }}
fn main() {{
    process fdm;
    let hole = move(rotate(printed_thread_hole(6mm, 1mm, 8mm), 1, 0, 0, 180deg), 10mm, 10mm, 12mm);
    let block = cut(box(20mm, 20mm, 12mm), hole);
    let thread = printed_thread(6mm, 1mm, {thread_len});
    let shoulder = move(cylinder(7mm, 4.2mm, datum_z()), 0mm, 0mm, -4.2mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -8.2mm), shoulder, thread);
    screw(hole, thread);
    let bore = cylinder(7.4mm, 4mm, datum_z());
    let link = cut(move(box(30mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    pivot(provide(bolt.shoulder, Axle {{ d: 7mm }}, shoulder), provide(link.bore, Axle {{ d: 7.4mm }}, bore));
    let demo = assembly(block, bolt, link);
    emit demo;
}}
"#
    )
}

fn run(args: &[&str]) -> (Option<i32>, String) {
    let out = Command::new(env!("CARGO_BIN_EXE_datum"))
        .args(args)
        .env("NO_COLOR", "1")
        .output()
        .expect("run datum");
    let mut text = String::from_utf8_lossy(&out.stdout).to_string();
    text.push_str(&String::from_utf8_lossy(&out.stderr));
    (out.status.code(), text)
}

fn write(dir: &std::path::Path, name: &str, src: &str) -> String {
    let p = dir.join(name);
    std::fs::write(&p, src).expect("write source");
    p.to_string_lossy().to_string()
}

#[test]
fn a_screwed_link_mounts_in_a_verified_order() {
    let dir = scratch("pivot");
    let f = write(&dir, "pivot.datum", &pivot_demo("5mm"));
    let (code, out) = run(&["assembly", &f]);
    assert_eq!(code, Some(0), "{out}");
    assert!(
        out.contains("screwed in: overlap only inside the thread zone"),
        "{out}"
    );
    assert!(
        out.contains("stopped by part #0") && out.contains("stopped by part #1"),
        "the link is held by the block and the screw head:\n{out}"
    );
    assert!(
        out.contains("Mounting instructions (verified order):"),
        "{out}"
    );
    assert!(out.contains("2. Put `link` in place"), "{out}");
    assert!(
        out.contains("3. Screw `bolt` into `block` (M6 x 1, about 5 turns, until it seats)"),
        "{out}"
    );
    assert!(
        out.contains("`bolt` is also the pivot pin of `link`"),
        "{out}"
    );
    // Its free pivot turns in no sweep (nothing is ranged): said once, never silently.
    assert_eq!(
        out.matches("note: pivot #0 (the pin of `bolt` in the bore of `link`) turns freely and no swept motion turns it").count(),
        1,
        "{out}"
    );
}

#[test]
fn a_thread_running_past_its_blind_hole_collides() {
    let dir = scratch("blind");
    let f = write(&dir, "blind.datum", &pivot_demo("10mm"));
    let (code, out) = run(&["assembly", &f]);
    assert_eq!(code, Some(1), "{out}");
    assert!(out.contains("OUTSIDE the thread zone"), "{out}");
}

/// A lever whose pin (16 mm, 6 mm of it below the plate) turns in a bore of the BASE plate —
/// the pin is on the moving part. `CAP` / `CAP_MEMBER` add a cap glued to a post of the base,
/// 12 mm above the lever: within the 16 mm the pin can rise before it leaves its bore.
const LEVER_ON_BASE: &str = r#"
struct Axle { d: Length }
struct Seat { d: Length }
fn main() {
    process fdm;
    let bore = move(cylinder(7.8mm, 10mm, datum_z()), 10mm, 15mm, 0mm);
    let base = cut(fuse(box(40mm, 30mm, 10mm), move(box(6mm, 30mm, 16mm), 34mm, 0mm, 10mm)), bore);
    let pin = move(cylinder(7mm, 16mm, datum_z()), 0mm, 0mm, -16mm);
    let axle = fuse(move(cylinder(7mm, 0.2mm, datum_z()), 0mm, 0mm, -10mm), pin);
    let lever = fuse(move(box(25mm, 10mm, 4mm), -5mm, -5mm, 0mm), pin);
    pivot(provide(lever.pin, Axle { d: 7mm }, axle), provide(base.bore, Axle { d: 7.8mm }, bore));
    CAP
    let demo = assembly(base, lever CAP_MEMBER);
    emit demo;
}
"#;

// Value: protects=a part whose PIN turns in a bore of the base is proven against sliding off its
// pin both ways, and the slide-off limit is measured for the pin side moving; fails_when=only the
// bore side gets slide-off claims (the free lever passes with no proof), or the pin side's limit
// is the hub's (the captured lever's stop 12 mm up lies past the swapped 10 mm limit and is
// missed); why_new=every pivot so far had its bore on the moving part; seam=none; no_claim=the
// insertion order and the motion sweep
#[test]
fn a_lever_pinned_in_a_base_bore_must_be_stopped_both_ways() {
    let dir = scratch("lever_on_base");
    let free = write(
        &dir,
        "free.datum",
        &LEVER_ON_BASE
            .replace("    CAP\n", "")
            .replace(" CAP_MEMBER", ""),
    );
    let (code, out) = run(&["assembly", &free]);
    assert_eq!(code, Some(1), "{out}");
    assert!(
        out.contains("NOT RETAINED: part #1 on its pin / guide slide-off — nothing stops it from sliding off its pin / guide this way"),
        "nothing holds the lever down on its pin:\n{out}"
    );
    // The E0366 and the loose line say the lever slides off its pin, not that a nest fails.
    assert!(
        out.contains(
            "part #1 can slide off its pin / guide: its `pivot` with part #0 leaves it free to slide \
             along (0.000, 0.000, 1.000) — nothing stops it from sliding off its pin / guide this way"
        ) && out.contains("LOOSE: part #1 (free to slide off its pin / guide)"),
        "{out}"
    );
    assert!(
        out.contains("[E0366]") && !out.contains("in its nest"),
        "{out}"
    );
    let capped = write(
        &dir,
        "capped.datum",
        &LEVER_ON_BASE
            .replace(
                "    CAP\n",
                "    provide(base.cap_seat, Seat { d: 1mm }, move(box(1mm, 1mm, 1mm), 34mm, 0mm, 26mm));
    let cap = box(36mm, 30mm, 4mm);
    glue(base.cap_seat, provide(cap.seat, Seat { d: 1mm }, move(box(1mm, 1mm, 1mm), 30mm, 0mm, 0mm)));
",
            )
            .replace(" CAP_MEMBER", ", cap"),
    );
    let (code, out) = run(&["assembly", &capped]);
    assert!(!out.contains("NOT RETAINED"), "{out}");
    assert!(
        out.contains("RETAINED: part #1 on its pin / guide slide-off — stopped by part #0")
            && out.contains("RETAINED: part #1 on its pin / guide slide-off — stopped by part #2"),
        "the plate holds the lever down, the glued cap holds it on its pin:\n{out}"
    );
    assert_eq!(code, Some(0), "{out}");
}

/// The lever of `LEVER_ON_BASE` with its bore in a BRACKET glued to the base (the left half
/// of the old plate; the base keeps the right half and the post): the pin's partner is the
/// bracket, not the ground. `CAP` / `CAP_MEMBER` add the same cap glued to the post.
const LEVER_IN_BRACKET: &str = r#"
struct Axle { d: Length }
struct Seat { d: Length }
fn main() {
    process fdm;
    let bore = move(cylinder(7.8mm, 10mm, datum_z()), 10mm, 15mm, 0mm);
    let bracket = cut(box(20mm, 30mm, 10mm), bore);
    let base = fuse(move(box(20mm, 30mm, 10mm), 20mm, 0mm, 0mm), move(box(6mm, 30mm, 16mm), 34mm, 0mm, 10mm));
    glue(provide(base.side, Seat { d: 1mm }, move(box(1mm, 1mm, 1mm), 20mm, 0mm, 0mm)), provide(bracket.side, Seat { d: 1mm }, move(box(1mm, 1mm, 1mm), 20mm, 0mm, 0mm)));
    let pin = move(cylinder(7mm, 16mm, datum_z()), 0mm, 0mm, -16mm);
    let axle = fuse(move(cylinder(7mm, 0.2mm, datum_z()), 0mm, 0mm, -10mm), pin);
    let lever = fuse(move(box(25mm, 10mm, 4mm), -5mm, -5mm, 0mm), pin);
    pivot(provide(lever.pin, Axle { d: 7mm }, axle), provide(bracket.bore, Axle { d: 7.8mm }, bore));
    CAP
    let demo = assembly(base, bracket, lever CAP_MEMBER);
    emit demo;
}
"#;

// Value: protects=a part whose PIN turns in a bore of a part glued to the base (not the base
// itself) is proven against sliding off its pin both ways; fails_when=the pin side gets
// slide-off claims only when its partner is member 0, so the lever reaches rank 6 with no
// claim and the free lever passes (exit 0, "no loose parts"); why_new=the pin-side test only
// had its bore in the ground; seam=none; no_claim=a bolted / screwed bracket (the same rigid
// cluster rule) and the insertion order
#[test]
fn a_lever_pinned_in_a_glued_bracket_must_be_stopped_both_ways() {
    let dir = scratch("lever_in_bracket");
    let free = write(
        &dir,
        "free.datum",
        &LEVER_IN_BRACKET
            .replace("    CAP\n", "")
            .replace(" CAP_MEMBER", ""),
    );
    let (code, out) = run(&["assembly", &free]);
    assert_eq!(code, Some(1), "{out}");
    assert!(
        out.contains("NOT RETAINED: part #2 on its pin / guide slide-off — nothing stops it from sliding off its pin / guide this way"),
        "nothing holds the lever down on its pin:\n{out}"
    );
    assert!(out.contains("[E0366]"), "{out}");
    // The E0366 and the loose line say the lever slides off its pin, not that a nest fails.
    assert!(
        out.contains(
            "part #2 can slide off its pin / guide: its `pivot` with part #1 leaves it free to slide \
             along (0.000, 0.000, 1.000) — nothing stops it from sliding off its pin / guide this way"
        ) && out.contains("LOOSE: part #2 (free to slide off its pin / guide)"),
        "{out}"
    );
    assert!(!out.contains("in its nest"), "{out}");
    assert!(!out.contains("no loose parts"), "{out}");
    let capped = write(
        &dir,
        "capped.datum",
        &LEVER_IN_BRACKET
            .replace(
                "    CAP\n",
                "    provide(base.cap_seat, Seat { d: 1mm }, move(box(1mm, 1mm, 1mm), 34mm, 0mm, 26mm));
    let cap = box(36mm, 30mm, 4mm);
    glue(base.cap_seat, provide(cap.seat, Seat { d: 1mm }, move(box(1mm, 1mm, 1mm), 30mm, 0mm, 0mm)));
",
            )
            .replace(" CAP_MEMBER", ", cap"),
    );
    let (code, out) = run(&["assembly", &capped]);
    assert!(!out.contains("NOT RETAINED"), "{out}");
    assert!(
        out.contains("RETAINED: part #2 on its pin / guide slide-off — stopped by part #0")
            && out.contains("RETAINED: part #2 on its pin / guide slide-off — stopped by part #3"),
        "the base holds the lever down, the glued cap holds it on its pin:\n{out}"
    );
    assert!(out.contains("no loose parts"), "{out}");
    // The lever carries the pin and turns in the bracket's bore: each side named by its role.
    assert!(
        out.contains("note: pivot #0 (the pin of `lever` in the bore of `bracket`) turns freely"),
        "{out}"
    );
    assert!(!out.contains("`bracket` on `lever`"), "{out}");
    assert_eq!(code, Some(0), "{out}");
}

/// A printed bolt screwed sideways into a wall, under a roof and over a floor, with a pillar
/// beyond each straight way out (−X, +Y, −Y): once out of its thread it only gets clear along
/// a horizontal diagonal.
const UNDER_THE_ROOF: &str = r#"
fn main() {
    process fdm;
    let hole = rotate(printed_thread_hole(6mm, 1mm, 8mm), 0, 1, 0, 90deg);
    let wall = cut(move(box(10mm, 20mm, 24mm), 0mm, -10mm, -12mm), hole);
    let floor = move(box(90mm, 140mm, 4mm), -70mm, -70mm, -12mm);
    let roof = move(box(40mm, 60mm, 4mm), -30mm, -30mm, 8mm);
    let p_x = move(box(5mm, 20mm, 24mm), -55mm, -10mm, -12mm);
    let p_y = move(box(30mm, 5mm, 24mm), -25mm, 45mm, -12mm);
    let p_my = move(box(30mm, 5mm, 24mm), -25mm, -50mm, -12mm);
    let frame = fuse(floor, wall, roof, p_x, p_y, p_my);
    let thread = printed_thread(6mm, 1mm, 6mm);
    let bolt = fuse(move(extrude(regular_profile(6, 10mm), 4mm, datum_z()), 0mm, 0mm, -4mm), thread);
    screw(hole, thread);
    let demo = assembly(frame, bolt);
    emit demo;
}
"#;

#[test]
fn a_screw_under_a_roof_leaves_along_a_diagonal() {
    let dir = scratch("roof");
    let f = write(&dir, "roof.datum", UNDER_THE_ROOF);
    let (code, out) = run(&["assembly", &f]);
    assert_eq!(code, Some(0), "{out}");
    assert!(
        out.contains("ORDERED: a collision-free insertion order exists"),
        "{out}"
    );
    assert!(
        out.contains("2. Screw `bolt` into `frame` (M6 x 1, about 6 turns, until it seats), moving diagonally toward +X −Y, then 12 mm toward +X into place."),
        "{out}"
    );
}

/// A board set down on a ledge, its peg hanging into a hole of the ledge, under a roof 5 mm
/// above it: no straight or L-shaped way out (the peg holds it sideways, the roof is closer
/// than the board's own thickness + 2 mm) until it is LIFTED off its rest.
const HUNG_BOARD: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let floor = box(60mm, 40mm, 4mm);
    let ledge = cut(move(box(40mm, 30mm, 10mm), 10mm, 5mm, 4mm), move(cylinder(5mm, 4mm, datum_z()), 30mm, 20mm, 10.5mm));
    let p1 = move(box(4mm, 4mm, 19mm), 0mm, 0mm, 4mm);
    let p2 = move(box(4mm, 4mm, 19mm), 56mm, 0mm, 4mm);
    let p3 = move(box(4mm, 4mm, 19mm), 0mm, 36mm, 4mm);
    let p4 = move(box(4mm, 4mm, 19mm), 56mm, 36mm, 4mm);
    let roof = move(box(60mm, 40mm, 4mm), 0mm, 0mm, 23mm);
    let frame = fuse(floor, ledge, p1, p2, p3, p4, roof);
    let peg = move(cylinder(4mm, 3mm, datum_z()), 0mm, 0mm, -3mm);
    let board = fuse(move(box(30mm, 20mm, 4mm), -15mm, -10mm, 0mm), peg);
    rest(provide(frame.seat, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 30mm, 20mm, 14mm)), provide(board.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z())));
    let demo = assembly(frame, board);
    emit demo;
}
"#;

// Value: protects=the insertion search's maneuver (find_maneuver + apply_move + the memo cleared after it) and the mounting text it writes; fails_when=a hung part is not lifted off its rest (a false no-order), or the mounting loses the displaced / 'Move … together' steps; why_new=no test ran a maneuver end to end; seam=none; no_claim=does not pin the ladder rung beyond this design
#[test]
fn a_hung_board_is_lifted_off_its_rest_to_come_out() {
    let dir = scratch("hung");
    let f = write(&dir, "hung.datum", HUNG_BOARD);
    let (code, out) = run(&["assembly", &f]);
    assert_eq!(code, Some(0), "{out}");
    assert!(
        out.contains("ORDERED: a collision-free insertion order exists"),
        "{out}"
    );
    assert!(
        out.contains("insertion order: part #0 (ground) -> part #1"),
        "{out}"
    );
    // It goes in lifted (displaced), then is lowered onto its rest in its own step.
    assert!(
        out.contains("2. Set `board` down on `frame` (it rests there by its weight), moving toward −X. It goes in 3 mm above its final place (it is moved there in a later step)."),
        "{out}"
    );
    assert!(
        out.contains("3. Move `board` together 3 mm down (−Z) until it rests on `frame`."),
        "{out}"
    );
}

/// The OCCT kernel, with `locate` refused when `refuse_locate` (a kernel that cannot move a
/// solid). The sweeps judge their samples on the collision meshes, so only a maneuver's move
/// needs `locate`.
#[cfg(feature = "occt")]
struct MaybeLocate {
    inner: datum_occt::OcctBackend,
    refuse_locate: bool,
}

#[cfg(feature = "occt")]
mod maybe_locate {
    use super::MaybeLocate;
    use datum_core::geom::{
        ArenaMark, BBox, GeometryBackend, GeometryError, GeometryResult, Handle,
    };

    impl GeometryBackend for MaybeLocate {
        fn cylinder(&mut self, d: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cylinder(d, h)
        }
        fn cone(&mut self, base: f64, top: f64, h: f64) -> GeometryResult<Handle> {
            self.inner.cone(base, top, h)
        }
        fn box3(&mut self, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.box3(dx, dy, dz)
        }
        fn cut(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.cut(a, b)
        }
        fn fuse(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.fuse(a, b)
        }
        fn fuse_many(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.fuse_many(parts)
        }
        fn intersect(&mut self, a: Handle, b: Handle) -> GeometryResult<Handle> {
            self.inner.intersect(a, b)
        }
        fn translate(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<Handle> {
            self.inner.translate(h, dx, dy, dz)
        }
        fn rotate(
            &mut self,
            h: Handle,
            ax: f64,
            ay: f64,
            az: f64,
            angle: f64,
        ) -> GeometryResult<Handle> {
            self.inner.rotate(h, ax, ay, az, angle)
        }
        fn rotate_z(&mut self, h: Handle, angle: f64) -> GeometryResult<Handle> {
            self.inner.rotate_z(h, angle)
        }
        fn locate(
            &mut self,
            h: Handle,
            axis: [f64; 3],
            angle: f64,
            trans: [f64; 3],
        ) -> GeometryResult<Handle> {
            if self.refuse_locate {
                return Err(GeometryError::new("scripted: the solid cannot be located"));
            }
            self.inner.locate(h, axis, angle, trans)
        }
        fn compound(&mut self, parts: &[Handle]) -> GeometryResult<Handle> {
            self.inner.compound(parts)
        }
        fn distance(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.distance(a, b)
        }
        fn separation(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.separation(a, b)
        }
        fn common_volume(&mut self, a: Handle, b: Handle) -> GeometryResult<f64> {
            self.inner.common_volume(a, b)
        }
        fn volume(&mut self, h: Handle) -> GeometryResult<f64> {
            self.inner.volume(h)
        }
        fn bounding_extent(&mut self, h: Handle, dx: f64, dy: f64, dz: f64) -> GeometryResult<f64> {
            self.inner.bounding_extent(h, dx, dy, dz)
        }
        fn measure_bbox(&mut self, h: Handle) -> GeometryResult<BBox> {
            self.inner.measure_bbox(h)
        }
        fn collision_mesh(&mut self, h: Handle) -> Option<datum_core::collide::MeshInstance> {
            self.inner.collision_mesh(h)
        }
        fn arena_mark(&self) -> ArenaMark {
            self.inner.arena_mark()
        }
        fn arena_truncate(&mut self, mark: ArenaMark) -> GeometryResult<()> {
            self.inner.arena_truncate(mark)
        }
        fn write_step(&mut self, h: Handle, p: &std::path::Path) -> GeometryResult<()> {
            self.inner.write_step(h, p)
        }
        fn write_stl(&mut self, h: Handle, p: &std::path::Path, d: f64) -> GeometryResult<usize> {
            self.inner.write_stl(h, p, d)
        }
    }
}

// Value: protects=a maneuver the kernel cannot apply makes the insertion order INDETERMINATE
// (never "no order", never ordered); fails_when=find_maneuver's Err (a trial move that could
// not be applied) is read as "no maneuver", so the hung board reads BLOCKED with a confident
// no-order, or the unapplied move is dropped silently; why_new=no test drove the unapplied
// maneuver outcome; seam=none; no_claim=the main loop's own apply_move failure (the trial
// applies the same move first) and the mounting text
#[cfg(feature = "occt")]
#[test]
fn a_maneuver_the_kernel_cannot_apply_leaves_the_order_indeterminate() {
    use datum_core::insertion::{solve_order_with_search, OrderOutcome, OrderSearch};
    assert!(
        datum_core::collide::enabled(),
        "the sweeps must judge on the collision meshes (unset DATUM_MESH_COLLISION): only then is the maneuver the one move that needs `locate`"
    );
    let design = datum_core::pipeline::compile(HUNG_BOARD)
        .design
        .expect("the hung board compiles");
    let graph = datum_core::assembly::build_graph(&design);
    let solved = datum_core::assembly::solve(&design, &graph);
    // The order is searched on the check view, as `datum assembly` does.
    let view = datum_core::mechanism::check_view(&design);
    let order = |refuse_locate: bool| {
        let mut backend = MaybeLocate {
            inner: datum_occt::OcctBackend::new(),
            refuse_locate,
        };
        solve_order_with_search(
            &view,
            &graph,
            &solved,
            &mut backend,
            &[],
            OrderSearch::Pruned,
        )
    };
    // The wrapper forwards everything the search needs: with `locate` the board is lifted.
    let ok = order(false);
    assert_eq!(ok.outcome, OrderOutcome::Ordered, "{}", ok.detail);
    assert_eq!(ok.maneuvers.len(), 1, "{:?}", ok.maneuvers);
    // Without it the lift cannot be applied: not known, never a confident "no order".
    let refused = order(true);
    assert_eq!(
        refused.outcome,
        OrderOutcome::Indeterminate,
        "{}",
        refused.detail
    );
    assert!(
        refused.detail.starts_with(
            "insertion order is indeterminate: parts #1 could only come out after a maneuver that \
             could not be applied (a maneuver could not be tried: moving #1 by "
        ),
        "{}",
        refused.detail
    );
    assert!(
        refused.detail.ends_with(
            "failed: scripted: the solid cannot be located); not silently reported as assemblable"
        ),
        "{}",
        refused.detail
    );
    assert_eq!(refused.order, vec![0]);
    assert_eq!(refused.blocked, vec![1]);
    assert!(refused.maneuvers.is_empty(), "{:?}", refused.maneuvers);
}

/// A block set down on the floor of a closed frame, a board resting on it with the block's
/// pin in its hole. Neither comes out as it sits (the pin locks both sideways, the roof and
/// the walls keep the board in); only the opening in the front wall below the board's level
/// lets a part out. Lifting the board frees the BLOCK under it (out through the opening);
/// then the board drops and leaves the same way.
const UNDER_THE_BOARD: &str = r#"
struct S { d: Length }
fn main() {
    process fdm;
    let floor = box(60mm, 50mm, 4mm);
    let wl = move(box(5mm, 50mm, 30mm), 0mm, 0mm, 4mm);
    let wr = move(box(5mm, 50mm, 30mm), 55mm, 0mm, 4mm);
    let wb = move(box(60mm, 5mm, 30mm), 0mm, 0mm, 4mm);
    let lip = move(box(60mm, 5mm, 18.5mm), 0mm, 45mm, 15.5mm);
    let roof = move(box(60mm, 50mm, 4mm), 0mm, 0mm, 34mm);
    let frame = fuse(floor, wl, wr, wb, lip, roof);
    let pin = move(cylinder(4mm, 3mm, datum_z()), 0mm, 0mm, 8mm);
    let block = fuse(move(box(20mm, 25mm, 8mm), -10mm, -12.5mm, 0mm), pin);
    let board = cut(move(box(40mm, 30mm, 4mm), -20mm, -15mm, 0mm), move(cylinder(5mm, 6mm, datum_z()), 0mm, 0mm, -1mm));
    rest(provide(frame.seat, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 30mm, 22.5mm, 4mm)), provide(block.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z())));
    rest(provide(block.top, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 0mm, 0mm, 8mm)), provide(board.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z())));
    let demo = assembly(frame, block, board);
    emit demo;
}
"#;

// Value: protects=a maneuver that frees a part OTHER than the moved one is found; fails_when=find_maneuver tests only the moved cluster's members after each trial move, so lifting the board never counts as freeing the block under it (a false no-order); why_new=no test needed a maneuver whose freed part is not the moved one; seam=none; no_claim=does not pin the search's run time
#[test]
fn lifting_a_board_frees_the_block_under_it() {
    let dir = scratch("under");
    let f = write(&dir, "under.datum", UNDER_THE_BOARD);
    let (code, out) = run(&["assembly", &f]);
    assert_eq!(code, Some(0), "{out}");
    assert!(
        out.contains("insertion order: part #0 (ground) -> part #2 -> part #1"),
        "{out}"
    );
    // The board goes in first, held lifted until the block is under it (step 3), then is
    // lowered onto the block in its own step.
    assert!(
        out.contains("2. Put `board` in place, moving toward −Y, then 6 mm up (+Z) into place, and hold it there: nothing holds it until step 3. It goes in 3 mm above its final place (it is moved there in a later step)."),
        "{out}"
    );
    assert!(
        out.contains(
            "3. Set `block` down on `frame` (it rests there by its weight), moving toward −Y."
        ),
        "{out}"
    );
    // `rest(block.top, board.foot)`: the board rests on the block, never the other way.
    assert!(out.contains("`board` now also rests on `block`"), "{out}");
    assert!(!out.contains("`block` now also rests on `board`"), "{out}");
    assert!(
        out.contains("4. Move `board` together 3 mm down (−Z) until it rests on `block`."),
        "{out}"
    );
}

/// A LEGACY design (no printed screw, no mechanism joint): a plate nested on a post that
/// stands in a through hole of the frame, over a block nested on the floor, its left end
/// under a shelf. The post drops out through its hole; then the plate (up: the shelf; down:
/// the block) and the block (up: the plate) are trapped — only a hand move of the loose
/// plate sideways would free them.
const LEGACY_HAND_MOVE: &str = r#"
struct S { d: Length }
fn main() {
    let floor = box(80mm, 40mm, 4mm);
    let wall = box(4mm, 40mm, 40mm);
    let shelf = move(box(20mm, 40mm, 4mm), 4mm, 0mm, 30mm);
    let frame = cut(fuse(floor, wall, shelf), move(cylinder(8.4mm, 4mm, datum_z()), 55mm, 20mm, 0mm));
    let post = cylinder(8mm, 20mm, datum_z());
    let plate = box(50mm, 20mm, 4mm);
    let block = box(20mm, 20mm, 10mm);
    nest(provide(frame.hole, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 55mm, 20mm, 0mm)), provide(post.foot, S { d: 1mm }, cylinder(1mm, 0.2mm, datum_z())));
    nest(provide(post.top, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 0mm, 0mm, 20mm)), provide(plate.foot, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 45mm, 10mm, 0mm)));
    nest(provide(frame.seat, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 36mm, 20mm, 4mm)), provide(block.foot, S { d: 1mm }, move(cylinder(1mm, 0.2mm, datum_z()), 10mm, 10mm, 0mm)));
    let demo = assembly(frame, block, post, plate);
    emit demo;
}
"#;

// A located assembly can also use a hand move. Rigid paths found by the solver
// must appear in mounting instructions even for designs without mechanism joints.
#[test]
fn a_located_assembly_reports_the_hand_path_it_found() {
    let dir = scratch("legacy_move");
    let f = write(&dir, "legacy.datum", LEGACY_HAND_MOVE);
    let (code, out) = run(&["assembly", &f]);
    // The independent nest-retention check still rejects the design.
    assert_eq!(code, Some(1), "{out}");
    assert!(
        out.contains("ORDERED: a collision-free insertion order"),
        "{out}"
    );
    assert!(out.contains("Guide `plate` through these poses"), "{out}");
}

const FOURBAR: &str = r#"
struct Pin { d: Length }
fn crank() -> (Solid, Solid, Solid) {
    let bore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let pin = move(rotate(cylinder(6mm, 4mm, datum_z()), 0, 0, 1, -90deg), 30mm, 0mm, 4mm);
    let bar = cut(move(box(40mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    return (fuse(bar, pin), bore, pin);
}
fn main() {
    process fdm;
    let pin1 = rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg);
    let pin2 = move(rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg), 40mm, 0mm, 0mm);
    let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2, POST);
    let (k1, b1, p1) = crank();
    let (k2, b2, p2) = crank();
    let c1 = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let c2 = move(cylinder(6.4mm, 5mm, datum_z()), 40mm, 0mm, -0.5mm);
    let koppel = cut(cut(move(box(50mm, 10mm, 4mm), -5mm, -5mm, 0mm), c1), c2);
    pivot(provide(base.pin1, Pin { d: 6mm }, pin1), provide(k1.bore, Pin { d: 6.4mm }, b1), -30deg, 60deg);
    pivot(provide(base.pin2, Pin { d: 6mm }, pin2), provide(k2.bore, Pin { d: 6.4mm }, b2));
    pivot(provide(k1.pin, Pin { d: 6mm }, p1), provide(koppel.b1, Pin { d: 6.4mm }, c1));
    pivot(provide(k2.pin, Pin { d: 6mm }, p2), provide(koppel.b2, Pin { d: 6.4mm }, c2));
    let linkage = assembly(base, k1, k2, koppel);
    emit linkage;
}
"#;

#[test]
fn the_motion_sweep_finds_a_collision_inside_the_range() {
    let dir = scratch("motion");
    // Free over its range.
    let clear = write(&dir, "clear.datum", &FOURBAR.replace(", POST", ""));
    let (_, out) = run(&["assembly", &clear]);
    assert!(
        out.contains("PASS: motion of pivot #0 from -30.00° to 60.00°"),
        "{out}"
    );
    // Its three free pivots turn with the swept crank (the loop drives them): no note.
    assert!(!out.contains("note: pivot #"), "{out}");
    // A post the crank only reaches at about 45°.
    let post = write(
        &dir,
        "post.datum",
        &FOURBAR.replace("POST", "move(box(4mm, 4mm, 12mm), -27mm, 16mm, 0mm)"),
    );
    let (code, out) = run(&["assembly", &post]);
    assert_eq!(code, Some(1), "{out}");
    assert!(out.contains("FAIL: motion of pivot #0"), "{out}");
    assert!(out.contains("collide at driver"), "{out}");
}

/// The four-bar with every hub held: a cap glued on each pin's top keeps the hub on it, so
/// nothing is loose, nothing collides and the order is found — only the MOTION can fail.
/// `RANGE2` is the second crank's range (or nothing), `COUPLER2` where the coupler's second
/// bore sits (40 mm: a parallelogram).
const CAPPED_FOURBAR: &str = r#"
struct Pin { d: Length }
struct Cap { d: Length }
fn crank() -> (Solid, Solid, Solid, Solid) {
    let bore = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let pin = move(rotate(cylinder(6mm, 5mm, datum_z()), 0, 0, 1, -90deg), 30mm, 0mm, 4mm);
    let top = move(cylinder(6mm, 0.2mm, datum_z()), 30mm, 0mm, 9mm);
    let bar = cut(move(box(40mm, 10mm, 4mm), -5mm, -5mm, 0mm), bore);
    return (fuse(bar, pin), bore, pin, top);
}
fn main() {
    process fdm;
    let pin1 = rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg);
    let pin2 = move(rotate(cylinder(6mm, 9mm, datum_z()), 0, 0, 1, 90deg), 40mm, 0mm, 0mm);
    let top1 = move(cylinder(6mm, 0.2mm, datum_z()), 0mm, 0mm, 9mm);
    let top2 = move(cylinder(6mm, 0.2mm, datum_z()), 40mm, 0mm, 9mm);
    let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2);
    let (k1, b1, p1, t1) = crank();
    let (k2, b2, p2, t2) = crank();
    let c1 = move(cylinder(6.4mm, 5mm, datum_z()), 0mm, 0mm, -0.5mm);
    let c2 = move(cylinder(6.4mm, 5mm, datum_z()), COUPLER2, 0mm, -0.5mm);
    let koppel = cut(cut(move(box(50mm, 10mm, 4mm), -5mm, -5mm, 0mm), c1), c2);
    let a1 = cylinder(10mm, 1mm, datum_z());
    let a2 = cylinder(10mm, 1mm, datum_z());
    let a3 = cylinder(10mm, 1mm, datum_z());
    let a4 = cylinder(10mm, 1mm, datum_z());
    pivot(provide(base.pin1, Pin { d: 6mm }, pin1), provide(k1.bore, Pin { d: 6.4mm }, b1), -30deg, 60deg);
    pivot(provide(base.pin2, Pin { d: 6mm }, pin2), provide(k2.bore, Pin { d: 6.4mm }, b2)RANGE2);
    pivot(provide(k1.pin, Pin { d: 6mm }, p1), provide(koppel.b1, Pin { d: 6.4mm }, c1));
    pivot(provide(k2.pin, Pin { d: 6mm }, p2), provide(koppel.b2, Pin { d: 6.4mm }, c2));
    glue(provide(base.top1, Cap { d: 6mm }, top1), provide(a1.bottom, Cap { d: 6mm }, a1));
    glue(provide(base.top2, Cap { d: 6mm }, top2), provide(a2.bottom, Cap { d: 6mm }, a2));
    glue(provide(k1.top, Cap { d: 6mm }, t1), provide(a3.bottom, Cap { d: 6mm }, a3));
    glue(provide(k2.top, Cap { d: 6mm }, t2), provide(a4.bottom, Cap { d: 6mm }, a4));
    let linkage = assembly(base, k1, k2, koppel, a1, a2, a3, a4);
    emit linkage;
}
"#;

fn capped_fourbar(range2: &str, coupler2: &str) -> String {
    CAPPED_FOURBAR
        .replace("RANGE2", range2)
        .replace("COUPLER2", coupler2)
}

// Value: protects=a ranged joint the swept driver pushes out of its range fails `datum assembly`; fails_when=the sweep stops checking the joints it moves (or the CLI stops printing / exiting on it); why_new=no CLI test drove a coupled ranged joint out of its range; seam=none; no_claim=does not check the driver value of the first violation beyond the range end
#[test]
fn a_coupled_joint_pushed_past_its_range_fails_the_motion() {
    let dir = scratch("coupled");
    // The second crank turns with the first: wide enough, the mechanism passes.
    let wide = write(
        &dir,
        "wide.datum",
        &capped_fourbar(", -40deg, 70deg", "40mm"),
    );
    let (code, out) = run(&["assembly", &wide]);
    assert_eq!(code, Some(0), "{out}");
    assert!(
        out.contains("PASS: motion of pivot #0 from -30.00° to 60.00°"),
        "{out}"
    );
    assert!(out.contains("2 joint(s) moving with it"), "{out}");
    // Ranged −10°..10°, the first crank's −30° takes it out of its range.
    let narrow = write(
        &dir,
        "narrow.datum",
        &capped_fourbar(", -10deg, 10deg", "40mm"),
    );
    let (code, out) = run(&["assembly", &narrow]);
    assert_eq!(code, Some(1), "{out}");
    assert!(
        out.contains("FAIL: motion of pivot #0 from -30.00° to 60.00°"),
        "{out}"
    );
    assert!(
        out.contains("FAIL: pivot #1 leaves its range at driver -30.00° (it reaches -30.00°)"),
        "{out}"
    );
    assert!(
        out.contains("error: the mechanism's motion fails"),
        "the motion alone fails it:\n{out}"
    );
    assert!(
        out.contains("no loose parts") && out.contains("0 colliding"),
        "{out}"
    );
}

// Value: protects=a loop the driver cannot close at the end of its range fails `datum assembly`; fails_when=the sweep drops the samples whose loops do not close (or the CLI stops reporting them); why_new=no CLI test swept a loop that opens inside the range; seam=none; no_claim=does not pin where exactly between samples the loop opens
#[test]
fn a_loop_that_cannot_close_at_the_range_end_fails_the_motion() {
    let dir = scratch("open_loop");
    // A coupler 35 mm between its bores on cranks 40 mm apart closes at the modeled pose
    // but not once the first crank turns past about 46°.
    let f = write(&dir, "open.datum", &capped_fourbar("", "35mm"));
    let (code, out) = run(&["assembly", &f]);
    assert_eq!(code, Some(1), "{out}");
    assert!(
        out.contains("FAIL: motion of pivot #0 from -30.00° to 60.00°"),
        "{out}"
    );
    assert!(
        out.contains("FAIL: the loops do not close at driver 60.00°"),
        "{out}"
    );
    assert!(
        !out.contains("the loops do not close at driver 40.00°"),
        "{out}"
    );
    assert!(
        out.contains("error: the mechanism's motion fails"),
        "the motion alone fails it:\n{out}"
    );
    assert!(
        out.contains("no loose parts") && out.contains("0 colliding"),
        "{out}"
    );
}

#[test]
fn the_export_writes_the_global_step_and_each_distinct_part_once() {
    let dir = scratch("export");
    let f = write(&dir, "linkage.datum", &FOURBAR.replace(", POST", ""));
    let outdir = dir.join("out");
    let (code, out) = run(&["export", &f, "-o", outdir.to_str().unwrap()]);
    assert_eq!(code, Some(0), "{out}");
    assert!(
        out.contains("part `k1` × 2"),
        "the two identical cranks are one file:\n{out}"
    );
    assert!(out.contains("assembly `linkage`"), "{out}");
    assert!(outdir.join("linkage.step").exists());
    assert!(!outdir.join("k2.step").exists());
}

// Value: protects=a maneuver trial seeded with the pair verdicts known at the stall finds exactly what an unseeded trial finds — and a pair with a member the trial moved is judged again, never carried over; fails_when=some_withdrawable carries the stall verdict of a pair whose member the trial moved (or whose candidate the move changed), so lifting the board leaves the block under it "blocked by the board" (UNDER_THE_BOARD) or the lifted board still "on its peg" (HUNG_BOARD) and the seeded search finds no maneuver or another one; why_new=the trials' seeding (find_maneuver's `known`) had no test against unseeded trials; seam=solve_order_with_unseeded_trials (the pruned search with `known = None`); no_claim=does not compare run times, nor the exhaustive reference (on UNDER_THE_BOARD it differs by its documented unmeasurable-sample rule)
#[cfg(feature = "occt")]
#[test]
fn a_seeded_maneuver_trial_finds_what_an_unseeded_one_finds() {
    use datum_core::insertion::{
        solve_order_with_search, solve_order_with_unseeded_trials, OrderOutcome, OrderSearch,
    };
    for (name, src) in [
        // The lifted board comes out itself: the moved member's pairs are judged again.
        ("hung board", HUNG_BOARD),
        // Lifting the board frees the block: the pair block / board has the moved board.
        ("under the board", UNDER_THE_BOARD),
    ] {
        let design = datum_core::pipeline::compile(src)
            .design
            .expect("the fixture compiles");
        let graph = datum_core::assembly::build_graph(&design);
        let solved = datum_core::assembly::solve(&design, &graph);
        let view = datum_core::mechanism::check_view(&design);
        let mut backend = datum_occt::OcctBackend::new();
        let seeded = solve_order_with_search(
            &view,
            &graph,
            &solved,
            &mut backend,
            &[],
            OrderSearch::Pruned,
        );
        let mut backend = datum_occt::OcctBackend::new();
        let unseeded = solve_order_with_unseeded_trials(&view, &graph, &solved, &mut backend, &[]);
        assert_eq!(
            seeded.outcome,
            OrderOutcome::Ordered,
            "{name}: {}",
            seeded.detail
        );
        assert!(!seeded.maneuvers.is_empty(), "{name}: a maneuver is needed");
        assert_eq!(
            seeded, unseeded,
            "{name}: the seeded trials must find what the unseeded ones find"
        );
    }
}

/// `datum assembly` on `src`: the exit code, the report, and the steps of its mounting
/// instructions.
fn mounted(name: &str, src: &str) -> (Option<i32>, String, Vec<String>) {
    let dir = scratch(name);
    let path = write(&dir, "design.datum", src);
    let (code, out) = run(&["assembly", &path]);
    let steps = out
        .lines()
        .skip_while(|l| !l.starts_with("Mounting instructions"))
        .skip(1)
        .take_while(|l| l.starts_with(|c: char| c.is_ascii_digit()))
        .map(str::to_string)
        .collect();
    (code, out, steps)
}

// Value: protects=the bolts are steps of the mounting instructions, with size and count: the same
// bolts of the same two parts one step, other bolts one of their own, and equal bolts two steps
// when one of them has to wait for another part, each said to be where it is; fails_when=a
// bolted part is mounted without a word of its bolts, or the count joins bolts that do not
// follow each other; why_new=there were no steps for bolts; seam=none; no_claim=bolts with a
// washer of another size.
#[test]
fn bolts_are_steps_with_size_and_count() {
    let mixed = include_str!("fixtures/hardware/mixed_bolts.datum");
    let (code, out, steps) = mounted("bolt_steps", mixed);
    assert_eq!(code, Some(0), "{out}");
    assert_eq!(
        steps,
        [
            "1. Place `frame` (the base).",
            "2. Place `lid` on `frame`, moving down (−Z).",
            "3. Put in 4 x ISO 4762 M4x12 and tighten: they hold `lid` to `frame` and go in down (−Z).",
            "4. Put in 1 x ISO 4762 M3x10 and tighten: it holds `lid` to `frame` and goes in down (−Z).",
        ],
    );
    let waits = include_str!("fixtures/hardware/one_bolt_waits.datum");
    let (code, out, steps) = mounted("bolt_waits", waits);
    assert_eq!(code, Some(0), "{out}");
    let put_in: Vec<(usize, &String)> = steps
        .iter()
        .enumerate()
        .filter(|(_, s)| s.contains("Put in 1 x ISO 4762 M4x10 and tighten"))
        .collect();
    let slide = steps.iter().position(|s| s.contains("Bond `slide`"));
    let [(first, a), (second, b)] = put_in[..] else {
        panic!("two steps: {steps:#?}");
    };
    assert!(Some(first) < slide && slide < Some(second), "{steps:#?}");
    assert!(a.contains("at (-15, 0, 0) mm"), "{a}");
    assert!(b.contains("at (15, 0, 0) mm"), "{b}");
    // Washers are named with their bolt.
    let washers = mixed.replace("cap_screw(M4, 12))", "cap_screw(M4, 12), plain_washer(M4))");
    let (code, out, steps) = mounted("washer_steps", &washers);
    assert_eq!(code, Some(0), "{out}");
    assert!(
        steps[2].starts_with("3. Put in 4 x ISO 4762 M4x12, each with ISO 7089"),
        "{steps:#?}"
    );
}

// Value: protects=a panel nut goes in by a way of its own: through the block's side window and up
// against the panel, before the part that is screwed into it; with the window closed it cannot
// go in at all; fails_when=a nut may only move along its axis (the window design is rejected),
// or is not looked at (the closed one is accepted); why_new=it was not; seam=none;
// no_claim=turning the part while the nut is held.
#[test]
fn a_panel_nut_goes_in_through_its_window() {
    let example = include_str!("../../../examples/panel_mount_nut.datum");
    let (code, out, steps) = mounted("panel_nut", example);
    assert_eq!(code, Some(0), "{out}");
    let nut = steps
        .iter()
        .position(|s| s.contains("Put the nut `socket nut` in its place behind `block`"))
        .unwrap_or_else(|| panic!("no step for the nut: {out}"));
    assert!(
        steps[nut].contains("moving toward −X, then 1 mm up (+Z)")
            && steps[nut].contains(&format!("until `socket` is in (step {})", nut + 2)),
        "{steps:#?}"
    );
    assert!(steps[nut + 1].contains("Mount `socket` through `block`, into its nut"));
    // The window closed: a room without a way in.
    let window = "bx(0.0mm, 51.0mm, -18.5mm, 18.5mm, top - plate_t - room_h, top - plate_t)";
    let closed = "bx(0.0mm, 18.0mm, -5.0mm, 5.0mm, top - plate_t - room_h, top - plate_t)";
    assert!(example.contains(window), "the example changed");
    let (code, out, _) = mounted("panel_nut_closed", &example.replace(window, closed));
    assert_eq!(code, Some(1), "{out}");
    assert!(
        out.contains("`socket nut` cannot be put in: `block` (part #0) is in its way"),
        "{out}"
    );
    // No body below the panel in the way: the nut comes from behind, after the part.
    let open = example
        .replace(
            "top - plate_t - room_h), 0.0mm));",
            "top - plate_t - room_h), 0.0mm));",
        )
        .replace(
            "move(cylinder(31.5mm, 22.0mm, z), 0.0mm, 0.0mm, -1.0mm)",
            "move(cylinder(38.0mm, 23.0mm, z), 0.0mm, 0.0mm, -1.0mm)",
        );
    let (code, out, steps) = mounted("panel_nut_open", &open);
    assert_eq!(code, Some(0), "{out}");
    assert!(
        steps
            .last()
            .is_some_and(|s| s.contains("Turn the nut `socket nut` onto `socket`")
                && s.contains("moving up (+Z)")),
        "{steps:#?}"
    );
}
