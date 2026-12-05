//! Which side of a pivot proves it cannot slide off (kernel-free): the slide-off claims of
//! each joint are made ONCE — by the hub whenever it holds on its pin, by the pin part only
//! when its bore is in a part held through it (the ground, a bracket glued to the base).

use datum_core::assembly::{build_graph, loose_parts, solve, ClaimKind};
use datum_core::pipeline::compile;

/// A parallelogram four-bar: cranks on ground pins at (0,0) and (40,0), a coupler on their
/// far pins — every pivot's two sides reach ground independently except the cranks' own.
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
    let base = fuse(move(box(60mm, 20mm, 3mm), -10mm, -10mm, -3mm), pin1, pin2);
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

/// A lever whose PIN turns in a bore of the base (the ground).
const LEVER_ON_BASE: &str = r#"
struct Axle { d: Length }
fn main() {
    process fdm;
    let bore = move(cylinder(7.8mm, 10mm, datum_z()), 10mm, 15mm, 0mm);
    let base = cut(box(40mm, 30mm, 10mm), bore);
    let pin = move(cylinder(7mm, 16mm, datum_z()), 0mm, 0mm, -16mm);
    let axle = fuse(move(cylinder(7mm, 0.2mm, datum_z()), 0mm, 0mm, -10mm), pin);
    let lever = fuse(move(box(25mm, 10mm, 4mm), -5mm, -5mm, 0mm), pin);
    pivot(provide(lever.pin, Axle { d: 7mm }, axle), provide(base.bore, Axle { d: 7.8mm }, bore));
    let demo = assembly(base, lever);
    emit demo;
}
"#;

/// Every member's slide-off claims as `(member, connector)`, once per joint side.
fn slide_off_claims(src: &str) -> Vec<(usize, usize)> {
    let design = compile(src).design.expect("the design compiles");
    let graph = build_graph(&design);
    let solved = solve(&design, &graph);
    let mut out: Vec<(usize, usize)> = loose_parts(&design, &graph, &solved)
        .loose
        .iter()
        .flat_map(|lp| {
            lp.claims
                .iter()
                .filter(|c| c.kind == ClaimKind::Axial)
                .map(move |c| (lp.member, c.connector))
        })
        .collect();
    out.dedup();
    out
}

// Value: protects=each pivot's slide-off is proven once, from the hub, when both sides reach ground independently; fails_when=the pin side gets slide-off claims whenever its partner holds without it, so a crank of the four-bar also proves the coupler's pivot from its pin (a second, stricter probe, and its own E0366 / LOOSE line when unstopped); why_new=the pin-side tests only had the bore in the ground or a bracket held through the pin part; seam=none; no_claim=the kernel probes themselves (cli_mechanism)
#[test]
fn a_joint_whose_sides_both_reach_ground_is_proven_from_the_hub_only() {
    // Members: base 0, k1 1, k2 2, koppel 3; connectors: base/k1 0, base/k2 1, k1/koppel 2,
    // k2/koppel 3. Each crank proves its hub on the base pin; the coupler proves its two
    // hubs on the crank pins — and no crank proves the coupler's pivots from its pin.
    assert_eq!(
        slide_off_claims(FOURBAR),
        vec![(1, 0), (2, 1), (3, 2), (3, 3)]
    );
    // A pin in a bore of the ground: the bore side is never analysed, the pin side proves it.
    assert_eq!(slide_off_claims(LEVER_ON_BASE), vec![(1, 0)]);
}
