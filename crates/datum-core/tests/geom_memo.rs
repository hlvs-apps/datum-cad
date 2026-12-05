//! P2 backend geometry memoization, kernel-free (plan W3 perf bullet P2, Outside Voice
//! OV7): the lowering reuses STRUCTURALLY identical unplaced geometry through the
//! backend memo, while the IR — shape ids, assembly membership, connectors, per-instance
//! placement — stays exactly as it is. Exercised on the dependency-free `StubBackend`,
//! whose memo is opt-in (`StubBackend::with_geom_memo`) and whose recorded call sequence
//! shows every reused instance as a `StubNode::MemoInstance`.

use std::collections::BTreeSet;

use datum_core::assembly::{build_graph, solve};
use datum_core::geom::{
    lower_with_placements_with_warnings, GeometryBackend, Lowered, MemoStats, StubBackend, StubNode,
};
use datum_core::ir::{Design, ShapeId, ShapeKind};
use datum_core::pipeline::compile;

/// The committed many-identical-parts fixture (128 glued links by default).
const LINK_CHAIN: &str = include_str!("../../datum-occt/tests/fixtures/link_chain.datum");

/// The fixture with `n` links.
fn chain_source(n: usize) -> String {
    assert!(
        LINK_CHAIN.contains("n: Count = 128"),
        "the fixture's default changed"
    );
    LINK_CHAIN.replace("n: Count = 128", &format!("n: Count = {n}"))
}

fn design_of(src: &str) -> Design {
    let r = compile(src);
    assert!(r.accepted(), "{:#?}", r.diagnostics);
    r.design.expect("an evaluated design")
}

fn lower(design: &Design, b: &mut StubBackend) -> Lowered {
    lower_with_placements_with_warnings(design, b).expect("the design lowers on the stub")
}

fn stats(b: &mut StubBackend) -> MemoStats {
    b.geom_memo().expect("the stub has a memo").stats()
}

fn memo_instances(b: &StubBackend) -> Vec<usize> {
    b.nodes()
        .iter()
        .filter_map(|n| match n {
            StubNode::MemoInstance { slot } => Some(*slot),
            _ => None,
        })
        .collect()
}

/// The union members (link roots) in member order.
fn members(design: &Design) -> Vec<ShapeId> {
    build_graph(design).parts.iter().map(|p| p.shape).collect()
}

#[test]
fn the_stub_memo_is_off_by_default_and_records_the_historical_sequence() {
    let d = design_of(&chain_source(4));
    let mut b = StubBackend::new();
    lower(&d, &mut b);
    assert!(memo_instances(&b).is_empty());
    assert_eq!(stats(&mut b), MemoStats::default());
    assert!(b.memo_nodes().is_empty());
}

#[test]
fn one_hundred_twenty_eight_identical_links_stay_128_members_with_their_own_placements() {
    // OV7: the memo is BACKEND-only. Membership, connectors and placement come from the
    // IR exactly as before; only the kernel work is shared.
    let d = design_of(&chain_source(128));
    let graph = build_graph(&d);
    assert_eq!(graph.parts.len(), 128, "128 members, none merged");
    assert_eq!(graph.edges.len(), 127, "127 glue connectors");
    let solved = solve(&d, &graph);
    assert!(solved.disconnected.is_empty());
    for i in 0..128 {
        let t = solved.placement(i).expect("every link is placed");
        assert_eq!(
            t.trans,
            [20.0 * i as f64, 0.0, 0.0],
            "link {i}: one pitch + gap per link"
        );
    }

    let mut on = StubBackend::with_geom_memo();
    let l_on = lower(&d, &mut on);
    let mut off = StubBackend::new();
    let l_off = lower(&d, &mut off);

    // The same placed members, in the same order, each its own handle.
    let ids_on: Vec<ShapeId> = l_on.placements.iter().map(|(id, _)| *id).collect();
    let ids_off: Vec<ShapeId> = l_off.placements.iter().map(|(id, _)| *id).collect();
    assert_eq!(ids_on, ids_off);
    let member_ids = members(&d);
    for id in &member_ids {
        assert_eq!(
            ids_on.iter().filter(|x| *x == id).count(),
            1,
            "{id:?} placed once"
        );
    }
    let handles: BTreeSet<_> = l_on.placements.iter().map(|(_, h)| *h).collect();
    assert_eq!(
        handles.len(),
        l_on.placements.len(),
        "no two members share a handle"
    );

    // The link geometry is built ONCE: links 2..128 are private copies of link 1's kept
    // shape (its root is a `cut`), each then moved by its own solved transform.
    let s = stats(&mut on);
    assert_eq!(s.fallbacks, 0);
    assert!(s.hits >= 127, "{s:?}");
    let kept_root_slots: BTreeSet<usize> = on
        .memo_nodes()
        .iter()
        .enumerate()
        .filter(|(_, n)| matches!(n, StubNode::Cut { .. }))
        .map(|(i, _)| i)
        .collect();
    let root_instances = memo_instances(&on)
        .into_iter()
        .filter(|slot| kept_root_slots.contains(slot))
        .count();
    assert_eq!(
        root_instances, 127,
        "every link after the first is an instance"
    );
    let placed_members: Vec<_> = l_on
        .placements
        .iter()
        .filter(|(id, _)| member_ids.contains(id))
        .collect();
    assert_eq!(placed_members.len(), 128);
    assert!(
        matches!(on.node(placed_members[0].1), Some(StubNode::Cut { .. })),
        "the ground link is the original build"
    );
    for (k, (_, h)) in placed_members.iter().enumerate().skip(1) {
        match on.node(*h) {
            Some(StubNode::Translate { inner, dx, .. }) => {
                assert!(matches!(
                    on.node(*inner),
                    Some(StubNode::MemoInstance { .. })
                ));
                assert!(*dx > 0.0, "member {k} keeps its own placement");
            }
            other => panic!("member {k}: expected a placed instance, got {other:?}"),
        }
    }
    assert!(
        on.nodes().len() * 4 < off.nodes().len(),
        "far fewer kernel calls: {} vs {}",
        on.nodes().len(),
        off.nodes().len()
    );
    assert_eq!(l_on.warnings, l_off.warnings);
}

#[test]
fn kept_shapes_live_outside_the_arena_so_a_truncate_never_leaves_a_stale_instance() {
    let d = design_of(&chain_source(3));
    let mut b = StubBackend::with_geom_memo();
    let mark = b.arena_mark();
    let first = lower(&d, &mut b);
    let kept = b.memo_nodes().len();
    assert!(kept > 0, "the shared link structure was kept");
    // Release EVERYTHING the first lowering built, including the original link shapes
    // the kept copies were taken from.
    b.arena_truncate(mark).expect("truncate");
    assert!(b.node(first.handle).is_none(), "the old root is stale");
    assert_eq!(
        b.memo_nodes().len(),
        kept,
        "a truncate never touches kept shapes"
    );

    let hits_before = stats(&mut b).hits;
    let second = lower(&d, &mut b);
    assert!(b.node(second.handle).is_some(), "the new root is live");
    for (id, h) in &second.placements {
        assert!(b.node(*h).is_some(), "{id:?}: a live handle");
    }
    let s = stats(&mut b);
    assert_eq!(s.fallbacks, 0);
    assert!(
        s.hits >= hits_before + 3,
        "every link is now an instance: {s:?}"
    );
    // Every instance handed out is a fresh, live arena node (never a released slot).
    for (i, node) in b.nodes().iter().enumerate() {
        if let StubNode::MemoInstance { slot } = node {
            assert!(*slot < kept, "node {i} names a kept slot");
        }
    }

    // A truncate between instances (mark AFTER the memo is warm) is fine too.
    let mark2 = b.arena_mark();
    lower(&d, &mut b);
    b.arena_truncate(mark2).expect("truncate again");
    let third = lower(&d, &mut b);
    assert!(b.node(third.handle).is_some());
    assert_eq!(stats(&mut b).fallbacks, 0);
}

/// Wrap `body` (statements defining `body`) in a two-member glued assembly whose members
/// are two calls of the same function.
fn twin_source(func: &str) -> String {
    format!(
        "struct Pad {{ w: Length }}\n\
         {func}\n\
         fn twins() -> Part {{\n\
             let a = thing();\n\
             let b = thing();\n\
             glue(a.head, b.tail);\n\
             return assembly(a, b);\n\
         }}\n\
         fn main() {{ process fdm; emit twins(); }}\n"
    )
}

const PADS: &str = "provide(body.tail, Pad { w: 2.0mm }, box(2.0mm, 2.0mm, 1.0mm));\n\
                    provide(body.head, Pad { w: 2.0mm }, move(box(2.0mm, 2.0mm, 1.0mm), 40.0mm, 0.0mm, 0.0mm));\n";

/// Kinds of the kept nodes an instance was served from.
fn instanced_kinds(b: &StubBackend) -> Vec<String> {
    memo_instances(b)
        .into_iter()
        .map(|slot| {
            let n = format!("{:?}", b.memo_nodes()[slot]);
            n.split([' ', '{', '(']).next().unwrap_or("").to_string()
        })
        .collect()
}

#[test]
fn a_twin_body_is_one_instance_of_the_other() {
    let src = twin_source(&format!(
        "fn thing() -> Solid {{\n\
             let axis: Axis = datum_z();\n\
             let body = cut(box(30.0mm, 10.0mm, 4.0mm), move(cylinder(3.0mm, 6.0mm, axis), 5.0mm, 5.0mm, -1.0mm));\n\
             {PADS}\
             return body;\n\
         }}"
    ));
    let d = design_of(&src);
    let mut b = StubBackend::with_geom_memo();
    lower(&d, &mut b);
    assert_eq!(
        instanced_kinds(&b),
        vec!["Cut"],
        "the second body is a copy of the first"
    );
}

#[test]
fn a_tool_shared_by_two_bodies_keeps_the_bodies_unshared() {
    // `hole` is ONE shape cut out of both bodies: the bodies' subtrees are not closed, so
    // they are NOT memoized (a copy would drop the kernel sharing a rebuild has). Their
    // identical, unshared boxes still are.
    let src = "struct Pad { w: Length }\n\
        fn twins() -> Part {\n\
            let axis: Axis = datum_z();\n\
            let hole = move(cylinder(3.0mm, 6.0mm, axis), 5.0mm, 5.0mm, -1.0mm);\n\
            let a = cut(box(30.0mm, 10.0mm, 4.0mm), hole);\n\
            let b = cut(box(30.0mm, 10.0mm, 4.0mm), hole);\n\
            provide(a.head, Pad { w: 2.0mm }, move(box(2.0mm, 2.0mm, 1.0mm), 40.0mm, 0.0mm, 0.0mm));\n\
            provide(b.tail, Pad { w: 2.0mm }, box(2.0mm, 2.0mm, 1.0mm));\n\
            glue(a.head, b.tail);\n\
            return assembly(a, b);\n\
        }\n\
        fn main() { process fdm; emit twins(); }\n";
    let d = design_of(src);
    let mut b = StubBackend::with_geom_memo();
    lower(&d, &mut b);
    assert_eq!(
        instanced_kinds(&b),
        vec!["Box"],
        "only the unshared twin box is reused"
    );
    let cuts = b
        .nodes()
        .iter()
        .filter(|n| matches!(n, StubNode::Cut { .. }))
        .count();
    assert_eq!(cuts, 2, "both bodies are cut for real");
}

#[test]
fn cut_opt_subtrees_keep_their_own_warnings() {
    let src = twin_source(&format!(
        "fn thing() -> Solid {{\n
            let body = cut_opt(box(30mm, 10mm, 4mm), move(box(2mm, 2mm, 2mm), 100mm, 0mm, 0mm));
            {PADS} return body;
        }}"
    ));
    let d = design_of(&src);
    let mut b = StubBackend::with_geom_memo();
    let l_on = lower(&d, &mut b);
    let kinds = instanced_kinds(&b);
    assert!(!kinds.iter().any(|k| k == "Cut"), "{kinds:?}");
    let mut off = StubBackend::new();
    let l_off = lower(&d, &mut off);
    assert_eq!(l_on.warnings, l_off.warnings);
}

#[test]
fn different_parameters_never_share() {
    // Each link gets its own pitch: no two link roots are structurally equal.
    let src = chain_source(6).replace(
        "[link() for i in 0..n]",
        "[link(10.0mm + i * 1.0mm) for i in 0..n]",
    );
    let d = design_of(&src);
    let mut b = StubBackend::with_geom_memo();
    lower(&d, &mut b);
    let kinds = instanced_kinds(&b);
    assert!(!kinds.iter().any(|k| k == "Cut"), "{kinds:?}");
}

#[test]
fn every_memoizable_kind_is_a_pure_subtree_function() {
    // Sanity on the fixture IR: the links are `cut` roots over closed subtrees, the
    // members are distinct shapes, and the union stays the assembly root.
    let d = design_of(&chain_source(8));
    let m = members(&d);
    assert_eq!(m.len(), 8);
    assert_eq!(m.iter().collect::<BTreeSet<_>>().len(), 8);
    for id in &m {
        assert!(matches!(d.shapes[id.0].kind, ShapeKind::Cut));
    }
}

// A moved operand invalidates the fuse's geometry key and a wrapper's key, while the
// same operands can be memoized at their identity poses. A placed union is never keyed.
#[test]
fn part_measurement_keys_require_identity_compound_inputs() {
    let source = r#"
        struct Pad { d: Length }
        fn main() {
            let a = box(10mm, 9mm, 4mm);
            let b = box(6mm, 8mm, 4mm);
            let marker = box(1mm, 1mm, 1mm);
            glue(provide(a.head, Pad { d: 1mm }, move(marker, OFFSET, 0mm, 0mm)),
                 provide(b.tail, Pad { d: 1mm }, marker));
            emit move(fuse(a, b), 1mm, 0mm, 0mm);
            emit assembly(a, b);
        }
    "#;
    for (offset, cacheable) in [("0mm", true), ("8mm", false)] {
        let design = design_of(&source.replace("OFFSET", offset));
        let keys = datum_core::geom::part_measurement_digests(&design);
        for shape in &design.shapes {
            match shape.kind {
                ShapeKind::Fuse => assert_eq!(keys[shape.id.0].is_some(), cacheable),
                ShapeKind::Union => assert!(keys[shape.id.0].is_none()),
                ShapeKind::Translate { .. }
                    if matches!(design.shapes[shape.inputs[0].0].kind, ShapeKind::Fuse) =>
                {
                    assert_eq!(keys[shape.id.0].is_some(), cacheable);
                }
                _ => {}
            }
        }
    }
}
