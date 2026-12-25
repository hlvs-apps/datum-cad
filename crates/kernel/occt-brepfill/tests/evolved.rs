// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! `BRepOffsetAPI_MakeEvolved` against `oracle/brepfill_evolved.cpp`.

pub mod common;

use common::{Agree, check_valid, compare_shape, count, selected, shape, sub_shape, wire, Tally};
use occt_brepbuilder::make_edge::MakeEdge;
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_brepbuilder2::make_wire::MakeWire;
use occt_brepfill::api::{EvolvedOptions, MakeEvolved};
use occt_brepfill::Result;
use occt_gp::{Ax2, Circ, Dir, Pnt};
use occt_shapediff::read_text;
use occt_topo::brep_tools;
use occt_topo::top_abs::{Orientation, ShapeEnum};
use occt_topo::topods::Iterator as TIterator;
use occt_topo::{Builder, Location, Shape};
use serde_json::Value;

/// OCCT makes the faces in the order of addresses, and all faces of a shell run as the first of them does: which way
/// round changes from run to run, and with round profiles also whether a solid is inside out. Here every shell lies
/// forward, and its faces are turned so that the signed volume below them is not negative.
fn settled(s: &Shape) -> Shape {
    let children = |s: &Shape| {
        let mut it = TIterator::new(s, false, false);
        let mut v = Vec::new();
        while it.more() {
            v.push(it.value().clone());
            it.next();
        }
        v
    };
    let with = |s: &Shape, parts: Vec<Shape>| {
        // The parts are relative to the shape.
        let mut new = s.empty_copied().located(Location::default()).oriented(Orientation::Forward);
        parts.iter().for_each(|p| Builder.add(&new, p).unwrap());
        new.set_closed(s.closed());
        new.set_location(s.location().clone());
        new.oriented(s.orientation())
    };
    let turned = |s: &Shape| with(s, children(s).iter().map(Shape::reversed).collect());
    match s.shape_type() {
        ShapeEnum::Compound => with(s, children(s).iter().map(settled).collect()),
        ShapeEnum::Solid => {
            let shell = |s: Shape| settled(&if s.orientation() == Orientation::Reversed { turned(&s).oriented(Orientation::Forward) } else { s });
            with(s, children(s).into_iter().map(shell).collect())
        }
        ShapeEnum::Shell if occt_gprop::volume_properties(s, false, false).is_ok_and(|g| g.mass() < 0.) => turned(s),
        _ => s.clone(),
    }
}

pub fn run(c: &Value, volume: bool, t: &mut Tally) -> Result<()> {
    let name = c["name"].as_str().unwrap();
    let yes = |k: &str| c[k].as_bool().unwrap();
    let (spine, profile) = (shape(&c["spine"]), wire(&c["profile"]));
    let mk = MakeEvolved::new(&spine, &profile, &EvolvedOptions { axe_prof: yes("axe"), solid: yes("solid"), volume, ..Default::default() })?;
    let mut check = |what: &str, got: &Shape, want: &Value| match want.as_str() {
        Some(w) => t.add(name, what, compare_shape(&format!("{name}.{what}"), got, w)),
        None if got.is_null() => {}
        None => t.fail(name, what, "OCCT has none"),
    };
    if volume {
        check("result", mk.shape(), &c["result"]);
        if !mk.shape().is_null() {
            check_valid(t, name, "result", mk.shape(), &c["valid"]);
        }
        return Ok(());
    }
    let Some(text) = c["result"].as_str() else {
        return Ok(());
    };
    // Along a spline the flat faces have parallels of it as borders. OCCT approximates their curves on the plane, and
    // the flat ones are not valid; here they are the parallels themselves.
    if ["blob-flat", "blob-gutter"].iter().any(|n| name.starts_with(n)) {
        let volume = |s: &Shape| occt_gprop::volume_properties(s, false, false).map(|g| g.mass().abs());
        let (got, want) = (volume(mk.shape())?, volume(&read_text(text).unwrap())?);
        if (got - want).abs() > 1e-6 * want.max(1.) {
            t.fail(name, "volume", &format!("{got}, OCCT {want}"));
        }
        if name.starts_with("blob-flat") {
            check_valid(t, name, "result", mk.shape(), &Value::Bool(true));
        }
        return Ok(());
    }
    match compare_shape(&format!("{name}.result"), mk.shape(), text).0 {
        Agree::Different => check("result", &settled(mk.shape()), &Value::String(brep_tools::write(&settled(&read_text(text).unwrap())))),
        _ => check("result", mk.shape(), &c["result"]),
    }
    check("top", mk.top(), &c["top"]);
    check("bottom", mk.bottom(), &c["bottom"]);
    let parts = |s: &Shape| -> Vec<Shape> {
        let of = |k: ShapeEnum| (1..=count(s, k)).map(|i| sub_shape(s, k, i)).collect::<Vec<_>>();
        [of(ShapeEnum::Edge), of(ShapeEnum::Vertex)].concat()
    };
    let (of_spine, of_profile) = (parts(&spine), parts(&profile));
    let generated: Vec<&[Shape]> = of_spine.iter().flat_map(|s| of_profile.iter().map(|p| mk.generated_shapes(s, p))).collect();
    let counts: Vec<u64> = generated.iter().map(|g| g.len() as u64).collect();
    let wanted: Vec<u64> = c["counts"].as_array().unwrap().iter().map(|n| n.as_u64().unwrap()).collect();
    for (k, i) in [0, (of_spine.len() - 1) * of_profile.len()].into_iter().enumerate() {
        let all = Builder.make_compound();
        for s in generated[i] {
            Builder.add(&all, s)?;
        }
        check(&format!("generated {i}"), &all, &c["generated"][k]);
    }
    if counts != wanted {
        t.fail(name, "history", &format!("{counts:?}, OCCT {wanted:?}"));
    }
    check_valid(t, name, "result", mk.shape(), &c["valid"]);
    Ok(())
}

fn compare(golden: &str, volume: bool) {
    let mut t = Tally::default();
    for c in occt_testkit::golden(golden) {
        let name = c["name"].as_str().unwrap();
        // OCCT makes these with another number of edges or solids in each run.
        let varies = !volume && ["blob-arc-in", "blob-arc-out"].iter().any(|n| name.starts_with(n));
        if varies || !selected(name) {
            continue;
        }
        match (run(&c, volume, &mut t), c.get("error").and_then(Value::as_str)) {
            (Ok(()), None) => {}
            // OCCT cannot join two circles about one centre; `circles_about_one_centre` looks at these.
            (Ok(()), Some(_)) if !volume && name.starts_with("ring-") => {}
            (Ok(()), Some(w)) => t.fail(name, "outcome", &format!("no error, OCCT: {w}")),
            (Err(e), Some(_)) if !e.to_string().contains("NotImplemented") => {}
            // The profile starts on the axis: OCCT makes a cone whose directions are no numbers, and of that an empty
            // compound.
            (Err(e), None) if volume && ["circle-deep", "ring-deep"].iter().any(|n| name.starts_with(n)) && e.to_string().contains("zero norm") => {}
            (Err(e), _) => t.fail(name, "error", &e.to_string()),
        }
    }
    t.print();
    assert!(t.bad.is_empty());
}

#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn every_profile() {
    compare("brepfill_evolved", false);
}

/// The way of BRepFill_AdvancedEvolved.
#[test]
#[ignore = "needs OCCT_GOLDENS"]
fn every_volume() {
    compare("brepfill_evolved_volume", true);
}

/// A ring with the radii 14 and 5 along straight and bent profiles, against the volume that calculus gives.
#[test]
fn circles_about_one_centre() {
    let wire_of = |e: MakeEdge| {
        let mut w = MakeWire::new();
        w.add_edge(e.edge().unwrap()).unwrap();
        w.wire().unwrap().clone()
    };
    let circle = |r: f64| {
        let ax = Ax2::new(Pnt::new(0., 0., 0.), Dir::DZ, Dir::DX).unwrap();
        wire_of(MakeEdge::curve(&MakeEdge::circle(&Circ::new(ax, r).unwrap())).unwrap())
    };
    let spine = make_face_wire(&circle(14.), true).unwrap().1.unwrap();
    Builder.add(&spine, &circle(5.).reversed()).unwrap();
    // The profile goes `s` to the side and `h` up: the section at each height is a ring.
    let area = |s: f64| std::f64::consts::PI * ((14. - s).powi(2) - (5. + s).powi(2));
    for (s, h) in [(2., 3.), (-2., 3.), (-4., 1.), (4., 1.)] {
        let profile = wire_of(MakeEdge::from_points(&Pnt::new(0., 0., 0.), &Pnt::new(0., s, h)).unwrap());
        let mk = MakeEvolved::new(spine.as_shape(), &profile, &EvolvedOptions { solid: true, ..Default::default() }).unwrap();
        let volume = occt_gprop::volume_properties(mk.shape(), false, false).unwrap().mass().abs();
        // Simpson's rule is exact for a polynomial of the second degree.
        let want = h / 6. * (area(0.) + 4. * area(s / 2.) + area(s));
        assert!((volume - want).abs() < 1e-6 * want, "side {s}, height {h}: {volume}, not {want}");
        assert!(occt_check::Analyzer::new(mk.shape(), true).unwrap().is_valid(mk.shape()).unwrap());
    }
}
