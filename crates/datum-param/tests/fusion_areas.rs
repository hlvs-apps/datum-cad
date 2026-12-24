//! A sketch of several filled areas in the Fusion scripts. Nothing here talks to Fusion:
//! `node_finds_the_areas_in_any_order` runs the script's own `areasOf` against
//! `tests/js/areas.mjs`, a fake of the few Fusion objects it reads. It needs node (22.13 or
//! later) and is run by hand:
//!
//! ```sh
//! cargo test -p datum-param --test fusion_areas -- --ignored
//! ```

mod models;

use datum_param::model::*;
use datum_param::target::{EmitError, EmitOptions, ParamTarget, Scope};
use datum_param::targets::fusion::{set_parameters_script, sync, FusionTarget};
use models::mm;

fn script(m: &ParamModel) -> String {
    let files = FusionTarget
        .emit(m, &EmitOptions::default())
        .expect("emits");
    files[0].contents.clone()
}

// Value: protects=one extrude takes every area of a sketch, by the loops of each, and a sketch
// of one area is still built by the old call; fails_when=the second bar of `II` is a hole of the
// first again; seam=the writer's profile argument; no_claim=Fusion
#[test]
fn an_extrude_names_the_loops_of_every_area() {
    for (m, call) in [
        (models::label_ii(), "areasOf(s0_2, [1, 1])"),
        (models::label_8(), "profileOf(s0_2, 3)"),
        (models::label_ae(), "areasOf(s0_2, [1, 2, 1])"),
        (models::label_at(), "areasOf(s0_2, [1, 2, 2])"),
    ] {
        let ts = script(&m);
        assert!(ts.contains(&format!("s0_2, {call}, '{{depth}}'")), "{call}");
        assert_eq!(ts.contains("function areasOf("), call.starts_with("areas"));
    }
}

// Value: protects=a hole that goes to another area is another structure, so a saved document is
// not taken for up to date; fails_when=the structure masks the loops of the areas;
// seam=sync::structure; no_claim=Fusion
#[test]
fn which_area_has_the_hole_is_structure() {
    let at = script(&models::label_at());
    let other = at.replace("areasOf(s0_2, [1, 2, 2])", "areasOf(s0_2, [2, 1, 2])");
    assert_ne!(at, other);
    assert_ne!(
        sync::structure(&[&at], &[]),
        sync::structure(&[&other], &[])
    );
}

// Value: protects=parameters that bring two areas together are refused before Fusion sees them;
// fails_when=the script is written and Fusion joins or drops areas; seam=set_parameters_script;
// no_claim=a parameter changed by hand in Fusion
#[test]
fn the_parameters_script_refuses_areas_that_would_touch() {
    let set = |ring: f64| {
        let values = [("ring".to_string(), mm(ring))].into();
        set_parameters_script(&models::label_at(), &values, &Scope::Assembly, "at")
    };
    assert!(set(17.0).is_ok());
    // The slotted shape in the ring's hole is 9 mm long: 10 mm clear it, 9 mm touch it.
    assert!(set(12.0).is_ok());
    match set(11.0) {
        Err(EmitError::Options(m)) => {
            assert_eq!(m, "label_at/letter: area 3 touches or overlaps area 2")
        }
        other => panic!("{other:?}"),
    }
}

// Value: protects=the areas are found by the curves the regions share, nested to any depth and
// listed in any order, and a sketch whose regions are others is an error; fails_when=the choice
// reads Fusion's order, or takes a hole or the largest region; why_new=script text alone does
// not show the choice; seam=areasOf as the export writes it, on a fake of the objects it reads;
// no_claim=Fusion's own profiles
#[test]
#[ignore = "needs node (22.13 or later) on PATH"]
fn node_finds_the_areas_in_any_order() {
    let dir = std::path::Path::new(env!("CARGO_TARGET_TMPDIR"));
    let path = dir.join("fusion_areas.ts");
    std::fs::write(&path, script(&models::label_at())).expect("the script");
    let harness = concat!(env!("CARGO_MANIFEST_DIR"), "/tests/js/areas.mjs");
    let out = std::process::Command::new("node")
        .args([harness.as_ref(), path.as_os_str()])
        .output()
        .expect("node runs");
    let text = String::from_utf8_lossy(&out.stdout);
    let errors = String::from_utf8_lossy(&out.stderr);
    assert!(out.status.success(), "{text}\n{errors}");
    println!("{text}");
}
