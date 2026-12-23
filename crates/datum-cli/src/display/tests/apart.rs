//! Pictures of a view with the parts apart, or at a step of the mounting.

use super::*;
use datum_view_proto::{
    Apart, ApartWhy, Arrangement, Explode, MeasureContext, MeasureKind, Measurement, Moved, Pose,
    Standing,
};

/// `state` with the bodies as in `arrangement`.
fn with(state: &ViewState, arrangement: Arrangement) -> ViewState {
    ViewState {
        apart: Some(Box::new(Apart {
            why: ApartWhy::Explode {
                explode: Explode::default(),
                standing: Standing::Proven,
            },
            arrangement,
        })),
        ..state.clone()
    }
}

fn moved(node: u32, pose: Pose) -> Arrangement {
    Arrangement {
        moved: vec![Moved { node, pose }],
        ..Arrangement::default()
    }
}

/// The colour of a picture where the user saw `p` of the scene, by its name in the legend.
fn color_at(seen: &Seen, state: &ViewState, p: [f64; 3]) -> &'static str {
    let size = [seen.canvas.width, seen.canvas.height].map(|s| s as usize);
    let [x, y] = raster::View::new(&state.camera.unwrap(), size)
        .pixel(p)
        .expect("in the picture");
    let hex = seen.canvas.hex_at(x, y);
    match (seen.legend.iter().find(|e| e.hex == hex), hex.as_str()) {
        (Some(e), _) => e.color,
        (None, "#ffffff") => "white",
        (None, "#000000") => "black",
        _ => "?",
    }
}

/// The lid of the covered plate is over its left half, z = 12 to 14.
const ON_LID: [f64; 3] = [-4.0, 3.0, 14.0];

#[test]
fn with_nothing_displaced_the_picture_is_the_same_to_the_byte() {
    let scene = covered_plate(1);
    for (perspective, section) in [(false, None), (true, Some(CUT))] {
        let state = ViewState {
            section,
            ..view(&scene, [0.7, -1.0, 1.1], [900.0, 600.0], perspective)
        };
        let in_place = with(&state, Arrangement::default());
        for picked in ["bore", "lid"] {
            let bytes = |state: &ViewState| {
                let pick = chosen(&scene, named(&scene, picked, 0), PickScope::Feature, state);
                let m = message(vec![pick], state.clone());
                let seen = pictures(&m, &[&scene], true).remove(0);
                assert!(seen.marked.is_empty());
                seen.canvas.png().unwrap()
            };
            assert!(bytes(&state) == bytes(&in_place), "{picked}");
        }
    }
}

/// The click is in the coordinates of the assembled design, the ring where the user clicked.
#[test]
fn a_displaced_part_is_drawn_where_the_user_saw_it() {
    let scene = covered_plate(1);
    let lid = named(&scene, "lid", 0);
    let top = (0u32..)
        .zip(&scene.faces)
        .find(|(_, f)| f.node == lid && f.bbox.min[2] > 13.0)
        .unwrap()
        .0;
    let about = [-7.5, 0.0, 13.0];
    for pose in [
        Pose::shifted([0.0, 0.0, 9.0]),
        // Beside the plate, stood on its edge.
        Pose::about(
            about,
            Pose::turned([0.0, 0.0, 0.5]).turn,
            [-14.0, -12.0, 6.0],
        ),
    ] {
        for perspective in [false, true] {
            // Room for where it goes.
            let mut state = view(&scene, [0.2, -0.6, 1.0], [900.0, 700.0], perspective);
            let camera = state.camera.as_mut().unwrap();
            camera.height *= 2.0;
            camera.eye = std::array::from_fn(|k| 2.0 * camera.eye[k] - camera.target[k]);
            let apart = with(&state, moved(lid, pose));
            let pick = PickContext {
                point: Some(ON_LID),
                face_index: Some(top),
                ..chosen(&scene, lid, PickScope::Part, &apart)
            };
            let m = message(vec![pick], apart.clone());
            for others in [false, true] {
                let seen = pictures(&m, &[&scene], others).remove(0);
                let there = pose.point(ON_LID);
                assert_eq!(color_at(&seen, &apart, there), "red");
                let size = [seen.canvas.width, seen.canvas.height].map(|s| s as usize);
                let eye = raster::View::new(&apart.camera.unwrap(), size);
                assert_eq!(seen.clicked, eye.pixel(there));
                // The plate has stayed.
                let under = color_at(&seen, &apart, [13.0, 13.0, 10.0]);
                assert_eq!(under != "white", others, "{under}");
                assert_eq!((&seen.missing, &seen.uncovered), (&vec![], &vec![]));
            }
        }
    }
}

/// The promise of the pictures holds with the parts apart too: every pixel shows what a click there
/// would hit, and the ring is where the user clicked, though the click is told in the coordinates
/// of the assembled design.
#[test]
fn every_pixel_of_a_displaced_view_shows_what_a_click_there_would_hit() {
    let scene = Arc::new(demo::machine());
    let node = |name: &str| named(&scene, name, 0);
    let mut arrangement = Arrangement {
        moved: vec![
            Moved {
                node: node("wheel"),
                pose: Pose::about(
                    [0.0, 0.0, 50.0],
                    Pose::turned([0.4, 0.2, 0.9]).turn,
                    [10.0, -50.0, 40.0],
                ),
            },
            Moved {
                node: node("base_plate"),
                pose: Pose::shifted([0.0, 0.0, -30.0]),
            },
        ],
        ..Arrangement::default()
    };
    arrangement.moved.sort_by_key(|m| m.node);
    // A picture for each of these takes its time.
    const CLICKS: usize = 2;
    for perspective in [false, true] {
        for (from, size) in [
            ([1.0, -1.0, 1.0], [640.0, 400.0]),
            ([-0.3, -0.9, -0.2], [300.0, 520.0]),
        ] {
            let state = with(&view(&scene, from, size, perspective), arrangement.clone());
            let mut viewer = Viewer::new(&scene, &state);
            viewer.shown.apart = model::Apart::new(&viewer.model, &arrangement);
            let model = raster::Model::new(&scene).standing(&arrangement);
            let pixels = size.map(|s| s as usize);
            let eye = raster::View::new(&state.camera.unwrap(), pixels);
            let shown = model.look(&eye, &vec![Draw::Yes; scene.faces.len()], None);
            let mut clicks = 0;
            for y in (0..pixels[1]).step_by(3) {
                for x in (0..pixels[0]).step_by(3) {
                    let there = viewer.surface([x as f64 + 0.5, y as f64 + 0.5]);
                    let wanted = there.map_or(NOTHING, |(face, _)| face);
                    let here = shown[y * pixels[0] + x];
                    assert_eq!(here, wanted, "{from:?} {perspective} at {x} {y}");
                    let of_wheel = (scene.faces.get(here as usize))
                        .is_some_and(|f| scene.is_below(f.node, node("wheel")));
                    if !of_wheel || (x + y) % 40 != 0 || clicks == CLICKS {
                        continue;
                    }
                    clicks += 1;
                    let at = [x as f64 + 0.5, y as f64 + 0.5];
                    let pick = viewer.click(at, PickScope::Part, &state);
                    let seen =
                        pictures(&message(vec![pick], state.clone()), &[&scene], true).remove(0);
                    let clicked = seen.clicked.unwrap();
                    let scale = 1500.0 / size[0].max(size[1]);
                    for k in 0..2 {
                        // A click near an edge is caught by it, a few points away.
                        let off = (clicked[k] as f64 + 0.5) / scale - at[k];
                        assert!(off.abs() < 12.0, "{at:?} {clicked:?}");
                    }
                }
            }
            assert_eq!(clicks, CLICKS);
        }
    }
}

/// While parts are apart the viewer cuts nothing open, and no line between two of them is where
/// it was measured.
#[test]
fn a_displaced_view_has_no_cut_and_no_measured_line() {
    let scene = covered_plate(1);
    let state = view(&scene, [0.0, 0.0, 1.0], [600.0, 600.0], false);
    let cut = ViewState {
        section: Some(SectionPlane {
            normal: [0.0, 0.0, 1.0],
            offset: 5.0,
        }),
        ..state.clone()
    };
    let up = moved(named(&scene, "lid", 0), Pose::shifted([0.0, 0.0, 5.0]));
    let whole = pictures(&message(vec![], with(&state, up.clone())), &[&scene], false);
    let mut m = message(vec![], with(&cut, up));
    let seen = pictures(&m, &[&scene], false);
    assert!(seen[0].canvas.png().unwrap() == whole[0].canvas.png().unwrap());

    m.measurements.push(MeasureContext {
        generation: 1,
        kind: MeasureKind::Distance,
        shown: "20.00 mm".into(),
        value: 20.0,
        exact: true,
        ends: Vec::new(),
        line: vec![[-10.0, -10.0, 14.0], [10.0, -10.0, 10.0]],
        numbers: Measurement::default(),
        view: Some(state.clone()),
    });
    // So it has a picture of its own, from where it was taken.
    let seen = pictures(&m, &[&scene], false);
    let drawn: Vec<_> = seen.iter().map(|s| s.measured.clone()).collect();
    assert_eq!(drawn, [vec![], vec![0]]);
    // But not from a view with the parts apart.
    m.measurements[0].view = Some(m.view.clone());
    assert_eq!(pictures(&m, &[&scene], false).len(), 1);
}

#[test]
fn a_step_shows_what_is_in_and_what_it_is_about() {
    let scene = covered_plate(1);
    let (plate, lid) = (named(&scene, "plate", 0), named(&scene, "lid", 0));
    let state = view(&scene, [0.0, 0.0, 1.0], [600.0, 600.0], false);
    let before = with(
        &state,
        Arrangement {
            hidden: vec![lid],
            marked: vec![plate],
            ..Arrangement::default()
        },
    );
    let on_plate = [-12.0, -12.0, 10.0];
    let seen = pictures(&message(vec![], before.clone()), &[&scene], false).remove(0);
    assert_eq!(seen.marked, [plate]);
    assert_eq!(
        color_at(&seen, &before, on_plate),
        entry(&seen, "plate").color
    );
    assert!(seen.legend.iter().all(|e| e.node != lid));

    // The lid comes and has the thick line, which takes nothing of it.
    let coming = with(
        &state,
        Arrangement {
            marked: vec![lid],
            ..Arrangement::default()
        },
    );
    let seen = pictures(&message(vec![], coming.clone()), &[&scene], false).remove(0);
    assert_eq!(seen.marked, [lid]);
    let mm = 1500.0 / state.camera.unwrap().height;
    let at = |pixels: f64| color_at(&seen, &coming, [pixels / mm, 3.0, 14.0]);
    let (lids, plates) = (entry(&seen, "lid").color, entry(&seen, "plate").color);
    assert_eq!((at(-4.0), at(1.6), at(8.0)), (lids, "black", plates));

    // What was selected and has not come yet is not hidden by the user.
    for (state, hidden_nodes, why) in [
        (&before, vec![], Why::NotInYet),
        (&before, vec![lid], Why::HiddenByUser),
    ] {
        let state = ViewState {
            hidden_nodes,
            ..state.clone()
        };
        let pick = chosen(&scene, lid, PickScope::Part, &state);
        let seen = pictures(&message(vec![pick], state), &[&scene], true).remove(0);
        assert_eq!(seen.missing, [(0, why)]);
    }
}
