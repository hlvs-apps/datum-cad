//! The pictures of what the user saw, against the viewer's own code: its camera and its picking
//! are compiled in here from `datum-view`, so a pixel of a picture can be asked what a click
//! there would have hit.

#[allow(dead_code)]
#[path = "../../../datum-view/src/viewport/bvh.rs"]
mod bvh;
#[allow(dead_code)]
#[path = "../../../datum-view/src/viewport/camera.rs"]
mod camera;
#[path = "../../../datum-view/examples/viewport/demo.rs"]
mod demo;
#[allow(dead_code)]
#[path = "../../../datum-view/src/viewport/exact.rs"]
mod exact;
#[allow(dead_code)]
#[path = "../../../datum-view/src/viewport/math.rs"]
mod math;
#[allow(dead_code)]
#[path = "../../../datum-view/src/viewport/model.rs"]
mod model;
#[allow(dead_code)]
#[path = "../../../datum-view/src/viewport/pick.rs"]
mod pick;
#[allow(dead_code)]
#[path = "../../../datum-view/src/viewport/section.rs"]
mod section;

mod apart;

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

use datum_view_proto::{
    NodeRole, PickContext, PickScope, Scene, SectionPlane, ViewState, ViewerMessage,
};

use self::demo::{Builder, Outline, Place};
use super::paint::NOTHING;
use super::raster::{self, Draw};
use super::user_view::{draw, moments, Entry, NoPicture, Owner, Seen, Why};

/// As in `viewport/mod.rs`, for `pick.rs`.
#[derive(Clone, Copy, Debug)]
pub struct Hit {
    pub face: u32,
    pub node: u32,
    pub point: [f64; 3],
    #[allow(dead_code)]
    pub snap: Snap,
    #[allow(dead_code)]
    pub cut: bool,
}

#[derive(Clone, Copy, Debug)]
#[allow(dead_code)]
pub enum Snap {
    Corner([f64; 3]),
    Edge(u32),
    Face(u32),
}

const CUT: SectionPlane = SectionPlane {
    normal: [0.0, -1.0, 0.0],
    offset: 0.0,
};

/// The viewer as the user has it.
struct Viewer {
    model: model::Model,
    shown: model::Shown,
    section: Option<section::Section>,
    view: camera::View,
    size: [f64; 2],
}

impl Viewer {
    fn new(scene: &Arc<Scene>, state: &ViewState) -> Viewer {
        let model = model::Model::new(scene.clone());
        let hidden: BTreeSet<u32> = state.hidden_nodes.iter().copied().collect();
        let shown = model::Shown::new(&model, &hidden, state.section.as_ref());
        Viewer {
            section: section::Section::new(&model, &shown),
            view: camera::View::from_camera(&state.camera.unwrap()).unwrap(),
            size: state.size,
            shown,
            model,
        }
    }

    fn picker(&self) -> pick::Picker<'_> {
        pick::Picker {
            model: &self.model,
            shown: &self.shown,
            section: self.section.as_ref(),
            view: &self.view,
            size: self.size,
        }
    }

    /// The face under a place of the view and whether it is a cut surface there.
    fn surface(&self, at: [f64; 2]) -> Option<(u32, bool)> {
        let ray = self.view.ray(at, self.size);
        let hit = self.picker().surface(&ray)?;
        Some((hit.face, hit.cut))
    }

    /// A click, as the app makes a pick of it.
    fn click(&self, at: [f64; 2], scope: PickScope, state: &ViewState) -> PickContext {
        let hit = self.picker().pick(at).expect("the click hits something");
        PickContext {
            scope,
            face: self.model.scene.faces.get(hit.face as usize).cloned(),
            point: Some(hit.point),
            face_index: Some(hit.face),
            ..chosen(&self.model.scene, hit.node, scope, state)
        }
    }
}

/// A pick made in the tree.
fn chosen(scene: &Scene, node: u32, scope: PickScope, state: &ViewState) -> PickContext {
    PickContext {
        generation: scene.generation,
        scope,
        path: Vec::new(),
        face: None,
        point: None,
        node,
        face_index: None,
        view: Some(state.clone()),
    }
}

/// Everything of the scene in the picture, seen from `from`.
fn view(scene: &Scene, from: [f64; 3], size: [f64; 2], perspective: bool) -> ViewState {
    let mut view = camera::View {
        perspective,
        ..camera::View::default()
    }
    .looking_from(from);
    let corners: Vec<_> = (scene.mesh.positions.iter())
        .map(|p| p.map(f64::from))
        .collect();
    view.frame(&corners, size, Default::default());
    ViewState {
        generation: scene.generation,
        camera: Some(view.to_camera()),
        size,
        ..ViewState::default()
    }
}

fn message(picks: Vec<PickContext>, view: ViewState) -> ViewerMessage {
    ViewerMessage {
        client_id: "a".into(),
        text: "this".into(),
        picks,
        measurements: vec![],
        parameters: vec![],
        view,
    }
}

fn pictures(m: &ViewerMessage, scenes: &[&Arc<Scene>], others: bool) -> Vec<Seen> {
    let scenes: BTreeMap<u64, Arc<Scene>> = (scenes.iter())
        .map(|s| (s.generation, (*s).clone()))
        .collect();
    (draw(m, &scenes, others, 0..moments(m).len())
        .pictures
        .into_iter())
    .map(|p| p.expect("a picture"))
    .collect()
}

fn named(scene: &Scene, name: &str, nth: usize) -> u32 {
    (0u32..)
        .zip(&scene.nodes)
        .filter(|(_, n)| n.name == name)
        .nth(nth)
        .unwrap()
        .0
}

fn entry<'a>(seen: &'a Seen, name: &str) -> &'a Entry {
    (seen.legend.iter())
        .find(|e| e.owner != Owner::Cut && seen.scene.nodes[e.node as usize].name == name)
        .unwrap_or_else(|| panic!("no {name} in the legend"))
}

/// A plate with a bore through its middle, 30 x 30 x 10, and a lid over its left half.
fn covered_plate(generation: u64) -> Arc<Scene> {
    let mut b = Builder::default();
    let top = b.node(None, NodeRole::Group, "box", "assembly");
    if generation > 1 {
        // In the next build every node has another number.
        b.node(Some(top), NodeRole::Part, "label", "box");
    }
    let part = b.node(Some(top), NodeRole::Part, "plate", "cut");
    let mut within = part;
    if generation > 2 {
        // And in the one after it the body has one more cut around it.
        within = b.node(Some(part), NodeRole::Feature, "slotted", "cut");
    }
    let body = b.node(Some(within), NodeRole::Feature, "body", "box");
    let bore = b.node(Some(part), NodeRole::Feature, "bore", "bore_hole");
    let outline = Outline::polygon(&[[-15., -15.], [15., -15.], [15., 15.], [-15., 15.]]);
    let hole = Outline::circle([-7.0, 0.0], 4.0);
    let place = Place::at(0.0, 0.0, 0.0);
    b.extrude(body, place, &outline, &[(bore, hole)], [0.0, 10.0]);
    let lid = b.node(Some(top), NodeRole::Part, "lid", "box");
    b.block_in(lid, [-15.0, -15.0, 12.0], [0.0, 15.0, 14.0]);
    let mut scene = b.finish("");
    scene.generation = generation;
    Arc::new(scene)
}

/// The promise of the whole feature: the picture shows at every pixel what the user would have
/// clicked there.
#[test]
fn every_pixel_shows_what_a_click_there_would_hit() {
    let scene = Arc::new(demo::machine());
    let wheel = named(&scene, "wheel", 0);
    let slanted = SectionPlane {
        normal: [0.6, -0.8, 0.0],
        offset: 3.0,
    };
    // Exactly on the top of the base plate, and on the feet of the blocks that stand on it.
    let on_face = |z| SectionPlane {
        normal: [0.0, 0.0, 1.0],
        offset: z,
    };
    let (mut cuts_seen, mut borders) = (0, 0);
    for perspective in [false, true] {
        for (from, size) in [
            ([1.0, -1.0, 1.0], [640.0, 400.0]),
            ([-0.3, -0.9, -0.2], [300.0, 520.0]),
            ([0.0, 0.0, 1.0], [410.0, 410.0]),
        ] {
            for (cut, hidden) in [
                (None, vec![]),
                (None, vec![wheel]),
                (Some(CUT), vec![]),
                (Some(slanted), vec![wheel]),
                (Some(on_face(12.0)), vec![]),
                (Some(on_face(22.0)), vec![]),
            ] {
                let mut state = view(&scene, from, size, perspective);
                state.section = cut;
                state.hidden_nodes = hidden.clone();
                // Near enough that the model is cut off on all sides.
                if perspective {
                    let c = state.camera.as_mut().unwrap();
                    c.height *= 0.5;
                    c.eye = std::array::from_fn(|i| 0.5 * (c.eye[i] + c.target[i]));
                }
                let viewer = Viewer::new(&scene, &state);
                let model = raster::Model::new(&scene);
                let pixels = size.map(|s| s as usize);
                let eye = raster::View::new(&state.camera.unwrap(), pixels);
                let is_hidden = |n: u32| hidden.iter().any(|h| scene.is_below(n, *h));
                let drawn: Vec<Draw> = (scene.faces.iter())
                    .map(|f| {
                        if is_hidden(f.node) {
                            Draw::No
                        } else {
                            Draw::Yes
                        }
                    })
                    .collect();
                let shown = model.look(&eye, &drawn, state.section.as_ref());
                let mut wrong = Vec::new();
                for y in (0..pixels[1]).step_by(3) {
                    for x in (0..pixels[0]).step_by(3) {
                        let there = viewer.surface([x as f64 + 0.5, y as f64 + 0.5]);
                        let wanted = match there {
                            None => NOTHING,
                            Some((face, false)) => face,
                            Some((face, true)) => {
                                cuts_seen += 1;
                                let body = model.body[scene.faces[face as usize].node as usize];
                                scene.faces.len() as u32 + body
                            }
                        };
                        let here = shown[y * pixels[0] + x];
                        if here == wanted {
                            continue;
                        }
                        // On the outline of a cut, where its material meets a face, the two take a
                        // hair differently.
                        let border = there.is_some_and(|(face, _)| {
                            let body = model.body[scene.faces[face as usize].node as usize];
                            here == scene.faces.len() as u32 + body || here == face
                        });
                        if border {
                            borders += 1;
                        } else {
                            wrong.push((x, y, here, wanted));
                        }
                    }
                }
                assert!(
                    wrong.is_empty(),
                    "{from:?} {cut:?} perspective {perspective}: {} wrong, {:?}",
                    wrong.len(),
                    &wrong[..wrong.len().min(8)]
                );
            }
        }
    }
    assert!(cuts_seen > 10_000 && borders <= 3, "{cuts_seen} {borders}");
}

/// Two clicks from two sides: a picture each, of what was seen then, with both things in their
/// colours in both, and the clicked pixel in the colour of what was clicked.
#[test]
fn every_pick_gets_its_own_picture_and_keeps_its_colour() {
    let scene = covered_plate(1);
    let bore = named(&scene, "bore", 0);
    for perspective in [false, true] {
        for size in [[900.0, 500.0], [400.0, 700.0]] {
            let first = view(&scene, [0.6, -0.5, -1.0], size, perspective);
            let second = view(&scene, [-0.4, -1.0, 1.2], size, perspective);
            let at = |state: &ViewState, p| {
                let viewer = Viewer::new(&scene, state);
                (viewer.view.project(p, size).unwrap(), viewer)
            };
            let (p, viewer) = at(&first, [-9.8, 2.83, 1.0]);
            let one = viewer.click(p, PickScope::Feature, &first);
            assert_eq!(one.node, bore);
            let (q, viewer) = at(&second, [-9.0, 3.0, 14.0]);
            let two = viewer.click(q, PickScope::Part, &second);
            let m = message(vec![one, two], second.clone());
            for others in [false, true] {
                let seen = pictures(&m, &[&scene], others);
                assert_eq!(seen.len(), 2);
                for (picture, (clicked, color)) in seen.iter().zip([(p, "red"), (q, "blue")]) {
                    let canvas = &picture.canvas;
                    let long = canvas.width.max(canvas.height);
                    assert_eq!(
                        (long, size[0] > size[1]),
                        (1500, canvas.width > canvas.height)
                    );
                    let [x, y] = picture.clicked.unwrap();
                    let scale = 1500.0 / size[0].max(size[1]);
                    for (at, there) in [x, y].into_iter().zip(clicked) {
                        assert!(
                            (at as f64 + 0.5 - there * scale).abs() <= 1.01,
                            "{at} {there}"
                        );
                    }
                    let hex = |name: &str| {
                        let e = picture.legend.iter().find(|e| e.color == name);
                        e.map(|e| e.hex.clone())
                    };
                    assert_eq!(Some(canvas.hex_at(x, y)), hex(color));
                    assert_eq!(picture.on_cut_of, None);
                }
                // The bore is behind the plate in the second picture, the lid is in both.
                assert_eq!(entry(&seen[0], "bore").color, "red");
                assert_eq!(entry(&seen[0], "lid").color, "blue");
                assert_eq!(entry(&seen[1], "lid").color, "blue");
                assert_eq!(entry(&seen[0], "body").color, entry(&seen[1], "body").color);
                assert!(entry(&seen[0], "body").color.starts_with("light"));
                assert!(seen
                    .iter()
                    .flat_map(|s| &s.legend)
                    .all(|e| e.same_color_as.is_empty()));
            }
        }
    }
}

/// The default leaves out what was not picked, and then says what the user could not see.
#[test]
fn other_parts_are_drawn_only_when_asked_for() {
    let scene = covered_plate(1);
    let above = view(&scene, [0.0, 0.0, 1.0], [600.0, 600.0], false);
    let (bore, lid) = (named(&scene, "bore", 0), named(&scene, "lid", 0));
    // Through the lid, in the tree.
    let pick = chosen(&scene, named(&scene, "body", 0), PickScope::Feature, &above);
    let m = message(
        vec![pick, chosen(&scene, bore, PickScope::Feature, &above)],
        above.clone(),
    );
    let slanted = view(&scene, [-0.5, 0.0, 1.0], [600.0, 600.0], false);
    let hidden = ViewState {
        hidden_nodes: vec![lid],
        ..slanted.clone()
    };
    let alone = pictures(&m, &[&scene], false);
    let names = |s: &Seen| -> Vec<String> {
        let name = |e: &Entry| scene.nodes[e.node as usize].name.clone();
        s.legend.iter().map(name).collect()
    };
    assert_eq!(names(&alone[0]), ["body"]);
    let all = pictures(&m, &[&scene], true);
    assert_eq!(names(&all[0]), ["body", "lid"]);
    assert_eq!(entry(&all[0], "lid").color, "gray");
    assert_eq!(all[0].clicked, None);

    // Seen at a slant, a wall of the bore comes out, but for the user the lid was over it.
    let pick = |state: &ViewState| chosen(&scene, bore, PickScope::Feature, state);
    let m = message(vec![pick(&slanted)], slanted.clone());
    let seen = pictures(&m, &[&scene], false).remove(0);
    assert_eq!(
        (seen.missing, seen.uncovered),
        (vec![], vec![(0, Why::Behind(vec![lid]))])
    );
    let seen = pictures(&m, &[&scene], true).remove(0);
    let behind = Why::Behind(vec![lid, named(&scene, "body", 0)]);
    assert_eq!((seen.missing, seen.uncovered), (vec![(0, behind)], vec![]));
    let m = message(vec![pick(&hidden)], hidden.clone());
    let seen = pictures(&m, &[&scene], true).remove(0);
    assert_eq!((&seen.missing, &seen.uncovered), (&vec![], &vec![]));
    assert_eq!(
        names(&seen),
        ["bore", "body"],
        "what is hidden stays hidden"
    );
}

/// Why something is not there, each with its own reason.
#[test]
fn a_pick_that_cannot_be_seen_says_why() {
    let scene = covered_plate(1);
    let node = |name: &str| named(&scene, name, 0);
    let state = view(&scene, [0.0, 0.0, 1.0], [600.0, 600.0], false);
    let why = |name: &str, state: ViewState, others: bool| {
        let m = message(
            vec![chosen(&scene, node(name), PickScope::Part, &state)],
            state,
        );
        pictures(&m, &[&scene], others).remove(0).missing
    };
    assert_eq!(why("lid", state.clone(), false), []);
    let hidden = ViewState {
        hidden_nodes: vec![node("lid")],
        ..state.clone()
    };
    assert_eq!(why("lid", hidden, false), [(0, Why::HiddenByUser)]);
    let cut = ViewState {
        section: Some(SectionPlane {
            normal: [0.0, 0.0, 1.0],
            offset: 5.0,
        }),
        ..state.clone()
    };
    assert_eq!(why("lid", cut, true), [(0, Why::CutAway)]);
    let mut beside = state.clone();
    let camera = beside.camera.as_mut().unwrap();
    for p in [&mut camera.eye, &mut camera.target] {
        p[0] += 500.0;
    }
    assert_eq!(why("lid", beside, true), [(0, Why::OutsideTheView)]);
    assert_eq!(why("bore", state.clone(), false), [(0, Why::EdgeOn)]);
    let below = view(&scene, [0.5, 0.0, 1.0], [600.0, 600.0], false);
    let behind = why("bore", below, true);
    assert_eq!(behind, [(0, Why::Behind(vec![node("lid"), node("body")]))]);

    // The same thing twice, and a step with its only face.
    let twice = vec![chosen(&scene, node("lid"), PickScope::Part, &state); 2];
    let seen = pictures(&message(twice, state), &[&scene], false);
    assert_eq!(seen[1].missing, [(1, Why::Same(0))]);
}

/// A part, a step in it and a face of that step are three things with three colours.
#[test]
fn the_innermost_pick_has_the_colour() {
    let scene = covered_plate(1);
    let node = |name: &str| named(&scene, name, 0);
    let state = view(&scene, [1.0, -1.0, 1.0], [800.0, 600.0], false);
    let viewer = Viewer::new(&scene, &state);
    let top = viewer.view.project([8.0, 0.0, 10.0], state.size).unwrap();
    let face = viewer.click(top, PickScope::Face, &state);
    let step = chosen(&scene, node("body"), PickScope::Feature, &state);
    let part = chosen(&scene, node("plate"), PickScope::Part, &state);
    let seen = pictures(
        &message(vec![part, step, face], state.clone()),
        &[&scene],
        false,
    );
    let colors: Vec<_> = (seen[2].legend.iter())
        .map(|e| (e.owner, e.color))
        .collect();
    // What is left of the plate is its bore.
    assert_eq!(
        colors,
        [
            (Owner::Pick(0), "red"),
            (Owner::Pick(1), "blue"),
            (Owner::Pick(2), "green")
        ]
    );
    let [x, y] = seen[2].clicked.unwrap();
    assert_eq!(seen[2].canvas.hex_at(x, y), seen[2].legend[2].hex);

    // A group is everything in it, its cut surfaces too.
    let cut = ViewState {
        section: Some(CUT),
        ..state
    };
    let group = chosen(&scene, node("box"), PickScope::Part, &cut);
    let seen = pictures(&message(vec![group], cut), &[&scene], true).remove(0);
    assert_eq!(seen.legend.len(), 1);
    assert_eq!((seen.legend[0].owner, seen.cut.len()), (Owner::Pick(0), 2));
}

/// Of the rows with pixels of this colour, the one with the fewest side by side.
fn narrowest_row(seen: &Seen, hex: &str) -> usize {
    let (width, height) = (seen.canvas.width as usize, seen.canvas.height as usize);
    (0..height)
        .map(|y| {
            let (mut run, mut most) = (0, 0);
            for x in 0..width {
                let is = seen.canvas.hex_at(x, y) == hex;
                run = if is { run + 1 } else { 0 };
                most = most.max(run);
            }
            most
        })
        .filter(|n| *n > 0)
        .min()
        .unwrap_or(0)
}

/// A groove of 0.3 mm in a plate of 300: one or two pixels of a picture, and all of them next to
/// a border. It is there in its colour all the same, and wide enough to be found.
#[test]
fn a_thin_pick_is_not_lost_among_the_borders() {
    let mut b = Builder::default();
    let part = b.node(None, NodeRole::Part, "plate", "cut");
    let body = b.node(Some(part), NodeRole::Feature, "body", "box");
    let groove = b.node(Some(part), NodeRole::Feature, "groove", "box");
    b.block_in(body, [-150.0, -150.0, 0.0], [-0.15, 150.0, 10.0]);
    b.block_in(body, [0.15, -150.0, 0.0], [150.0, 150.0, 10.0]);
    b.block_in(groove, [-0.15, -150.0, 0.0], [0.15, 150.0, 8.0]);
    let scene = Arc::new(b.finish(""));
    let floor = (0u32..)
        .zip(&scene.faces)
        .find(|(_, f)| f.node == groove && f.bbox.min[2] > 7.0);
    for (from, size) in [
        ([0.0, 0.0, 1.0], [1012.0, 700.0]),
        ([0.0, 0.0, 1.0], [2400.0, 1600.0]),
        ([0.3, -1.0, 2.0], [1012.0, 700.0]),
    ] {
        let state = view(&scene, from, size, false);
        let step = chosen(&scene, groove, PickScope::Feature, &state);
        let face = PickContext {
            scope: PickScope::Face,
            face_index: Some(floor.unwrap().0),
            ..step.clone()
        };
        let part = chosen(&scene, part, PickScope::Part, &state);
        // Alone, and within something else that was picked.
        for picks in [vec![step], vec![face, part]] {
            let m = message(picks, state.clone());
            let seen = pictures(&m, &[&scene], false).remove(0);
            assert_eq!(seen.missing, []);
            let first = &seen.legend[0];
            assert_eq!((first.color, first.wider), ("red", true));
            assert!(seen.legend[1..].iter().all(|e| !e.wider));
            let across = narrowest_row(&seen, &first.hex);
            assert!((3..=5).contains(&across), "{from:?} {size:?}: {across}");
        }
    }
}

/// A cut surface belongs to no step, so it has a colour of its own and is no hole.
#[test]
fn cut_material_has_its_own_colour() {
    let scene = covered_plate(1);
    let state = ViewState {
        section: Some(CUT),
        ..view(&scene, [0.3, -1.0, 0.4], [800.0, 600.0], true)
    };
    let viewer = Viewer::new(&scene, &state);
    let at = viewer.view.project([8.0, 0.0, 5.0], state.size).unwrap();
    let pick = viewer.click(at, PickScope::Feature, &state);
    for others in [false, true] {
        let m = message(vec![pick.clone()], state.clone());
        let seen = pictures(&m, &[&scene], others).remove(0);
        let plate = named(&scene, "plate", 0);
        assert_eq!(seen.on_cut_of, Some(plate));
        let [x, y] = seen.clicked.unwrap();
        let cut = seen.legend.iter().find(|e| e.owner == Owner::Cut).unwrap();
        assert_eq!((cut.color, cut.node), ("dark gray", plate));
        assert_eq!(seen.canvas.hex_at(x, y), cut.hex);
        assert_eq!(seen.cut.len(), if others { 2 } else { 1 });
    }
}

/// A rebuild between two clicks: each picture is of its own build, and what is found again in the
/// other has the same colour there.
#[test]
fn picks_of_two_builds_are_found_in_each_other() {
    let old = covered_plate(1);
    for new in [covered_plate(2), covered_plate(3)] {
        let build = new.generation;
        assert_ne!(named(&old, "lid", 0), named(&new, "lid", 0));
        let state = |scene: &Arc<Scene>| view(scene, [0.6, -0.5, -1.0], [600.0, 400.0], false);
        let (before, after) = (state(&old), state(&new));
        let bore = chosen(&old, named(&old, "bore", 0), PickScope::Feature, &before);
        let lid = {
            let viewer = Viewer::new(&new, &after);
            let at = viewer
                .view
                .project([-4.0, -15.0, 13.0], after.size)
                .unwrap();
            viewer.click(at, PickScope::Face, &after)
        };
        let m = message(vec![bore, lid], after);
        let scenes = BTreeMap::from([(1, old.clone()), (build, new.clone())]);
        let all = draw(&m, &scenes, false, 0..2);
        assert_eq!((all.builds, all.not_in_all.len()), (vec![1, build], 0));
        let seen: Vec<Seen> = all.pictures.into_iter().flatten().collect();
        for (picture, build) in seen.iter().zip([1, build]) {
            assert_eq!(picture.scene.generation, build);
            assert_eq!(entry(picture, "bore").color, "red");
            let face = picture.legend.iter().find(|e| e.owner == Owner::Pick(1));
            assert_eq!(face.unwrap().color, "blue");
            assert_eq!(entry(picture, "body").color, "light yellow");
        }

        // The older build is gone: its picture too, and nobody can say where its pick is now.
        let left = BTreeMap::from([(build, new.clone())]);
        let mut drawn = draw(&m, &left, false, 0..2).pictures;
        assert_eq!(drawn[0].as_ref().err(), Some(&NoPicture::Gone(1)));
        let second = drawn.remove(1).ok().unwrap();
        assert_eq!(second.missing, [(0, Why::Gone(1))]);

        // What is there keeps its own colour, and nothing has that of the other.
        let mut m = m.clone();
        m.picks[1].scope = PickScope::Part;
        let second = draw(&m, &left, false, 0..2).pictures.remove(1);
        let second = second.ok().unwrap();
        assert_eq!(second.missing, [(0, Why::Gone(1))]);
        let lid = entry(&second, "lid");
        assert_eq!((lid.owner, lid.color), (Owner::Pick(1), "blue"));
        assert!(second.legend.iter().all(|e| e.color != "red"));
    }
}

/// Nothing picked: the whole view once, in the colours `render` has.
#[test]
fn a_message_about_nothing_shows_the_view_at_send() {
    let scene = covered_plate(1);
    let state = view(&scene, [1.0, -1.0, 1.0], [800.0, 600.0], false);
    let seen = pictures(&message(vec![], state.clone()), &[&scene], false);
    assert_eq!(seen.len(), 1);
    let colors: Vec<_> = seen[0].legend.iter().map(|e| e.color).collect();
    assert_eq!(colors, ["red", "blue"]);
    assert_eq!(
        entry(&seen[0], "plate").owner,
        Owner::Part(named(&scene, "plate", 0))
    );

    let nothing = message(vec![], ViewState::default());
    let drawn = draw(&nothing, &BTreeMap::new(), false, 0..1).pictures;
    assert_eq!(drawn[0].as_ref().err(), Some(&NoPicture::Empty));
}

/// The 3D view may have had no room in the window, and a number that is not there finds nothing.
/// What the user measured is in the picture as they saw it, over everything; what they measured on
/// another build is not.
#[test]
fn a_measurement_is_drawn_where_it_was_taken() {
    use datum_view_proto::{MeasureContext, MeasureKind, MeasuredEnd, Measurement};
    let scene = Arc::new(demo::machine());
    let (a, b) = ([-60.0, -40.0, 12.0], [60.0, 40.0, 12.0]);
    let bore = MeasuredEnd {
        name: "bore wall of bore".into(),
        snap: None,
        at: None,
        on: None,
        plane: None,
    };
    let measured = |generation| MeasureContext {
        generation,
        kind: MeasureKind::Things,
        shown: "144.22 mm".into(),
        value: 144.22,
        exact: true,
        ends: vec![bore.clone(), bore.clone()],
        line: vec![a, b],
        // Between their walls it is shorter, but what the user saw is the line between the axes.
        numbers: Measurement {
            points: Some([[-50.0, 0.0, 12.0], [50.0, 0.0, 12.0]]),
            ..Measurement::default()
        },
        view: None,
    };
    let state = view(&scene, [0.0, 0.0, 1.0], [600.0, 400.0], false);
    let mut m = message(vec![], state.clone());
    let plain = pictures(&m, &[&scene], false).remove(0);
    assert!(plain.measured.is_empty());
    let mut next = demo::machine();
    next.generation = scene.generation + 1;
    let next = Arc::new(next);
    m.measurements = vec![measured(next.generation), measured(scene.generation)];
    // Seen from the side, where it was measured on the other build.
    m.measurements[0].view = Some(view(&next, [0.0, -1.0, 0.3], [600.0, 400.0], false));
    let mut both = pictures(&m, &[&scene, &next], false);
    assert_eq!(both.len(), 2);
    let other = both.remove(1);
    assert_eq!(other.scene.generation, next.generation);
    assert_eq!(other.measured, [0]);
    let seen = both.remove(0);
    assert_eq!(seen.measured, [1]);
    let pixels = [seen.canvas.width, seen.canvas.height].map(|s| s as usize);
    let eye = raster::View::new(&state.camera.unwrap(), pixels);
    for share in [0.0, 0.25, 0.4, 1.0] {
        let p = std::array::from_fn(|k| a[k] + share * (b[k] - a[k]));
        let [x, y] = eye.pixel(p).expect("in the picture");
        assert_eq!(seen.canvas.hex_at(x, y), "#000000", "{share}");
        // The rim, across the line.
        let rim = (1..8).any(|d| seen.canvas.hex_at(x + d, y + d) == "#ffffff");
        assert!(rim, "{share}");
    }
}

#[test]
fn a_view_of_nothing_and_a_pick_of_nothing_are_survived() {
    let scene = covered_plate(1);
    let good = view(&scene, [1.0, -1.0, 1.0], [800.0, 600.0], true);
    let broken = [
        ViewState {
            size: [0.0, 5.0],
            ..good.clone()
        },
        ViewState {
            camera: None,
            ..good.clone()
        },
    ];
    for state in broken {
        let m = message(vec![], state);
        let drawn = draw(&m, &BTreeMap::from([(1, scene.clone())]), false, 0..1).pictures;
        assert_eq!(drawn[0].as_ref().err(), Some(&NoPicture::Empty));
    }
    let mut pick = chosen(&scene, 9999, PickScope::Face, &good);
    pick.face_index = Some(9999);
    pick.point = Some([f64::NAN; 3]);
    let mut inside = good;
    inside.hidden_nodes = vec![9999];
    // The eye within the plate.
    let c = inside.camera.as_mut().unwrap();
    c.target = [8.0, 0.0, 5.0];
    c.eye = [8.0, -1.0, 5.0];
    pick.view = Some(inside.clone());
    let seen = pictures(&message(vec![pick], inside), &[&scene], true).remove(0);
    assert_eq!(seen.missing, [(0, Why::NotThere(1))]);
    assert_eq!(seen.clicked, None);
}

// Value: protects=a part is drawn as finely as its size asks for, and keeps its tolerance through an
// edit that hardly changes the size; fails_when=a step is coarser than the size allows, finer than
// an export or far finer than wanted; why_new=the tolerance used to follow every micrometre;
// seam=display/build.rs deflection; no_claim=none
#[test]
fn the_tolerance_of_a_part_comes_in_steps() {
    let of = super::build::deflection;
    let mut steps = Vec::new();
    for diagonal in (1..4000).map(|d| 0.05 * f64::from(d)) {
        let (d, wanted) = (of(diagonal), (diagonal / 1000.0).clamp(0.01, 0.05));
        assert!(d <= wanted && d >= 0.919 * wanted, "{diagonal}: {d}");
        steps.push(d);
    }
    assert!(steps.is_sorted());
    steps.dedup();
    assert!(steps.len() < 25, "{steps:?}");
    assert_eq!((of(0.0), of(1e6)), (0.01, 0.05));
}
