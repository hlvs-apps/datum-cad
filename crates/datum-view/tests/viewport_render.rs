//! What the 3D view looks like, read back from the picture. Runs on any Vulkan or GL
//! driver, Mesa's software one included.

#[path = "../examples/viewport/demo.rs"]
mod demo;
#[path = "../examples/viewport/headless.rs"]
mod headless;

use std::collections::BTreeSet;
use std::sync::Arc;

use datum_view::viewport::plane::Plane;
use datum_view::viewport::{node_colors, Dimension, EarlyBodies, Grid, Look, Marked, Viewport};
use datum_view_proto::{
    Arrangement, Camera, ColorBy, Moved, NamedView, NodeRole, Pose, Scene, SectionPlane,
};
use headless::{Headless, Picture};

const SIZE: [u32; 2] = [480, 360];

/// One scene seen from one side.
struct Stage {
    screen: Headless,
    view: Viewport,
    scene: Arc<Scene>,
}

impl Stage {
    fn new(scene: Scene, from: NamedView, dark: bool) -> Stage {
        let screen = Headless::new(SIZE, 1.0, dark).unwrap_or_else(|e| panic!("{e}"));
        let scene = Arc::new(scene);
        let mut view = Viewport::new();
        view.attach_gpu(screen.state.clone());
        view.set_scene(scene.clone());
        view.look_from(from, &[], &Look::default());
        Stage {
            screen,
            view,
            scene,
        }
    }

    fn shoot(&mut self, look: &Look) -> Picture {
        self.screen.settle(&mut self.view, look)
    }

    /// The pixel where a scene point is seen. Only for orthographic views.
    fn pixel(&self, p: [f64; 3]) -> [u32; 2] {
        let c = self.view.camera().unwrap();
        let sub = |a: [f64; 3], b: [f64; 3]| -> [f64; 3] { std::array::from_fn(|k| a[k] - b[k]) };
        let dot = |a: [f64; 3], b: [f64; 3]| (0..3).map(|k| a[k] * b[k]).sum::<f64>();
        let back = sub(c.eye, c.target);
        let right = [
            c.up[1] * back[2] - c.up[2] * back[1],
            c.up[2] * back[0] - c.up[0] * back[2],
            c.up[0] * back[1] - c.up[1] * back[0],
        ];
        let l = dot(right, right).sqrt();
        let d = sub(p, c.target);
        let px = f64::from(SIZE[1]) / c.height;
        [
            (f64::from(SIZE[0]) / 2.0 + dot(d, right) / l * px) as u32,
            (f64::from(SIZE[1]) / 2.0 - dot(d, c.up) * px) as u32,
        ]
    }

    /// The mean colour of the few pixels around a scene point.
    fn color(&self, picture: &Picture, p: [f64; 3]) -> [f64; 3] {
        let [x, y] = self.pixel(p);
        let mut sum = [0.0; 3];
        for dx in 0..7 {
            for dy in 0..7 {
                let c = picture.at(x + dx - 3, y + dy - 3);
                for k in 0..3 {
                    sum[k] += f64::from(c[k]) / 49.0;
                }
            }
        }
        sum
    }

    fn node(&self, name: &str) -> u32 {
        self.scene
            .nodes
            .iter()
            .position(|n| n.name == name)
            .unwrap() as u32
    }
}

/// Hue as a unit vector, so brightness and shading do not matter; the length is how
/// colourful it is.
fn hue(c: [f64; 3]) -> [f64; 2] {
    let a = c[0] - 0.5 * (c[1] + c[2]);
    let b = 0.866 * (c[1] - c[2]);
    [a / 255.0, b / 255.0]
}

fn like(a: [f64; 3], b: [f64; 3]) -> bool {
    let (p, q) = (hue(a), hue(b));
    let (lp, lq) = (p[0].hypot(p[1]), q[0].hypot(q[1]));
    lp > 0.03 && lq > 0.03 && (p[0] * q[0] + p[1] * q[1]) / (lp * lq) > 0.94
}

fn differ(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|k| (a[k] - b[k]).abs()).fold(0.0, f64::max)
}

/// Two parts side by side on the ground (z = 0) with a gap between, and `inside`, a small
/// part in the hollow middle of nothing: it stands INSIDE the solid `left`.
fn parts() -> Scene {
    let mut b = demo::Builder::default();
    b.block("ground", [-40.0, -30.0, -4.0], [40.0, 30.0, 0.0]);
    b.block("left", [-30.0, -15.0, 0.0], [-5.0, 15.0, 20.0]);
    b.block("right", [5.0, -15.0, 0.0], [30.0, 15.0, 20.0]);
    b.block("inside", [-22.0, -6.0, 5.0], [-13.0, 6.0, 15.0]);
    b.finish("parts.datum")
}

fn palette(scene: &Scene, node: u32) -> [f64; 3] {
    node_colors(scene, ColorBy::Part)[node as usize].map(f64::from)
}

fn cut(normal: [f64; 3], offset: f64) -> Look {
    Look {
        section: Some(SectionPlane { normal, offset }),
        ..Default::default()
    }
}

#[test]
fn every_part_has_its_palette_colour() {
    let mut s = Stage::new(parts(), NamedView::Top, false);
    let p = s.shoot(&Look::default());
    let (left, right) = ([-17.0, 0.0, 20.0], [17.0, 0.0, 20.0]);
    let (l, r) = (s.color(&p, left), s.color(&p, right));
    assert!(like(l, palette(&s.scene, s.node("left"))), "{l:?}");
    assert!(like(r, palette(&s.scene, s.node("right"))), "{r:?}");
    assert!(!like(l, r), "{l:?} {r:?}");

    let plain = s.shoot(&Look {
        color_by: ColorBy::Plain,
        ..Default::default()
    });
    assert!(differ(s.color(&plain, left), s.color(&plain, right)) < 4.0);
}

#[test]
fn shading_tells_the_sides_of_a_box_apart() {
    let mut s = Stage::new(parts(), NamedView::Iso, false);
    let p = s.shoot(&Look::default());
    let sides = [[17.0, 0.0, 20.0], [17.0, -15.0, 10.0], [30.0, 0.0, 10.0]]
        .map(|at| s.color(&p, at).iter().sum::<f64>() / 3.0);
    assert!(sides[0] > sides[1] + 12.0, "the top is lightest: {sides:?}");
    assert!((sides[1] - sides[2]).abs() > 8.0, "{sides:?}");
}

#[test]
fn edges_are_dark_lines() {
    let mut s = Stage::new(parts(), NamedView::Top, false);
    let p = s.shoot(&Look::default());
    let [x, y] = s.pixel([5.0, 0.0, 20.0]);
    let darkest = (x - 2..=x + 2)
        .map(|x| p.at(x, y).iter().map(|c| u32::from(*c)).sum::<u32>())
        .min()
        .unwrap();
    assert!(darkest < 3 * 90, "{darkest}");
}

#[test]
fn a_hidden_part_is_gone_and_shows_what_is_behind() {
    let mut s = Stage::new(parts(), NamedView::Top, false);
    let all = s.shoot(&Look::default());
    let look = Look {
        hidden: BTreeSet::from([s.node("right")]),
        ..Default::default()
    };
    let p = s.shoot(&look);
    let ground = s.color(&all, [0.0, 25.0, 0.0]);
    assert!(differ(s.color(&p, [17.0, 0.0, 0.0]), ground) < 4.0);
    // Its edges too.
    assert!(differ(s.color(&p, [5.0, 0.0, 0.0]), ground) < 4.0);
    let left = [-17.0, 0.0, 20.0];
    assert!(differ(s.color(&p, left), s.color(&all, left)) < 2.0);
}

#[test]
fn caps_are_filled_in_the_colour_of_each_part() {
    for dark in [false, true] {
        let mut s = Stage::new(parts(), NamedView::Top, dark);
        let p = s.shoot(&cut([0.0, 0.0, 1.0], 10.0));
        for (name, at) in [
            ("left", [-27.0, 0.0, 10.0]),
            ("right", [17.0, 0.0, 10.0]),
            // Not covered by the bigger part it is inside of.
            ("inside", [-17.5, 0.0, 10.0]),
        ] {
            let c = s.color(&p, at);
            assert!(like(c, palette(&s.scene, s.node(name))), "{name}: {c:?}");
        }
        // Between the two parts the cap of neither runs on: the ground is seen.
        let whole = s.shoot(&Look::default());
        let gap = [0.0, 0.0, 0.0];
        assert!(differ(s.color(&p, gap), s.color(&whole, gap)) < 4.0);
        // A hidden part has no cap.
        let mut look = cut([0.0, 0.0, 1.0], 10.0);
        look.hidden.insert(s.node("right"));
        let p = s.shoot(&look);
        let c = s.color(&p, [17.0, 0.0, 0.0]);
        assert!(!like(c, palette(&s.scene, s.node("right"))), "{c:?}");
    }
}

/// All caps of one plane are in the same place: also seen at a slant the order decides, not how
/// their depths were rounded.
#[test]
fn the_cap_of_a_part_within_another_is_whole_from_every_side() {
    let mut s = Stage::new(parts(), NamedView::Iso, false);
    let p = s.shoot(&cut([0.0, 0.0, 1.0], 10.0));
    let wanted = palette(&s.scene, s.node("inside"));
    for x in 0..8 {
        for y in 0..10 {
            let at = [-21.0 + f64::from(x), -4.5 + f64::from(y), 10.0];
            let [px, py] = s.pixel(at);
            let c = p.at(px, py).map(f64::from);
            assert!(like(c, wanted), "{at:?}: {c:?}");
        }
    }
}

#[test]
fn a_cap_is_hatched_and_a_bore_in_it_stays_open() {
    let mut s = Stage::new(demo::machine(), NamedView::Top, false);
    let p = s.shoot(&cut([0.0, 0.0, 1.0], 6.0));
    // Through the window of the plate one sees the background, as beside the plate.
    let window = s.color(&p, [0.0, 0.0, 6.0]);
    let [x, y] = s.pixel([0.0, 0.0, 6.0]);
    let beside = p.at(8, y).map(f64::from);
    assert!(differ(window, beside) < 4.0, "{window:?} {beside:?} at {x}");
    // The hatch: light and dark pixels on a line across the cap.
    let [x, y] = s.pixel([0.0, -40.0, 6.0]);
    let row: Vec<u32> = (x - 30..x + 30)
        .map(|x| p.at(x, y).iter().map(|c| u32::from(*c)).sum())
        .collect();
    let (lo, hi) = (row.iter().min().unwrap(), row.iter().max().unwrap());
    assert!(hi - lo > 60, "{lo} {hi}");
}

#[test]
fn a_plane_on_a_face_leaves_no_film_of_the_part_above() {
    let mut s = Stage::new(parts(), NamedView::Top, false);
    let hidden = Look {
        hidden: ["left", "right", "inside"].map(|n| s.node(n)).into(),
        ..Default::default()
    };
    let bare = s.shoot(&hidden);
    let p = s.shoot(&cut([0.0, 0.0, 1.0], 0.0));
    for at in [[17.0, 0.0, 0.0], [-17.0, 3.0, 0.0], [5.0, 0.0, 0.0]] {
        let (a, b) = (s.color(&p, at), s.color(&bare, at));
        assert!(differ(a, b) < 4.0, "{at:?}: {a:?} {b:?}");
    }
    // With nothing below them either, only the background is left where they stood.
    let mut look = cut([0.0, 0.0, 1.0], 0.0);
    look.hidden.insert(s.node("ground"));
    let p = s.shoot(&look);
    let [_, y] = s.pixel([17.0, 0.0, 0.0]);
    let background = p.at(4, y).map(f64::from);
    for at in [[17.0, 0.0, 0.0], [-27.0, 0.0, 0.0], [5.0, 0.0, 0.0]] {
        let c = s.color(&p, at);
        assert!(differ(c, background) < 4.0, "{at:?}: {c:?}");
    }
}

/// A 60 x 40 x 20 block with a 10 mm bore, whose top face has long thin triangles, and one
/// slanted side.
fn bored() -> Scene {
    let mut b = demo::Builder::default();
    let part = b.node(None, NodeRole::Part, "block", "cut");
    let outline =
        demo::Outline::polygon(&[[-30., -20.], [30., -20.], [30., 20.], [0., 20.], [-30., 5.]]);
    let bore = demo::Outline::circle([-8.0, 1.0], 5.0);
    let place = demo::Place::at(0.0, 0.0, 0.0);
    b.extrude(part, place, &outline, &[(part, bore)], [0.0, 20.0]);
    b.finish("")
}

/// Where the plane lies exactly on a face, cap and face are in the same place. The face shows,
/// all of it: streaks of hatch came through along its thin triangles.
#[test]
fn a_plane_exactly_on_a_face_shows_the_face_without_streaks() {
    let slanted = {
        let l = 15.0_f64.hypot(30.0);
        [-15.0 / l, 30.0 / l, 0.0]
    };
    let on_slant = slanted[1] * 20.0;
    for (normal, offset, eye) in [
        ([0.0, 0.0, 1.0], 20.0, [1.0, -1.0, 1.0]),
        ([0.0, 0.0, 1.0], 20.0, [-0.3, -2.0, 0.6]),
        (slanted, on_slant, [-1.0, 1.0, 0.7]),
    ] {
        for perspective in [false, true] {
            let mut s = Stage::new(bored(), NamedView::Iso, false);
            s.shoot(&Look::default());
            let c = s.view.camera().unwrap();
            s.view.set_camera(Camera {
                eye: std::array::from_fn(|k| c.target[k] + eye[k]),
                up: [0.0, 0.0, 1.0],
                perspective,
                ..c
            });
            let whole = s.shoot(&Look::default());
            let on_it = s.shoot(&cut(normal, offset));
            // Only the lines around it get thicker.
            let far = |a: [u8; 3], b: [u8; 3]| differ(a.map(f64::from), b.map(f64::from)) > 8.0;
            let inner = |x: u32, y: u32| {
                let around = (0..25).map(|i| whole.at(x + i % 5 - 2, y + i / 5 - 2));
                around.into_iter().all(|c| !far(c, whole.at(x, y)))
            };
            let changed = (2..SIZE[0] - 2)
                .flat_map(|x| (2..SIZE[1] - 2).map(move |y| (x, y)))
                .filter(|(x, y)| far(whole.at(*x, *y), on_it.at(*x, *y)) && inner(*x, *y))
                .count();
            assert_eq!(changed, 0, "{normal:?} {perspective}");
        }
    }
}

#[test]
fn a_selection_shines_through_material_and_a_mark_looks_different() {
    let mut s = Stage::new(parts(), NamedView::Top, false);
    let inside = s.node("inside");
    let (over, beside) = ([-17.5, 0.0, 20.0], [-27.0, 0.0, 20.0]);
    let plain = s.shoot(&Look::default());
    assert!(
        differ(s.color(&plain, over), s.color(&plain, beside)) < 2.0,
        "unselected, it cannot be seen"
    );

    let selected = s.shoot(&Look {
        selected: vec![Marked::Node(inside)],
        ..Default::default()
    });
    let c = s.color(&selected, over);
    let b = s.color(&selected, beside);
    assert!(c[2] - c[0] > b[2] - b[0] + 40.0, "bluer: {c:?} than {b:?}");
    assert!(differ(b, s.color(&plain, beside)) < 2.0, "only there");

    let marked = s.shoot(&Look {
        highlight: BTreeSet::from([inside]),
        ..Default::default()
    });
    let m = s.color(&marked, over);
    assert!(m[0] - m[2] > c[0] - c[2] + 60.0, "orange: {m:?} not {c:?}");

    // On the surface it is stronger than through material.
    let right = s.node("right");
    let top = s.shoot(&Look {
        selected: vec![Marked::Node(right)],
        ..Default::default()
    });
    let c = s.color(&top, [17.0, 0.0, 20.0]);
    assert!(c[2] - c[0] > 120.0, "{c:?}");
}

#[test]
fn hovering_is_lighter_than_selecting() {
    let mut s = Stage::new(parts(), NamedView::Top, false);
    let right = s.node("right");
    let at = [17.0, 0.0, 20.0];
    let plain = s.shoot(&Look::default());
    let hovered = s.shoot(&Look {
        hovered: Some(Marked::Node(right)),
        ..Default::default()
    });
    let selected = s.shoot(&Look {
        selected: vec![Marked::Node(right)],
        ..Default::default()
    });
    let plain = s.color(&plain, at);
    let (h, c) = (s.color(&hovered, at), s.color(&selected, at));
    assert!(differ(h, plain) > 10.0, "{h:?} {plain:?}");
    assert!(differ(c, plain) > 2.0 * differ(h, plain), "{c:?} {h:?}");
}

#[test]
fn marked_edges_and_points_and_measurements_are_drawn_on_top() {
    let mut s = Stage::new(parts(), NamedView::Top, false);
    // An edge of `inside`, buried in `left`.
    let inside = s.node("inside");
    let edge = s
        .scene
        .edges
        .iter()
        .position(|e| {
            let p = &s.scene.mesh.edge_points[e.points as usize..][..2];
            s.scene.faces[e.faces[0] as usize].node == inside
                && p.iter().all(|p| p[1] == 6.0 && p[2] == 15.0)
        })
        .unwrap() as u32;
    let plain = s.shoot(&Look::default());
    let p = s.shoot(&Look {
        selected: vec![Marked::Edge(edge), Marked::Point([17.0, 10.0, 0.0])],
        dimensions: vec![Dimension {
            points: vec![[8.0, -8.0, 0.0], [27.0, -8.0, 0.0]],
            text: "19.00".into(),
            ..Dimension::default()
        }],
        ..Default::default()
    });
    for at in [[-17.5, 6.0, 15.0], [17.0, 10.0, 0.0], [17.5, -8.0, 0.0]] {
        let (a, b) = (s.color(&p, at), s.color(&plain, at));
        assert!(differ(a, b) > 15.0, "{at:?}: {a:?} {b:?}");
    }
}

#[test]
fn a_stale_scene_is_grey() {
    let mut s = Stage::new(parts(), NamedView::Top, false);
    let p = s.shoot(&Look {
        stale: true,
        ..cut([0.0, 0.0, 1.0], 10.0)
    });
    for at in [[-27.0, 0.0, 10.0], [17.0, 0.0, 10.0], [0.0, 25.0, 0.0]] {
        let c = s.color(&p, at);
        assert!(differ(c, [c[1]; 3]) < 12.0, "{at:?}: {c:?}");
    }
}

#[test]
fn perspective_and_an_empty_scene_are_drawn() {
    let mut s = Stage::new(parts(), NamedView::Iso, true);
    s.shoot(&Look::default());
    let mut c = s.view.camera().unwrap();
    c.perspective = true;
    s.view.set_camera(c);
    let p = s.shoot(&cut([0.0, -1.0, 0.0], 0.0));
    let middle = p.at(SIZE[0] / 2, SIZE[1] / 2).map(f64::from);
    let background = p.at(4, SIZE[1] / 2).map(f64::from);
    assert!(differ(middle, background) > 20.0);

    s.view.set_scene(Arc::new(Scene::default()));
    let p = s.shoot(&cut([0.0, -1.0, 0.0], 0.0));
    let middle = p.at(SIZE[0] / 2, SIZE[1] / 2).map(f64::from);
    assert!(differ(middle, background) < 4.0);
}

/// The arrow is drawn over the model, also where material is in front of its foot; as large in
/// points at every pixel ratio; and it stands out from a selection in either theme.
#[test]
fn the_arrow_of_the_cut_is_seen_on_everything() {
    use datum_view::viewport::{CutArrow, Reading};
    for (dark, ratio) in [(false, 1.0), (true, 1.0), (false, 2.0), (true, 1.5)] {
        let size = SIZE.map(|s| (s as f32 * ratio) as u32);
        let mut screen = Headless::new(size, ratio, dark).unwrap_or_else(|e| panic!("{e}"));
        let mut view = Viewport::new();
        view.attach_gpu(screen.state.clone());
        view.set_scene(Arc::new(parts()));
        view.look_from(NamedView::Front, &[], &Look::default());
        for selected in [vec![], vec![Marked::Node(2)]] {
            let mut look = cut([1.0, 0.0, 0.0], 12.0);
            look.selected = selected;
            screen.settle(&mut view, &look);
            let without = screen.settle(&mut view, &look);
            // Within `right`, behind its front.
            look.arrow = Some(CutArrow {
                at: Some([12.0, 0.0, 10.0]),
                node: None,
                cut: 1,
                reading: Reading {
                    zero: 0.0,
                    backwards: false,
                    before: "X ",
                    after: "",
                },
            });
            let with = screen.settle(&mut view, &look);
            let far = |x: u32, y: u32| {
                let (a, b) = (
                    with.at(x, y).map(f64::from),
                    without.at(x, y).map(f64::from),
                );
                differ(a, b) > 25.0
            };
            let changed: Vec<[u32; 2]> = (0..size[0])
                .flat_map(|x| (0..size[1]).map(move |y| [x, y]))
                .filter(|[x, y]| far(*x, *y))
                .collect();
            let reach = |k: usize| {
                let all = changed.iter().map(|p| p[k]);
                (all.clone().max().unwrap() - all.min().unwrap()) as f32 / ratio
            };
            let (wide, high) = (reach(0), reach(1));
            assert!((82.0..98.0).contains(&wide), "{dark} {ratio}: {wide} wide");
            assert!((18.0..30.0).contains(&high), "{dark} {ratio}: {high} high");
            // A solid thing, and all of it: not only its rim differs.
            let points = changed.len() as f32 / (ratio * ratio);
            assert!(points > 700.0, "{dark} {ratio}: {points}");
        }
    }
}

/// The plane of a standard view, as the app sets it.
fn grid(view: NamedView, origin: [f64; 3]) -> Look {
    Look {
        grid: Some(Grid {
            plane: Plane::of_view(view, origin).unwrap(),
            name: String::new(),
            on_top: true,
        }),
        ..Default::default()
    }
}

/// The strongest difference between two pictures in the few pixels around a scene point.
fn drawn_at(s: &Stage, a: &Picture, b: &Picture, p: [f64; 3]) -> ([f64; 3], f64) {
    let [x, y] = s.pixel(p);
    let around = (0..25).map(|i| [x + i % 5 - 2, y + i / 5 - 2]);
    around
        .map(|[x, y]| {
            let [c, d] = [a.at(x, y), b.at(x, y)].map(|c| [c[0], c[1], c[2]].map(f64::from));
            (std::array::from_fn(|k| c[k] - d[k]), differ(c, d))
        })
        .max_by(|a, b| a.1.total_cmp(&b.1))
        .unwrap()
}

#[test]
fn the_grid_lies_in_the_space_of_the_model() {
    for dark in [false, true] {
        let mut s = Stage::new(parts(), NamedView::Top, dark);
        // So far out that a line stands every 10 mm, 18 pixels apart.
        s.view.set_camera(Camera {
            eye: [0.0, 0.0, 400.0],
            target: [0.0; 3],
            up: [0.0, 1.0, 0.0],
            height: 200.0,
            perspective: false,
        });
        let plain = s.shoot(&Look::default());
        let p = s.shoot(&grid(NamedView::Top, [0.0; 3]));
        let seen = |at: [f64; 3]| drawn_at(&s, &p, &plain, at);
        let (line, thick) = (seen([60.0, 45.0, 0.0]).1, seen([100.0, 45.0, 0.0]).1);
        assert!(line > 5.0 && thick > 1.4 * line, "{line} {thick}");
        assert!(seen([65.0, 45.0, 0.0]).1 < 3.0);
        // The axes in their colours: X red, Y green.
        let [r, g, b] = seen([65.0, 0.0, 0.0]).0;
        assert!(r > g + 40.0 && r > b + 40.0, "{r} {g} {b}");
        let [r, g, b] = seen([0.0, 45.0, 0.0]).0;
        assert!(g > r + 20.0 && g > b + 20.0, "{r} {g} {b}");
        // On the ground it lies on it is seen, below the block that stands there it is not.
        assert!(seen([0.0, 25.0, 0.0]).1 > 5.0);
        assert!(seen([20.0, 0.0, 20.0]).1 < 2.0);
        // Unless it was put there: then what stands on the plane covers it.
        let mut quiet = grid(NamedView::Top, [0.0; 3]);
        if let Some(g) = &mut quiet.grid {
            g.on_top = false;
        }
        let quiet = s.shoot(&quiet);
        assert!(drawn_at(&s, &quiet, &plain, [0.0, 25.0, 0.0]).1 < 2.0);
        assert!(drawn_at(&s, &quiet, &plain, [60.0, 45.0, 0.0]).1 > 5.0);
        // Above everything it goes over everything.
        let above = s.shoot(&grid(NamedView::Top, [0.0, 0.0, 300.0]));
        assert!(drawn_at(&s, &above, &plain, [20.0, 5.0, 20.0]).1 > 5.0);
        // Below it, behind everything.
        let below = s.shoot(&grid(NamedView::Top, [0.0, 0.0, -300.0]));
        assert!(drawn_at(&s, &below, &plain, [20.0, 25.0, 0.0]).1 < 2.0);
        assert!(drawn_at(&s, &below, &plain, [60.0, 45.0, 0.0]).1 > 5.0);
    }
}

/// Seen at a flat angle the lines would run together into a grey patch, and at the horizon into
/// a flicker.
#[test]
fn the_grid_fades_towards_the_horizon_and_edge_on() {
    let mut s = Stage::new(parts(), NamedView::Front, false);
    let plain = s.shoot(&Look::default());
    let p = s.shoot(&grid(NamedView::Top, [0.0, 0.0, -20.0]));
    let off = |p: &Picture, plain: &Picture, x: u32, y: u32| {
        let [a, b] = [p.at(x, y), plain.at(x, y)].map(|c| [c[0], c[1], c[2]].map(f64::from));
        differ(a, b)
    };
    for y in 0..SIZE[1] {
        assert!(off(&p, &plain, 5, y) < 2.0, "row {y}");
    }
    s.view.set_camera(Camera {
        eye: [0.0, -300.0, 60.0],
        target: [0.0, 0.0, 0.0],
        up: [0.0, 0.0, 1.0],
        height: 150.0,
        perspective: true,
    });
    let plain = s.shoot(&Look::default());
    let p = s.shoot(&grid(NamedView::Top, [0.0; 3]));
    let row = |y: u32| (0..SIZE[0]).map(|x| off(&p, &plain, x, y)).sum::<f64>();
    let (near, far) = (row(SIZE[1] - 20), row(20));
    assert!(near > 500.0, "{near}");
    assert!(far < 100.0, "{far}");
}

/// How many pixels differ by more than rounding.
fn unlike(a: &Picture, b: &Picture) -> usize {
    let pixels = a.rgba.chunks(4).zip(b.rgba.chunks(4));
    let far = |(p, q): (&[u8], &[u8])| p.iter().zip(q).any(|(x, y)| x.abs_diff(*y) > 8);
    pixels.map(far).filter(|far| *far).count()
}

/// A body of the build that runs looks as it will when that is done, also where it is cut, and
/// the old one is gone. Without it the picture is the old one again, to the last pixel.
// Value: protects=what is shown early is what will be there; fails_when=the old body shines
// through, the new one has another colour, no cap or no edges, or the old picture does not return.
#[test]
fn an_early_body_looks_as_in_its_scene_and_leaves_without_a_trace() {
    let machine = |height: f64| {
        let mut b = demo::Builder::default();
        b.block("ground", [-40.0, -30.0, -4.0], [40.0, 30.0, 0.0]);
        b.block("left", [-30.0, -15.0, 0.0], [-5.0, 15.0, height]);
        b.block("right", [5.0, -15.0, 0.0], [30.0, 15.0, 20.0]);
        demo::in_bodies(b.finish("parts.datum"))
    };
    let (old, new) = (machine(20.0), machine(9.0));
    let mut early = demo::Builder::default();
    early.block("left", [-30.0, -15.0, 0.0], [-5.0, 15.0, 9.0]);
    let early = EarlyBodies {
        scene: Arc::new(demo::in_bodies(early.finish(""))),
        instead_of: vec![Some(1)],
    };
    for look in [Look::default(), cut([0.0, -1.0, 0.0], 1.0)] {
        let mut s = Stage::new(old.clone(), NamedView::Iso, false);
        let before = s.shoot(&look);
        s.view.set_early(Some(early.clone()));
        let camera = s.view.camera();
        let meanwhile = s.shoot(&look);
        assert_eq!(s.view.camera(), camera);
        s.view.set_early(None);
        assert_eq!(unlike(&s.shoot(&look), &before), 0);
        s.view.set_early(Some(early.clone()));
        s.view.set_scene(Arc::new(new.clone()));
        let done = s.shoot(&look);
        assert!(
            unlike(&before, &done) > 1000,
            "the old body looks like the new one"
        );
        // Where edges of two bodies meet, the order they are drawn in may show.
        assert!(
            unlike(&meanwhile, &done) < 40,
            "{}",
            unlike(&meanwhile, &done)
        );

        // Hidden is hidden, whichever build it is of.
        let hidden = Look {
            hidden: BTreeSet::from([1]),
            ..look.clone()
        };
        let without = s.shoot(&hidden);
        s.view.set_early(Some(early.clone()));
        assert_eq!(unlike(&s.shoot(&hidden), &without), 0);
    }
}

// ---------------------------------------------------------------------------
// Bodies that are not in their places
// ---------------------------------------------------------------------------

fn moved(all: &[(u32, Pose)]) -> Arrangement {
    let moved = all.iter().map(|&(node, pose)| Moved { node, pose });
    Arrangement {
        moved: moved.collect(),
        ..Arrangement::default()
    }
}

/// Looks with everything there is to draw.
fn looks(s: &Stage) -> Vec<Look> {
    let node = |name| s.node(name);
    vec![
        Look::default(),
        Look {
            selected: vec![Marked::Node(node("inside")), Marked::Edge(3)],
            hovered: Some(Marked::Node(node("left"))),
            highlight: BTreeSet::from([node("ground")]),
            ..Look::default()
        },
        Look {
            stale: true,
            ..cut([0.0, 0.6, 0.8], 9.0)
        },
        Look {
            hidden: BTreeSet::from([node("left")]),
            color_by: ColorBy::Feature,
            ..grid(NamedView::Top, [0.0; 3])
        },
    ]
}

/// Byte for byte, whatever was moved before.
#[test]
fn with_everything_in_its_place_the_picture_is_the_same_as_ever() {
    for (from, dark) in [(NamedView::Iso, false), (NamedView::Front, true)] {
        let mut s = Stage::new(parts(), from, dark);
        let before: Vec<Picture> = looks(&s).iter().map(|l| s.shoot(l)).collect();
        let apart = moved(&[
            (s.node("right"), Pose::shifted([30.0, 0.0, 12.0])),
            (s.node("inside"), Pose::turned([0.4, 0.0, 0.0])),
        ]);
        s.view.set_arrangement(&apart);
        assert!(s.view.displaced());
        let other = s.shoot(&Look::default());
        assert!(other.rgba != before[0].rgba);
        s.view.set_arrangement(&Arrangement::default());
        assert!(!s.view.displaced());
        for (look, before) in looks(&s).iter().zip(&before) {
            assert!(s.shoot(look).rgba == before.rgba, "{look:?}");
        }
        // Another scene comes with everything in its place.
        s.view.set_arrangement(&apart);
        s.view.set_scene(s.scene.clone());
        assert!(!s.view.displaced());
        assert!(s.shoot(&Look::default()).rgba == before[0].rgba);
    }
}

/// What is not moved is drawn as before while something else is, also byte for byte.
#[test]
fn what_stays_is_drawn_the_same_beside_what_is_moved() {
    let mut s = Stage::new(parts(), NamedView::Iso, false);
    let (inside, right) = (s.node("inside"), s.node("right"));
    let look = Look {
        hidden: BTreeSet::from([inside]),
        selected: vec![Marked::Node(right)],
        ..Look::default()
    };
    let before = s.shoot(&look);
    // Out of sight, and not farther out than the others, or depth would be told differently.
    s.view
        .set_arrangement(&moved(&[(inside, Pose::shifted([1.0, 0.0, 0.0]))]));
    assert!(s.shoot(&look).rgba == before.rgba);
}

/// Faces, edges, silhouettes, selections and marks: all as if the parts had been built there.
#[test]
fn a_displaced_part_looks_as_if_it_were_built_there() {
    let turned = |v| Pose::turned(v).turn;
    let poses = [
        Pose::STILL,
        Pose::about([0.0, 0.0, 5.0], turned([0.3, -0.5, 1.1]), [-6.0, 3.0, 21.0]),
        Pose::about(
            [12.0, 6.0, 8.0],
            turned([0.0, 1.4, 0.0]),
            [22.0, -9.0, -4.0],
        ),
    ];
    let apart = moved(&[(1, poses[1]), (2, poses[2])]);
    for (from, perspective) in [(NamedView::Iso, false), (NamedView::Front, true)] {
        let mut built = Stage::new(demo::stood(poses), from, false);
        let mut other = Stage::new(demo::stood([Pose::STILL; 3]), from, false);
        other.view.set_arrangement(&apart);
        let edge = (built.scene.edges.iter())
            .position(|e| built.scene.faces[e.faces[0] as usize].node == 2)
            .unwrap() as u32;
        let marks = Look {
            selected: vec![Marked::Node(1), Marked::Edge(edge)],
            highlight: BTreeSet::from([2]),
            ..Look::default()
        };
        for look in [Look::default(), marks] {
            built.shoot(&look);
            other.view.look_from(from, &[], &look);
            other.shoot(&look);
            // Framed as they stand, about as large as those that were built there.
            assert!(other.view.shows_all(&look));
            let [c, d] = [&built, &other].map(|s| s.view.camera().unwrap());
            assert!((0.8..1.3).contains(&(d.height / c.height)), "{c:?} {d:?}");
            for s in [&mut built, &mut other] {
                s.view.set_camera(Camera { perspective, ..c });
            }
            let (a, b) = (built.shoot(&look), other.shoot(&look));
            // As their lines are rounded differently, a few pixels of them may.
            let n = unlike(&a, &b);
            assert!(n < 60, "{from:?} {look:?}: {n} pixels");
        }
        let still = other.scene.clone();
        let mut home = Stage::new((*still).clone(), from, false);
        assert!(
            unlike(
                &home.shoot(&Look::default()),
                &built.shoot(&Look::default())
            ) > 2000
        );
    }
}

#[test]
fn a_step_hides_what_is_not_in_yet_and_marks_what_moves() {
    let mut s = Stage::new(parts(), NamedView::Top, false);
    let (left, right) = ([-17.0, 0.0, 20.0], [17.0, 0.0, 20.0]);
    let plain = s.shoot(&Look::default());
    s.view.set_arrangement(&Arrangement {
        hidden: vec![s.node("left"), s.node("inside")],
        marked: vec![s.node("right")],
        ..Arrangement::default()
    });
    // Nothing is out of its place, so a cut is still one through the design.
    assert!(!s.view.displaced());
    let p = s.shoot(&Look::default());
    let ground = s.color(&plain, [0.0, 25.0, 0.0]);
    assert!(differ(s.color(&p, left), ground) < 4.0);
    let marked = s.color(&p, right);
    assert!(differ(marked, s.color(&plain, right)) > 15.0);
    // Not to be taken for what the agent marked, or for a selection.
    for look in [
        Look {
            highlight: BTreeSet::from([s.node("right")]),
            ..Look::default()
        },
        Look {
            selected: vec![Marked::Node(s.node("right"))],
            ..Look::default()
        },
    ] {
        let other = s.shoot(&look);
        assert!(differ(marked, s.color(&other, right)) > 25.0, "{look:?}");
    }
    // Besides what the user has hidden.
    let look = Look {
        hidden: BTreeSet::from([s.node("right")]),
        ..Look::default()
    };
    let p = s.shoot(&look);
    assert!(differ(s.color(&p, right), ground) < 4.0);
}

/// A corner that was picked is marked where it is seen, though it is told where it belongs. Two
/// parts that touch have a corner in the same place: only the node says whose it is.
#[test]
fn a_marked_point_is_painted_on_the_part_it_belongs_to() {
    let mut s = Stage::new(parts(), NamedView::Top, false);
    let (right, ground) = (s.node("right"), s.node("ground"));
    let shift = [4.0, -8.0, 30.0];
    let (corner, seen) = ([30.0, 15.0, 0.0], [34.0, 7.0, 30.0]);
    s.view
        .set_arrangement(&moved(&[(right, Pose::shifted(shift))]));
    let plain = s.shoot(&Look::default());
    let mut painted = |node| {
        let look = Look {
            selected: vec![Marked::PointOn { node, at: corner }],
            ..Look::default()
        };
        let p = s.shoot(&look);
        [seen, corner].map(|at| differ(s.color(&p, at), s.color(&plain, at)) > 15.0)
    };
    assert_eq!(painted(right), [true, false]);
    assert_eq!(painted(ground), [false, true]);
    s.view.set_arrangement(&Arrangement::default());
    let plain = s.shoot(&Look::default());
    let look = Look {
        selected: vec![Marked::PointOn {
            node: right,
            at: corner,
        }],
        ..Look::default()
    };
    let p = s.shoot(&look);
    assert!(differ(s.color(&p, corner), s.color(&plain, corner)) > 15.0);
}

/// A cut and a measurement speak of the design: where the parts are not there is neither.
#[test]
fn a_cut_and_measurements_are_not_drawn_on_displaced_parts() {
    let mut s = Stage::new(parts(), NamedView::Iso, false);
    let shift = Pose::shifted([25.0, 0.0, 15.0]);
    let apart = moved(&[(s.node("right"), shift)]);
    s.view.set_arrangement(&apart);
    let plain = s.shoot(&Look::default());
    let look = Look {
        dimensions: vec![Dimension {
            points: vec![[8.0, -8.0, 20.0], [27.0, -8.0, 20.0]],
            text: "19.00".into(),
            ..Dimension::default()
        }],
        ..cut([0.0, 0.0, 1.0], 10.0)
    };
    assert!(s.shoot(&look).rgba == plain.rgba);
    s.view.set_arrangement(&Arrangement::default());
    assert!(s.shoot(&look).rgba != s.shoot(&Look::default()).rgba);
}
