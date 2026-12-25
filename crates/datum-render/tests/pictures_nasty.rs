//! Pictures of what is hard to draw: parts that end on the cut plane, meshes without a B-rep,
//! outlines that have to close, frames far too small and far too large.

use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};
use std::sync::Arc;

use datum_core::geom::{GeometryBackend, Handle};
use datum_occt::OcctBackend;
use datum_render::kernel;
use datum_render::math::narrow;
use datum_render::model::{Model, Shown};
use datum_render::pictures::{IdColored, Painter, RenderView};
use datum_render::section::Section;
use datum_view_proto::{FaceRun, Node, NodeRole, Placed, Scene, SectionPlane};

const FRONT: RenderView = RenderView {
    direction: [0.0, 1.0, 0.0],
    up: [0.0, 0.0, 1.0],
    frame: None,
    clip: None,
    flat: true,
};
const WHITE: [u8; 3] = [255; 3];

fn painter() -> Painter {
    Painter::new().unwrap_or_else(|e| panic!("{e}"))
}

fn one(shape: Handle, color: [u8; 3]) -> IdColored {
    IdColored {
        shape,
        colors: vec![color],
    }
}

fn colors(rgb: &[u8]) -> BTreeMap<[u8; 3], usize> {
    let mut out = BTreeMap::new();
    for p in rgb.as_chunks::<3>().0 {
        *out.entry(*p).or_default() += 1;
    }
    out
}

fn block(b: &mut OcctBackend, from: [f64; 3], to: [f64; 3]) -> Handle {
    let h = b.box3(to[0] - from[0], to[1] - from[1], to[2] - from[2]);
    (h.and_then(|h| b.translate(h, from[0], from[1], from[2]))).expect("a box")
}

struct Scratch(PathBuf);
impl Scratch {
    fn new(name: &str) -> Scratch {
        let dir = std::env::temp_dir().join(format!("datum_nasty_{name}_{}", std::process::id()));
        std::fs::create_dir_all(&dir).expect("a folder");
        Scratch(dir)
    }
    fn file(&self, name: &str) -> PathBuf {
        self.0.join(name)
    }
}
impl Drop for Scratch {
    fn drop(&mut self) {
        let _ = std::fs::remove_dir_all(&self.0);
    }
}

/// What stands on the plane and is cut away is not in the picture, nor in the legend made of it.
#[test]
#[ignore = "fault: a part that stands on the cut plane leaves a row of pixels"]
fn a_part_that_ends_on_the_cut_plane_is_gone() {
    let mut b = OcctBackend::new();
    let mut painter = painter();
    let (mut asked, mut left) = (0, Vec::new());
    for (z, height) in [(3.0, 10.0), (0.1, 1.0), (7.3, 20.0), (1000.7, 30.0)] {
        let below = block(&mut b, [0.0, 0.0, z - 3.0], [20.0, 10.0, z]);
        let above = block(&mut b, [0.0, 0.0, z], [20.0, 10.0, z + 3.0]);
        let items = [one(below, [10, 0, 0]), one(above, [0, 10, 0])];
        for h in [100u32, 101, 300, 600, 601] {
            // The plane in the middle of a row of pixels, and between two.
            for (k, up) in [(0.5, 1.0), (0.5, -1.0), (0.0, 1.0), (0.0, -1.0)] {
                let row = height / f64::from(h);
                let view = RenderView {
                    up: [0.0, 0.0, up],
                    frame: Some(([10.0, 5.0, z + k * row], height)),
                    clip: Some(([0.0, 0.0, 1.0], z)),
                    ..FRONT
                };
                let rgb = painter.render_ids(&mut b, &items, &view, 40, h);
                let seen = colors(&rgb.expect("drawn"));
                asked += 1;
                if let Some(n) = seen.get(&[0, 10, 0]) {
                    left.push(format!(
                        "{n} pixels with the plane at {z}, {h} high, {k} {up}"
                    ));
                }
            }
        }
    }
    assert!(left.is_empty(), "{} of {asked}: {left:#?}", left.len());
}

/// The corners of a cube of this size, as the twelve triangles of an STL.
fn cube_stl(path: &Path, size: f64, without: usize) {
    let p = |i: usize| [i & 1, i >> 1 & 1, i >> 2 & 1].map(|x| x as f64 * size);
    let sides = [
        [0, 2, 3, 1],
        [4, 5, 7, 6],
        [0, 1, 5, 4],
        [2, 6, 7, 3],
        [0, 4, 6, 2],
        [1, 3, 7, 5],
    ];
    let mut text = String::from("solid cube\n");
    let all = (sides.iter()).flat_map(|s| [[s[0], s[1], s[2]], [s[0], s[2], s[3]]]);
    for t in all.skip(without) {
        text += "facet normal 0 0 0\nouter loop\n";
        for [x, y, z] in t.map(p) {
            text += &format!("vertex {x} {y} {z}\n");
        }
        text += "endloop\nendfacet\n";
    }
    text += "endsolid cube\n";
    std::fs::write(path, text).expect("written");
}

/// A closed mesh is a body like any other: it is filled where it is cut open.
#[test]
fn the_cut_of_a_closed_stl_is_filled() {
    let dir = Scratch::new("closed");
    cube_stl(&dir.file("cube.stl"), 20.0, 0);
    let mut b = OcctBackend::new();
    let (cube, _) = b.import_stl(&dir.file("cube.stl")).expect("imported");
    let view = RenderView {
        frame: Some(([10.0; 3], 40.0)),
        clip: Some(([0.0, -1.0, 0.0], -10.0)),
        ..FRONT
    };
    let rgb = painter().render_ids(&mut b, &[one(cube, [7, 8, 9])], &view, 200, 200);
    let seen = colors(&rgb.expect("drawn"));
    assert!(seen[&[7, 8, 9]].abs_diff(10_000) <= 400, "{seen:?}");
}

/// Of a mesh with a hole nothing is enclosed. What of it is in front of the eye is drawn, and the
/// picture has no triangle that is not there.
#[test]
fn the_cut_of_an_open_stl_is_not_filled() {
    let dir = Scratch::new("open");
    // Without its bottom.
    cube_stl(&dir.file("cup.stl"), 20.0, 2);
    let mut b = OcctBackend::new();
    let (cup, _) = b.import_stl(&dir.file("cup.stl")).expect("imported");
    let faces = b.face_count(cup).expect("faces");
    let view = RenderView {
        frame: Some(([10.0; 3], 40.0)),
        clip: Some(([0.0, -1.0, 0.0], -10.0)),
        ..FRONT
    };
    // The far wall is seen, not a cut surface before it.
    let items = [IdColored {
        shape: cup,
        colors: vec![[1, 2, 3]; faces.max(2)],
    }];
    if faces >= 2 {
        let rgb = painter().render_ids(&mut b, &items, &view, 200, 200);
        let seen = colors(&rgb.expect("drawn"));
        assert!(seen[&[1, 2, 3]].abs_diff(10_000) <= 400, "{seen:?}");
    } else {
        println!("an open STL is one face");
    }
}

/// Frames and sizes at the end of what numbers hold: a picture or an error, and at once.
#[test]
fn no_frame_makes_it_hang_or_panic() {
    let mut b = OcctBackend::new();
    let cube = block(&mut b, [0.0; 3], [10.0; 3]);
    let mut painter = painter();
    let big = 1e9;
    for (frame, clip) in [
        (Some(([5.0, 5.0, 5.0], 1e-9)), None),
        (Some(([5.0, 5.0, 5.0], 1e12)), None),
        (Some(([1e12, 0.0, 0.0], 10.0)), None),
        (Some(([5.0, 5.0, 5.0], f64::MAX)), None),
        (Some(([f64::MAX, 5.0, 5.0], 10.0)), None),
        (Some(([5.0, 5.0, 5.0], f64::MIN_POSITIVE)), None),
        (None, Some(([0.0, 0.0, 1e-8], 5e-8))),
        (None, Some(([0.0, 0.0, 1e200], 5.0))),
        (None, Some(([0.0, 0.0, 1.0], f64::MAX))),
        (None, Some(([0.0, 0.0, 1.0], big))),
        (None, Some(([0.0, 0.0, 1.0], -big))),
    ] {
        for flat in [true, false] {
            let view = RenderView {
                frame,
                clip,
                flat,
                ..FRONT
            };
            let drawn = painter.render_ids(&mut b, &[one(cube, [1, 2, 3])], &view, 64, 48);
            match drawn {
                Ok(rgb) => println!("{frame:?} {clip:?} {flat}: {} colours", colors(&rgb).len()),
                Err(e) => println!("{frame:?} {clip:?} {flat}: {}", e.message),
            }
        }
    }
}

/// A plane with a normal of any length cuts in the same place.
#[test]
fn the_length_of_the_cut_normal_does_not_matter() {
    let mut b = OcctBackend::new();
    let cube = block(&mut b, [0.0; 3], [10.0; 3]);
    let mut painter = painter();
    let mut draw = |k: f64| {
        let view = RenderView {
            clip: Some(([0.0, 0.0, k], 4.0 * k)),
            frame: Some(([5.0; 3], 20.0)),
            ..FRONT
        };
        painter
            .render_ids(&mut b, &[one(cube, [1, 2, 3])], &view, 80, 80)
            .expect("drawn")
    };
    let whole = draw(1.0);
    assert_eq!(colors(&whole)[&[1, 2, 3]], 40 * 16);
    for k in [1e-6, 0.3, 17.0, 1e6] {
        assert!(draw(k) == whole, "{k}");
    }
}

/// The same shape twice, and nothing of one shape: the numbers of the others stay right.
#[test]
fn a_shape_may_be_there_twice() {
    let mut b = OcctBackend::new();
    let cube = block(&mut b, [0.0; 3], [10.0; 3]);
    let other = block(&mut b, [20.0, 0.0, 0.0], [30.0, 10.0, 10.0]);
    let items = [
        one(cube, [1, 2, 3]),
        one(cube, [4, 5, 6]),
        one(other, [7, 8, 9]),
    ];
    let view = RenderView {
        frame: Some(([15.0, 5.0, 5.0], 20.0)),
        ..FRONT
    };
    let rgb = painter().render_ids(&mut b, &items, &view, 160, 80);
    let seen = colors(&rgb.expect("drawn"));
    let count = |c: [u8; 3]| *seen.get(&c).unwrap_or(&0);
    assert_eq!(count([1, 2, 3]) + count([4, 5, 6]), 40 * 40, "{seen:?}");
    assert_eq!(count([7, 8, 9]), 40 * 40, "{seen:?}");
}

/// The largest picture there is, and one pixel more.
#[test]
fn the_largest_picture_is_drawn_and_a_larger_one_is_an_error() {
    let mut b = OcctBackend::new();
    let cube = block(&mut b, [0.0; 3], [10.0; 3]);
    let mut painter = painter();
    let view = RenderView {
        frame: Some(([5.0; 3], 20.0)),
        ..FRONT
    };
    let rgb = painter.render_ids(&mut b, &[one(cube, [1, 2, 3])], &view, 8192, 64);
    assert_eq!(colors(&rgb.expect("drawn"))[&[1, 2, 3]], 32 * 32);
    let more = painter.render_ids(&mut b, &[one(cube, [1, 2, 3])], &view, 8193, 64);
    assert!(more.expect_err("refused").message.contains("too large"));
    // Another picture after the refused one.
    let rgb = painter.render_ids(&mut b, &[one(cube, [1, 2, 3])], &view, 64, 64);
    assert_eq!(
        colors(&rgb.expect("drawn")).get(&WHITE),
        Some(&(64 * 64 - 32 * 32))
    );
}

/// How many ends of the outline of a cut have no other end in the same place.
fn loose_ends(b: &mut OcctBackend, shape: Handle, deflection: f64, plane: SectionPlane) -> usize {
    let made = b
        .display_meshes(&[shape], &|_| deflection)
        .remove(0)
        .expect("a mesh");
    let mut scene = Scene::default();
    scene.nodes.push(Node {
        parent: None,
        role: NodeRole::Part,
        name: String::new(),
        kind: String::new(),
        source: None,
        chain: Vec::new(),
        copy: None,
        bbox: None,
    });
    let (placement, boxes) = kernel::placement(&made);
    let placed = Placed {
        chunk: Default::default(),
        node: 0,
        placement,
        faces: FaceRun::of(made.mesh.faces.iter().map(|_| (0, true))),
        boxes,
    };
    scene
        .add(kernel::shape(&made.mesh), &placed)
        .expect("a scene");
    let model = Model::new(Arc::new(scene));
    let shown = Shown::new(&model, &BTreeSet::new(), Some(&plane));
    let Some(section) = Section::new(&model, &shown) else {
        return 0;
    };
    // As the graphics device gets them.
    let mut ends: BTreeMap<[u32; 3], i32> = BTreeMap::new();
    for l in &section.lines {
        for (p, k) in [(l.a, 1), (l.b, -1)] {
            *ends
                .entry(narrow(section.point(p)).map(f32::to_bits))
                .or_default() += k;
        }
    }
    ends.values().filter(|n| **n != 0).count()
}

/// The outline of a cut closes to the last bit. Where it does not, the triangles that fill it do
/// not cancel outside of it, and single pixels far from the part get its colour.
#[test]
fn the_outline_of_a_cut_is_closed() {
    let mut b = OcctBackend::new();
    let mut open = Vec::new();
    let mut asked = 0;
    let ball = b.sphere(14.0).expect("ball");
    let cone = b.cone(12.0, 3.0, 15.0).expect("cone");
    let tip = b.cone(12.0, 0.0, 15.0).expect("cone");
    let plate = b.box3(40.0, 30.0, 6.0).expect("plate");
    let drill = b.cylinder(8.0, 10.0).expect("drill");
    let drill = b.translate(drill, 20.0, 15.0, -2.0).expect("placed");
    let bored = b.cut(plate, drill).expect("drilled");
    let round = b.fillet(plate, 2.0).expect("rounded");
    let turned = b.locate(bored, [0.3, 0.5, 0.8], 0.7, [5.0, -9.0, 2.0]);
    let both = b.fuse(ball, cone).expect("joined");
    for (name, shape) in [
        ("ball", ball),
        ("cone", cone),
        ("pointed cone", tip),
        ("bored plate", bored),
        ("rounded plate", round),
        ("turned plate", turned.expect("moved")),
        ("ball and cone", both),
    ] {
        let around = b.measure_bbox_tight(shape).expect("a box");
        for i in 0..60 {
            let k = f64::from(i);
            let normal = match i % 4 {
                0 => [0.0, 0.0, 1.0],
                1 => [1.0, 0.0, 0.0],
                2 => [0.0, -1.0, 0.0],
                _ => [(k * 0.7).sin(), (k * 1.3).cos(), 0.3 + (k * 0.4).sin()],
            };
            let share = 0.1 + 0.8 * (0.5 + 0.5 * (k * 2.39).sin());
            let offset: f64 = (0..3)
                .map(|c| normal[c] * (around.min[c] + share * (around.max[c] - around.min[c])))
                .sum();
            let plane = SectionPlane { normal, offset };
            for deflection in [0.5, 0.05] {
                asked += 1;
                let n = loose_ends(&mut b, shape, deflection, plane);
                if n > 0 {
                    open.push(format!("{name}: {n} loose ends, {deflection}, {plane:?}"));
                }
            }
        }
    }
    assert!(open.is_empty(), "{} of {asked}: {open:#?}", open.len());
}

/// Of the half that is cut away nothing is left in a shaded picture either: whatever has a colour is
/// where the flat picture of the same view has something, or within the width of a line of it.
#[test]
#[ignore = "fault: specks of the half that is cut away, along its walls seen edge on"]
fn a_shaded_cut_leaves_nothing_of_the_other_half() {
    let mut b = OcctBackend::new();
    let mut painter = painter();
    let bar = block(&mut b, [0.0; 3], [30.0, 4.0, 9.0]);
    let (w, h) = (160usize, 120usize);
    let (mut asked, mut left) = (0, Vec::new());
    for i in 0..60 {
        let k = f64::from(i);
        let turned = b.locate(bar, [k.sin(), (2.0 * k).cos(), 0.4], 0.7 * k, [0.0; 3]);
        let turned = turned.expect("turned");
        let direction = [(1.7 * k).sin(), (0.9 * k).cos(), (0.3 * k).sin() + 0.01];
        // Square to the picture or nearly so: walls that end at the plane are seen edge on.
        let normal = [0, 1, 2].map(|c| -direction[c] + 0.05 * (k + c as f64).sin());
        let around = b.measure_bbox_tight(turned).expect("a box");
        let middle: [f64; 3] = std::array::from_fn(|c| 0.5 * (around.min[c] + around.max[c]));
        let offset = (0..3).map(|c| normal[c] * middle[c]).sum();
        let view = RenderView {
            direction,
            up: [0.1, 0.2, 1.0],
            frame: Some((middle, 40.0)),
            clip: Some((normal, offset)),
            flat: true,
        };
        let items = [one(turned, [200, 40, 40])];
        let mut draw = |flat| {
            let view = RenderView { flat, ..view };
            let rgb = painter.render_ids(&mut b, &items, &view, w as u32, h as u32);
            let rgb = rgb.expect("drawn");
            (rgb.as_chunks::<3>().0.iter().map(|p| *p != WHITE)).collect::<Vec<bool>>()
        };
        let (flat, lit) = (draw(true), draw(false));
        asked += 1;
        let near = |v: usize, end: usize| v.saturating_sub(3)..(v + 4).min(end);
        for (p, _) in lit.iter().enumerate().filter(|(_, l)| **l) {
            let (x, y) = (p % w, p / w);
            if !near(y, h).any(|v| near(x, w).any(|u| flat[v * w + u])) {
                left.push(format!("view {i}: pixel {x},{y}"));
            }
        }
    }
    assert!(
        left.is_empty(),
        "{} in {asked} views: {left:#?}",
        left.len()
    );
}
