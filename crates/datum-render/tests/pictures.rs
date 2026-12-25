//! Pictures of real shapes, read pixel by pixel. They need a graphics device; Mesa's software
//! driver is one.
#![cfg(feature = "pictures")]

use std::collections::BTreeMap;

use datum_core::draw::{ViewDir, ViewPicture};
use datum_core::geom::display::FaceSurface;
use datum_core::geom::{GeometryBackend, Handle};
use datum_occt::OcctBackend;
use datum_render::pictures::{solid_color, IdColored, Painter, RenderView};

/// Looking along +Y with Z up.
const FRONT: RenderView = RenderView {
    direction: [0.0, 1.0, 0.0],
    up: [0.0, 0.0, 1.0],
    frame: None,
    clip: None,
    flat: true,
};
const WHITE: [u8; 3] = [255; 3];

fn plate_with_bore(b: &mut OcctBackend) -> Handle {
    let plate = b.box3(40.0, 30.0, 6.0).expect("plate");
    let drill = b.cylinder(8.0, 10.0).expect("drill");
    let drill = b.translate(drill, 20.0, 15.0, -2.0).expect("placed");
    b.cut(plate, drill).expect("drilled")
}

fn painter() -> Painter {
    Painter::new().unwrap_or_else(|e| panic!("{e}"))
}

fn one(shape: Handle, color: [u8; 3]) -> IdColored {
    IdColored {
        shape,
        colors: vec![color],
    }
}

/// A picture that can be asked for single pixels.
struct Picture {
    w: usize,
    pixels: Vec<[u8; 3]>,
}

impl Picture {
    fn of(rgb: Vec<u8>, [w, h]: [u32; 2]) -> Picture {
        assert_eq!(rgb.len(), 3 * w as usize * h as usize);
        Picture {
            w: w as usize,
            pixels: rgb.as_chunks::<3>().0.to_vec(),
        }
    }

    fn at(&self, x: usize, y: usize) -> [u8; 3] {
        self.pixels[y * self.w + x]
    }

    /// How many pixels each colour has.
    fn colors(&self) -> BTreeMap<[u8; 3], usize> {
        let mut out = BTreeMap::new();
        for p in &self.pixels {
            *out.entry(*p).or_default() += 1;
        }
        out
    }

    /// From where to where something is drawn, across and down.
    fn drawn(&self) -> [[usize; 2]; 2] {
        let there = (self.pixels.iter().enumerate()).filter(|(_, p)| **p != WHITE);
        let there: Vec<[usize; 2]> = there.map(|(i, _)| [i % self.w, i / self.w]).collect();
        [0, 1].map(|k| {
            let all = there.iter().map(|p| p[k]);
            [all.clone().min().expect("drawn"), all.max().expect("drawn")]
        })
    }
}

/// Every pixel of a flat picture has a colour its legend names.
#[test]
fn a_flat_picture_has_only_the_given_colours() {
    let mut b = OcctBackend::new();
    let plate = plate_with_bore(&mut b);
    let ball = b.sphere(7.0).expect("ball");
    let ball = b.translate(ball, 8.0, 8.0, 9.0).expect("placed");
    let faces = b.face_count(plate).expect("faces");
    // Neighbouring numbers, as a picture that tells faces apart by colour uses them.
    let mut given: Vec<[u8; 3]> = (0..faces).map(|k| [0, 0, 1 + k as u8]).collect();
    let plate = IdColored {
        shape: plate,
        colors: given.clone(),
    };
    let items = [plate, one(ball, [200, 101, 3])];
    given.extend([[200, 101, 3], WHITE]);
    let mut painter = painter();
    for clip in [None, Some(([0.0, 1.0, 0.0], 15.0))] {
        let view = RenderView {
            direction: [1.0, 1.0, -1.0],
            clip,
            ..FRONT
        };
        let rgb = (painter.render_ids(&mut b, &items, &view, 320, 240)).expect("drawn");
        let seen = Picture::of(rgb, [320, 240]).colors();
        assert!(seen.keys().all(|c| given.contains(c)), "{seen:?}");
        // Three sides, the ball and the background.
        assert!(seen.len() >= 5, "{seen:?}");
    }
}

/// Of 256 shades of each channel none comes out as its neighbour.
#[test]
fn every_colour_comes_out_as_it_was_given() {
    let mut b = OcctBackend::new();
    let cube = b.box3(10.0, 10.0, 10.0).expect("box");
    let mut painter = painter();
    for v in 0..=255u8 {
        let color = [v, 255 - v, v / 2 + 7];
        let view = RenderView {
            frame: Some(([5.0; 3], 1.0)),
            ..FRONT
        };
        let rgb = (painter.render_ids(&mut b, &[one(cube, color)], &view, 8, 8)).expect("drawn");
        assert_eq!(Picture::of(rgb, [8, 8]).pixels, vec![color; 64]);
    }
}

#[test]
fn a_frame_sets_the_scale_of_a_picture() {
    let mut b = OcctBackend::new();
    let cube = b.box3(10.0, 10.0, 10.0).expect("box");
    let mut painter = painter();
    // 40 mm high: 0.2 mm a pixel across the wide picture, 0.1 mm across the tall one.
    for (w, h, side) in [(400u32, 200u32, 50usize), (200, 400, 100)] {
        let view = RenderView {
            // The cube is 5 mm left of the middle.
            frame: Some(([10.0, 5.0, 5.0], 40.0)),
            ..FRONT
        };
        let rgb = painter.render_ids(&mut b, &[one(cube, [10, 20, 30])], &view, w, h);
        let [[x0, x1], [y0, y1]] = Picture::of(rgb.expect("drawn"), [w, h]).drawn();
        let near = |a: usize, b: usize| a.abs_diff(b) <= 1;
        assert!(
            near(x1 - x0 + 1, side) && near(y1 - y0 + 1, side),
            "{w}x{h}"
        );
        assert!(near(x1 + 1, w as usize / 2), "{w}x{h}: {x0}..{x1}");
        assert!(near(y0 + side / 2, h as usize / 2), "{w}x{h}: {y0}..{y1}");
    }
}

/// Without a frame all of it is there, with a margin of 5 %.
#[test]
fn a_picture_without_a_frame_fits_everything() {
    let mut b = OcctBackend::new();
    let long = b.box3(80.0, 10.0, 10.0).expect("box");
    let rgb = painter().render_ids(&mut b, &[one(long, [1, 2, 3])], &FRONT, 420, 100);
    let [[x0, x1], [y0, y1]] = Picture::of(rgb.expect("drawn"), [420, 100]).drawn();
    let near = |a: usize, b: usize| a.abs_diff(b) <= 1;
    // 5 pixels per mm.
    assert!(near(x0, 10) && near(x1, 409), "{x0}..{x1}");
    assert!(near(y0, 25) && near(y1, 74), "{y0}..{y1}");
}

#[test]
fn a_cut_shows_the_inside() {
    let mut b = OcctBackend::new();
    let plate = plate_with_bore(&mut b);
    let made = b.display_meshes(&[plate], &|_| 0.1).remove(0);
    let faces = &made.expect("mesh").mesh.faces;
    let bore = (faces.iter())
        .position(|f| matches!(f.surface, FaceSurface::Cylinder { .. }))
        .expect("a bore");
    let mut each = vec![[200, 0, 0]; faces.len()];
    each[bore] = [0, 0, 200];
    // 48 x 12 mm at 10 pixels per mm around the 40 x 6 mm plate.
    let frame = Some(([20.0, 15.0, 3.0], 12.0));
    let half = Some(([0.0, -1.0, 0.0], -15.0));
    let mut painter = painter();
    let mut draw = |colors: &[[u8; 3]], clip| {
        let item = IdColored {
            shape: plate,
            colors: colors.to_vec(),
        };
        let view = RenderView {
            frame,
            clip,
            ..FRONT
        };
        let rgb = painter.render_ids(&mut b, &[item], &view, 480, 120);
        Picture::of(rgb.expect("drawn"), [480, 120]).colors()
    };
    let near = |n: usize, want: usize| n.abs_diff(want) * 50 < want;

    let whole = draw(&each, None);
    assert!(near(whole[&[200, 0, 0]], 24000) && !whole.contains_key(&[0, 0, 200]));
    // Cut through the middle, the bore's far half is all there is of a face; the material
    // beside it belongs to none.
    let cut = draw(&each, half);
    assert!(near(cut[&[0, 0, 200]], 4800), "{cut:?}");
    assert!(cut.get(&[200, 0, 0]).is_none_or(|n| *n < 100), "{cut:?}");
    // A shape of one colour fills the cut with it.
    let cut = draw(&[[7, 8, 9]], half);
    assert!(near(cut[&[7, 8, 9]], 24000), "{cut:?}");
}

/// A cut surface hides what is behind it, and one body in another shows in its own colour.
#[test]
fn the_cuts_of_two_bodies_stay_apart() {
    let mut b = OcctBackend::new();
    let block = b.box3(40.0, 20.0, 20.0).expect("block");
    let pin = b.cylinder(8.0, 20.0).expect("pin");
    let pin = b.translate(pin, 20.0, 10.0, 0.0).expect("placed");
    let behind = b.box3(40.0, 5.0, 20.0).expect("block");
    let behind = b.translate(behind, 0.0, 30.0, 0.0).expect("placed");
    let items = [
        one(block, [10, 0, 0]),
        one(pin, [0, 10, 0]),
        one(behind, [0, 0, 10]),
    ];
    let view = RenderView {
        frame: Some(([20.0, 10.0, 10.0], 20.0)),
        clip: Some(([0.0, -1.0, 0.0], -10.0)),
        ..FRONT
    };
    let rgb = painter().render_ids(&mut b, &items, &view, 400, 200);
    let picture = Picture::of(rgb.expect("drawn"), [400, 200]);
    // 10 pixels per mm: the pin is 80 wide in the middle.
    assert_eq!(picture.at(200, 100), [0, 10, 0]);
    assert_eq!(picture.at(165, 100), [0, 10, 0]);
    assert_eq!(picture.at(155, 100), [10, 0, 0]);
    let seen = picture.colors();
    assert!(!seen.contains_key(&[0, 0, 10]), "{seen:?}");
    assert!(seen[&[0, 10, 0]].abs_diff(80 * 200) <= 400, "{seen:?}");
}

/// An open surface has no material that a plane could cut: nothing is filled.
#[test]
fn a_surface_that_is_cut_stays_open() {
    let mut b = OcctBackend::new();
    // A patch that arches over 20 x 20 mm, 5 mm high.
    let mut points = Vec::new();
    for i in 0..5 {
        for k in 0..5 {
            let (x, y) = (5.0 * f64::from(i), 5.0 * f64::from(k));
            points.push([x, y, 5.0 - (x - 10.0) * (x - 10.0) / 20.0]);
        }
    }
    let arch = b.surface_patch(5, &points).expect("a patch");
    let view = RenderView {
        frame: Some(([10.0, 10.0, 2.5], 20.0)),
        clip: Some(([0.0, -1.0, 0.0], -10.0)),
        ..FRONT
    };
    let rgb = painter().render_ids(&mut b, &[one(arch, [9, 9, 9])], &view, 200, 200);
    let seen = Picture::of(rgb.expect("drawn"), [200, 200]).colors();
    // Seen edge on it is a line at most; filled it would cover 6000 pixels.
    assert!(seen[&WHITE] > 200 * 200 - 1500, "{seen:?}");
}

/// Meshes are kept from one picture to the next, and never show in it.
#[test]
fn a_picture_does_not_depend_on_the_ones_before() {
    let far = RenderView {
        direction: [1.0, 1.0, -1.0],
        ..FRONT
    };
    let near = RenderView {
        frame: Some(([20.0, 11.0, 6.0], 2.0)),
        ..far
    };
    let shaded = RenderView { flat: false, ..far };
    let draw = |views: &[RenderView]| {
        let mut b = OcctBackend::new();
        let item = [one(plate_with_bore(&mut b), [1, 2, 3])];
        let mut painter = painter();
        let mut draw = |v| painter.render_ids(&mut b, &item, v, 160, 120);
        let mut pictures = views.iter().map(|v| draw(v).expect("drawn"));
        pictures.next_back().expect("a picture")
    };
    assert!(draw(&[near, far]) == draw(&[far]));
    assert!(draw(&[far, shaded, far, near]) == draw(&[near]));
    assert!(draw(&[far, near, shaded]) == draw(&[shaded]));
}

#[test]
fn a_shaded_picture_has_light_and_lines() {
    let mut b = OcctBackend::new();
    let ball = b.sphere(10.0).expect("ball");
    let cube = b.box3(10.0, 10.0, 10.0).expect("box");
    let cube = b.translate(cube, 10.0, -5.0, -5.0).expect("moved");
    let items = [one(ball, [200, 60, 60]), one(cube, [60, 60, 200])];
    let view = RenderView {
        flat: false,
        ..FRONT
    };
    let rgb = painter().render_ids(&mut b, &items, &view, 320, 240);
    let seen = Picture::of(rgb.expect("drawn"), [320, 240]).colors();
    let reds = seen.keys().filter(|c| c[0] > c[2].saturating_add(40));
    let reds = reds.count();
    assert!(reds > 20, "the ball has {reds} shades");
    let dark = seen.iter().filter(|(c, _)| c.iter().all(|v| *v < 40));
    let dark: usize = dark.map(|(_, n)| n).sum();
    assert!(dark > 200, "the box and the ball have an outline: {dark}");
    let white = seen[&WHITE];
    assert!(white > 320 * 240 / 3, "the paper is white: {white}");
}

/// Each solid of a shape has the next colour of the palette, wherever it is in the picture.
#[test]
fn every_solid_has_a_palette_colour() {
    let mut b = OcctBackend::new();
    let cube = b.box3(10.0, 10.0, 10.0).expect("box");
    let place = |b: &mut OcctBackend, i: i32| b.translate(cube, 20.0 * f64::from(i), 0.0, 0.0);
    let solids = [0, 1, 2].map(|i| place(&mut b, i).expect("placed"));
    let all = b.compound(&solids).expect("together");
    let picture = ViewPicture {
        view: ViewDir::Top,
        center: [25.0, 5.0, 0.0],
        height: 10.0,
        w: 500,
        h: 100,
    };
    let rgb = painter().render_view(&mut b, all, &picture).expect("drawn");
    let picture = Picture::of(rgb, [500, 100]);
    for i in 0..3 {
        // Lit from above: near the colour itself, in all channels alike.
        let (seen, own) = (picture.at(50 + 200 * i, 50), solid_color(i));
        let over: [i32; 3] = std::array::from_fn(|k| i32::from(seen[k]) - i32::from(own[k]));
        assert!(over.iter().all(|d| d.abs() <= 30), "{i}: {over:?}");
        let (least, most) = (over.iter().min(), over.iter().max());
        assert!(
            most.expect("three") - least.expect("three") <= 12,
            "{i}: {over:?}"
        );
    }
    assert_eq!(picture.at(150, 50), WHITE);
}

/// A sheet shows a view as seen from its side: the front of the part is at the bottom of its top
/// view, and its right side is on the right of the front view.
#[test]
fn a_view_of_a_drawing_is_seen_from_its_side() {
    let mut b = OcctBackend::new();
    let left = b.box3(10.0, 10.0, 10.0).expect("box");
    let right = b.translate(left, 30.0, 0.0, 0.0).expect("placed");
    let back = b.translate(left, 0.0, 30.0, 0.0).expect("placed");
    let all = b.compound(&[left, right, back]).expect("together");
    let mut painter = painter();
    let mut drawn = |view, center, at: [[usize; 2]; 4]| {
        let picture = ViewPicture {
            view,
            center,
            height: 40.0,
            w: 80,
            h: 80,
        };
        let rgb = painter.render_view(&mut b, all, &picture).expect("drawn");
        let picture = Picture::of(rgb, [80, 80]);
        at.map(|[x, y]| picture.at(x, y) != WHITE)
    };
    let corners = [[10, 70], [70, 70], [10, 10], [70, 10]];
    let top = drawn(ViewDir::Top, [20.0, 20.0, 0.0], corners);
    assert_eq!(top, [true, true, true, false]);
    let front = drawn(ViewDir::Front, [20.0, 0.0, 20.0], corners);
    assert_eq!(front, [true, true, false, false]);
    // From the right the back is on the right.
    let right = drawn(ViewDir::Right, [0.0, 20.0, 20.0], corners);
    assert_eq!(right, [true, true, false, false]);
}

#[test]
fn a_picture_that_cannot_be_drawn_is_an_error() {
    let mut b = OcctBackend::new();
    let cube = b.box3(10.0, 10.0, 10.0).expect("box");
    let item = |n: usize| IdColored {
        shape: cube,
        colors: vec![[1, 2, 3]; n],
    };
    let mut painter = painter();
    let mut fails = |items: &[IdColored], view: RenderView, w| {
        let drawn = painter.render_ids(&mut b, items, &view, w, 48);
        drawn.expect_err("refused").message
    };
    assert!(fails(&[item(5)], FRONT, 64).contains("6 faces but 5 colours"));
    fails(&[item(0)], FRONT, 64);
    fails(&[], FRONT, 64);
    fails(&[item(1)], FRONT, 0);
    assert!(fails(&[item(1)], FRONT, 1_000_000).contains("too large"));
    let none = [0.0; 3];
    for view in [
        RenderView {
            direction: none,
            ..FRONT
        },
        RenderView {
            frame: Some((none, 0.0)),
            ..FRONT
        },
        RenderView {
            clip: Some((none, 1.0)),
            ..FRONT
        },
    ] {
        fails(&[item(1)], view, 64);
    }
}

/// An up along the line of sight says nothing: another one is taken.
#[test]
fn a_page_up_along_the_view_still_gives_a_picture() {
    let mut b = OcctBackend::new();
    let cube = b.box3(10.0, 10.0, 10.0).expect("box");
    let view = RenderView {
        up: FRONT.direction,
        ..FRONT
    };
    let rgb = painter().render_ids(&mut b, &[one(cube, [1, 2, 3])], &view, 64, 64);
    let seen = Picture::of(rgb.expect("drawn"), [64, 64]).colors();
    assert!(seen[&[1, 2, 3]] > 3000, "{seen:?}");
}

/// What was looked at before an export never shows in its bytes.
#[test]
fn a_picture_leaves_the_export_of_a_shape_alone() {
    let dir = std::env::temp_dir().join(format!("datum_render_export_{}", std::process::id()));
    std::fs::create_dir_all(&dir).expect("a folder");
    let path = dir.join("plate.stl");
    let stl = |looked: bool| {
        let mut b = OcctBackend::new();
        let h = plate_with_bore(&mut b);
        if looked {
            let mut painter = painter();
            let item = [one(h, [9, 9, 9])];
            (painter.render_ids(&mut b, &item, &FRONT, 64, 48)).expect("drawn");
            (painter.render_shaded(&mut b, h, &FRONT, 64, 48)).expect("drawn");
        }
        b.write_stl(h, &path, 0.1).expect("written");
        std::fs::read(&path).expect("read")
    };
    let same = stl(true) == stl(false);
    let _ = std::fs::remove_file(&path);
    let _ = std::fs::remove_dir(&dir);
    assert!(same, "the export changed");
}
