//! `survey` (the body table of `datum inspect`) against the real kernel: only a CLOSED
//! shell encloses a volume. A watertight STL mesh — read as a sewn shell of triangles, not a
//! solid — reports its volume and centroid; an OPEN mesh (a surface) reports no volume and
//! takes its centroid from its area, wherever it lies (the divergence integral of an open
//! shell depends on the origin, so it must never be printed as a volume).

use std::path::{Path, PathBuf};

use datum_core::geom::GeometryBackend;
use datum_occt::OcctBackend;

fn scratch(tag: &str) -> PathBuf {
    let dir =
        std::env::temp_dir().join(format!("datum_survey_volume_{tag}_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    std::fs::create_dir_all(&dir).expect("scratch dir");
    dir
}

/// One side of a box: its name, outward normal and corners.
type Side<'a> = (&'a str, [f64; 3], [[f64; 3]; 4]);

/// An ASCII STL of the box `lo..hi` (two triangles per side, wound outward), leaving out
/// the sides named in `skip` (`"top"` …).
fn box_stl(path: &Path, lo: [f64; 3], hi: [f64; 3], skip: &[&str]) {
    let [x0, y0, z0] = lo;
    let [x1, y1, z1] = hi;
    // Each side's corners counter-clockwise seen from outside.
    let sides: [Side; 6] = [
        (
            "bottom",
            [0.0, 0.0, -1.0],
            [[x0, y0, z0], [x0, y1, z0], [x1, y1, z0], [x1, y0, z0]],
        ),
        (
            "top",
            [0.0, 0.0, 1.0],
            [[x0, y0, z1], [x1, y0, z1], [x1, y1, z1], [x0, y1, z1]],
        ),
        (
            "front",
            [0.0, -1.0, 0.0],
            [[x0, y0, z0], [x1, y0, z0], [x1, y0, z1], [x0, y0, z1]],
        ),
        (
            "back",
            [0.0, 1.0, 0.0],
            [[x0, y1, z0], [x0, y1, z1], [x1, y1, z1], [x1, y1, z0]],
        ),
        (
            "left",
            [-1.0, 0.0, 0.0],
            [[x0, y0, z0], [x0, y0, z1], [x0, y1, z1], [x0, y1, z0]],
        ),
        (
            "right",
            [1.0, 0.0, 0.0],
            [[x1, y0, z0], [x1, y1, z0], [x1, y1, z1], [x1, y0, z1]],
        ),
    ];
    let mut s = String::from("solid box\n");
    for (name, n, c) in sides {
        if skip.contains(&name) {
            continue;
        }
        for tri in [[c[0], c[1], c[2]], [c[0], c[2], c[3]]] {
            s.push_str(&format!(
                "facet normal {} {} {}\n outer loop\n",
                n[0], n[1], n[2]
            ));
            for v in tri {
                s.push_str(&format!("  vertex {} {} {}\n", v[0], v[1], v[2]));
            }
            s.push_str(" endloop\nendfacet\n");
        }
    }
    s.push_str("endsolid box\n");
    std::fs::write(path, s).expect("write STL");
}

/// The surveys of every body of an STL, as `datum inspect` reads it (import, then its
/// solids — the shell itself when it holds none).
fn surveys(path: &Path) -> Vec<datum_core::inspect::Survey> {
    let mut b = OcctBackend::new();
    let (h, _) = b.import_stl(path).expect("import STL");
    let bodies = b.solids_of(h).expect("bodies");
    bodies
        .into_iter()
        .map(|h| b.survey(h).expect("survey"))
        .collect()
}

// Value: protects=only closed shells contribute volume in `survey` (datum inspect's body table); fails_when=an open shell's origin-dependent divergence integral is reported as its volume, or a watertight STL shell (no solid) loses its volume; why_new=no test surveyed a mesh or an open surface; seam=none; no_claim=open shells with interior (non-manifold) edges, STEP surface models.
#[test]
fn a_watertight_stl_reports_its_volume_and_an_open_one_none() {
    let dir = scratch("stl");
    // Far from the origin: an open shell's divergence integral is large there.
    let (lo, hi) = ([100.0, 200.0, 300.0], [110.0, 220.0, 330.0]);

    let closed = dir.join("closed.stl");
    box_stl(&closed, lo, hi, &[]);
    let s = surveys(&closed);
    assert_eq!(s.len(), 1, "one body");
    let s = &s[0];
    assert_eq!(s.solids, 0, "an STL reads as a shell, not a solid");
    assert!(
        (s.volume - 6000.0).abs() < 1e-6,
        "volume {} {s:?}",
        s.volume
    );
    assert!((s.area - 2200.0).abs() < 1e-6, "area {}", s.area);
    for (c, want) in s.centroid.iter().zip([105.0, 210.0, 315.0]) {
        assert!((c - want).abs() < 1e-6, "centroid {:?}", s.centroid);
    }

    let open = dir.join("open.stl");
    box_stl(&open, lo, hi, &["top"]);
    let s = surveys(&open);
    assert_eq!(s.len(), 1, "one body");
    let s = &s[0];
    assert_eq!(
        s.volume, 0.0,
        "an open shell encloses no volume: {}",
        s.volume
    );
    // bottom 10x20 + front/back 10x30 + left/right 20x30
    assert!((s.area - 2000.0).abs() < 1e-6, "area {}", s.area);
    // the area centroid: z = (200*300 + 1200*315 + 600*315) / 2000
    let zc = (200.0 * 300.0 + 1800.0 * 315.0) / 2000.0;
    for (c, want) in s.centroid.iter().zip([105.0, 210.0, zc]) {
        assert!((c - want).abs() < 1e-6, "centroid {:?}", s.centroid);
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// A Ø10 x 8 cylinder whose wall is one PERIODIC B-spline face of three spans.
// Value: protects=the volume, area, centroid and moments of inertia of a body with a face of several spans are the exact ones, in `volume`, `surface_area`, `centroid` and the survey alike; fails_when=a face is integrated across its knots by one rule (OCCT's own: 634.07 mm^3 and 409.08 mm^2 here, the centroid 0.035 mm and the moments up to 3.8 % off); why_new=the volume tests had analytic faces and straight STL facets only; seam=none; no_claim=none
#[test]
fn a_cylinder_of_spline_spans_measures_its_closed_form() {
    use std::f64::consts::PI;
    let file = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/periodic_bspline_cylinder.step"
    );
    let mut b = OcctBackend::new();
    let (h, _) = b.import_step(Path::new(file)).expect("import");
    let survey = b.survey(h).expect("survey");
    for (got, want) in [
        (b.volume(h).expect("volume"), 200.0 * PI),
        (survey.volume, 200.0 * PI),
        (b.surface_area(h).expect("area"), 130.0 * PI),
        (survey.area, 130.0 * PI),
    ] {
        assert!((got - want).abs() < 1e-9 * want, "{got} for {want}");
    }
    let middle = [0.0, 0.0, 4.0];
    near(b.centroid(h).expect("centroid"), middle, 1e-9);
    near(survey.centroid, middle, 1e-9);
    // m r^2 / 2 about its axis, m (3 r^2 + h^2) / 12 across it.
    let across = 200.0 * PI * (3.0 * 25.0 + 64.0) / 12.0;
    near(survey.moments, [across, across, 2500.0 * PI], 1e-6);
}

fn near(got: [f64; 3], want: [f64; 3], tolerance: f64) {
    for (g, w) in got.iter().zip(want) {
        assert!((g - w).abs() < tolerance, "{got:?} for {want:?}");
    }
}

/// The integral of x_i x_j over the body about the origin, from its survey.
fn second_moments(s: &datum_core::inspect::Survey) -> [[f64; 3]; 3] {
    let trace: f64 = s.moments.iter().sum();
    std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            let inertia: f64 = (0..3)
                .map(|k| s.moments[k] * s.axes[k][i] * s.axes[k][j])
                .sum();
            let own = if i == j { trace / 2.0 } else { 0.0 } - inertia;
            own + s.volume * s.centroid[i] * s.centroid[j]
        })
    })
}

// Value: protects=the centroid and the inertia of a body (its moments and their axes) are those of its closed form, on every kind of analytic face, off its own axis and far from the origin; fails_when=a moment's flux is divided wrongly, or the parts are put together about the wrong point; why_new=no test read the moments or the axes of a body; seam=none; no_claim=faces of several spans (the cylinder above), faces that meet only to within a tolerance (the rails of boolean_operands.rs).
#[test]
fn a_body_has_the_centroid_and_the_inertia_of_its_closed_form() {
    use std::f64::consts::PI;
    let mut b = OcctBackend::new();
    // A cone frustum O12 to O4, 9 high.
    let cone = b.cone(12.0, 4.0, 9.0).expect("cone");
    let s = b.survey(cone).expect("survey");
    let volume = PI * 9.0 / 3.0 * (36.0 + 12.0 + 4.0);
    assert!((s.volume - volume).abs() < 1e-9 * volume);
    near(
        s.centroid,
        [0.0, 0.0, 9.0 / 4.0 * (36.0 + 24.0 + 12.0) / 52.0],
        1e-10,
    );
    let spin = PI * 9.0 * (6f64.powi(5) - 2f64.powi(5)) / (10.0 * 4.0);
    assert!((s.moments[2] - spin).abs() < 1e-9 * spin, "{:?}", s.moments);
    // A ball O14: every axis is one.
    let ball = b.sphere(14.0).expect("ball");
    let ball = b.translate(ball, 1.0, 2.0, 3.0).expect("move");
    let s = b.survey(ball).expect("survey");
    near(s.centroid, [1.0, 2.0, 3.0], 1e-10);
    let spin = 0.4 * 4.0 / 3.0 * PI * 7f64.powi(5);
    near(s.moments, [spin; 3], 1e-9 * spin);
    // 60 deg of a ring of section O6 about a radius of 20: nothing of it lies along an axis. Then
    // far from the origin, where its own size is lost among the digits of the place.
    let section = b
        .profile_outline(&datum_core::geom::circle_outline((20.0, 0.0), 3.0))
        .expect("section");
    let turn = PI / 3.0;
    let ring = b
        .revolve_profile(section, datum_core::geom::ProfileAxis::Y, turn)
        .expect("ring");
    let volume = turn * 20.0 * PI * 9.0;
    let across = volume * (400.0 + 0.75 * 9.0);
    let (sin, cos) = turn.sin_cos();
    let reach = (400.0 + 9.0 / 4.0) / 20.0 / turn;
    let middle = [reach * sin, reach * (1.0 - cos), 0.0];
    let want = [
        [
            across * (0.5 + sin * cos / (2.0 * turn)),
            across * sin * sin / (2.0 * turn),
            0.0,
        ],
        [
            across * sin * sin / (2.0 * turn),
            across * (0.5 - sin * cos / (2.0 * turn)),
            0.0,
        ],
        [0.0, 0.0, volume * 9.0 / 4.0],
    ];
    let s = b.survey(ring).expect("survey");
    near(s.centroid, middle, 1e-10);
    for (got, want) in second_moments(&s).into_iter().zip(want) {
        near(got, want, 1e-9 * across);
    }
    let at = [3e4, -2e4, 1e4];
    let far = b.translate(ring, at[0], at[1], at[2]).expect("move");
    let there = b.survey(far).expect("survey");
    near(
        there.centroid,
        std::array::from_fn(|i| middle[i] + at[i]),
        1e-9,
    );
    near(there.moments, s.moments, 1e-8 * across);
}

/// A pyramid 12 high on a square of side 10, its four slopes ONE degree-1 spline face of four spans
/// round and one up, whose upper side is the tip. `tip`: whether the face has the edge without length
/// that lies there; `seam`: whether it has the edge it is closed along.
fn pyramid(b: &mut OcctBackend, tip: bool, seam: bool) -> datum_core::geom::Handle {
    use datum_core::geom::{
        BSplineSurface, BrepCoedge, BrepCurve, BrepCurve2d, BrepDesc, BrepEdge, BrepFace,
        BrepFrame, BrepLoop, BrepPcurve, BrepShell, BrepSolid, BrepSurface, BrepVertex,
    };
    let foot = [
        [5.0, 5.0, 0.0],
        [-5.0, 5.0, 0.0],
        [-5.0, -5.0, 0.0],
        [5.0, -5.0, 0.0],
    ];
    let peak = [0.0, 0.0, 12.0];
    let vertices = (foot.iter().chain([&peak]))
        .map(|&point| BrepVertex {
            point,
            tolerance: 1e-7,
        })
        .collect();
    let straight = |start: usize, end: usize| {
        let (p, q) = (foot[start], *foot.get(end).unwrap_or(&peak));
        let d: [f64; 3] = std::array::from_fn(|i| q[i] - p[i]);
        let length = d.iter().map(|v| v * v).sum::<f64>().sqrt();
        BrepEdge {
            curve: Some(BrepCurve::Line {
                origin: p,
                dir: d.map(|v| v / length),
            }),
            range: [0.0, length],
            start,
            end,
            tolerance: 1e-7,
        }
    };
    let mut edges: Vec<BrepEdge> = (0..4).map(|i| straight(i, (i + 1) % 4)).collect();
    edges.push(straight(0, 4));
    edges.push(BrepEdge {
        curve: None,
        range: [0.0, 40.0],
        start: 4,
        end: 4,
        tolerance: 1e-7,
    });
    // The surface's parameters run as the edges do: along v as long as the seam, along u as the foot.
    let up = edges[4].range[1];
    let coedge = |edge: usize, reversed: bool, origin: [f64; 2], dir: [f64; 2]| BrepCoedge {
        edge,
        reversed,
        pcurve: Some(BrepPcurve {
            curve: BrepCurve2d::Line { origin, dir },
            range: edges[edge].range,
        }),
    };
    // Once round the foot and once round the tip, joined by the seam where it is there.
    let mut foot_loop: Vec<BrepCoedge> = (0..4)
        .map(|i| coedge(i, false, [10.0 * i as f64, 0.0], [1.0, 0.0]))
        .collect();
    let mut tip_loop: Vec<BrepCoedge> = (tip.then(|| coedge(5, true, [0.0, up], [1.0, 0.0])))
        .into_iter()
        .collect();
    if seam {
        foot_loop.push(coedge(4, false, [40.0, 0.0], [0.0, 1.0]));
        foot_loop.append(&mut tip_loop);
        foot_loop.push(coedge(4, true, [0.0, 0.0], [0.0, 1.0]));
    }
    let slopes = [foot_loop, tip_loop];
    let below = (0..4).rev().map(|i| BrepCoedge {
        edge: i,
        reversed: true,
        pcurve: None,
    });
    let face = |surface: BrepSurface, loops: &[Vec<BrepCoedge>]| BrepFace {
        surface,
        reversed: false,
        loops: (loops.iter().filter(|l| !l.is_empty()))
            .map(|l| BrepLoop { coedges: l.clone() })
            .collect(),
        tolerance: 1e-7,
    };
    let slope = BSplineSurface {
        u_degree: 1,
        v_degree: 1,
        nu: 5,
        nv: 2,
        poles: (0..5).flat_map(|i| [foot[i % 4], peak]).collect(),
        weights: None,
        u_knots: (0..5).map(|i| 10.0 * i as f64).collect(),
        u_mults: vec![2, 1, 1, 1, 2],
        v_knots: vec![0.0, up],
        v_mults: vec![2, 2],
        u_periodic: false,
        v_periodic: false,
    };
    let floor = BrepFrame {
        origin: [0.0; 3],
        x: [1.0, 0.0, 0.0],
        y: [0.0, -1.0, 0.0],
        z: [0.0, 0.0, -1.0],
    };
    let desc = BrepDesc {
        vertices,
        edges,
        faces: vec![
            face(BrepSurface::BSpline(slope), &slopes),
            face(BrepSurface::Plane { frame: floor }, &[below.collect()]),
        ],
        shells: vec![BrepShell {
            faces: vec![0, 1],
            closed: true,
        }],
        solids: vec![BrepSolid { shells: vec![0] }],
        loose_faces: vec![],
    };
    b.brep_rebuild(&desc).expect("rebuild")
}

// Value: protects=a face whose boundary lacks an edge is either measured right or said not to be known; fails_when=what the boundary's ends leave open is passed over in silence (a cone without the edge at its tip lost its whole slope, 260 of 360 mm^2 here, "known to 1e-13"); why_new=every face measured before had all its edges; seam=OcctBackend::brep_rebuild (no import and no boolean was found that leaves such an edge out); no_claim=a missing hole, a face with a pole at both ends.
#[test]
fn a_boundary_without_an_edge_is_measured_right_or_not_known() {
    let mut b = OcctBackend::new();
    // Four slopes of 10 x 13 / 2 and the foot; 10 x 10 x 12 / 3.
    let (area, volume) = (360.0, 400.0);
    for (tip, seam) in [(true, true), (false, true), (true, false), (false, false)] {
        let h = pyramid(&mut b, tip, seam);
        let what = format!("tip {tip}, seam {seam}");
        let volume_error = b.volume_error(h).expect("volume error");
        let s = b.survey(h).expect("survey");
        if seam {
            assert!(s.area_error < 1e-9 && volume_error < 1e-9, "{what}: {s:?}");
        }
        assert!(
            (s.area - area).abs() <= s.area_error + 1e-9,
            "{what}: {s:?}"
        );
        let got = b.volume(h).expect("volume");
        assert!((got - volume).abs() <= volume_error + 1e-9, "{what}: {got}");
    }
}

// Value: protects=a flat closed body has no volume and takes its centroid and inertia from its area, wherever it lies; fails_when=the rounding of its place counts as a volume (2e-12 mm^3 two metres from the origin, so that its centroid was "off by an unknown amount"); why_new=the bodies above enclose something or are open; seam=none; no_claim=a body that is only thin.
#[test]
fn a_flat_body_has_the_centroid_of_its_area_wherever_it_lies() {
    let dir = scratch("flat");
    // A slanted parallelogram, two triangles there and two back, along the other diagonal.
    let (along, over) = ([6.228, 8.304, 13.84], [-7.28, 5.46, 0.0]);
    for (k, at) in [[0.1, -0.2, 0.3], [1000.1, -2000.2, 333.3]]
        .into_iter()
        .enumerate()
    {
        let corner = |s: f64, t: f64| -> [f64; 3] {
            std::array::from_fn(|i| at[i] + s * along[i] + t * over[i])
        };
        let p = [
            corner(0.0, 0.0),
            corner(1.0, 0.0),
            corner(1.0, 1.0),
            corner(0.0, 1.0),
        ];
        let mut stl = String::from("solid flat\n");
        for triangle in [[0, 1, 2], [0, 2, 3], [1, 0, 3], [1, 3, 2]] {
            stl.push_str("facet normal 0 0 0\n outer loop\n");
            for v in triangle.map(|i: usize| p[i]) {
                stl.push_str(&format!("  vertex {} {} {}\n", v[0], v[1], v[2]));
            }
            stl.push_str(" endloop\nendfacet\n");
        }
        stl.push_str("endsolid flat\n");
        let path = dir.join(format!("flat{k}.stl"));
        std::fs::write(&path, stl).expect("write STL");
        let s = &surveys(&path)[0];
        assert_eq!(s.volume, 0.0, "{s:?}");
        assert!(s.volume_error < 1e-9, "{s:?}");
        assert!(s.centroid_error < 1e-9 && s.inertia_error < 1e-6, "{s:?}");
        near(s.centroid, corner(0.5, 0.5), 1e-9);
    }
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a mesh wound inside out has the centroid and the (positive) moments of its box, like its volume; fails_when=the sign of the volume is dropped and that of the moments is not (they read negative, the largest first); why_new=the volume alone was made positive; seam=none; no_claim=a body of which one part is inside out.
#[test]
fn an_inside_out_body_has_the_moments_of_the_body() {
    let dir = scratch("inside_out");
    let path = dir.join("box.stl");
    // Two corners swapped along x: every triangle is wound the other way.
    box_stl(&path, [10.0, 0.0, 0.0], [0.0, 20.0, 30.0], &[]);
    let s = &surveys(&path)[0];
    assert!((s.volume - 6000.0).abs() < 1e-9, "{}", s.volume);
    near(s.centroid, [5.0, 10.0, 15.0], 1e-10);
    // m (a^2 + b^2) / 12, ascending.
    near(
        s.moments,
        [500.0 * 500.0, 500.0 * 1000.0, 500.0 * 1300.0],
        1e-6,
    );
    let _ = std::fs::remove_dir_all(&dir);
}

// Value: protects=a centroid is refused where a surface is open, since it would change with the point it is taken about; fails_when=the motion inference takes the sign of an axis from such a point; why_new=`centroid` returned what the kernel's rule read; seam=none; no_claim=a centroid that is refused for its error (no shape here has one).
#[test]
fn an_open_surface_beside_a_solid_leaves_it_without_a_centroid() {
    let file = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/solid_and_sheet.step"
    );
    let mut b = OcctBackend::new();
    let (h, _) = b.import_step(Path::new(file)).expect("import");
    let e = b.centroid(h).expect_err("a sheet beside a solid");
    assert!(e.message.contains("open surface"), "{}", e.message);
    // The survey leaves the sheet out: the 20 mm cube alone.
    near(b.survey(h).expect("survey").centroid, [10.0; 3], 1e-10);
}

// Value: protects=a cut that leaves the surface of a mesh open is E0417: a mesh is no solid, so the kernel takes the triangles inside the tool away and closes nothing; fails_when=the open surface is taken for the solid that was asked for (`build` wrote the open shells, and their "volume" lay between 5000 and 8000 mm^3), or only its volume is looked at (the two openings of a through cut cancel); why_new=no test cut a mesh; seam=none; no_claim=a boolean of a mesh that gives a solid (the kernel has none).
#[test]
fn what_a_cut_leaves_of_a_mesh_is_no_solid() {
    let dir = scratch("cut_mesh");
    let path = dir.join("cube.stl");
    box_stl(&path, [0.0; 3], [20.0; 3], &[]);
    let mut b = OcctBackend::new();
    let (mesh, _) = b.import_stl(&path).expect("import");
    let tool = b.box3(10.0, 10.0, 30.0).expect("tool");
    let mut cut_at = |z: f64, x: f64| {
        let tool = b.translate(tool, x, 5.0, z).expect("place the tool");
        let left = b.cut(mesh, tool)?;
        b.volume(left)
    };
    for (what, z) in [("a pocket", 5.0), ("a hole through it", -5.0)] {
        let e = cut_at(z, 5.0).expect_err(what);
        assert_eq!(e.code.as_deref(), Some("E0417"), "{what}: {e:?}");
        assert!(e.message.contains("open surface"), "{what}: {e:?}");
    }
    // A tool beside it leaves the mesh as it is.
    let whole = cut_at(5.0, 50.0).expect("cut");
    assert!((whole - 8000.0).abs() < 1e-6, "{whole} mm^3");
    let _ = std::fs::remove_dir_all(&dir);
}

/// `triangles_only_box.step`: a 10 x 20 x 30 box of six TRIANGULATED_FACEs, which have no surface.
// Value: protects=a tessellated STEP import keeps its area and volume, wherever it is moved; fails_when=a face without a surface is integrated as one of no size (0 mm^2 and 0 mm^3, reported as exact: a `mass <=` obligation passes); why_new=an STL is read as planar faces; seam=none; no_claim=booleans on such faces.
#[test]
fn a_face_that_has_only_triangles_is_measured_by_them() {
    let file = concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/tests/fixtures/triangles_only_box.step"
    );
    let mut b = OcctBackend::new();
    let (h, _) = b.import_step(Path::new(file)).expect("import");
    let moved = b.translate(h, 500.0, -300.0, 80.0).expect("move");
    for h in [h, moved] {
        assert!((b.volume(h).expect("volume") - 6000.0).abs() < 1e-9);
        assert!((b.surface_area(h).expect("area") - 2200.0).abs() < 1e-9);
        assert!((b.survey(h).expect("survey").area - 2200.0).abs() < 1e-9);
    }
    let middle = b.survey(h).expect("survey").centroid;
    near(middle, [5.0, 10.0, 15.0], 1e-10);
    let middle = b.survey(moved).expect("survey").centroid;
    near(middle, [505.0, -290.0, 95.0], 1e-10);
}

// Value: protects=a kernel solid still reports its volume after the closed-shell rule; fails_when=the closed-shell test rejects a solid's own shell (a cut solid with a seam, a translated copy); why_new=the STL case above has no solid, curved face or seam edge; seam=none; no_claim=solids whose STEP shell is defective.
#[test]
fn a_solid_keeps_its_volume() {
    let mut b = OcctBackend::new();
    let block = b.box3(40.0, 30.0, 20.0).expect("block");
    let drill = b.cylinder(10.0, 30.0).expect("drill");
    let drill = b.translate(drill, 20.0, 15.0, -5.0).expect("place drill");
    let part = b.cut(block, drill).expect("cut");
    let part = b.translate(part, 500.0, -300.0, 80.0).expect("move");
    let s = b.survey(part).expect("survey");
    let want = 40.0 * 30.0 * 20.0 - std::f64::consts::PI * 25.0 * 20.0;
    assert!(
        (s.volume - want).abs() < 1e-6,
        "volume {} want {want}",
        s.volume
    );
    for (c, want) in s.centroid.iter().zip([520.0, -285.0, 90.0]) {
        assert!((c - want).abs() < 1e-6, "centroid {:?}", s.centroid);
    }
}

/// `step` with the last face of its first `CLOSED_SHELL` dropped (a solid with a hole in its
/// skin, as a defective export hands it over). Panics when the file holds no such shell.
fn drop_one_face(step: &str) -> String {
    let i = step.find("CLOSED_SHELL(").expect("a closed shell");
    let close = i + step[i..].find("))").expect("the shell's face list ends");
    let last_comma = step[i..close].rfind(',').expect("more than one face") + i;
    format!("{}{}", &step[..last_comma], &step[close..])
}

// Value: protects=a body whose shells bound no volume says what is open (`Survey::open`: open shells / loose faces and their unshared or misoriented edges) instead of a bare 0, and a closed body says nothing is open; fails_when=an imported solid with one missing face reports volume 0 with nothing left out, an open STL mesh is not named open, or a closed solid / STL reports open parts; why_new=the closed-shell rule had no way to say why a body measured 0 (a `1 solid` STEP printed `volume 0` unexplained); seam=none; no_claim=which faces are missing, non-manifold STL meshes.
#[test]
fn an_open_body_names_what_bounds_no_volume() {
    use datum_core::inspect::OpenParts;
    let dir = scratch("open");
    let (lo, hi) = ([100.0, 200.0, 300.0], [110.0, 220.0, 330.0]);

    // An STL with its top missing: the top square's four edges are used by one triangle each.
    let open = dir.join("open.stl");
    box_stl(&open, lo, hi, &["top"]);
    let s = surveys(&open);
    assert_eq!(s.len(), 1, "one body");
    assert_eq!(s[0].volume, 0.0);
    assert!(
        !s[0].open.is_empty(),
        "the open mesh is named open: {:?}",
        s[0]
    );
    assert_eq!(s[0].open.free_edges, 4, "{:?}", s[0].open);
    assert_eq!(s[0].open.unbalanced_edges, 0, "{:?}", s[0].open);
    let closed = dir.join("closed.stl");
    box_stl(&closed, lo, hi, &[]);
    let s = surveys(&closed);
    assert_eq!(
        s[0].open,
        OpenParts::default(),
        "a watertight mesh is closed"
    );
    // The same mesh with its first triangle wound inward: closed, but its three edges run
    // the same way in both triangles that share them.
    let text = std::fs::read_to_string(&closed).expect("read STL");
    let mut lines: Vec<&str> = text.lines().collect();
    let v = lines
        .iter()
        .position(|l| l.trim_start().starts_with("vertex"))
        .expect("a vertex");
    lines.swap(v + 1, v + 2);
    let flipped = dir.join("flipped.stl");
    std::fs::write(&flipped, lines.join("\n") + "\n").expect("write STL");
    let s = surveys(&flipped);
    assert_eq!(s[0].volume, 0.0, "an incoherent shell bounds no volume");
    assert_eq!(
        (s[0].open.free_edges, s[0].open.unbalanced_edges),
        (0, 3),
        "{:?}",
        s[0].open
    );

    // A STEP solid one of whose six faces is missing: the reader hands it over as its open
    // shell (a solid needs a closed one).
    let mut b = OcctBackend::new();
    let block = b.box3(40.0, 30.0, 20.0).expect("block");
    let good = dir.join("good.step");
    b.write_step(block, &good).expect("write STEP");
    let text = std::fs::read_to_string(&good).expect("read STEP");
    let bad = dir.join("bad.step");
    std::fs::write(&bad, drop_one_face(&text)).expect("write defective STEP");

    let bodies = b.import_step_bodies(&good).expect("import the good STEP");
    assert_eq!(bodies.len(), 1);
    let s = b.survey(bodies[0].0).expect("survey");
    assert!((s.volume - 24000.0).abs() < 1e-6, "volume {}", s.volume);
    assert_eq!(s.open, OpenParts::default(), "a closed solid: {:?}", s.open);

    let bodies = b
        .import_step_bodies(&bad)
        .expect("import the defective STEP");
    assert_eq!(bodies.len(), 1);
    let s = b.survey(bodies[0].0).expect("survey");
    assert_eq!((s.shells, s.faces), (1, 5), "the five faces left: {s:?}");
    assert_eq!(s.volume, 0.0, "an open shell bounds no volume");
    assert_eq!(
        s.open,
        OpenParts {
            shells: 1,
            loose_faces: 0,
            free_edges: 4,
            unbalanced_edges: 0,
            through_itself: false,
        },
        "{s:?}"
    );
    let _ = std::fs::remove_dir_all(&dir);
}
