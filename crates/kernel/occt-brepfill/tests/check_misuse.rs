// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Inputs that make no sense: the sweeps and lofts say so, or answer; they do not panic.

use std::panic::{catch_unwind, AssertUnwindSafe};
use std::sync::Arc;

use occt_brepbuilder::make_edge::{MakeEdge, MakeVertex};
use occt_brepbuilder2::find_surface::make_face_wire;
use occt_brepbuilder2::make_wire::MakeWire;
use occt_brepfill::api::{EvolvedOptions, MakeDraft, MakeEvolved, MakePipe, MakePipeShell, ThruSections};
use occt_brepfill::{brep_fill, Result, TransitionMode, TypeOfContact};
use occt_geom::{Circle, Curve, HCurve};
use occt_geomfill::law::{LawFunc, LawLinear};
use occt_gp::{Ax2, Dir, Pnt};
use occt_topo::topods::{Builder, Edge, Shape, Wire};

fn line(a: [f64; 3], b: [f64; 3]) -> Edge {
    MakeEdge::from_points(&Pnt::new(a[0], a[1], a[2]), &Pnt::new(b[0], b[1], b[2])).unwrap().edge().unwrap().clone()
}

fn wire(e: &[Edge]) -> Wire {
    MakeWire::from_edges(e).unwrap().wire().unwrap().clone()
}

fn path(p: &[[f64; 3]]) -> Wire {
    let mut w = MakeWire::new();
    for q in p.windows(2) {
        w.add_edge(&line(q[0], q[1])).unwrap();
    }
    w.wire().unwrap().clone()
}

fn circle(r: f64, z: f64) -> Wire {
    let c: HCurve = Arc::new(Curve::Circle(Circle::new(Ax2::new(Pnt::new(0., 0., z), Dir::DZ, Dir::DX).unwrap(), r).unwrap()));
    wire(&[MakeEdge::curve(&c).unwrap().edge().unwrap().clone()])
}

fn square(r: f64, z: f64) -> Wire {
    path(&[[r, r, z], [-r, r, z], [-r, -r, z], [r, -r, z], [r, r, z]])
}

fn point(x: f64, y: f64, z: f64) -> Shape {
    MakeVertex::new(&Pnt::new(x, y, z)).into_shape()
}

/// Two edges that do not meet, in one wire.
fn torn() -> Wire {
    let w = Builder.make_wire();
    Builder.add(w.as_shape(), line([0., 0., 0.], [0., 0., 5.]).as_shape()).unwrap();
    Builder.add(w.as_shape(), line([9., 0., 7.], [9., 0., 12.]).as_shape()).unwrap();
    w
}

/// Edges that share no vertex though they meet.
fn loose() -> Wire {
    let w = Builder.make_wire();
    Builder.add(w.as_shape(), line([0., 0., 0.], [0., 0., 5.]).as_shape()).unwrap();
    Builder.add(w.as_shape(), line([0., 0., 5.], [3., 0., 9.]).as_shape()).unwrap();
    w
}

fn spines() -> Vec<(&'static str, Wire)> {
    vec![
        ("null", Wire::default()),
        ("empty", Builder.make_wire()),
        ("line", path(&[[0., 0., 0.], [0., 0., 10.]])),
        ("short", path(&[[0., 0., 0.], [0., 0., 2e-7]])),
        ("tiny and long", path(&[[0., 0., 0.], [0., 0., 1e-6], [0., 0., 1e4]])),
        ("back and forth", path(&[[0., 0., 0.], [0., 0., 10.], [0., 0., 3.]])),
        ("torn", torn()),
        ("loose", loose()),
        ("ring", circle(20., 0.)),
        ("corner", path(&[[0., 0., 0.], [0., 0., 10.], [10., 0., 10.]])),
        ("closed", path(&[[0., 0., 0.], [0., 0., 10.], [10., 0., 10.], [0., 0., 0.]])),
        ("far", path(&[[1e7, 0., 0.], [1e7, 0., 10.]])),
    ]
}

fn sections() -> Vec<(&'static str, Vec<Shape>)> {
    let face = make_face_wire(&circle(1., 0.), true).unwrap().1.unwrap().into_shape();
    vec![
        ("none", vec![]),
        ("null", vec![Shape::default()]),
        ("empty wire", vec![Builder.make_wire().into_shape()]),
        ("empty compound", vec![Builder.make_compound().into_shape()]),
        ("circle", vec![circle(1., 0.).into_shape()]),
        ("face", vec![face]),
        ("edge", vec![line([1., 0., 0.], [2., 0., 0.]).into_shape()]),
        ("point", vec![point(1., 0., 0.)]),
        ("point on the path", vec![point(0., 0., 0.)]),
        ("two points", vec![point(0., 0., 0.), point(0., 0., 10.)]),
        ("along the path", vec![path(&[[0., 0., 0.], [0., 0., 10.]]).into_shape()]),
        ("torn", vec![torn().into_shape()]),
        ("huge", vec![circle(1e5, 0.).into_shape()]),
        ("same place", vec![circle(1., 0.).into_shape(), circle(2., 0.).into_shape()]),
        ("the same twice", vec![circle(1., 0.).into_shape(); 2]),
        ("circle square", vec![circle(1., 0.).into_shape(), square(1., 10.).into_shape()]),
        ("open closed", vec![path(&[[1., 0., 0.], [2., 0., 0.]]).into_shape(), square(1., 10.).into_shape()]),
        ("three", vec![square(1., 0.).into_shape(), circle(2., 5.).into_shape(), square(1., 10.).into_shape()]),
        ("circle point", vec![circle(1., 0.).into_shape(), point(0., 0., 10.)]),
    ]
}

/// Runs every way and gives back what panicked.
fn told(name: &str, f: impl FnOnce() -> Result<()>, bad: &mut Vec<String>) {
    // ONLY=<part of a name> runs some of them and tells the time.
    let only = std::env::var("ONLY").ok();
    if only.as_ref().is_some_and(|o| !name.contains(o)) {
        return;
    }
    let start = std::time::Instant::now();
    if let Err(p) = catch_unwind(AssertUnwindSafe(f)) {
        let why = p.downcast_ref::<String>().cloned().or(p.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default();
        bad.push(format!("{name}: {why}"));
    }
    let seconds = start.elapsed().as_secs_f64();
    if only.is_some() || seconds > 10. {
        println!("{name}: {seconds:.1} s");
    }
}

fn end(cases: usize, bad: &[String]) {
    println!("{cases} calls, {} panics", bad.len());
    bad.iter().for_each(|b| println!("  {b}"));
    assert!(bad.is_empty());
}

/// Every path with every section in every way; `null` picks the null shapes, or leaves them out.
fn all_pipe_shells(null: bool) {
    let (mut n, mut bad) = (0, Vec::new());
    for (sn, spine) in spines() {
        for (pn, profiles) in sections() {
            if null != (sn == "null" || pn == "null") {
                continue;
            }
            for mode in ["none", "frenet", "discrete", "binormal", "fixed", "support", "guide", "guide ac", "contact", "border", "null guide", "law", "round", "right", "at"] {
                // (`round_corners_and_a_section_along_the_path`)
                if pn == "along the path" && mode == "round" {
                    continue;
                }
                n += 1;
                let run = || -> Result<()> {
                    let mut mk = MakePipeShell::new(&spine);
                    let _ = mk.is_ready();
                    match mode {
                        "frenet" => mk.set_mode_frenet(true)?,
                        "discrete" => mk.set_discrete_mode()?,
                        "binormal" => mk.set_mode_binormal(&Dir::DX)?,
                        "fixed" => mk.set_mode_fixed(&Ax2::new(Pnt::new(0., 0., 0.), Dir::DZ, Dir::DX).unwrap())?,
                        "support" => {
                            mk.set_mode_support(make_face_wire(&circle(1., 0.), true)?.1.unwrap().as_shape())?;
                        }
                        "guide" => mk.set_mode_auxiliary_spine(&path(&[[5., 0., 0.], [5., 0., 10.]]), false, TypeOfContact::NoContact)?,
                        "guide ac" => mk.set_mode_auxiliary_spine(&path(&[[5., 0., 0.], [5., 0., 4.], [5., 1., 10.]]), true, TypeOfContact::NoContact)?,
                        "contact" => mk.set_mode_auxiliary_spine(&path(&[[1., 0., 0.], [2., 0., 10.]]), true, TypeOfContact::Contact)?,
                        "border" => mk.set_mode_auxiliary_spine(&path(&[[1., 0., 0.], [2., 0., 10.]]), false, TypeOfContact::ContactOnBorder)?,
                        "null guide" => mk.set_mode_auxiliary_spine(&Builder.make_wire(), false, TypeOfContact::NoContact)?,
                        "round" => mk.set_transition_mode(TransitionMode::Round),
                        "right" => mk.set_transition_mode(TransitionMode::Right),
                        _ => {}
                    }
                    for p in &profiles {
                        match mode {
                            "law" => mk.set_law(p, LawFunc::from_linear(LawLinear::with_values(0., 1., 1., 0.)), true, true)?,
                            "at" => mk.add_at(p, &occt_topo::top_exp::first_vertex(&line([0., 0., 0.], [1., 0., 0.]), true), false, true)?,
                            _ => mk.add(p, false, mode == "frenet")?,
                        }
                    }
                    let _ = mk.is_ready();
                    let _ = mk.make_solid();
                    let _ = mk.simulate(3);
                    let r = mk.build();
                    let _ = mk.simulate(2);
                    r?;
                    mk.make_solid()?;
                    let _ = mk.make_solid();
                    let _ = (mk.generated(spine.as_shape()), mk.first_shape(), mk.last_shape(), mk.error_on_surface());
                    mk.build()
                };
                told(&format!("{sn} / {pn} / {mode}"), run, &mut bad);
            }
        }
    }
    end(n, &bad);
}

#[test]
#[ignore = "slow"]
fn pipe_shells() {
    all_pipe_shells(false);
}

#[test]
#[ignore = "fault: a null section panics, 'null TopoDS_Shape'"]
fn pipe_shells_of_nothing() {
    all_pipe_shells(true);
}

/// The booleans know nothing of an edge without a length; OCCT reads before its array.
#[test]
#[ignore = "fault: index out of bounds in DS::shape, from TrimShellCorner::make_faces_non_sec"]
fn round_corners_and_a_section_along_the_path() {
    let mut bad = Vec::new();
    let run = || -> Result<()> {
        let mut mk = MakePipeShell::new(&path(&[[0., 0., 0.], [0., 0., 10.], [10., 0., 10.]]));
        mk.set_transition_mode(TransitionMode::Round);
        mk.add(path(&[[0., 0., 0.], [0., 0., 10.]]).as_shape(), false, false)?;
        mk.build()
    };
    told("corner", run, &mut bad);
    end(1, &bad);
}

#[test]
fn pipes() {
    let (mut n, mut bad) = (0, Vec::new());
    for (sn, spine) in spines() {
        for (pn, profiles) in sections() {
            for p in &profiles {
                n += 1;
                let run = || -> Result<()> {
                    let mk = MakePipe::new(&spine, p)?;
                    let _ = (mk.shape(), mk.first_shape(), mk.generated(p), mk.generated_pair(spine.as_shape(), p));
                    mk.into_pipe().pipe_line(&Pnt::new(0., 0., 0.)).map(|_| ())
                };
                told(&format!("{sn} / {pn}"), run, &mut bad);
            }
        }
    }
    end(n, &bad);
}

#[test]
#[ignore = "slow"]
fn lofts() {
    let (mut n, mut bad) = (0, Vec::new());
    for (pn, profiles) in sections() {
        for (qn, more) in sections() {
            for kind in 0..12 {
                // Smoothing from 100 km to 1 mm takes more than 10 GB, in OCCT too.
                if kind / 4 == 1 && (pn == "huge" || qn == "huge") {
                    continue;
                }
                n += 1;
                let run = || -> Result<()> {
                    let mut mk = ThruSections::new(kind & 1 > 0, kind & 2 > 0, if kind == 11 { 0. } else { 1e-6 });
                    mk.set_smoothing(kind / 4 == 1);
                    mk.check_compatibility(kind / 4 != 2);
                    for s in profiles.iter().chain(&more) {
                        match occt_topo::topods::vertex(s) {
                            Ok(v) => mk.add_vertex(&v)?,
                            Err(_) => mk.add_wire(&occt_topo::topods::wire(s)?),
                        }
                    }
                    let _ = mk.shape();
                    mk.build()?;
                    for s in profiles.iter().chain(&more) {
                        let _ = (mk.generated(s), mk.generated_face(s));
                    }
                    mk.build()
                };
                told(&format!("{pn} + {qn} / {kind}"), run, &mut bad);
            }
        }
    }
    end(n, &bad);
}

fn all_the_others(null: bool) {
    let (mut n, mut bad) = (0, Vec::new());
    for (sn, a) in spines() {
        for (qn, b) in spines() {
            if null != (sn == "null" || qn == "null") {
                continue;
            }
            n += 2;
            told(&format!("shell {sn} {qn}"), || brep_fill::shell(&a, &b).map(|_| ()), &mut bad);
            let run = || MakeEvolved::new(a.as_shape(), &b, &EvolvedOptions { axe_prof: true, solid: true, ..Default::default() }).map(|_| ());
            told(&format!("evolved {sn} {qn}"), run, &mut bad);
        }
        for angle in [0., 0.3, -0.3, 1.57, f64::NAN] {
            if null != (sn == "null") {
                continue;
            }
            n += 1;
            let run = || {
                let mut mk = MakeDraft::new(a.as_shape(), &Dir::DZ, angle)?;
                mk.perform_length(5.)
            };
            told(&format!("draft {sn} {angle}"), run, &mut bad);
        }
    }
    end(n, &bad);
}

#[test]
#[ignore = "slow"]
fn ruled_faces_drafts_and_evolved_shapes() {
    all_the_others(false);
}

#[test]
#[ignore = "fault: null shapes panic, 'null TopoDS_Shape'"]
fn ruled_faces_drafts_and_evolved_shapes_of_nothing() {
    all_the_others(true);
}

/// Two and three sections on a path that ends where it starts.
#[test]
fn several_sections_on_closed_paths() {
    let (mut n, mut bad) = (0, Vec::new());
    let frame = path(&[[0., 0., 0.], [0., 0., 30.], [40., 0., 30.], [40., 0., 0.], [0., 0., 0.]]);
    let ring: HCurve = Arc::new(Curve::Circle(Circle::new(Ax2::new(Pnt::new(20., 0., 0.), Dir::DY, Dir::new(-1., 0., 0.).unwrap()).unwrap(), 20.).unwrap()));
    let ring = wire(&[MakeEdge::curve(&ring).unwrap().edge().unwrap().clone()]);
    let tilted = |r: f64, x: f64, z: f64, along: Dir, corners: bool| -> Shape {
        let ax = Ax2::new(Pnt::new(x, 0., z), along, Dir::DY).unwrap();
        let c = Circle::new(ax, r).unwrap();
        if corners {
            use occt_geom::GeomCurve;
            let p: Vec<_> = (0..5).map(|i| c.value(f64::from(i % 4) * std::f64::consts::FRAC_PI_2).unwrap()).map(|p| [p.x(), p.y(), p.z()]).collect();
            return path(&p).into_shape();
        }
        let h: HCurve = Arc::new(Curve::Circle(c));
        wire(&[MakeEdge::curve(&h).unwrap().edge().unwrap().clone()]).into_shape()
    };
    for (sn, spine) in [("frame", &frame), ("ring", &ring)] {
        for corners in [false, true] {
            for (pn, at) in [("start", vec![(0., 0., Dir::DZ)]), ("start twice", vec![(0., 0., Dir::DZ); 2]), ("start and beside", vec![(0., 0., Dir::DZ), (0.3, 1., Dir::DZ)]),
                ("start and far side", vec![(0., 0., Dir::DZ), (40., 0., Dir::DZ)]), ("three", vec![(0., 0., Dir::DZ), (40., 0., Dir::DZ), (0., 0., Dir::DZ)])] {
                for mode in 0..4 {
                    n += 1;
                    let run = || -> Result<()> {
                        let mut mk = MakePipeShell::new(spine);
                        match mode {
                            1 => mk.set_mode_frenet(true)?,
                            2 => mk.set_discrete_mode()?,
                            3 => mk.set_transition_mode(TransitionMode::Right),
                            _ => {}
                        }
                        for (i, (x, z, d)) in at.iter().enumerate() {
                            mk.add(&tilted(2. + 0.5 * i as f64, *x, *z, *d, corners), false, false)?;
                        }
                        mk.build()
                    };
                    told(&format!("{sn} / {pn} / corners {corners} / mode {mode}"), run, &mut bad);
                }
            }
        }
    }
    end(n, &bad);
}
