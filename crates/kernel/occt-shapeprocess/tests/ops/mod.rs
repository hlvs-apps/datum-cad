// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! The operations of `oracle/heal_ops.cpp`, each on one body: the shape and what the operation reports.

use std::fmt::Write;

use occt_shapeanalysis::prelude::*;
use occt_shapediff::{compare, read_text, Category, Difference, Options, Verdict};
use occt_topo::Compound;
use occt_shapeanalysis::shape_analysis as sa;
use occt_brepbuilder2::modifier::Copy;
use occt_shapeanalysis::shape_construct::make_triangulation::MakeTriangulation;
use occt_shapeanalysis::shape_construct::{join_pcurves, ProjectCurveOnSurface};
use occt_shapeanalysis::shape_analysis::{CheckSmallFace, FreeBounds, ShapeAnalysisCurve, ShapeAnalysisSurface, ShapeAnalysisWire};

use occt_shapefix::{
    shapefix, ShapeFixEdgeConnect, ShapeFixFaceConnect, ShapeFixEdgeProjAux, ShapeFixFace, ShapeFixFixSmallFace, ShapeFixFixSmallSolid, ShapeFixFreeBounds, ShapeFixSplitCommonVertex, ShapeFixShape, ShapeFixShapeTolerance, ShapeFixShell, ShapeFixWire, ShapeFixWireframe};
use occt_shapeprocess::shape_algo as algo_tools;
use occt_shapeprocess::shape_process::{self as sp, Operation, ShapeContext};
use occt_shapeprocess::shape_custom::{self as sc, ConvertToBSpline, Restriction, RestrictionParameters};
use occt_shapeupgrade::shell_sewing::apply_sewing;
use occt_shapeupgrade::{AreaOptions, BezierModes, ContinuityOptions, RemoveInternalWires, RemoveLocations, ShapeDivide, UnifySameDomain};

type R = Result<Shape, Box<dyn std::error::Error>>;

const STATUSES: [Status; 18] = [
    Status::Ok, Status::Done1, Status::Done2, Status::Done3, Status::Done4, Status::Done5, Status::Done6, Status::Done7, Status::Done8,
    Status::Done, Status::Fail1, Status::Fail2, Status::Fail3, Status::Fail4, Status::Fail5, Status::Fail6, Status::Fail7, Status::Fail8,
];

/// The statuses a tool answers to, as one number.
fn flags(f: impl Fn(Status) -> bool) -> i32 {
    STATUSES.iter().enumerate().map(|(i, &s)| i32::from(f(s)) << i).sum()
}

/// A number as `printf("%.17g")` writes it.
fn num(v: f64) -> String {
    occt_topo::brep_tools::fmt::g(v, 17)
}

fn arr(v: &[f64]) -> String {
    format!("[{}]", v.iter().map(|x| num(*x)).collect::<Vec<_>>().join(","))
}

fn analyze(s: &Shape, said: &mut String) -> R {
    for (nf, f) in Explorer::find(s, ShapeEnum::Face).enumerate() {
        let f = as_f(&f);
        let (a, b, c, d) = sa::get_face_uv_bounds(&f)?;
        write!(said, "\nface{} outer={} {} ", nf + 1, i32::from(sa::is_outer_bound(&f)?), arr(&[a, b, c, d]))?;
        for w in TIter::of(&f.oriented(Orientation::Forward)) {
            let wire = as_w(&w);
            let mut q = ShapeAnalysisWire::from_wire_face(&wire, &f, 1e-6)?;
            write!(said, "\n  wire {} ", i32::from(q.perform()?))?;
            for (n, v) in [
                ("order", q.status_order), ("connected", q.status_connected), ("curves", q.status_edge_curves), ("degenerated", q.status_degenerated),
                ("closed", q.status_closed), ("small", q.status_small), ("selfint", q.status_self_intersection), ("lacking", q.status_lacking),
            ] {
                write!(said, "{n}={} ", flags(|s| decode_status(v, s)))?;
            }
            q.check_gaps_3d()?;
            write!(said, "{} ", num(q.min_distance_3d()))?;
            q.check_gaps_2d()?;
            write!(said, "{} ", num(q.min_distance_2d()))?;
            q.check_curve_gaps()?;
            write!(said, "{} ", num(q.min_distance_3d()))?;
            for (n, v) in [("gaps3d", q.status_gaps_3d), ("gaps2d", q.status_gaps_2d), ("curvegaps", q.status_curve_gaps)] {
                write!(said, "{n}={} ", flags(|s| decode_status(v, s)))?;
            }
            write!(said, "bound={} smallarea={} area={} ", i32::from(q.check_outer_bound(true)?), i32::from(q.check_small_area(&wire)?), num(sa::contour_area(&wire)?))?;
            let nb = q.nb_edges();
            for i in 1..=nb {
                if let Some((n, p)) = q.check_notched_edges(i, 1e-4)? {
                    write!(said, "notch{i}:{n},{} ", num(p))?;
                }
                let wd = q.wire_data().unwrap();
                let (e1, e2) = (wd.edge(i), wd.edge(if i == nb { 1 } else { i + 1 }));
                if let Some((a, b, c, d)) = q.check_tail(&e1, &e2, 0.1f64.sin(), 1e-2, 1e-2)? {
                    write!(said, "tail{i}:{}{}{}{} ", i32::from(!a.is_null()), i32::from(!b.is_null()), i32::from(!c.is_null()), i32::from(!d.is_null()))?;
                }
            }
            let (mut lv, mut ve, mut sm, mut se) = (IndexedMapOfShape::new(), IndexedDataMapOfShape::new(), MapOfShape::new(), MapOfShape::new());
            let l = q.check_loop(&mut lv, &mut ve, &mut sm, &mut se)?;
            write!(said, "loop={}{}{}{}{} ", i32::from(l), lv.extent(), ve.extent(), sm.extent(), se.extent())?;
        }
    }
    Ok(s.clone())
}

fn projection(s: &Shape, said: &mut String) -> R {
    for f in Explorer::find(s, ShapeEnum::Face) {
        let mut q = ShapeAnalysisSurface::new(surface_of(&as_f(&f)).ok_or("no surface")?)?;
        write!(said, "\nface {}{}", i32::from(q.is_u_closed(-1.)?), i32::from(q.is_v_closed(-1.)?))?;
        write!(said, "{}{} {} ", i32::from(q.is_u_closed(1e-3)?), i32::from(q.is_v_closed(1e-3)?), q.nb_singularities(1e-4)?)?;
        for i in 1..=q.nb_singularities(1e3)? {
            let (p, z, m, n, x, y, u) = q.singularity(i)?.ok_or("singularity")?;
            write!(said, "{}{} ", arr(&[p, z.x(), z.y(), z.z(), m.x(), m.y(), n.x(), n.y(), x, y]), i32::from(u))?;
        }
        let mut last = Pnt2d::new(0., 0.);
        for k in Explorer::find(&f, ShapeEnum::Edge) {
            let (Some(c), a, b) = curve3d(&as_e(&k)) else { continue };
            for i in 0..5 {
                let t = f64::from(i);
                let mut p = c.value(a + (b - a) * t / 4.)?;
                p.translate(&Vec3::new(1e-3 * t, 2e-3 * t, -1e-3 * t));
                let m = q.value_of_uv(p, 1e-6)?;
                write!(said, "\n v {}", arr(&[m.x(), m.y(), q.gap()]))?;
                last = q.next_value_of_uv(last, p, 1e-6, if i % 2 == 1 { -1. } else { 1e-2 })?;
                write!(said, " n {}", arr(&[last.x(), last.y(), q.gap()]))?;
                let (g, z, t) = ShapeAnalysisCurve::new().project_range(&c, &p, 1e-6, a, b, true)?;
                write!(said, " c {}", arr(&[g, t, z.x()]))?;
                let (g, z, t) = ShapeAnalysisCurve::new().project(&c, &p, 1e-6, true)?;
                write!(said, " w {}", arr(&[g, t, z.x()]))?;
            }
        }
    }
    Ok(s.clone())
}

fn project(s: &Shape, said: &mut String) -> R {
    for f in Explorer::find(s, ShapeEnum::Face) {
        let surf = surface_of(&as_f(&f)).ok_or("no surface")?;
        for mode in [1, 0, -1] {
            let mut q = ProjectCurveOnSurface::new();
            q.init(&surf, if mode == 0 { 1e-3 } else { 1e-7 })?;
            q.set_adjust_over_degen_mode(mode);
            write!(said, "\nface {mode}")?;
            for k in Explorer::find(&f, ShapeEnum::Edge) {
                let (Some(c), a, b) = curve3d(&as_e(&k)) else { continue };
                for lib in 0..2 {
                    let d = if lib == 1 { Ok(q.perform_by_proj_lib(&c, a, b)) } else { q.perform(&c, a, b, -1., -1.) };
                    let Ok(d) = d else {
                        write!(said, " threw")?;
                        continue;
                    };
                    write!(said, "\n {lib}={} ", flags(|s| q.status(s)))?;
                    let Some(d) = d else { continue };
                    write!(said, "{}", if let Curve2d::BSpline(b) = &*d { b.nb_poles() } else { 0 })?;
                    for i in 0..=4 {
                        let m = d.value(a + (b - a) * f64::from(i) / 4.)?;
                        write!(said, "{}", arr(&[m.x(), m.y()]))?;
                    }
                }
            }
        }
    }
    Ok(s.clone())
}

fn say_wire(w: &ShapeFixWire, said: &mut String) {
    let t = &w.statuses;
    for (n, v) in [
        ("reorder", t.reorder), ("small", t.small), ("connected", t.connected), ("curves", t.edge_curves), ("degenerated", t.degenerated),
        ("selfint", t.self_intersection), ("lacking", t.lacking), ("closed", t.closed), ("gaps3d", t.gaps3d), ("gaps2d", t.gaps2d),
        ("notches", t.notches), ("tails", t.tails),
    ] {
        *said += &format!("{n}={} ", flags(|s| decode_status(v, s)));
    }
}

thread_local! {
    static BY_SECTORS: std::cell::Cell<bool> = const { std::cell::Cell::new(false) };
}

/// Runs with every surface of the body in `ShapeFixWire::by_sectors`: the wires at the poles go where their faces are. OCCT
/// does not do that, and the operations do it only when they are asked.
pub fn by_sectors<T>(of_what: impl FnOnce() -> T) -> T {
    BY_SECTORS.set(true);
    let got = of_what();
    BY_SECTORS.set(false);
    got
}

/// The surfaces that the tools get.
fn sectors(s: &Shape) -> Vec<HSurface> {
    if !BY_SECTORS.get() {
        return Vec::new();
    }
    Explorer::find(s, ShapeEnum::Face).filter_map(|f| bt::surface(&as_f(&f)).0).collect()
}

fn fix_shape(op: &str, s: &Shape, said: &mut String) -> R {
    let mut f = ShapeFixShape::from_shape(s);
    f.fix_wire_tool().by_sectors = sectors(s);
    if op == "shape_step" {
        f.set_precision(1e-5);
        f.set_max_tolerance(1.0);
        f.set_min_tolerance(1e-7);
        f.fix_face_tool().modes.fix_small_area_wire = 1;
    }
    if op == "shape_all" {
        f.set_max_tolerance(1e-2);
        f.modes.fix_vertex_position = 1;
        let q = &mut f.fix_face_tool().modes;
        q.fix_small_area_wire = 1;
        q.remove_small_area_face = 1;
        q.fix_split_face = 1;
        let w = f.fix_wire_tool();
        w.modes.fix_gaps3d = 1;
        w.modes.fix_gaps2d = 1;
        w.modes.fix_notched_edges = 1;
        w.modes.fix_tails = 1;
        w.set_max_tail_angle(0.1);
        w.set_max_tail_width(1e-2);
        w.modes.fix_self_intersecting_edge = 1;
        w.modes.fix_intersecting_edges = 1;
        w.modes.fix_non_adjacent_intersecting_edges = 1;
    }
    write!(said, "{} ", i32::from(f.perform()?))?;
    write!(said, "shape={} ", flags(|x| f.status(x)))?;
    let t = f.fix_solid_tool();
    write!(said, "solid={} ", flags(|x| t.status(x)))?;
    let t = f.fix_shell_tool();
    write!(said, "shell={} ", flags(|x| t.status(x)))?;
    let t = f.fix_face_tool();
    write!(said, "face={} ", flags(|x| t.status(x)))?;
    say_wire(f.fix_wire_tool(), said);
    Ok(f.shape())
}

fn fix_faces(s: &Shape, said: &mut String) -> R {
    let ctx = HReShape::new();
    for x in Explorer::find(s, ShapeEnum::Face) {
        let mut f = ShapeFixFace::new();
        f.fix_wire_tool().by_sectors = sectors(s);
        f.init(&as_f(&x))?;
        f.set_context(Some(ctx.clone()));
        write!(said, "{} ", i32::from(f.perform()?))?;
        write!(said, "face={} ", flags(|x| f.status(x)))?;
        say_wire(f.fix_wire_tool(), said);
        ctx.replace(&x, f.result());
    }
    Ok(ctx.apply(s))
}

fn fix_shells(s: &Shape, said: &mut String) -> R {
    let ctx = HReShape::new();
    for x in Explorer::find(s, ShapeEnum::Shell) {
        let mut f = ShapeFixShell::new();
        f.set_context(Some(ctx.clone()));
        let r = f.fix_face_orientation(&as_shell(&x), true, false)?;
        write!(said, "{} {} shell={} ", i32::from(r), f.nb_shells(), flags(|x| f.status(x)))?;
    }
    Ok(ctx.apply(s))
}

fn two_compounds(a: &Compound, b: &Compound) -> R {
    let c = Builder.make_compound();
    for w in [a, b] {
        if !w.is_null() {
            Builder.add(&c, w)?;
        }
    }
    Ok(c.into_shape())
}

fn small_check(s: &Shape, said: &mut String) -> R {
    for x in Explorer::find(s, ShapeEnum::Face) {
        let f = as_f(&x);
        for tol in [-1., 1e-3, 3.] {
            let mut q = CheckSmallFace::new();
            q.set_tolerance(tol);
            let (k, p, t) = q.is_spot_face(&f, tol)?;
            write!(said, "\nspot {k} ")?;
            if k != 0 {
                *said += &arr(&[p.x(), p.y(), p.z(), t]);
            }
            write!(said, "support {} ", i32::from(q.is_strip_support(&f, tol)?))?;
            write!(said, "strip {} ", i32::from(q.check_strip_face(&f, tol)?.is_some()))?;
            write!(said, "strip={} ", flags(|x| q.status_strip(x)))?;
            if let Some((row, sense)) = q.check_pin(&f)? {
                write!(said, "pin {row}{sense} ")?;
            }
            write!(said, "pin={} ", flags(|x| q.status_pin(x)))?;
            if let Some((u, v)) = q.check_twisted(&f)? {
                write!(said, "twisted {}", arr(&[u, v]))?;
            }
            let r = q.check_splitting_vertices(&f)?;
            write!(said, "splitting {} ", r.vertices.len())?;
            for v in &r.vertices {
                for x in r.params.seek(v).into_iter().flatten() {
                    write!(said, "{} ", num(*x))?;
                }
            }
            if first_of(&f, ShapeEnum::Wire).is_some() {
                let (done, pins) = q.check_pin_face(&f, tol)?;
                write!(said, "pins {}{} ", i32::from(done), pins.extent())?;
            }
        }
    }
    Ok(s.clone())
}

/// unify[-e][-f][-b][-i][-u][-t][-k], as in the oracle.
fn unify(op: &str, s: &Shape, said: &mut String) -> R {
    let has = |k: &str| op.contains(k);
    let mut u = UnifySameDomain::from_shape(s.clone(), !has("-e"), !has("-f"), has("-b"));
    u.allow_internal_edges(has("-i"));
    u.set_safe_input_mode(!has("-u"));
    if has("-t") {
        u.set_linear_tolerance(1e-3);
        u.set_angular_tolerance(1e-3);
    }
    if has("-k") {
        for e in Explorer::find(s, ShapeEnum::Edge).step_by(3) {
            u.keep_shape(&e);
        }
    }
    u.build()?;
    for t in [ShapeEnum::Face, ShapeEnum::Edge, ShapeEnum::Vertex] {
        let (mut m, mut r) = (IndexedMapOfShape::new(), IndexedMapOfShape::new());
        top_exp::map_shapes(s, t, &mut m);
        if !u.shape().is_null() {
            top_exp::map_shapes(u.shape(), t, &mut r);
        }
        for x in m.iter() {
            *said += if u.history().is_removed(x) { "x" } else { "" };
            for q in u.history().modified(x) {
                *said += if r.contains(q) { "m" } else { "?" };
            }
            *said += if u.history().generated(x).is_empty() { "," } else { "g," };
        }
        *said += " ";
    }
    Ok(u.shape().clone())
}

/// divide-<...>, as in the oracle.
fn divide(k: &str, s: &Shape, said: &mut String) -> R {
    use occt_geom::Shape::C2;
    let by_parts = AreaOptions { max_area: -1., nb_parts: 5, ..AreaOptions::default() };
    let bezier = BezierModes { mode_2d: true, mode_3d: true, mode_surface: true, ..BezierModes::default() };
    let mut d = match k {
        "angle" => ShapeDivide::angle(s, std::f64::consts::PI / 2.),
        "angle1" => ShapeDivide::angle(s, 1.),
        "closed" => ShapeDivide::closed(s, 1),
        "closed2" => ShapeDivide::closed(s, 2),
        "edges" => ShapeDivide::closed_edges(s),
        "area" => ShapeDivide::area(s, AreaOptions { max_area: occt_gprop::brep_gprop::surface_properties(s, false)?.mass() / 20., ..AreaOptions::default() }),
        "parts" => ShapeDivide::area(s, by_parts),
        "squares" => ShapeDivide::area(s, AreaOptions { by_number: true, ..by_parts }),
        "c1" => ShapeDivide::continuity(s, ContinuityOptions::default()),
        "c2" => ShapeDivide::continuity(s, ContinuityOptions { curve3d: C2, curve2d: C2, surface: C2, tolerance3d: 1e-3, tolerance2d: 1e-4 }),
        "bezier" => ShapeDivide::to_bezier(s, bezier),
        "beziercurves" => ShapeDivide::to_bezier(s, BezierModes { mode_surface: false, ..bezier }),
        "beziersurfaces" => ShapeDivide::to_bezier(s, BezierModes { mode_2d: false, mode_3d: false, ..bezier }),
        "bezierconics" => ShapeDivide::to_bezier(s, BezierModes { circle_3d: false, plane: false, revolution: false, extrusion: false, ..bezier }),
        _ => return Err("unknown operation".into()),
    };
    write!(said, "{} divide={} ", i32::from(d.perform(true)?), flags(|x| d.status(x)))?;
    Ok(d.result().clone())
}

/// custom-<...>, as in the oracle.
fn custom(k: &str, s: &Shape) -> R {
    let mut p = RestrictionParameters::default();
    match k {
        "direct" => return Ok(sc::direct_faces(s)?),
        "scale" => return Ok(sc::scale_shape(s, 2.5)?),
        "revolution" => return Ok(sc::convert_to_revolution(s)?),
        "elementary" => return Ok(sc::swept_to_elementary(&sc::convert_to_revolution(s)?)?),
        "bspline" => return Ok(sc::convert_to_bspline(s, &ConvertToBSpline::default())?),
        "planes" => return Ok(sc::convert_to_bspline(s, &ConvertToBSpline { extrusion: true, revolution: false, offset: false, plane: true })?),
        "elementaries" => p = RestrictionParameters { plane: true, cone: true, sphere: true, cylinder: true, torus: true, bezier_surface: true, ..p },
        "untrimmed" => p = RestrictionParameters { segment_surface: false, extrusion: false, revolution: false, ..p },
        "conics" => p = RestrictionParameters { curve3d: false, curve2d: false, offset_surface: false, offset_curve3d: false, ..p },
        _ => {}
    }
    let c1 = occt_geom::Shape::C1;
    let (max_degree, max_segments, priority_degree) = if k == "segments" { (3, 20, false) } else { (5, 200, true) };
    let r = Restriction {
        tol3d: 1e-3,
        tol2d: 1e-4,
        max_degree,
        max_segments,
        continuity3d: c1,
        continuity2d: c1,
        priority_degree,
        convert_rational: k == "conics",
        parameters: p,
        ..Restriction::default()
    };
    Ok(sc::bspline_restriction(s, r)?)
}

/// Sets of operators, as in the oracle: name, operators, down to which kind of shape changes are recorded, parameters.
const PROCESSES: [(&str, &str, i32, &str); 9] = [
    ("step", "FixShape", 7, "FixShape.Tolerance3d:1e-6|FixShape.MaxTolerance3d:1|FixShape.MinTolerance3d:1e-7|FixShape.CreateOpenSolidMode:0|FixShape.FixEdgeSameParameterMode:0"),
    ("write", "DirectFaces SplitCommonVertex", 4, ""),
    ("split", "SplitAngle SplitContinuity SplitClosedFaces SplitClosedEdges", 6, "SplitAngle.Angle:1.5707963267948966|SplitClosedFaces.NbSplitPoints:2|SplitContinuity.Tolerance3d:1e-5"),
    ("convert", "ElementaryToRevolution SurfaceToBSpline BSplineRestriction", 4, "SurfaceToBSpline.RevolutionMode:0|BSplineRestriction.RequiredDegree:5|BSplineRestriction.Tolerance3d:1e-3|BSplineRestriction.Tolerance2d:1e-4|BSplineRestriction.PlaneMode:1"),
    ("bezier", "ToBezier", 8, "ToBezier.Curve3dMode:1|ToBezier.Curve2dMode:1|ToBezier.SurfaceMode:1|ToBezier.PlaneMode:0|ToBezier.Conic3dMode:0|ToBezier.EdgeMode:1|ToBezier.MinCurveLength:1e-3"),
    ("small", "SameParameter SetTolerance FixWireGaps FixFaceSize DropSmallSolids DropSmallEdges", 7, "SameParameter.Force:1|SetTolerance.Mode:1|SetTolerance.Value:1e-4|SetTolerance.Ratio:10|SetTolerance.Regularity:0.01|FixWireGaps.Tolerance3d:1e-4|FixFaceSize.Tolerance:1e-3|DropSmallSolids.VolumeThreshold:20|DropSmallSolids.MergeSolids:1|DropSmallEdges.Tolerance3d:& FixFaceSize.Tolerance"),
    ("tails", "FixShape DropSmallEdges", 6, "FixShape.FixTailMode:1|FixShape.MaxTailAngle:5|FixShape.MaxTailWidth:1e-2|FixShape.FixSmallAreaWireMode:1|FixShape.RemoveSmallAreaFaceMode:1|FixShape.FixSplitFaceMode:1|FixShape.FixVertexPositionMode:1|FixShape.FixSelfIntersectingEdgeMode:1|FixShape.FixIntersectingEdgesMode:1|FixShape.FixNonAdjacentIntersectingEdgesMode:1|FixShape.MaxTolerance3d:1e-2|DropSmallEdges.Tolerance3d:2e-3"),
    ("elementary", "SweptToElementary DirectFaces", 8, ""),
    ("sequence", "", 4, "s.exec.op:SplitAngle,FixShape;nothing DirectFaces|s.SplitAngle.Angle:2|s.FixShape.FixFaceMode:0"),
];

const KINDS: [ShapeEnum; 9] = [
    ShapeEnum::Compound, ShapeEnum::CompSolid, ShapeEnum::Solid, ShapeEnum::Shell, ShapeEnum::Face, ShapeEnum::Wire, ShapeEnum::Edge, ShapeEnum::Vertex, ShapeEnum::Shape,
];

fn process(k: &str, s: &Shape, messages: bool, said: &mut String) -> R {
    let &(_, operators, until, parameters) = PROCESSES.iter().find(|p| p.0 == k).ok_or("unknown process")?;
    let mut c = ShapeContext::new(s);
    c.by_sectors = sectors(s);
    c.until = KINDS[until as usize];
    c.resources.parse(&parameters.replace('|', "\n"));
    let names: Vec<_> = operators.split(' ').filter_map(Operation::from_name).collect();
    let done = if k == "sequence" { sp::perform_sequence(&mut c, "s") } else { sp::perform(&mut c, &names) };
    if std::env::var("LOUD").is_ok() {
        eprintln!("{:?}", c.failed);
    }
    write!(said, "{} ", i32::from(done))?;
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes_all(s, &mut m, true, true);
    if messages {
        write!(said, "{}", c.messages.all().len())?;
        for (i, x) in m.iter().enumerate() {
            if let Some(l) = c.messages.of(x) {
                write!(said, "\n{} {}", i + 1, l.join(" "))?;
            }
        }
        return Ok(c.result().clone());
    }
    for x in m.iter() {
        match c.map().seek(x) {
            None => *said += ".",
            Some(r) if r.is_null() => *said += "x",
            Some(r) => {
                let n = Explorer::find(r, x.shape_type()).count();
                write!(said, "{}/{n}{} ", r.shape_type() as i32, if r.orientation() == Orientation::Reversed { "-" } else { "" })?;
            }
        }
    }
    Ok(c.result().clone())
}

/// algo-<...>, as in the oracle.
fn algo(k: &str, s: &Shape, said: &mut String) -> R {
    use occt_geom::geom2d::BSplineCurve2d;
    use occt_geom::BSplineCurve;
    if k == "c1" {
        return Ok(algo_tools::c0_shape_to_c1_shape(s, 1e-4)?);
    }
    let all = Builder.make_compound();
    if k == "approx" {
        let mut i = 0;
        for f in Explorer::find(s, ShapeEnum::Face) {
            for e in Explorer::find(&f, ShapeEnum::Edge) {
                let n = 3 + i * 7 % 40;
                let knots: Vec<f64> = (1..=n).map(f64::from).collect();
                let mults: Vec<i32> = (1..=n).map(|j| if j == 1 || j == n { 2 } else { 1 }).collect();
                let at = |j: i32, u: f64, v: f64| u + (v - u) * f64::from(if i % 3 == 2 && j > n / 2 { j - 2 } else { j - 1 }) / f64::from(n - 1);
                if let (Some(c), u, v) = curve3d(&as_e(&e)) {
                    let p = (1..=n).map(|j| c.value(at(j, u, v))).collect::<Result<Vec<_>, _>>()?;
                    for x in algo_tools::approx_bspline_curve(&BSplineCurve::new(p, knots.clone(), mults.clone(), 1, false)?)? {
                        Builder.add(&all, occt_brepbuilder::MakeEdge::curve(&x)?.edge()?)?;
                    }
                }
                if let (Some(c), u, v) = pcurve(&as_e(&e), &as_f(&f)) {
                    let p = (1..=n).map(|j| c.value(at(j, u, v))).collect::<Result<Vec<_>, _>>()?;
                    let r = algo_tools::approx_bspline_curve_2d(&BSplineCurve2d::new(p, knots, mults, 1, false)?)?;
                    write!(said, "\n{n}:{}", r.len())?;
                    for x in &r {
                        for j in 0..4 {
                            let q = x.value(x.first_parameter() + (x.last_parameter() - x.first_parameter()) * f64::from(j) / 3.)?;
                            write!(said, " {}", arr(&[q.x(), q.y()]))?;
                        }
                    }
                }
                i += 1;
            }
        }
        return Ok(all.into_shape());
    }
    let wires: Vec<Wire> = Explorer::find(s, ShapeEnum::Wire).map(|w| as_w(&w)).collect();
    for i in (0..wires.len().saturating_sub(1)).take(12) {
        if k == "homo" {
            let r = algo_tools::homo_wires(&wires[i], &wires[i + 1])?;
            write!(said, "{} ", i32::from(r.is_some()))?;
            if let Some((x, y)) = r {
                Builder.add(&all, &x)?;
                Builder.add(&all, &y)?;
            }
            continue;
        }
        let whole = WireData::from_wire(&wires[i], true, true).0;
        let mut parts = [WireData::new(), WireData::new()];
        let half = (whole.nb_edges() + (i % 2) as i32) / 2;
        for j in 1..=whole.nb_edges() {
            parts[usize::from(j > half)].add_edge(&whole.edge(j), 0);
        }
        if i % 3 != 0 {
            parts[0].reverse();
        }
        if i % 4 > 1 {
            parts[1].reverse();
        }
        let [first, mut next] = parts;
        let mut q = ShapeAnalysisWire::new();
        q.load(first);
        q.set_precision(1e-5);
        let r = algo_tools::connect_next_wire(&mut q, &mut next, 1e-2)?;
        write!(said, "{}{}{}{} ", i32::from(r.done), i32::from(r.reversed), i32::from(r.next_reversed), arr(&[r.distance]))?;
        Builder.add(&all, &q.wire_data().ok_or("no wire")?.wire())?;
    }
    Ok(all.into_shape())
}

fn place(a: &occt_gp::Ax3) -> String {
    let (p, d, x) = (a.location(), a.direction(), a.x_direction());
    arr(&[p.x(), p.y(), p.z(), d.x(), d.y(), d.z(), x.x(), x.y(), x.z()])
}

fn canonical(op: &str, s: &Shape, said: &mut String) -> R {
    use occt_gp::{Ax3, Cone, Cylinder, Dir, Pln, Sphere};
    use sa::curve_to_ana_curve::{curve_to_ana_curve, Goal};
    use sa::surf_to_ana_surf::{is_same, surf_to_ana_surf};
    let from = Ax3::from_pnt_dir(Pnt::new(0.1, -0.2, 0.3), Dir::DZ);
    let kinds = if op == "canonical" { [ShapeEnum::Shell, ShapeEnum::Face] } else { [ShapeEnum::Wire, ShapeEnum::Edge] };
    for k in kinds {
        for (n, e) in Explorer::find(s, k).take(if k == ShapeEnum::Face { 12 } else { 4 }).enumerate() {
            let mut c = sa::CanonicalRecognition::new(&e);
            let tol = if n % 2 == 1 { 1e-3 } else { 1e-1 };
            let mut p = Pln::default();
            let (mut y, mut o, mut h) = (Cylinder::new(from, 4.5)?, Cone::new(from, 0.4, 4.)?, Sphere::new(from, 6.5)?);
            write!(said, "\n{}{n}:", k as i32)?;
            if c.is_plane(tol, &mut p)? {
                write!(said, "p{}", place(p.position()))?;
            }
            write!(said, "{}{}", c.status, arr(&[c.gap]))?;
            c.set_shape(&e);
            if c.is_cylinder(tol, &mut y)? {
                write!(said, "y{}{}", arr(&[y.radius()]), place(y.position()))?;
            }
            write!(said, "{}{}", c.status, arr(&[c.gap]))?;
            c.set_shape(&e);
            if c.is_cone(tol, &mut o)? {
                write!(said, "o{}{}", arr(&[o.semi_angle(), o.ref_radius()]), place(o.position()))?;
            }
            write!(said, "{}{}", c.status, arr(&[c.gap]))?;
            c.set_shape(&e);
            if c.is_sphere(tol, &mut h)? {
                write!(said, "h{}{}", arr(&[h.radius()]), place(h.position()))?;
            }
            write!(said, "{}{}", c.status, arr(&[c.gap]))?;
            if matches!(k, ShapeEnum::Wire | ShapeEnum::Edge) {
                c.set_shape(&e);
                if let Some(l) = c.is_line(tol)? {
                    write!(said, "l{}", arr(&[l.location().x(), l.location().y(), l.direction().x(), l.direction().z()]))?;
                }
                c.set_shape(&e);
                if let Some(r) = c.is_circle(tol)? {
                    write!(said, "r{}{}", arr(&[r.radius()]), place(&Ax3::from_ax2(r.position())))?;
                }
                c.set_shape(&e);
                if let Some(q) = c.is_ellipse(tol)? {
                    write!(said, "e{}{}", arr(&[q.major_radius(), q.minor_radius()]), place(&Ax3::from_ax2(q.position())))?;
                }
                write!(said, "{}{}", c.status, arr(&[c.gap]))?;
            }
            if k == ShapeEnum::Face {
                let own = surface_of(&as_f(&e)).ok_or("no surface")?;
                for goal in [Goal::Simplest, Goal::MinGap] {
                    let r = surf_to_ana_surf(&own, tol, goal)?;
                    write!(said, " s{}", i32::from(r.surface.is_some()))?;
                    if let Some(a) = r.surface {
                        let name = match &*a {
                            Surface::Plane(_) => "Geom_Plane",
                            Surface::Cylinder(_) => "Geom_CylindricalSurface",
                            Surface::Cone(_) => "Geom_ConicalSurface",
                            Surface::Sphere(_) => "Geom_SphericalSurface",
                            _ => "Geom_ToroidalSurface",
                        };
                        write!(said, "{name}{}{}", arr(&[r.gap]), i32::from(is_same(&a, &own, tol)?))?;
                    }
                }
            }
            if k == ShapeEnum::Edge {
                let (Some(g), f, l) = curve3d(&as_e(&e)) else { continue };
                let r = curve_to_ana_curve(&g, tol, f, l, Goal::MinGap)?;
                write!(said, " c{}", i32::from(r.is_some()))?;
                if let Some(r) = r {
                    let name = match &*r.curve {
                        Curve::Line(_) => "Geom_Line",
                        Curve::Circle(_) => "Geom_Circle",
                        _ => "Geom_Ellipse",
                    };
                    write!(said, "{name}{}", arr(&[r.gap, r.first, r.last]))?;
                }
            }
        }
    }
    Ok(s.clone())
}

pub fn run(op: &str, s: &Shape, said: &mut String) -> R {
    if let Some(op) = op.strip_prefix("in-") {
        run(op, s, said)?;
        return Ok(s.clone());
    }
    match op {
        "shape" | "shape_all" | "shape_step" => fix_shape(op, s, said),
        "faces" => fix_faces(s, said),
        "shell" => fix_shells(s, said),
        "smallfaces" | "splitfaces" => {
            let mut f = ShapeFixFixSmallFace::new();
            f.init(s);
            f.root.set_context(Some(HReShape::new()));
            if op == "splitfaces" {
                return Ok(f.fix_split_face()?);
            }
            f.root.set_precision(1e-3);
            f.root.set_max_tolerance(1e-2);
            f.perform()?;
            Ok(f.fix_shape()?)
        }
        "smallsolids" => {
            let mut f = ShapeFixFixSmallSolid::new();
            f.set_fix_mode(0);
            f.set_volume_threshold(100.);
            f.set_width_factor_threshold(1.);
            Ok(f.merge(s, &HReShape::new())?)
        }
        "splitvertex" => {
            let mut f = ShapeFixSplitCommonVertex::new();
            f.init(s);
            f.root.set_context(Some(HReShape::new()));
            f.perform()?;
            Ok(f.shape())
        }
        "projaux" => {
            for f in Explorer::find(s, ShapeEnum::Face) {
                for e in Explorer::find(&f, ShapeEnum::Edge) {
                    let mut q = ShapeFixEdgeProjAux::from_face_edge(&as_f(&f), &as_e(&e));
                    q.compute(1e-5)?;
                    write!(said, "{}{}{} ", i32::from(q.is_first_done()), i32::from(q.is_last_done()), arr(&[q.first_param(), q.last_param()]))?;
                }
            }
            Ok(s.clone())
        }
        "connect" => {
            let mut c = ShapeFixEdgeConnect::new();
            c.add_shape(s);
            c.build()?;
            Ok(s.clone())
        }
        "tolerance" => {
            let t = ShapeFixShapeTolerance::new();
            for (a, b, k) in [(1e-6, 1e-4, ShapeEnum::Shape), (5e-6, 5e-5, ShapeEnum::Wire), (2e-6, 0., ShapeEnum::Face)] {
                write!(said, "{}", i32::from(t.limit_tolerance(s, a, b, k)))?;
            }
            t.set_tolerance(s, 1e-3, ShapeEnum::Vertex);
            Ok(s.clone())
        }
        _ if op.starts_with("unify") => unify(op, s, said),
        _ if op.starts_with("custom-") => custom(&op[7..], s),
        _ if op.starts_with("process-") => process(&op[8..], s, false, said),
        _ if op.starts_with("messages-") => process(&op[9..], s, true, said),
        _ if op.starts_with("algo-") => algo(&op[5..], s, said),
        _ if op.starts_with("divide-") => divide(&op[7..], s, said),
        "internalwires" => {
            let mut r = RemoveInternalWires::new(s);
            r.min_area = 8.;
            let done = r.perform()?;
            write!(said, "{} {} {} removed={} ", i32::from(done), r.removed_wires().len(), r.removed_faces().len(), flags(|x| r.status(x)))?;
            Ok(r.result().clone())
        }
        "locations" | "locationsface" => {
            let mut r = RemoveLocations::new();
            r.set_remove_level(if op == "locations" { ShapeEnum::Shape } else { ShapeEnum::Face });
            write!(said, "{} ", i32::from(r.remove(s)?))?;
            Ok(r.result().clone())
        }
        "shellsewing" => Ok(apply_sewing(s, 1e-4)?.unwrap_or_default()),
        "smallcheck" => small_check(s, said),
        "freebounds" | "freeboundssew" => {
            let f = if op == "freebounds" { ShapeFixFreeBounds::shared(s, 0.5, true, false)? } else { ShapeFixFreeBounds::sewn(s, 1e-4, 0.5, true, false)? };
            two_compounds(f.closed_wires(), f.open_wires())
        }
        "gaps" | "smalledges" | "smalledgesdrop" => {
            let mut f = ShapeFixWireframe::from_shape(s);
            f.root.set_context(Some(HReShape::new()));
            f.root.set_precision(1e-4);
            f.root.set_max_tolerance(1e-2);
            if op == "gaps" {
                write!(said, "{} ", i32::from(f.fix_wire_gaps()?))?;
                write!(said, "gaps={} ", flags(|x| f.status_wire_gaps(x)))?;
            } else {
                f.root.set_precision(2e-3);
                f.mode_drop_small_edges = op == "smalledgesdrop";
                f.set_limit_angle(0.1);
                write!(said, "{} ", i32::from(f.fix_small_edges()?))?;
                write!(said, "small={} ", flags(|x| f.status_small_edges(x)))?;
            }
            Ok(f.shape())
        }
        "sameparameter" => {
            write!(said, "{} ", i32::from(shapefix::same_parameter(s, false, 0., None)?))?;
            Ok(s.clone())
        }
        "analyze" => analyze(s, said),
        "canonical" | "canonicaledges" => canonical(op, s, said),
        "faceconnect" | "faceconnect2" => {
            let b = Builder;
            let sh = b.make_shell();
            let mut fs = Vec::new();
            for f in Explorer::find(s, ShapeEnum::Face).take(6) {
                let f = as_f(Copy::new(&f, true)?.shape()?);
                b.add(&sh, &f)?;
                fs.push(f);
            }
            let mut c = ShapeFixFaceConnect::new();
            for i in 0..fs.len() {
                for j in i..fs.len() {
                    if if op == "faceconnect" { j > i } else { j == i + 1 || (i == j && i % 2 == 1) } {
                        write!(said, "{}", i32::from(c.add(&fs[i], &fs[j])))?;
                    }
                }
            }
            Ok(c.build(&sh, if op == "faceconnect" { 1e-4 } else { 1e-2 }, 1e-5)?.as_shape().clone())
        }
        "joinpcurves" => {
            for f in Explorer::find(s, ShapeEnum::Face) {
                let f = as_f(&f);
                for w in TIter::of(&f) {
                    let es: Vec<Shape> = TIter::of(&w).take(5).collect();
                    for k in 1..=es.len() {
                        let n = Builder.make_edge_empty();
                        write!(said, "\n{}", i32::from(join_pcurves(&es[..k], &f, &n)))?;
                        let (c, a, b) = pcurve(&n, &f);
                        write!(said, "{}{}", i32::from(c.is_some()), arr(&[a, b]))?;
                        let Some(c) = c else { continue };
                        for i in 0..=6 {
                            let q = c.value(a + (b - a) * f64::from(i) / 6.)?;
                            write!(said, "{}", arr(&[q.x(), q.y()]))?;
                        }
                    }
                }
            }
            Ok(s.clone())
        }
        "triangulation" => {
            let c = Builder.make_compound();
            for w in Explorer::find(s, ShapeEnum::Wire) {
                let mut ps = Vec::new();
                for e in TIter::of(&w) {
                    let (Some(g), f, l) = curve3d(&as_e(&e)) else { continue };
                    let r = e.orientation() == Orientation::Reversed;
                    for i in 0..3 {
                        let i = f64::from(i);
                        ps.push(g.value(if r { l + (f - l) * i / 3. } else { f + (l - f) * i / 3. })?);
                    }
                }
                if ps.len() > 40 {
                    continue;
                }
                let m = MakeTriangulation::from_wire(&as_w(&w), 1e-3)?;
                if m.is_done() {
                    Builder.add(&c, m.shape())?;
                }
                if ps.is_empty() {
                    continue;
                }
                let n = MakeTriangulation::from_points(&ps, 0.)?;
                write!(said, "{}{} ", i32::from(m.is_done()), i32::from(n.is_done()))?;
                if n.is_done() {
                    Builder.add(&c, n.shape())?;
                }
            }
            Ok(c.as_shape().clone())
        }
        "project" => project(s, said),
        "projection" => projection(s, said),
        "bounds" | "boundssew" => {
            let f = if op == "bounds" { FreeBounds::from_shape_shared(s, true, false, false)? } else { FreeBounds::from_shape_toler(s, 1e-4, true, false)? };
            two_compounds(f.get_closed_wires(), f.get_open_wires())
        }
        _ => {
            write!(said, "unknown operation")?;
            Ok(s.clone())
        }
    }
}

/// Bodies whose faces `unify` joins where OCCT leaves them apart (DEPARTURES.md, `Shifts`).
const JOINED: [(&str, &str); 4] =
    [("unify", "doubles57_tiny_sound"), ("unify", "doubles22_large_sound"), ("unify", "doubles33_here_sound"), ("unify", "thread26_nested_sound")];
/// Bodies that lose pcurves, and with them a part of their size, when OCCT cuts them (DEPARTURES.md, `keeps_pcurves`).
const CUT: [(&str, &str); 8] = [
    ("divide-closed2", "cylupper_sound"),
    ("divide-parts", "coneupper_sound"),
    ("messages-split", "coneupper_sound"),
    ("divide-angle", "turned2_placed_sound"),
    ("divide-area", "turned2_placed_sound"),
    ("process-split", "turned2_placed_sound"),
    ("divide-angle", "other_axes18_here_sound"),
    ("divide-area", "loft26_nested_sound"),
];
/// An edge that is kept inside of a new face and has no pcurve there in OCCT.
const KEPT_INSIDE: (&str, &str) = ("unify-b-i-t-k", "ribs8_nested_slit");
/// Cones that a single wire goes round, without the seam to the tip. OCCT adds an edge that closes the wire, or gives up.
const CAPS: [(&str, &str); 4] = [
    ("faces", "cap-cone-014_nested_noseam"),
    ("shape_all", "cap-cone-014_nested_noseam"),
    ("process-step", "cap-cone-014_nested_sound"),
    ("process-step", "cap-cone-140_nested_bridge"),
];
/// Bodies with faces whose pcurves do not hang together. Nothing sound comes of them, here or in OCCT.
const BROKEN: [(&str, &str); 6] = [
    ("unify-e", "spherehalves_shift"),
    ("unify-b-i-t-k", "spherehalves_shift"),
    ("unify-b-i-t-k", "cylcorner_shift"),
    ("unify-i", "apexhalves_revwire"),
    ("in-unify-b-i-t-k", "apexhalves_revwire"),
    ("unify", "halves9_tiny_gaps"),
];

/// What is wrong with a result, if anything: the first difference to OCCT, or, where OCCT is wrong, that the body has another
/// size than before or, when faces were joined, is not valid.
pub fn fault(op: &str, on: &str, input: &Shape, want: &str, says: &str, said: &str, got: &Result<Shape, String>) -> Option<String> {
    if BROKEN.contains(&(op, on)) {
        return got.as_ref().err().cloned();
    }
    if CAPS.contains(&(op, on)) {
        let to_the_tip = |f: Shape| Explorer::find(&f, ShapeEnum::Edge).any(|e| bt::degenerated(&as_e(&e)));
        // `faces` leaves the flags of the new seam as they are: the body is not valid until `ShapeFix_Shape` has looked at it.
        let sound = got.as_ref().is_ok_and(|s| {
            let valid = || occt_check::Analyzer::new(s, true).and_then(|a| a.is_valid_shape()).unwrap_or(false);
            Explorer::find(s, ShapeEnum::Face).all(to_the_tip) && (op == "faces" || valid())
        });
        return (!sound).then(|| "not a sound cap".into());
    }
    if (op, on) == KEPT_INSIDE {
        let bare = |s: &Shape| {
            let on = |f: &Shape| Explorer::find(f, ShapeEnum::Edge).filter(|e| pcurve(&as_e(e), &as_f(f)).0.is_none()).count();
            Explorer::find(s, ShapeEnum::Face).map(|f| on(&f)).sum::<usize>()
        };
        let better = matches!((got, read_text(want)), (Ok(s), Ok(w)) if bare(s) < bare(&w));
        return (!better).then(|| "no fewer edges without a pcurve".into());
    }
    let joined = JOINED.contains(&(op, on));
    if !joined && !CUT.contains(&(op, on)) {
        return Some(judge(want, says, said, got)).filter(|v| !v.starts_with("same") || v.contains("SAYS"));
    }
    let kept = || -> Result<bool, Box<dyn std::error::Error>> {
        let got = got.as_ref().map_err(|e| e.as_str())?;
        let size = |s: &Shape| -> Result<[f64; 2], Box<dyn std::error::Error>> {
            use occt_gprop::brep_gprop::{surface_properties, volume_properties};
            Ok([volume_properties(s, false, false)?.mass(), surface_properties(s, false)?.mass()])
        };
        let ([v, a], [w, b]) = (size(input)?, size(got)?);
        let same_size = |v: f64, w: f64, a: f64, b: f64| (a - b).abs() < 1e-5 * a && (v - w).abs() < 1e-5 * a.powf(1.5);
        let wanted = read_text(want)?;
        let [x, c] = size(&wanted)?;
        let faces = |s: &Shape| Explorer::find(s, ShapeEnum::Face).count();
        // As long as OCCT has it right, there is no reason to differ from it.
        let better = if joined { faces(got) < faces(&wanted) && occt_check::Analyzer::new(got, true)?.is_valid_shape()? } else { !same_size(v, x, a, c) };
        Ok(better && same_size(v, w, a, b))
    };
    match kept() {
        Ok(true) => None,
        Ok(false) => Some("no better than OCCT, or of another size".into()),
        Err(e) => Some(e.to_string()),
    }
}

/// Runs the cases of a golden that `wanted` chooses by operation and body, and tells which differ from OCCT.
pub fn replay(cases: &[serde_json::Value], wanted: impl Fn(&str, &str) -> bool) {
    let mut bodies = std::collections::BTreeMap::new();
    let (mut nb, mut wrong) = (0, vec![]);
    for c in cases {
        let text = |k: &str| c[k].as_str().unwrap();
        if !c["body"].is_null() {
            bodies.insert(text("body"), text("text"));
            continue;
        }
        let (op, on) = (text("op"), text("on"));
        if !wanted(op, on) {
            continue;
        }
        nb += 1;
        let s = read_text(bodies[on]).unwrap();
        let mut said = String::new();
        let got = if CAPS.contains(&(op, on)) { by_sectors(|| run(op, &s, &mut said)) } else { run(op, &s, &mut said) };
        let got = got.map_err(|e| format!("threw {e}"));
        if let Some(f) = fault(op, on, &s, text("out"), text("says").trim(), said.trim(), &got) {
            wrong.push(format!("{op} {on}: {f}"));
        }
    }
    assert!(nb > 0 && wrong.is_empty(), "{} of {nb} differ:\n{}", wrong.len(), wrong.join("\n"));
}

/// "same" when the port gave what OCCT gave: the same B-rep text, or one whose tolerances and ranges differ in the last
/// of the 15 digits that OCCT writes of them, and the same report. Otherwise the first difference.
pub fn judge(want: &str, says: &str, said: &str, got: &Result<Shape, String>) -> String {
    let says_differ = if says == said { String::new() } else { format!(" SAYS {}", first_difference(says, said)) };
    match (got, want.is_empty()) {
        (Err(_), true) => "same: both fail".into(),
        (Ok(s), true) if s.is_null() => format!("same: null{says_differ}"),
        (Err(e), false) => format!("ERR {e}"),
        (Ok(_), true) => format!("OCCT fails, port does not{says_differ}"),
        (Ok(s), false) => {
            let text = occt_topo::brep_tools::write(s);
            if without_checked(&text) == without_checked(want) {
                return format!("same{says_differ}");
            }
            // Both are read back, so that a direction is normalised as often in one as in the other.
            match (read_text(want), read_text(&text)) {
                (Err(e), _) | (_, Err(e)) => format!("INPUT {e}"),
                (Ok(w), Ok(s)) => {
                let r = compare(&w, &s, &Options::default());
                // Distances and areas are measured on what was read back, so they follow the written digits.
                let written = |d: &Difference| match d.category {
                    Category::Tolerance | Category::Range | Category::Vertex => d.ulps <= 60,
                    Category::Hausdorff | Category::Measure => true,
                    _ => false,
                };
                let first = r.differences.iter().find(|d| !written(d)).map(|d| d.line()).unwrap_or_default();
                match r.verdict {
                    Verdict::Different => format!("DIFF {first}{says_differ}"),
                    Verdict::Equivalent if !first.is_empty() => format!("close {first}{says_differ}"),
                    _ => format!("same{says_differ}"),
                }
                }
            }
        }
    }
}

/// A B-rep text without the flag Checked, which stands third in the seven flags of a shape.
fn without_checked(t: &str) -> Vec<String> {
    let is_flags = |l: &str| l.len() == 7 && l.bytes().all(|c| c == b'0' || c == b'1');
    t.lines().map(|l| if is_flags(l.trim()) { format!("{}{}", &l.trim()[..2], &l.trim()[3..]) } else { l.trim_end().to_string() }).collect()
}

/// The first words that differ, with what stands before them.
fn first_difference(want: &str, got: &str) -> String {
    let split = |s: &str| s.replace('\n', " / ").split([' ', ',']).map(String::from).collect::<Vec<_>>();
    let (a, b) = (split(want), split(got));
    let i = a.iter().zip(&b).position(|(x, y)| x != y).unwrap_or(a.len().min(b.len()));
    let from = i.saturating_sub(12);
    let show = |v: &[String]| v[i.min(v.len())..(i + 6).min(v.len())].join(" ");
    let n = a.iter().zip(&b).filter(|(x, y)| x != y).count();
    format!("({n} words) after [{}] occt[{}] port[{}]", a[from..i].join(" "), show(&a), show(&b))
}
