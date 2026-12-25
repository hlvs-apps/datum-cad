// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Measures a body with the kernel, and holds it against the formula where there is one.

use crate::shapes::{distinct, each};
use crate::truth::{self, V3};
use crate::{say, Outcome};
use occt_classify::brep_class3d::SolidClassifier;
use occt_geom::adaptor_surface::GeomAdaptorSurface;
use occt_gp::Pnt;
use occt_mesh::crossings::Sheet;
use occt_mesh::data::Parameters;
use occt_topo::brep::tool;
use occt_topo::top_exp::Explorer;
use occt_topo::{Face, Orientation, Shape, ShapeEnum, State};
use std::collections::BTreeMap;
use std::fmt::Display;

/// So many points near a body are asked whether they are inside, if a case does not say how many.
pub const TEST_POINTS: usize = 300;

/// `<prefix><name> <value>`, or `<prefix><name> unknown: <why>`.
fn say_or_why<E: Display>(prefix: &str, name: &str, value: Result<String, E>) {
    match value {
        Ok(v) => say!("{prefix}{name} {v}"),
        Err(e) => say!("{prefix}{name} unknown: {e}"),
    }
}

/// `points`: places near the body, each with whether it is inside; none for a body without a formula.
pub fn measure(s: &Shape, prefix: &str, points: Option<&[(V3, bool)]>) {
    if s.is_null() {
        say!("{prefix}null 1");
        return;
    }
    // With BREPS=<folder> and CASE=<name> set, the shape is kept, for another kernel to measure.
    if let (Ok(folder), Ok(case)) = (std::env::var("BREPS"), std::env::var("CASE")) {
        let end = if prefix.is_empty() { "brep" } else { "back.brep" };
        let _ = std::fs::write(format!("{folder}/{case}.{end}"), occt_topo::brep_tools::write(s));
    }
    let open = each(s, ShapeEnum::Shell).iter().filter(|q| !tool::is_closed(q)).count();
    let solids = distinct(s, ShapeEnum::Solid).extent();
    say!("{prefix}solids {solids}");
    say!("{prefix}faces {}", distinct(s, ShapeEnum::Face).extent());
    say!("{prefix}open_shells {open}");
    say!("{prefix}loose {}", loose(s, ShapeEnum::Shell, ShapeEnum::Solid) + loose(s, ShapeEnum::Face, ShapeEnum::Shell));
    let valid = occt_check::Analyzer::new(s, true).and_then(|a| a.is_valid_shape());
    say_or_why(prefix, "valid", valid.map(|v| (v as i32).to_string()));
    let volume = occt_gprop::volume_properties(s, false, false);
    say_or_why(prefix, "volume_plain", volume.map(|g| format!("{:.9}", g.mass())));
    let volume = occt_gprop::brep_gprop::volume_properties_eps(s, 1e-6, false, false);
    say_or_why(prefix, "volume", volume.map(|(g, _)| format!("{:.9}", g.mass())));
    let area = occt_gprop::surface_properties(s, false);
    say_or_why(prefix, "area_plain", area.map(|g| format!("{:.9}", g.mass())));
    let area = occt_gprop::brep_gprop::surface_properties_eps(s, 1e-6, false);
    say_or_why(prefix, "area", area.map(|(g, _)| format!("{:.9}", g.mass())));
    let mut kinds = BTreeMap::new();
    for a in each(s, ShapeEnum::Face).into_iter().filter_map(|f| surface(&Face::try_from(f).ok()?)) {
        *kinds.entry(a.get_type().as_i32()).or_insert(0) += 1;
    }
    let kinds: Vec<String> = kinds.iter().map(|(kind, n)| format!("{kind}x{n}")).collect();
    say!("{prefix}face_types {}", kinds.join(" "));
    if let (Some(points), 1..) = (points, solids) {
        let wrong = wrong_points(s, points).map(|wrong| format!("{wrong} of {}", points.len()));
        say_or_why(prefix, "points_wrong", wrong);
    }
}

/// How many shapes of a kind are in none of the larger kind.
fn loose(s: &Shape, kind: ShapeEnum, larger: ShapeEnum) -> usize {
    let mut e = Explorer::new(s, kind, larger);
    let mut n = 0;
    while e.more() {
        n += 1;
        e.next();
    }
    n
}

/// How many of the points the kernel puts on the other side of the surface than the formula.
fn wrong_points(s: &Shape, points: &[(V3, bool)]) -> occt_classify::Result<usize> {
    let mut inside = vec![false; points.len()];
    for solid in each(s, ShapeEnum::Solid) {
        let mut classifier = SolidClassifier::new(&solid)?;
        for ((p, _), inside) in points.iter().zip(&mut inside).filter(|(_, inside)| !**inside) {
            classifier.perform(&Pnt::new(p[0], p[1], p[2]), 1e-7)?;
            *inside = classifier.state() == State::In;
        }
    }
    Ok(points.iter().zip(&inside).filter(|((_, right), inside)| right != *inside).count())
}

pub fn surface(f: &Face) -> Option<GeomAdaptorSurface> {
    GeomAdaptorSurface::new(&tool::surface_transformed(f).ok()??).ok()
}

pub fn say_box(s: &Shape) {
    let mut plain = occt_bnd::BndBox::new();
    let mut tight = plain;
    let sides = |b: &occt_bnd::BndBox| b.get().map(|(a, b, c, d, e, f)| [a, b, c, d, e, f].map(|x| format!("{x:.6}")).join(" "));
    match occt_bnd::brep_bnd_lib::add(s, &mut plain, false) {
        Ok(()) => say_or_why("", "box_plain", sides(&plain)),
        Err(e) => say!("box_plain unknown: {e}"),
    }
    match occt_brepbnd::add_optimal(s, &mut tight, false, false) {
        Ok(()) => say_or_why("", "box_tight", sides(&tight)),
        Err(e) => say!("box_tight unknown: {e}"),
    }
    let mut snug = occt_bnd::BndBox::new();
    match occt_brepbnd::add_snug(s, &mut snug) {
        Ok(()) => say_or_why("", "box_snug", sides(&snug)),
        Err(e) => say!("box_snug unknown: {e}"),
    }
}

/// How many pairs of triangles cross by more than datum lets pass.
pub fn crossings(triangles: Vec<[occt_gp::XYZ; 3]>) -> usize {
    let all = Sheet { triangles, may_curl: true, is_asked: true, ..Sheet::default() };
    occt_mesh::crossings::crossings(&[all], 1e-4, false).len()
}

/// The triangles of `s` as datum asks for them.
pub fn meshed(s: &Shape, deflection: f64) -> occt_mesh::MeshResult {
    if std::env::var_os("AS_OCCT").is_some() {
        occt_mesh::AS_OCCT.store(true, std::sync::atomic::Ordering::Relaxed); // What the mesh of OCCT is.
    }
    let parameters = Parameters {
        deflection,
        deflection_interior: deflection,
        angle: 0.5,
        angle_interior: 0.5,
        relative: false,
        in_parallel: false,
        control_surface_deflection: true,
        enable_control_surface_deflection_all_surfaces: true,
        ..Default::default()
    };
    occt_mesh::IncrementalMesh::with_parameters(s, parameters).into_result()
}

pub fn measure_mesh(s: &Shape, deflection: f64, formula: Option<&truth::Body>) -> Outcome<()> {
    let start = std::time::Instant::now();
    let mesh = meshed(s, deflection);
    say!("mesh_seconds {:.2}", start.elapsed().as_secs_f64());
    say!("mesh_status {}", mesh.status);
    let (mut volume, mut triangles, mut bare) = (0.0, 0, 0);
    let mut all = Vec::new();
    let (mut off_surface, mut off_formula) = (0.0f64, 0.0f64);
    for f in each(s, ShapeEnum::Face) {
        let f = Face::try_from(f)?;
        let Some(t) = mesh.triangulation_for_face(&f) else {
            bare += 1;
            continue;
        };
        let surface = surface(&f).filter(|_| t.has_uv_nodes());
        let turned = f.as_shape().orientation() == Orientation::Reversed;
        let mut area = 0.0;
        for corners in &t.triangles {
            let corners = corners.map(|i| i - 1);
            all.push(corners.map(|i| t.nodes[i].xyz()));
            let [a, b, c] = corners.map(|i| [t.nodes[i].x(), t.nodes[i].y(), t.nodes[i].z()]);
            let (ab, ac) = (truth::sub(b, a), truth::sub(c, a));
            area += truth::norm(truth::cross(ab, ac)) / 2.0;
            volume += truth::dot(a, truth::cross(b, c)) / if turned { -6.0 } else { 6.0 };
            let between = |p: V3, q: V3| truth::scale(truth::add(p, q), 0.5);
            let middle = truth::scale(truth::add(truth::add(a, b), c), 1.0 / 3.0);
            if let Some(formula) = formula {
                for p in [middle, between(a, b), between(b, c), between(a, c)] {
                    off_formula = off_formula.max(formula.distance(p).abs());
                }
            }
            if let Some(surface) = &surface {
                let (u, v) = corners.iter().fold((0.0, 0.0), |s, &i| (s.0 + t.uv_nodes[i].x(), s.1 + t.uv_nodes[i].y()));
                if let Ok(p) = surface.value(u / 3.0, v / 3.0) {
                    off_surface = off_surface.max(truth::norm(truth::sub([p.x(), p.y(), p.z()], middle)));
                }
            }
        }
        triangles += t.triangles.len();
        let right = occt_gprop::surface_properties(f.as_shape(), false).map_or(f64::NAN, |g| g.mass());
        if !((area - right).abs() < 0.02 * right) {
            let kind = surface.map_or(-1, |a| a.get_type().as_i32());
            say!("mesh_bad_face kind {kind} area {area:.4} for {right:.4}, {} triangles", t.triangles.len());
        }
    }
    say!("triangles {triangles}");
    say!("faces_without_mesh {bare}");
    say!("mesh_crossings {}", crossings(all));
    say!("mesh_volume {volume:.9}");
    say!("mesh_off_surface {off_surface:.6}");
    if formula.is_some() {
        say!("mesh_off_formula {off_formula:.6}");
    }
    Ok(())
}
