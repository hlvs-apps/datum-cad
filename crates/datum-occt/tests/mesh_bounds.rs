//! The collision mesh's PROVEN deviation bound on curved faces (`curved_face_bound` in the
//! shim): on a sweep's ruled B-spline walls and on a cone it is never below the surface's
//! real distance from its triangles (sampled both ways), it falls with the mesh's size, and
//! the finer retry holds a cone to the acceptance bound; a face it cannot bound (a surface of
//! extrusion) keeps BRepMesh's own figure.

use datum_core::geom::{lower, Handle};
use datum_core::pipeline::compile;
use datum_occt::OcctBackend;

fn build(body: &str) -> (OcctBackend, Handle) {
    let src =
        format!("fn main() {{ process fdm; emit part(); }}\nfn part() -> Solid {{\n{body}\n}}");
    let result = compile(&src);
    assert!(result.accepted(), "{body}\n{:#?}", result.diagnostics);
    let mut b = OcctBackend::new();
    b.set_geom_cache_dir(None);
    let h = lower(result.design.as_ref().expect("design"), &mut b)
        .unwrap_or_else(|e| panic!("{body}\n{e:#?}"));
    (b, h)
}

/// A climbing S like the user's ramp, sampled every 3 mm.
fn ramp_path() -> String {
    let n = 100;
    let pts: Vec<String> = (0..=n)
        .map(|i| {
            let t = i as f64 / n as f64;
            let s = t * t * t * (10.0 - 15.0 * t + 6.0 * t * t);
            format!("({:.9}mm, {:.9}mm, {:.9}mm)", 300.0 * t, 60.0 * s, 45.0 * s)
        })
        .collect();
    format!("point_path([{}], (0, 0, 1))", pts.join(", "))
}

/// Per face: `[kind, figure, own, bound, dense, node, interior, surface type, to_mesh,
/// to_surface]` (`OcctBackend::collision_face_bounds`).
fn report(b: &OcctBackend, h: Handle, deflection: f64) -> Vec<[f64; 10]> {
    b.collision_face_bounds(h, deflection).expect("face bounds")
}

const KIND_NONE: f64 = 0.0;
const KIND_CURVED: f64 = 2.0;
const CONE: f64 = 2.0; // GeomAbs_Cone
const BSPLINE: f64 = 6.0; // GeomAbs_BSplineSurface
const EXTRUSION: f64 = 8.0; // GeomAbs_SurfaceOfExtrusion
const LIMIT: f64 = 0.0125; // datum_core::collide::MAX_MESH_DEVIATION_MM

/// The proven bound of a face is never below its real distance from its triangles, sampled
/// both ways (surface points to the face's triangles, triangle points to the surface), nor
/// below the surface's distance from the triangles' planes; returns the larger sampled
/// distance (-1: not sampled).
fn assert_sound(what: &str, f: &[f64; 10]) -> f64 {
    let [_, _, own, bound, _, _, _, _, to_mesh, to_surface] = *f;
    assert!(
        bound >= own,
        "{what}: bound {bound} below the plane distance {own}"
    );
    assert!(
        bound >= to_mesh,
        "{what}: bound {bound} below surface -> mesh {to_mesh}"
    );
    assert!(
        bound >= to_surface,
        "{what}: bound {bound} below mesh -> surface {to_surface}"
    );
    to_mesh.max(to_surface)
}

#[test]
fn a_ruled_sweep_wall_is_bounded_above_its_real_distance_both_ways() {
    // A channel swept along a climbing S: every wall a ruled B-spline (degree 1 across, high
    // along the path) whose parameter slides along the path between the mesh nodes.
    let path = ramp_path();
    let (b, h) = build(&format!(
        "let p = {path};\nreturn sweep(polygon_profile([(-30mm, -10mm), (30mm, -10mm), (30mm, 30mm), (22mm, 30mm), (22mm, 0mm), (-22mm, 0mm), (-22mm, 30mm), (-30mm, 30mm)]), p);"
    ));
    let mut worst = Vec::new();
    for d in [0.005, 0.00125] {
        let walls: Vec<_> = report(&b, h, d)
            .into_iter()
            .filter(|f| f[7] == BSPLINE)
            .collect();
        assert!(walls.len() >= 8, "{d}: {} walls", walls.len());
        let mut sampled = 0;
        for (i, f) in walls.iter().enumerate() {
            assert_eq!(
                f[0], KIND_CURVED,
                "{d}: wall {i} has no proven bound: {f:?}"
            );
            let real = assert_sound(&format!("{d}: wall {i}"), f);
            if real >= 0.0 {
                sampled += 1;
                // Tight to within an order of magnitude of the real distance.
                assert!(f[3] <= 25.0 * real.max(1e-4), "{d}: wall {i} loose: {f:?}");
            }
        }
        assert!(sampled >= 4, "{d}: {sampled} walls sampled");
        worst.push(walls.iter().map(|f| f[3]).fold(0.0, f64::max));
    }
    // A finer mesh, a smaller bound: it falls with the triangles' size.
    assert!(worst[1] < 0.5 * worst[0], "{worst:?}");
}

#[test]
fn a_cone_is_bounded_in_closed_form_and_held_to_the_limit_by_the_finer_mesh() {
    let (b, h) = build("return cone(10mm, 30mm, 20mm, datum_z());");
    for d in [0.005, 0.00125] {
        let cones: Vec<_> = report(&b, h, d)
            .into_iter()
            .filter(|f| f[7] == CONE)
            .collect();
        assert_eq!(cones.len(), 1, "{d}");
        let f = &cones[0];
        assert_eq!(f[0], KIND_CURVED, "{d}: {f:?}");
        assert_sound(&format!("cone at {d}"), f);
        if d < 0.004 {
            // The finer retry holds the cone's interior to its deflection too
            // (`EnableControlSurfaceDeflectionAllSurfaces`): within the acceptance bound.
            assert!(f[3] <= LIMIT, "{f:?}");
        }
    }
}

#[test]
fn a_cone_on_a_swept_wall_passes_the_first_mesh() {
    // OCCT 7.9.2 leaves the cone at 0.01846 mm without interior control.
    // Retrying the whole wall then takes 23,058 triangles instead of 6,056.
    let (b, h) = build(
        "let p = point_path([(0mm, 0mm, 0mm), (20mm, 0mm, 0mm),
            (30mm, 5mm, 1mm), (40mm, 10mm, 2mm)], (0,0,1));
         let wall = sweep(polygon_profile([(-2mm,-3mm), (2mm,-3mm),
            (2mm,3mm), (-2mm,3mm)]), p);
         return fuse(wall, move(cone(28mm,16mm,6mm,datum_z()),10mm,0mm,-8mm));",
    );
    let faces = report(&b, h, 0.005);
    let cone = faces.iter().find(|f| f[7] == CONE).expect("cone");
    assert!(cone[1].max(cone[2]) <= LIMIT, "{cone:?}");
}

#[test]
fn a_surface_the_bound_cannot_take_keeps_brepmesh_figure() {
    // An elliptic wall is a surface of linear extrusion: no proven bound, so the collision
    // mesh keeps BRepMesh's own figure (and with it the refusal above the limit).
    let (b, h) = build("return extrude(ellipse_profile(40mm, 15mm), 10mm, datum_z());");
    let r = report(&b, h, 0.005);
    let walls: Vec<_> = r.iter().filter(|f| f[7] == EXTRUSION).collect();
    assert_eq!(walls.len(), 1, "{r:?}");
    assert_eq!(walls[0][0], KIND_NONE, "{:?}", walls[0]);
    assert_eq!(walls[0][3], -1.0, "{:?}", walls[0]);
}

#[test]
fn transition_to_a_level_turn_keeps_the_collision_mesh() {
    use datum_core::geom::GeometryBackend;
    // At 0.00125 mm OCCT leaves a handful of long diagonals above the
    // collision limit. The finer mesh must work without changing the limit.
    let (mut b, h) = build(
        "let p = segment_path((0mm, 0mm, 0mm), 0deg, [
            path_line(105mm), path_turn(79mm, -77deg, 10mm), path_line(6mm)]);
        return sweep(polygon_profile([(-5mm,-23mm), (52mm,-23mm),
            (52mm,22mm), (-5mm,22mm)]), p);",
    );
    let m = b.collision_mesh(h).expect("a bounded swept wall");
    assert!(m.mesh.deviation <= LIMIT, "{}", m.mesh.deviation);
}

#[test]
fn locally_refined_sweep_is_closed_and_wound_consistently() {
    use datum_core::geom::GeometryBackend;
    use std::collections::BTreeMap;
    // On OCCT 7.9.2 the first meshing leaves >60 bad triangles on a wall,
    // requiring three rounds of local splits to reach 0.01 mm.
    let (mut b, h) = build(
        "let p = point_path([(0mm, 0mm, 0mm), (100mm, 0mm, 0mm),
            (180mm, 35mm, 60mm), (240mm, 115mm, 130mm),
            (300mm, 140mm, 130mm), (400mm, 140mm, 130mm)], (0,0,1));
         return sweep(polygon_profile([(-5mm,-23mm), (52mm,-23mm),
            (52mm,-20mm), (-5mm,-20mm)]), p);",
    );
    let mesh = b.triangulate(h, 0.01).expect("default print deflection");
    // Match the exact node positions across face boundaries. Every edge
    // must have exactly two incident triangles, one in each direction.
    let mut edges = BTreeMap::new();
    for tri in &mesh.tris {
        let v = tri.map(|i| mesh.positions[i as usize].map(f64::to_bits));
        for (a, b) in [(0, 1), (1, 2), (2, 0)] {
            let (x, y) = (v[a], v[b]);
            edges.entry((x.min(y), x.max(y))).or_insert([0, 0])[usize::from(x < y)] += 1;
        }
    }
    assert!(!edges.is_empty());
    assert!(edges.values().all(|e| *e == [1, 1]));
}
