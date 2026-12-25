// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Lines through faces on free-form surfaces, and points in thin wires (`FClass2d`), against known answers.

use std::sync::Arc;

use occt_classify::brep_class3d::SolidClassifier;
use occt_classify::curves_face::CurvesFaceIntersector;
use occt_classify::fclass2d::FClass2d;
use occt_extrema2::int_cs::TransitionOnCurve;
use occt_geom::geom2d::{BezierCurve2d, Circle2d, Curve2d, HCurve2d, Line2d};
use occt_geom::{
    BSplineSurface, BezierCurve, BezierSurface, Curve, HCurve, HSurface, Line,
    Plane, Surface, SurfaceOfLinearExtrusion, SurfaceOfRevolution,
};
use occt_gp::{Ax1, Ax2d, Ax3, Dir, Dir2d, Lin, Pnt, Pnt2d, Vec3};
use occt_topo::top_abs::{Orientation, State};
use occt_topo::topods::{Builder, Edge, Face, Shell, Solid, Vertex, Wire};
use occt_topo::Location;

/// Helper: build a rectangular face on `surf` covering `[u1, u2] x [v1, v2]` with 4 boundary edges & pcurves.
fn make_rect_face(surf: HSurface, u1: f64, u2: f64, v1: f64, v2: f64) -> Face {
    use occt_geom::GeomSurface;
    let bb = Builder;
    let tol = 1e-7;
    let id = Location::default();

    let p00 = surf.d0(u1, v1).unwrap();
    let p10 = surf.d0(u2, v1).unwrap();
    let p11 = surf.d0(u2, v2).unwrap();
    let p01 = surf.d0(u1, v2).unwrap();

    let v00: Vertex = bb.make_vertex(&p00, tol);
    let v10: Vertex = bb.make_vertex(&p10, tol);
    let v11: Vertex = bb.make_vertex(&p11, tol);
    let v01: Vertex = bb.make_vertex(&p01, tol);

    let make_edge = |va: &Vertex, vb: &Vertex, pa: Pnt2d, pb: Pnt2d, is_u: bool, fixed: f64, t0: f64, t1: f64| -> Edge {
        // Sample 3D boundary curve as a degree-4 Bezier curve.
        let n = 5;
        let mut pts3 = Vec::with_capacity(n);
        for i in 0..n {
            let t = t0 + (t1 - t0) * (i as f64 / (n - 1) as f64);
            let p = if is_u { surf.d0(t, fixed).unwrap() } else { surf.d0(fixed, t).unwrap() };
            pts3.push(p);
        }
        let c3: HCurve = Arc::new(Curve::Bezier(BezierCurve::new(pts3).unwrap()));
        let e = bb.make_edge(Some(c3), tol);
        let pc: HCurve2d = Arc::new(Curve2d::Bezier(BezierCurve2d::new(vec![pa, pb]).unwrap()));
        bb.update_edge_pcurve(&e, Some(pc), Some(&surf), &id, tol).unwrap();
        bb.range(&e, 0.0, 1.0, false).unwrap();

        bb.add(e.as_shape(), va.oriented(Orientation::Forward).as_shape()).unwrap();
        bb.add(e.as_shape(), vb.oriented(Orientation::Reversed).as_shape()).unwrap();
        e
    };

    let e_bot = make_edge(&v00, &v10, Pnt2d::new(u1, v1), Pnt2d::new(u2, v1), true, v1, u1, u2);
    let e_right = make_edge(&v10, &v11, Pnt2d::new(u2, v1), Pnt2d::new(u2, v2), false, u2, v1, v2);
    let e_top = make_edge(&v11, &v01, Pnt2d::new(u2, v2), Pnt2d::new(u1, v2), true, v2, u2, u1);
    let e_left = make_edge(&v01, &v00, Pnt2d::new(u1, v2), Pnt2d::new(u1, v1), false, u1, v2, v1);

    let wire: Wire = bb.make_wire();
    bb.add(wire.as_shape(), e_bot.as_shape()).unwrap();
    bb.add(wire.as_shape(), e_right.as_shape()).unwrap();
    bb.add(wire.as_shape(), e_top.as_shape()).unwrap();
    bb.add(wire.as_shape(), e_left.as_shape()).unwrap();

    let face: Face = bb.make_face(Some(surf), tol);
    bb.add(face.as_shape(), wire.as_shape()).unwrap();
    face
}

fn make_bezier_dome_surface(bump_z: f64) -> HSurface {
    // 4x4 Bezier patch over x in [-1, 1], y in [-1, 1], z = 1 on boundary, bumped at center.
    let xs = [-1.0, -1.0 / 3.0, 1.0 / 3.0, 1.0];
    let ys = [-1.0, -1.0 / 3.0, 1.0 / 3.0, 1.0];
    let mut poles = Vec::with_capacity(16);
    for (i, &x) in xs.iter().enumerate() {
        for (j, &y) in ys.iter().enumerate() {
            let interior = (i == 1 || i == 2) && (j == 1 || j == 2);
            let z = if interior { 1.0 + bump_z } else { 1.0 };
            poles.push(Pnt::new(x, y, z));
        }
    }
    Arc::new(Surface::Bezier(BezierSurface::new(&poles, 4).unwrap()))
}

#[test]
fn bezier_face_intersector_hits_and_transitions() {
    let surf = make_bezier_dome_surface(0.8);
    let face = make_rect_face(surf, 0.0, 1.0, 0.0, 1.0);

    let mut inter = CurvesFaceIntersector::with_options(&face, 1e-7, true, false).unwrap();
    assert!(!inter.bounding().is_void(), "polyhedron bounding box must be populated");

    // Vertical ray up through center (0, 0, -5) -> +Z: surface normal is +Z, so dot(dir, n) > 0 => Out.
    let ray_up = Lin::from_pnt_dir(Pnt::new(0.0, 0.0, -5.0), Dir::DZ);
    inter.perform(&ray_up, -100.0, 100.0).unwrap();
    assert!(inter.is_done());
    assert_eq!(inter.nb_pnt(), 1);
    let p = inter.pnt(1);
    assert!(p.x().abs() < 1e-8 && p.y().abs() < 1e-8);
    // For symmetric 4x4 Bezier at (0.5, 0.5): Bernstein weights at 0.5 are [1/8, 3/8, 3/8, 1/8],
    // interior sum = (6/8)*(6/8) = 9/16 = 0.5625 => z = 1.0 + 0.8 * 0.5625 = 1.45.
    assert!((p.z() - 1.45).abs() < 1e-8, "expected z=1.45, got {}", p.z());
    assert_eq!(inter.transition(1), TransitionOnCurve::Out);
    assert_eq!(inter.state(1), State::In);

    // Reversed face flips transition to In.
    let rev_face = face.oriented(Orientation::Reversed);
    let mut inter_rev = CurvesFaceIntersector::with_options(&rev_face, 1e-7, true, false).unwrap();
    inter_rev.perform(&ray_up, -100.0, 100.0).unwrap();
    assert_eq!(inter_rev.nb_pnt(), 1);
    assert_eq!(inter_rev.transition(1), TransitionOnCurve::In);

    // Ray missing the patch entirely.
    let ray_miss = Lin::from_pnt_dir(Pnt::new(5.0, 5.0, -5.0), Dir::DZ);
    inter.perform(&ray_miss, -100.0, 100.0).unwrap();
    assert_eq!(inter.nb_pnt(), 0);
}

#[test]
fn solid_classifier_with_bezier_dome_top() {
    // Build a closed solid: [-1,1] x [-1,1] x [-1,1] with a bumped Bezier top face (z up to 1.45)
    // and 5 planar faces (bottom + 4 sides), all oriented outward.
    let bb = Builder;
    let shell: Shell = bb.make_shell();

    // Top: Bezier dome (normal +Z => outward)
    let f_top = make_rect_face(make_bezier_dome_surface(0.8), 0.0, 1.0, 0.0, 1.0);
    bb.add(shell.as_shape(), f_top.as_shape()).unwrap();

    // Bottom: plane z = -1, normal -Z => outward
    let pln_bot: HSurface = Arc::new(Surface::Plane(Plane::new(
        Ax3::new(Pnt::new(0.0, 0.0, -1.0), Dir::new(0.0, 0.0, -1.0).unwrap(), Dir::DX).unwrap(),
    )));
    let f_bot = make_rect_face(pln_bot, -1.0, 1.0, -1.0, 1.0);
    bb.add(shell.as_shape(), f_bot.as_shape()).unwrap();

    // +X face: x = 1, normal +X
    let pln_px: HSurface = Arc::new(Surface::Plane(Plane::new(
        Ax3::new(Pnt::new(1.0, 0.0, 0.0), Dir::DX, Dir::DY).unwrap(),
    )));
    bb.add(shell.as_shape(), make_rect_face(pln_px, -1.0, 1.0, -1.0, 1.0).as_shape()).unwrap();

    // -X face: x = -1, normal -X
    let pln_mx: HSurface = Arc::new(Surface::Plane(Plane::new(
        Ax3::new(Pnt::new(-1.0, 0.0, 0.0), Dir::new(-1.0, 0.0, 0.0).unwrap(), Dir::DY).unwrap(),
    )));
    bb.add(shell.as_shape(), make_rect_face(pln_mx, -1.0, 1.0, -1.0, 1.0).as_shape()).unwrap();

    // +Y face: y = 1, normal +Y
    let pln_py: HSurface = Arc::new(Surface::Plane(Plane::new(
        Ax3::new(Pnt::new(0.0, 1.0, 0.0), Dir::DY, Dir::DZ).unwrap(),
    )));
    bb.add(shell.as_shape(), make_rect_face(pln_py, -1.0, 1.0, -1.0, 1.0).as_shape()).unwrap();

    // -Y face: y = -1, normal -Y
    let pln_my: HSurface = Arc::new(Surface::Plane(Plane::new(
        Ax3::new(Pnt::new(0.0, -1.0, 0.0), Dir::new(0.0, -1.0, 0.0).unwrap(), Dir::DZ).unwrap(),
    )));
    bb.add(shell.as_shape(), make_rect_face(pln_my, -1.0, 1.0, -1.0, 1.0).as_shape()).unwrap();

    let solid: Solid = bb.make_solid();
    bb.add(solid.as_shape(), shell.as_shape()).unwrap();

    let mut sc = SolidClassifier::new(solid.as_shape()).unwrap();
    // Deep inside
    sc.perform(&Pnt::new(0.0, 0.0, 0.0), 1e-7).unwrap();
    assert_eq!(sc.state(), State::In);
    // Inside the bumped dome region (above z=1.0, below z=1.45!)
    sc.perform(&Pnt::new(0.0, 0.0, 1.25), 1e-7).unwrap();
    assert_eq!(sc.state(), State::In);
    // On the curved Bezier dome apex
    sc.perform(&Pnt::new(0.0, 0.0, 1.45), 1e-7).unwrap();
    assert_eq!(sc.state(), State::On);
    // Just above the curved Bezier dome apex
    sc.perform(&Pnt::new(0.0, 0.0, 1.6), 1e-7).unwrap();
    assert_eq!(sc.state(), State::Out);
    // Far outside
    sc.perform(&Pnt::new(5.0, 0.0, 0.0), 1e-7).unwrap();
    assert_eq!(sc.state(), State::Out);
    // Infinite point must be Out
    sc.perform_infinite_point().unwrap();
    assert_eq!(sc.state(), State::Out);
}

#[test]
fn revolution_and_extrusion_surface_intersector() {
    // SurfaceOfRevolution: quarter-ellipse meridian revolved around Z.
    let meridian: HCurve = Arc::new(Curve::Bezier(
        BezierCurve::new(vec![
            Pnt::new(2.0, 0.0, 0.0),
            Pnt::new(2.0, 0.0, 1.0),
            Pnt::new(1.0, 0.0, 2.0),
        ])
        .unwrap(),
    ));
    let rev_surf: HSurface = Arc::new(Surface::Revolution(
        SurfaceOfRevolution::new(meridian, &Ax1::new(Pnt::new(0.0, 0.0, 0.0), Dir::DZ)),
    ));
    let rev_face = make_rect_face(rev_surf, 0.0, std::f64::consts::PI, 0.0, 1.0);
    let mut inter = CurvesFaceIntersector::with_options(&rev_face, 1e-7, true, false).unwrap();
    // Ray along +Y at z = 0.5 should hit the revolved surface once at y > 0.
    let ray = Lin::from_pnt_dir(Pnt::new(0.0, 0.0, 0.5), Dir::DY);
    inter.perform(&ray, 0.0, 10.0).unwrap();
    assert_eq!(inter.nb_pnt(), 1);
    let hit = inter.pnt(1);
    assert!(hit.y() > 1.5 && hit.y() < 2.1 && (hit.z() - 0.5).abs() < 1e-7);

    // SurfaceOfLinearExtrusion: parabolic Bezier in XY extruded along +Z.
    let profile: HCurve = Arc::new(Curve::Bezier(
        BezierCurve::new(vec![
            Pnt::new(-1.0, 0.0, 0.0),
            Pnt::new(0.0, 1.0, 0.0),
            Pnt::new(1.0, 0.0, 0.0),
        ])
        .unwrap(),
    ));
    let ext_surf: HSurface = Arc::new(Surface::LinearExtrusion(SurfaceOfLinearExtrusion::new(profile, Dir::DZ)));
    let ext_face = make_rect_face(ext_surf, 0.0, 1.0, 0.0, 3.0);
    let mut inter_ext = CurvesFaceIntersector::with_options(&ext_face, 1e-7, true, false).unwrap();
    let ray_y = Lin::from_pnt_dir(Pnt::new(0.0, -2.0, 1.5), Dir::DY);
    inter_ext.perform(&ray_y, 0.0, 10.0).unwrap();
    assert_eq!(inter_ext.nb_pnt(), 1);
    let h = inter_ext.pnt(1);
    // At u = 0.5, quadratic Bezier (-1,0),(0,1),(1,0) evaluates to (0, 0.5).
    assert!(h.x().abs() < 1e-8 && (h.y() - 0.5).abs() < 1e-8 && (h.z() - 1.5).abs() < 1e-8);
}

#[test]
fn fclass2d_thin_curved_sliver_refinement() {
    // Thin curved annulus arc: R_outer = 1.0, R_inner = 0.9999 (thickness = 1e-4), angle [0, pi].
    // Initial coarse discretization has sag >> 1e-4, triggering the adaptive deflection refinement path.
    let bb = Builder;
    let tol = 1e-7;
    let id = Location::default();
    let pln: HSurface = Arc::new(Surface::Plane(Plane::new(Ax3::default())));

    let r_out = 1.0;
    let r_in = 0.9999;
    let p_a = Pnt2d::new(r_out, 0.0);
    let p_b = Pnt2d::new(-r_out, 0.0);
    let p_c = Pnt2d::new(-r_in, 0.0);
    let p_d = Pnt2d::new(r_in, 0.0);

    let va = bb.make_vertex(&Pnt::new(p_a.x(), p_a.y(), 0.0), tol);
    let vb = bb.make_vertex(&Pnt::new(p_b.x(), p_b.y(), 0.0), tol);
    let vc = bb.make_vertex(&Pnt::new(p_c.x(), p_c.y(), 0.0), tol);
    let vd = bb.make_vertex(&Pnt::new(p_d.x(), p_d.y(), 0.0), tol);

    let make_arc_edge = |r: f64, v1: &Vertex, v2: &Vertex, rev: bool| -> Edge {
        let c3: HCurve = Arc::new(Curve::Circle(
            occt_geom::Circle::new(occt_gp::Ax2::default(), r).unwrap(),
        ));
        let e = bb.make_edge(Some(c3), tol);
        let c2: HCurve2d = Arc::new(Curve2d::Circle(
            Circle2d::new(&Ax2d::default(), r, true).unwrap(),
        ));
        bb.update_edge_pcurve(&e, Some(c2), Some(&pln), &id, tol).unwrap();
        bb.range(&e, 0.0, std::f64::consts::PI, false).unwrap();
        if !rev {
            bb.add(e.as_shape(), v1.oriented(Orientation::Forward).as_shape()).unwrap();
            bb.add(e.as_shape(), v2.oriented(Orientation::Reversed).as_shape()).unwrap();
            e
        } else {
            bb.add(e.as_shape(), v2.oriented(Orientation::Forward).as_shape()).unwrap();
            bb.add(e.as_shape(), v1.oriented(Orientation::Reversed).as_shape()).unwrap();
            e.oriented(Orientation::Reversed)
        }
    };

    let make_seg_edge = |pa: Pnt2d, pb: Pnt2d, v1: &Vertex, v2: &Vertex| -> Edge {
        let d = Vec3::new(pb.x() - pa.x(), pb.y() - pa.y(), 0.0);
        let len = d.magnitude();
        let c3: HCurve = Arc::new(Curve::Line(Line::new(Ax1::new(
            Pnt::new(pa.x(), pa.y(), 0.0),
            Dir::new(d.x() / len, d.y() / len, 0.0).unwrap(),
        ))));
        let e = bb.make_edge(Some(c3), tol);
        let c2: HCurve2d = Arc::new(Curve2d::Line(Line2d::new(Ax2d::new(
            pa,
            Dir2d::new(d.x() / len, d.y() / len).unwrap(),
        ))));
        bb.update_edge_pcurve(&e, Some(c2), Some(&pln), &id, tol).unwrap();
        bb.range(&e, 0.0, len, false).unwrap();
        bb.add(e.as_shape(), v1.oriented(Orientation::Forward).as_shape()).unwrap();
        bb.add(e.as_shape(), v2.oriented(Orientation::Reversed).as_shape()).unwrap();
        e
    };

    let e1 = make_arc_edge(r_out, &va, &vb, false);
    let e2 = make_seg_edge(p_b, p_c, &vb, &vc);
    let e3 = make_arc_edge(r_in, &vc, &vd, true);
    let e4 = make_seg_edge(p_d, p_a, &vd, &va);

    let wire: Wire = bb.make_wire();
    bb.add(wire.as_shape(), e1.as_shape()).unwrap();
    bb.add(wire.as_shape(), e2.as_shape()).unwrap();
    bb.add(wire.as_shape(), e3.as_shape()).unwrap();
    bb.add(wire.as_shape(), e4.as_shape()).unwrap();

    let face: Face = bb.make_face(Some(pln), tol);
    bb.add(face.as_shape(), wire.as_shape()).unwrap();

    let cls = FClass2d::new(&face, 1e-7).unwrap();
    // In the middle of the sliver. At the top of the arcs OCCT says Out: its polygon is too coarse there (DEPARTURES.md).
    for a in [0.123f64, 0.3, 0.7, std::f64::consts::FRAC_PI_2] {
        assert_eq!(cls.perform(&Pnt2d::new(0.99995 * a.cos(), 0.99995 * a.sin()), false).unwrap(), State::In);
    }
    // Just outside inner radius
    assert_eq!(cls.perform(&Pnt2d::new(0.0, 0.9995), false).unwrap(), State::Out);
    // Just outside outer radius
    assert_eq!(cls.perform(&Pnt2d::new(0.0, 1.0005), false).unwrap(), State::Out);
}

#[test]
fn bspline_surface_multi_hit_and_grazing() {
    // Wavy cubic BSpline surface z = sin(pi * u) * cos(pi * v) over [0, 2] x [0, 1] -> horizontal ray hits twice!
    use occt_geom::BSplineSurface;
    let nu = 7usize;
    let nv = 5usize;
    let mut poles = Vec::with_capacity(nu * nv);
    for i in 0..nu {
        let x = 2.0 * (i as f64) / ((nu - 1) as f64);
        for j in 0..nv {
            let y = (j as f64) / ((nv - 1) as f64);
            let z = (std::f64::consts::PI * x).sin();
            poles.push(Pnt::new(x, y, z));
        }
    }
    let u_knots = vec![0.0, 0.5, 1.0, 1.5, 2.0];
    let u_mults = vec![4, 1, 1, 1, 4];
    let v_knots = vec![0.0, 0.5, 1.0];
    let v_mults = vec![4, 1, 4];
    let bsp = BSplineSurface::new(&poles, nv, &u_knots, &v_knots, &u_mults, &v_mults, 3, 3, false, false).unwrap();
    let surf: HSurface = Arc::new(Surface::BSpline(bsp));
    let face = make_rect_face(surf, 0.0, 2.0, 0.0, 1.0);

    let mut inter = CurvesFaceIntersector::with_options(&face, 1e-7, true, false).unwrap();
    // Horizontal ray along +X at y=0.5, z=0.3 should intersect the positive half-wave twice!
    let ray = Lin::from_pnt_dir(Pnt::new(-1.0, 0.5, 0.3), Dir::DX);
    inter.perform(&ray, 0.0, 10.0).unwrap();
    assert!(inter.is_done());
    assert_eq!(inter.nb_pnt(), 2, "expected 2 intersections across wavy BSpline hump");
    assert!(inter.w_parameter(1) < inter.w_parameter(2));
    // Opposite transitions entering and leaving the hump
    assert_ne!(inter.transition(1), inter.transition(2));
}

/// A wall 100 mm long at y = 1.7 with a bump of 0.6 between x = 61.4 and 63.8: `y` over `x` is one cubic with many spans.
/// Its poles lie at the averages of three knots each, so `x` is the parameter.
struct Wall {
    knots: Vec<f64>,
    x: Vec<f64>,
    y: Vec<f64>,
}

impl Wall {
    fn new(spans: usize) -> Wall {
        let knots: Vec<f64> = (0..=spans).map(|i| 100.0 * i as f64 / spans as f64).collect();
        let flat = |i: usize| knots[i.saturating_sub(3).min(spans)];
        let x: Vec<f64> = (0..spans + 3).map(|i| (flat(i + 1) + flat(i + 2) + flat(i + 3)) / 3.0).collect();
        let y = x.iter().map(|x| if (61.4..63.8).contains(x) { 2.3 } else { 1.7 }).collect();
        Wall { knots, x, y }
    }

    /// Its `y` at `x`, by de Boor's algorithm.
    fn at(&self, x: f64) -> f64 {
        let spans = self.knots.len() - 1;
        let flat = |i: usize| self.knots[i.saturating_sub(3).min(spans)];
        let k = ((x / 100.0 * spans as f64) as usize).min(spans - 1) + 3;
        let mut d: Vec<f64> = (0..4).map(|j| self.y[k - 3 + j]).collect();
        for r in 1..=3 {
            for j in (r..=3).rev() {
                let (a, b) = (flat(k - 3 + j), flat(k + 1 + j - r));
                let t = (x - a) / (b - a);
                d[j] = (1.0 - t) * d[j - 1] + t * d[j];
            }
        }
        d[3]
    }

    /// The wall from z = 0 to 2.
    fn face(&self) -> Face {
        let poles: Vec<Pnt> = self.x.iter().zip(&self.y).flat_map(|(x, y)| [0.0, 2.0].map(|z| Pnt::new(*x, *y, z))).collect();
        let last = self.knots.len() - 1;
        let mults: Vec<i32> = (0..=last).map(|i| if i == 0 || i == last { 4 } else { 1 }).collect();
        let s = BSplineSurface::new(&poles, 2, &self.knots, &[0.0, 2.0], &mults, &[2, 2], 3, 1, false, false).unwrap();
        make_rect_face(Arc::new(Surface::BSpline(s)), 0.0, 100.0, 0.0, 2.0)
    }
}

/// A line that runs along a long wall goes in and out of each bump. (OCCT looks at 40 x 40 points of the whole face and
/// loses one that is narrower, #53.)
#[test]
fn a_line_along_a_long_wall_meets_every_bump() {
    for spans in [1, 25, 100, 200, 400] {
        let wall = Wall::new(spans);
        let mut inter = CurvesFaceIntersector::with_options(&wall.face(), 1e-7, true, false).unwrap();
        let mut met = 0;
        for y in [1.71, 1.75, 1.8, 1.9, 2.0, 2.1, 2.25] {
            for lean in [-0.002, 0.0, 0.003] {
                let line = Lin::from_pnt_dir(Pnt::new(-10.0, y, 0.7), Dir::new(1.0, lean, 0.004).unwrap());
                let height = |x: f64| y + lean * (x + 10.0) - wall.at(x);
                // Where the line changes sides, in steps of 0.01 mm.
                let mut right = Vec::new();
                for k in 0..10_000 {
                    let (mut a, mut b) = (0.01 * k as f64, 0.01 * (k + 1) as f64);
                    if (height(a) > 0.0) != (height(b) > 0.0) {
                        for _ in 0..50 {
                            let m = 0.5 * (a + b);
                            *(if (height(m) > 0.0) == (height(a) > 0.0) { &mut a } else { &mut b }) = m;
                        }
                        right.push(a);
                    }
                }
                inter.perform(&line, 0.0, 200.0).unwrap();
                assert!(inter.is_done());
                let found: Vec<f64> = (1..=inter.nb_pnt()).map(|i| inter.pnt(i).x()).collect();
                assert_eq!(found.len(), right.len(), "{spans} spans, y = {y}, {lean}: {found:?}, really {right:?}");
                assert!(found.iter().zip(&right).all(|(a, b)| (a - b).abs() < 1e-8), "{found:?}, really {right:?}");
                met += right.len();
            }
        }
        assert!(spans < 100 || met > 20, "{spans} spans: {met}");
        // One that lies in the wall says so.
        inter.perform(&Lin::from_pnt_dir(Pnt::new(-10.0, 1.7, 0.7), Dir::DX), 0.0, 200.0).unwrap();
        assert!(inter.touched().is_some() && !inter.is_done());
    }
}
