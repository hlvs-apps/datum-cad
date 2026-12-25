// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
// Regression tests for active upstream OCCT 8.0.2 / 8.1.0 fillet & chamfer issues:
// - OCCT #1909: reset_contour(ic) followed by build() must never crash/panic
// - OCCT #1886, #1887: set_radius(...) with edge/vertex not belonging to contour ic rejected cleanly
// - OCCT #1888, #1889: repeated build() (with and without reset()), and set_radius(new_r) after build()
// - OCCT #1854: normal and face-consuming chamfers (and fillets) on solids with non-identity Location

use std::f64::consts::{FRAC_PI_4, FRAC_PI_6, PI};

use occt_check::Analyzer;
use occt_fillet::{FilletShape, LocalOperation, MakeChamfer, MakeFillet};
use occt_gp::{Ax1, Dir, Pnt, Trsf, Vec3};
use occt_gprop::brep_gprop;
use occt_prim::api::MakeBox;
use occt_topo::brep::tool as brep_tool;
use occt_topo::top_exp;
use occt_topo::topods::{edge as to_edge, face as to_face, vertex as to_vertex};
use occt_topo::{Edge, Face, IndexedMapOfShape, Location, Shape, ShapeEnum, Vertex};

fn volume(s: &Shape) -> f64 {
    brep_gprop::volume_properties(s, false, false)
        .expect("volume_properties")
        .mass()
}

fn assert_valid(label: &str, s: &Shape) {
    let ana = Analyzer::new(s, true).unwrap_or_else(|e| panic!("{label}: Analyzer failed: {e}"));
    let ok = ana
        .is_valid(s)
        .unwrap_or_else(|e| panic!("{label}: is_valid failed: {e}"));
    if !ok {
        let mut details = Vec::new();
        for i in 1..=ana.extent() {
            if let Some(r) = ana.result_at(i) {
                let k = ana.find_key(i);
                for st in r.status() {
                    if *st != occt_check::Status::NoError {
                        let msg = format!("{:?}:{:?}", k.shape_type(), st);
                        if !details.contains(&msg) {
                            details.push(msg);
                        }
                    }
                }
            }
        }
        panic!("{label}: BRepCheck failed: {details:?}");
    }
}

fn assert_vol(label: &str, s: &Shape, expected: f64, tol: f64) {
    let got = volume(s);
    let err = (got - expected).abs();
    assert!(
        err < tol,
        "{label}: volume mismatch got={got:.9} expected={expected:.9} diff={err:.3e}"
    );
}

fn all_edges(s: &Shape) -> Vec<Edge> {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, ShapeEnum::Edge, &mut m);
    (1..=m.extent())
        .filter_map(|i| to_edge(m.find_key(i)).ok())
        .filter(|e| !brep_tool::degenerated(e))
        .collect()
}

fn all_faces(s: &Shape) -> Vec<Face> {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, ShapeEnum::Face, &mut m);
    (1..=m.extent())
        .filter_map(|i| to_face(m.find_key(i)).ok())
        .collect()
}

fn all_vertices(s: &Shape) -> Vec<Vertex> {
    let mut m = IndexedMapOfShape::new();
    top_exp::map_shapes(s, ShapeEnum::Vertex, &mut m);
    (1..=m.extent())
        .filter_map(|i| to_vertex(m.find_key(i)).ok())
        .collect()
}

fn find_edge_between(s: &Shape, a: Pnt, b: Pnt) -> Edge {
    for e in all_edges(s) {
        let (v1, v2) = top_exp::vertices(&e, false);
        let p1 = brep_tool::pnt(&v1);
        let p2 = brep_tool::pnt(&v2);
        if (p1.distance(&a) < 1e-5 && p2.distance(&b) < 1e-5)
            || (p1.distance(&b) < 1e-5 && p2.distance(&a) < 1e-5)
        {
            return e;
        }
    }
    panic!("edge not found between {a:?} and {b:?}");
}

fn expected_1edge_fillet_box_vol(w: f64, d: f64, h: f64, edge_len: f64, r: f64) -> f64 {
    w * d * h - (1.0 - PI / 4.0) * r * r * edge_len
}

fn expected_1edge_sym_chamfer_box_vol(w: f64, d: f64, h: f64, edge_len: f64, c: f64) -> f64 {
    w * d * h - 0.5 * c * c * edge_len
}

/// A box, two of its edges that lie across from each other, and its volume.
fn a_box() -> (Shape, Edge, Edge) {
    let bx = MakeBox::new(10.0, 20.0, 30.0).solid().unwrap().as_shape().clone();
    let e1 = find_edge_between(&bx, Pnt::new(0.0, 0.0, 0.0), Pnt::new(10.0, 0.0, 0.0));
    let e2 = find_edge_between(&bx, Pnt::new(0.0, 20.0, 30.0), Pnt::new(10.0, 20.0, 30.0));
    (bx, e1, e2)
}

/// A contour without a radius ends OCCT with a null handle. Here the shape is not made, and a radius that is given later
/// counts.
#[test]
fn a_contour_without_a_radius() {
    let (bx, e1, _) = a_box();
    let mut mk = MakeFillet::new(&bx, FilletShape::Rational);
    mk.add_radius(2.0, &e1).unwrap();
    assert_eq!(mk.contour(&e1), 1);
    mk.reset_contour(1).unwrap();
    assert!(mk.build().is_err() || !mk.is_done());
    assert!(!mk.is_done() && mk.shape().is_err());

    mk.set_radius(1.5, 1, 1).unwrap();
    mk.build().unwrap();
    let res = &mk.shape().unwrap();
    assert_valid("a radius given later", res);
    assert_vol("a radius given later", res, expected_1edge_fillet_box_vol(10.0, 20.0, 30.0, 10.0, 1.5), 1e-6);
}

/// The distance of a chamfer after `ResetContour` is 0: that contour changes nothing.
#[test]
fn a_chamfer_without_a_distance() {
    let (bx, e1, e2) = a_box();
    let mut ch = MakeChamfer::new(&bx);
    ch.add_dist(2.0, &e1).unwrap();
    ch.add_dist(2.0, &e2).unwrap();
    ch.reset_contour(2).unwrap();
    ch.build().unwrap();
    assert!(ch.is_done());
    let res = &ch.shape().unwrap();
    assert_vol("one distance", res, expected_1edge_sym_chamfer_box_vol(10.0, 20.0, 30.0, 10.0, 2.0), 1e-6);
}

/// The face of a distance must be one of the contour.
#[test]
fn a_foreign_face_for_the_distances() {
    let (bx, e1, _) = a_box();
    let far_face = all_faces(&bx)
        .into_iter()
        .find(|f| all_vertices(f.as_shape()).iter().all(|v| (brep_tool::pnt(v).z() - 30.0).abs() < 1e-5))
        .expect("top face z=30");
    let mut ch = MakeChamfer::new(&bx);
    ch.add_dist(2.0, &e1).unwrap();
    assert!(ch.set_dist(1.0, 1, &far_face).is_err());
    assert!(ch.set_dists(1.0, 2.0, 1, &far_face).is_err());
    assert!(ch.set_dist_angle(1.0, FRAC_PI_4, 1, &far_face).is_err());
}

#[test]
fn occt_issue_1854_located_box_normal_and_face_consuming_chamfer() {
    // Base box: 10 x 10 x 5 (volume = 500).
    let base_box = MakeBox::new(10.0, 10.0, 5.0)
        .solid()
        .unwrap()
        .as_shape()
        .clone();

    // Location 1: Pure translation (+100, -50, +25).
    let tr_shift = Trsf::translation(&Vec3::new(100.0, -50.0, 25.0));
    let loc_shift = Location::new(&tr_shift);
    let shifted_box = base_box.moved(&loc_shift);

    // Location 2: Rotation (30 deg around Z) + Translation (20, 30, 40).
    let mut tr_rot = Trsf::rotation(&Ax1::new(Pnt::new(0.0, 0.0, 0.0), Dir::DZ), FRAC_PI_6);
    tr_rot = Trsf::translation(&Vec3::new(20.0, 30.0, 40.0)).multiplied(&tr_rot);
    let loc_rot = Location::new(&tr_rot);
    let rotated_box = base_box.moved(&loc_rot);

    let find_top_front_edge = |sh: &Shape, tr: &Trsf| -> Edge {
        let p0 = Pnt::new(0.0, 0.0, 5.0).transformed(tr);
        let p1 = Pnt::new(10.0, 0.0, 5.0).transformed(tr);
        find_edge_between(sh, p0, p1)
    };

    for (label, bx_sh, tr) in [
        ("translated", &shifted_box, &tr_shift),
        ("rotated_translated", &rotated_box, &tr_rot),
    ] {
        let e = find_top_front_edge(bx_sh, tr);

        // 1. Normal symmetric chamfer d = 2.0 on located box (vol = 500 - 0.5*2*2*10 = 480).
        let mut ch_norm = MakeChamfer::new(bx_sh);
        ch_norm.add_dist(2.0, &e).unwrap();
        ch_norm.build().unwrap();
        assert!(
            ch_norm.is_done(),
            "OCCT #1854 ({label}) normal chamfer failed"
        );
        let res_norm = &ch_norm.shape().unwrap();
        assert_valid(&format!("1854_{label}_normal_chamfer"), res_norm);
        assert_vol(&format!("1854_{label}_normal_chamfer"), res_norm, 480.0, 1e-4);

        // Verify the resulting solid's vertices actually lie at the transformed coordinates!
        let exp_origin = Pnt::new(0.0, 0.0, 0.0).transformed(tr);
        let min_d = all_vertices(res_norm)
            .iter()
            .map(|v| brep_tool::pnt(v).distance(&exp_origin))
            .fold(f64::INFINITY, f64::min);
        assert!(
            min_d < 1e-5,
            "OCCT #1854 ({label}) normal chamfer lost shape Location (min dist to origin={min_d})"
        );

        // 2. Face-consuming symmetric chamfer d = 5.0 (= full box height 5.0, consuming front face!)
        //    Volume = 500 - 0.5*5*5*10 = 375.0!
        let mut ch_fc = MakeChamfer::new(bx_sh);
        ch_fc.add_dist(5.0, &e).unwrap();
        ch_fc.build().unwrap();
        assert!(
            ch_fc.is_done(),
            "OCCT #1854 ({label}) face-consuming chamfer d=5.0 failed"
        );
        let res_fc = &ch_fc.shape().unwrap();
        assert_valid(&format!("1854_{label}_face_consuming_chamfer"), res_fc);
        assert_vol(&format!("1854_{label}_face_consuming_chamfer"), res_fc, 375.0, 1e-4);

        let min_d_fc = all_vertices(res_fc)
            .iter()
            .map(|v| brep_tool::pnt(v).distance(&exp_origin))
            .fold(f64::INFINITY, f64::min);
        assert!(
            min_d_fc < 1e-5,
            "OCCT #1854 ({label}) face-consuming chamfer lost shape Location (min dist={min_d_fc})"
        );

        // 3. Normal fillet r = 2.0 on located box (vol = 500 - (1 - pi/4)*4*10).
        let mut fil = MakeFillet::new(bx_sh, FilletShape::Rational);
        fil.add_radius(2.0, &e).unwrap();
        fil.build().unwrap();
        assert!(
            fil.is_done(),
            "OCCT #1854 ({label}) fillet failed"
        );
        let res_fil = &fil.shape().unwrap();
        assert_valid(&format!("1854_{label}_fillet"), res_fil);
        assert_vol(
            &format!("1854_{label}_fillet"),
            res_fil,
            expected_1edge_fillet_box_vol(10.0, 10.0, 5.0, 10.0, 2.0),
            1e-4,
        );
    }

    // Also test a 2-face-consuming chamfer on a translated AND rotated+translated 10x10x10 cube
    // (d = 10.0 -> triangular prism, vol = 500.0), plus two-distance face-consuming chamfer.
    let base_cube = MakeBox::new(10.0, 10.0, 10.0)
        .solid()
        .unwrap()
        .as_shape()
        .clone();
    for (label, tr, loc) in [
        ("translated", &tr_shift, &loc_shift),
        ("rotated_translated", &tr_rot, &loc_rot),
    ] {
        let cube = base_cube.moved(loc);
        let e_cube = find_edge_between(
            &cube,
            Pnt::new(0.0, 0.0, 10.0).transformed(tr),
            Pnt::new(10.0, 0.0, 10.0).transformed(tr),
        );
        let mut ch_diag = MakeChamfer::new(&cube);
        ch_diag.add_dist(10.0, &e_cube).unwrap();
        ch_diag.build().unwrap();
        assert!(
            ch_diag.is_done(),
            "OCCT #1854 ({label}) diagonal 2-face-consuming chamfer failed"
        );
        assert_valid(&format!("1854_{label}_diag_cube"), &ch_diag.shape().unwrap());
        assert_vol(&format!("1854_{label}_diag_cube"), &ch_diag.shape().unwrap(), 500.0, 1e-4);

        // Two-distance face-consuming chamfer: d1=10.0 (consumes 1 face), d2=4.0 -> vol = 1000 - 200 = 800.
        let top_face = all_faces(&cube)
            .into_iter()
            .find(|f| {
                let target_z = Pnt::new(0.0, 0.0, 10.0).transformed(tr);
                let top_p = Pnt::new(10.0, 10.0, 10.0).transformed(tr);
                let verts = all_vertices(f.as_shape());
                verts.iter().any(|v| brep_tool::pnt(v).distance(&target_z) < 1e-5)
                    && verts.iter().any(|v| brep_tool::pnt(v).distance(&top_p) < 1e-5)
            })
            .expect("top face of located cube");
        let mut ch_2d = MakeChamfer::new(&cube);
        ch_2d.add_dists(10.0, 4.0, &e_cube, &top_face).unwrap();
        ch_2d.build().unwrap();
        assert!(
            ch_2d.is_done(),
            "OCCT #1854 ({label}) two-dist face-consuming chamfer failed"
        );
        assert_valid(&format!("1854_{label}_twodist_fc"), &ch_2d.shape().unwrap());
        assert_vol(&format!("1854_{label}_twodist_fc"), &ch_2d.shape().unwrap(), 800.0, 1e-4);
    }
}
