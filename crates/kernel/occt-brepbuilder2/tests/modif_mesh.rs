// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! BRepBuilderAPI_Copy, BRepBuilderAPI_Transform, BRepTools_GTrsfModification and BRepBuilderAPI_NurbsConvert on shapes
//! that carry a mesh, against goldens/mesh_copy.json and mesh_nurbs.json (oracle/mesh_copy.cpp).

use occt_brepbuilder2::modifier::gtrsf::GTrsfModification;
use occt_brepbuilder2::modifier::nurbs_convert::NurbsConvert;
use occt_brepbuilder2::modifier::{Copy, Modifier, Transform};
use occt_brepbuilder2::Result;
use occt_gp::{Ax1, Ax2, Dir, GTrsf, Pnt, Trsf};
use occt_topo::Shape;

fn hash(t: &str) -> String {
    let h = t.bytes().fold(0xcbf29ce484222325u64, |h, b| (h ^ b as u64).wrapping_mul(0x100000001b3));
    format!("{h:016x}")
}

fn operation(s: &Shape, name: &str, a: &[f64]) -> Result<Shape> {
    let p = |i: usize| Pnt::new(a[i], a[i + 1], a[i + 2]);
    let d = |i: usize| Dir::new(a[i], a[i + 1], a[i + 2]).unwrap();
    let mut t = Trsf::default();
    match name {
        "copy" => return Ok(Copy::with_mesh(s, a[0] != 0.0, a[1] != 0.0)?.shape()?.clone()),
        "nurbs" => return Ok(NurbsConvert::new(s)?.shape().clone()),
        "general" => {
            let mut g = GTrsf::new();
            for (i, &x) in a.iter().enumerate() {
                g.set_value(i as i32 / 4 + 1, i as i32 % 4 + 1, x)?;
            }
            let mut m = Modifier::new(s);
            m.perform(&GTrsfModification::new(&g))?;
            return Ok(m.modified_shape(s)?.clone());
        }
        "rotate" => t.set_rotation(&Ax1::new(p(1), d(4)), a[7]),
        "scale" => t.set_scale(&p(1), a[4])?,
        "mirror" => t.set_mirror_ax2(&Ax2::from_pnt_dir(p(1), d(4))),
        _ => panic!("{name}"),
    }
    Ok(Transform::with_mesh(s, &t, true, a[0] != 0.0)?.shape()?.clone())
}

fn compare(name: &str) {
    let mut bad = Vec::new();
    let mut n = 0;
    for c in occt_testkit::golden(name) {
        for op in c["ops"].as_array().unwrap() {
            let s = occt_topo::brep_tools::read(c["brep"].as_str().unwrap()).unwrap().shape;
            let a: Vec<f64> = op["a"].as_array().unwrap().iter().map(|x| x.as_f64().unwrap()).collect();
            let name = op["o"].as_str().unwrap();
            let ours = operation(&s, name, &a).map(|s| hash(&occt_topo::brep_tools::write_with(&s, true, true)));
            n += 1;
            if ours.as_ref().ok().map(|h| h.as_str()) != op["h"].as_str() {
                bad.push(format!("{} {name} {a:?}: {:?}", c["name"], ours.err()));
            }
        }
    }
    assert!(bad.is_empty(), "{} of {n} differ:\n{}", bad.len(), bad.join("\n"));
}

#[test]
fn meshes_go_with_their_shapes() {
    compare("mesh_copy");
}

#[test]
fn meshes_get_the_parameters_of_the_splines() {
    compare("mesh_nurbs");
}
