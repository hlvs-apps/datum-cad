// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Meshing with any parameters, as oracle/meshcheck.cpp does it, and what a mesh measures.
#![allow(dead_code)]

use occt_brepbuilder2::modifier::nurbs_convert::{self, NurbsConvert};
use occt_brepbuilder2::modifier::{Copy, Transform};
use occt_gp::{Ax1, Ax2, Dir, GTrsf, Pnt, Trsf};
use occt_mesh::{IncrementalMesh, MeshAlgoType, Parameters};
use occt_topo::brep::tool as bt;
use occt_topo::{brep_tools, Builder, Location, Orientation, Shape};
use std::collections::HashMap;

/// The parameters by the letters of oracle/meshcheck.cpp.
pub fn parameters(s: &str) -> Parameters {
    let mut p = Parameters { in_parallel: false, ..Parameters::default() };
    let b = s.as_bytes();
    let mut i = 0;
    while i < b.len() {
        let k = b[i] as char;
        i += 1;
        let from = i;
        while i < b.len() && b"0123456789.-".contains(&b[i]) {
            i += 1;
        }
        let v = s[from..i].parse().unwrap_or(0.0);
        match k {
            'D' => p.deflection = v,
            'A' => p.angle = v,
            'd' => p.deflection_interior = v,
            'a' => p.angle_interior = v,
            'm' => p.min_size = v,
            'R' => p.relative = true,
            'v' => p.internal_vertices_mode = false,
            's' => p.control_surface_deflection = false,
            'S' => p.enable_control_surface_deflection_all_surfaces = true,
            'j' => p.adjust_min_size = true,
            'F' => p.force_face_deflection = true,
            'q' => p.allow_quality_decrease = true,
            'b' => p.mesh_algo = MeshAlgoType::Delabella,
            _ => panic!("no such letter: {k}"),
        }
    }
    p
}

/// The step that makes another shape of `s`, None where the step is none of these.
fn changed(s: &Shape, k: &str) -> Option<Result<Shape, String>> {
    let at = |x, y, z| Pnt::new(x, y, z);
    let dir = |x, y, z| Dir::new(x, y, z).unwrap();
    let (mut turn, mut grow, mut mirror) = (Trsf::default(), Trsf::default(), Trsf::default());
    turn.set_rotation(&Ax1::new(at(1.0, -2.0, 0.5), dir(1.0, 2.0, -3.0)), 0.7);
    grow.set_scale(&at(3.0, 1.0, -4.0), 2.5).unwrap();
    mirror.set_mirror_ax2(&Ax2::from_pnt_dir(at(0.5, 0.0, 2.0), dir(1.0, 1.0, 0.2)));
    let place = Location::new(&turn);
    let copy = |geom, mesh| {
        let c = Copy::with_mesh(s, geom, mesh).map_err(|e| e.to_string())?;
        c.shape().cloned().map_err(|e| e.to_string())
    };
    let transform = |t: &Trsf, mesh| {
        let c = Transform::with_mesh(s, t, true, mesh).map_err(|e| e.to_string())?;
        c.shape().cloned().map_err(|e| e.to_string())
    };
    Some(match k {
        "copy" => copy(true, false),
        "copymesh" => copy(true, true),
        "sharemesh" => copy(false, true),
        "turn" => transform(&turn, false),
        "turnmesh" => transform(&turn, true),
        "grow" => transform(&grow, false),
        "growmesh" => transform(&grow, true),
        "mirror" => transform(&mirror, false),
        "mirrormesh" => transform(&mirror, true),
        "move" => Ok(s.moved(&place)),
        "back" => Ok(s.moved(&place.inverted())),
        "reverse" => Ok(s.reversed()),
        "last" => Ok(super::common::faces(s).last().map_or(s.clone(), |f| f.as_shape().clone())),
        "beside" => {
            let c = Builder.make_compound();
            Builder.add(&c, s).unwrap();
            Builder.add(&c, &s.moved(&place)).unwrap();
            Ok(c.as_shape().clone())
        }
        "text" => brep_tools::read(&brep_tools::write_with(s, true, true)).map(|r| r.shape).map_err(|e| e.to_string()),
        "normals" => {
            for f in super::common::faces(s) {
                if let (Some(t), _) = bt::triangulation(&f) {
                    t.write().compute_normals().unwrap();
                }
            }
            Ok(s.clone())
        }
        "nurbs" => NurbsConvert::new(s).map(|c| c.shape().clone()).map_err(|e| e.to_string()),
        "stretch" => {
            let mut t = GTrsf::default();
            t.set_affinity_ax1(&Ax1::new(at(1.0, 2.0, 3.0), dir(1.0, 1.0, 0.5)), 1.7);
            nurbs_convert::gtransform(s, &t).map_err(|e| e.to_string())
        }
        _ => return None,
    })
}

/// Does the steps of a spec on the shape and gives the last status, -1 where the mesher raises.
pub fn run(s: &mut Shape, spec: &str) -> i32 {
    let mesh = |s: &Shape, p: &str| IncrementalMesh::perform(s, parameters(p)).map_or(-1, |m| m.status_flags());
    let mut status = 0;
    for k in spec.split('+') {
        if let Some(new) = changed(s, k) {
            match new {
                Ok(new) => *s = new,
                Err(e) => return { eprintln!("{k}: {e}"); -9 },
            }
        } else if k == "clean" || k == "clean!" {
            brep_tools::clean(&*s, k.ends_with('!')).unwrap();
        } else if let Some(p) = k.strip_prefix("face") {
            let first = super::common::faces(s).next();
            if let Some(f) = first {
                status = mesh(&f, p);
            }
        } else {
            status = mesh(s, k);
        }
    }
    status
}

/// What the triangles on the faces of a shape measure.
#[derive(Debug, Default)]
pub struct Measures {
    pub volume: f64,
    pub surface: f64,
    pub triangles: usize,
    /// Faces without triangles.
    pub bare: usize,
    /// Sides of triangles that no other triangle has the other way round.
    pub open_sides: usize,
}

pub fn measure(s: &Shape) -> Measures {
    let mut m = Measures::default();
    // Sides by the places of their ends, to a billionth of the largest coordinate.
    let mut points = Vec::new();
    let mut triangles = Vec::new();
    for f in super::common::faces(s) {
        let (Some(t), l) = bt::triangulation(&f) else {
            m.bare += 1;
            continue;
        };
        let t = t.read();
        let first = points.len();
        points.extend(t.nodes.iter().map(|p| p.transformed(l.transformation())));
        for &[a, b, c] in &t.triangles {
            let [a, b, c] = [a, b, c].map(|n| first + n - 1);
            triangles.push(if f.orientation() == Orientation::Reversed { [a, c, b] } else { [a, b, c] });
        }
    }
    m.triangles = triangles.len();
    let size = points.iter().flat_map(|p| [p.x().abs(), p.y().abs(), p.z().abs()]).fold(0.0, f64::max);
    let grid = size * 1e-9;
    // Places nearer than the grid get one number.
    let mut order: Vec<usize> = (0..points.len()).collect();
    order.sort_by(|&a, &b| points[a].x().total_cmp(&points[b].x()));
    let mut id = vec![usize::MAX; points.len()];
    for (k, &i) in order.iter().enumerate() {
        if id[i] != usize::MAX {
            continue;
        }
        id[i] = i;
        for &j in &order[k + 1..] {
            if points[j].x() - points[i].x() > grid {
                break;
            }
            if id[j] == usize::MAX && points[i].distance(&points[j]) <= grid {
                id[j] = i;
            }
        }
    }
    let Some(&o) = points.first() else { return m };
    let mut sides: HashMap<(usize, usize), i64> = HashMap::new();
    for t in &triangles {
        let [a, b, c] = t.map(|i| points[i].xyz().subtracted(o.xyz()));
        let n = b.subtracted(a).crossed(c.subtracted(a));
        m.volume += a.dot(b.crossed(c)) / 6.0;
        m.surface += n.modulus() / 2.0;
        for k in 0..3 {
            let (a, b) = (id[t[k]], id[t[(k + 1) % 3]]);
            if a != b {
                *sides.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
            }
        }
    }
    m.open_sides = sides.values().filter(|&&n| n != 0).count();
    m
}

/// The parts of a mesh as `meshcheck golden` writes them.
pub fn part_hashes(s: &Shape) -> String {
    super::common::parts(s).iter().map(|(h, n)| format!(" {n}:{h}")).collect()
}

/// The length and the hash of the text of a shape, with triangles and normals.
pub fn written(s: &Shape) -> String {
    let t = brep_tools::write_with(s, true, true);
    format!("{}:{}", t.len(), super::common::hash(&format!("{t}\n")))
}
