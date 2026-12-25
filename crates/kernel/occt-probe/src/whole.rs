// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! A body held against its own triangles: whether they close and do not cross, whether its box holds them and is close, and
//! whether points are inside for the kernel where they are among the triangles. Needs no formula.

use crate::measure::{crossings, meshed, surface};
use crate::shapes::each;
use crate::truth::{add, cross, dot, norm, scale, sub, V3};
use crate::{say, Outcome};
use occt_classify::brep_class3d::SolidClassifier;
use occt_gp::Pnt;
use occt_topo::{Face, Orientation, Shape, ShapeEnum, State};
use std::collections::BTreeMap;
use std::f64::consts::PI;

/// The solid angle under which `p` sees a triangle (van Oosterom and Strackee).
fn angle_of([a, b, c]: &[V3; 3], p: V3) -> f64 {
    let (a, b, c) = (sub(*a, p), sub(*b, p), sub(*c, p));
    let (la, lb, lc) = (norm(a), norm(b), norm(c));
    let below = la * lb * lc + dot(a, b) * lc + dot(b, c) * la + dot(c, a) * lb;
    2.0 * dot(a, cross(b, c)).atan2(below)
}

/// How far `p` is from a triangle, or a little less.
pub fn distance(t: &[V3; 3], p: V3) -> f64 {
    let normal = cross(sub(t[1], t[0]), sub(t[2], t[0]));
    let area = dot(normal, normal);
    let (mut inside, mut least) = (area > 0.0, f64::INFINITY);
    for k in 0..3 {
        let (a, side) = (t[k], sub(t[(k + 1) % 3], t[k]));
        let part = (dot(sub(p, a), side) / dot(side, side).max(1e-300)).clamp(0.0, 1.0);
        least = least.min(norm(sub(p, add(a, scale(side, part)))));
        inside &= dot(cross(side, sub(p, a)), normal) >= 0.0;
    }
    if inside { (dot(sub(p, t[0]), normal) / area.sqrt()).abs() } else { least }
}

/// `deflection`: of the triangles. `nb`: of the points.
pub fn check(s: &Shape, deflection: f64, nb: usize) -> Outcome<()> {
    let mesh = meshed(s, deflection);
    let mut triangles: Vec<[V3; 3]> = Vec::new();
    let mut off = 0.0f64;
    for f in each(s, ShapeEnum::Face) {
        let f = Face::try_from(f)?;
        let Some(t) = mesh.triangulation_for_face(&f) else {
            say!("bare_faces 1");
            continue;
        };
        let surface = surface(&f).filter(|_| t.has_uv_nodes());
        let turned = f.as_shape().orientation() == Orientation::Reversed;
        for corners in &t.triangles {
            let mut corners = corners.map(|i| i - 1);
            if turned {
                corners.swap(1, 2);
            }
            let places = corners.map(|i| [t.nodes[i].x(), t.nodes[i].y(), t.nodes[i].z()]);
            if let Some(surface) = &surface {
                // (Not in the middle alone: four triangles around the middle of a twisted face meet it there.)
                const AT: [[f64; 3]; 7] =
                    [[1., 1., 1.], [2., 1., 1.], [1., 2., 1.], [1., 1., 2.], [1., 1., 0.], [0., 1., 1.], [1., 0., 1.]];
                for parts in AT {
                    let all: f64 = parts.iter().sum();
                    let at = corners.iter().zip(parts);
                    let (u, v) = at.fold((0.0, 0.0), |s, (&i, k)| (s.0 + t.uv_nodes[i].x() * k / all, s.1 + t.uv_nodes[i].y() * k / all));
                    let p = surface.value(u, v)?;
                    off = off.max(distance(&places, [p.x(), p.y(), p.z()]));
                }
            }
            triangles.push(places);
        }
    }
    say!("triangles {}", triangles.len());
    say!("off_surface {off:.6}");
    // Every side of a triangle has another one that runs the other way.
    let mut sides: BTreeMap<([u64; 3], [u64; 3]), i32> = BTreeMap::new();
    let bits = |p: V3| p.map(|x| ((x + 0.0) / 1e-6).round() as i64 as u64);
    for t in &triangles {
        for k in 0..3 {
            let (a, b) = (bits(t[k]), bits(t[(k + 1) % 3]));
            if a != b {
                *sides.entry((a.min(b), a.max(b))).or_default() += if a < b { 1 } else { -1 };
            }
        }
    }
    say!("mesh_open {}", sides.values().filter(|n| **n != 0).count());
    let as_xyz = triangles.iter().map(|t| t.map(|p| occt_gp::XYZ::new(p[0], p[1], p[2]))).collect();
    say!("mesh_crossings {}", crossings(as_xyz));

    let corners = || triangles.iter().flatten();
    let least = [0, 1, 2].map(|k: usize| corners().map(|p| p[k]).fold(f64::INFINITY, f64::min));
    let most = [0, 1, 2].map(|k: usize| corners().map(|p| p[k]).fold(f64::NEG_INFINITY, f64::max));
    let size = norm(sub(most, least));
    let mut plain = occt_bnd::BndBox::new();
    let mut tight = plain;
    let mut snug = plain;
    let start = std::time::Instant::now();
    occt_bnd::brep_bnd_lib::add(s, &mut plain, false)?;
    let plain_done = start.elapsed().as_secs_f64();
    occt_brepbnd::add_tight(s, &mut tight)?;
    let tight_done = start.elapsed().as_secs_f64();
    occt_brepbnd::add_snug(s, &mut snug)?;
    let snug_done = start.elapsed().as_secs_f64();
    say!("box_ms {:.3} {:.3} {:.3}", 1e3 * plain_done, 1e3 * (tight_done - plain_done), 1e3 * (snug_done - tight_done));
    for (name, b) in [("plain", plain), ("tight", tight), ("snug", snug)] {
        let (a, b, c, d, e, f) = b.get()?;
        let (low, high) = ([a, b, c], [d, e, f]);
        let lacks = (0..3).map(|k| (low[k] - least[k]).max(most[k] - high[k])).fold(0.0, f64::max);
        let too_large = (0..3).map(|k| (least[k] - low[k]).max(high[k] - most[k])).fold(0.0, f64::max);
        say!("box_{name}_lacks {lacks:.7}");
        say!("box_{name}_excess {:.5}", too_large / size);
    }

    // Points in the box, and near the surface: there each is moved off by a part of the size.
    let mut seed = 1u64;
    let mut random = || {
        seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (seed >> 33) as f64 / (1u64 << 31) as f64
    };
    let (mut classifiers, mut asked, mut wrong) = (Vec::new(), 0, Vec::new());
    for solid in each(s, ShapeEnum::Solid) {
        classifiers.push(SolidClassifier::new(&solid)?);
    }
    for i in 0..nb {
        let mut p = [0, 1, 2].map(|k: usize| least[k] + (most[k] - least[k]) * random());
        if i % 2 == 0 && !triangles.is_empty() {
            let t = &triangles[(random() * triangles.len() as f64) as usize % triangles.len()];
            let by = size * 10f64.powf(-1.0 - 2.5 * random());
            let to = [random() - 0.5, random() - 0.5, random() - 0.5];
            p = add(scale(add(add(t[0], t[1]), t[2]), 1.0 / 3.0), scale(to, by / norm(to).max(1e-9)));
        }
        if triangles.iter().any(|t| distance(t, p) < 2.0 * off + 1e-5) {
            continue; // the triangles do not tell
        }
        let turns = triangles.iter().map(|t| angle_of(t, p)).sum::<f64>() / (4.0 * PI);
        let mut inside = false;
        for c in &mut classifiers {
            c.perform(&Pnt::new(p[0], p[1], p[2]), 1e-7)?;
            inside |= c.state() == State::In;
        }
        asked += 1;
        if inside != (turns > 0.5) {
            wrong.push((p, turns));
        }
    }
    say!("points_unlike {} of {asked}", wrong.len());
    if let Some((p, turns)) = wrong.first() {
        say!("wrong_point {:?} {:?} {:?} turns {turns:.3}", p[0], p[1], p[2]);
    }
    Ok(())
}
