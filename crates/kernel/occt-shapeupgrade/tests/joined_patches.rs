// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Patches of a cylinder, a cone, a ball or a ring that lie side by side. Each has a surface of its own, turned, mirrored,
//! upside down or moved along the axis, and its pcurves within the period of that surface. `UnifySameDomain` has to make one
//! face of them. How large it is follows from the grid of the patches.

use std::f64::consts::PI;
use std::sync::Arc;

use occt_geom::geom2d::Line2d;
use occt_geom::{Circle, ConicalSurface, CylindricalSurface, Line, SphericalSurface, ToroidalSurface};
use occt_gp::{Ax2, Ax3, Dir, Dir2d};
use occt_shapeanalysis::prelude::*;
use occt_shapefix::ShapeFixFace;
use occt_shapeupgrade::UnifySameDomain;

const TURN: f64 = 2. * PI;

struct Rng(u64);

impl Rng {
    /// Between 0 and 1.
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 33) as f64 / (1u64 << 31) as f64
    }
    fn between(&mut self, a: f64, b: f64) -> f64 {
        a + (b - a) * self.next()
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() * n as f64) as usize
    }
    fn sign(&mut self) -> f64 {
        if self.next() < 0.5 { -1. } else { 1. }
    }
}

#[derive(Clone, Copy, Debug)]
enum Kind {
    Cylinder { r: f64 },
    Cone { r: f64, angle: f64 },
    Ball { r: f64 },
    Ring { major: f64, r: f64 },
}

/// The parameters of the common surface as those of the surface of one patch: `u' = su * u + u0`, `v' = sv * v + v0`.
struct Own {
    surface: HSurface,
    su: f64,
    u0: f64,
    sv: f64,
    v0: f64,
}

impl Kind {
    fn random(g: &mut Rng) -> Kind {
        let r = g.between(1., 3.);
        match g.below(4) {
            0 => Kind::Cylinder { r },
            1 => Kind::Cone { r, angle: g.sign() * g.between(0.2, 1.1) },
            2 => Kind::Ball { r },
            _ => Kind::Ring { major: g.between(3.5, 6.), r },
        }
    }

    /// Where V may begin and end.
    fn v_range(self, g: &mut Rng) -> (f64, f64) {
        match self {
            Kind::Cylinder { .. } => {
                let a = g.between(-5., 5.);
                (a, a + g.between(1., 5.))
            }
            // On one side of the tip.
            Kind::Cone { r, angle } => {
                let tip = -r / angle.sin();
                let (near, far) = (g.between(0.3, 2.), g.between(3., 6.));
                if angle > 0. { (tip + near, tip + far) } else { (tip - far, tip - near) }
            }
            Kind::Ball { .. } => (g.between(-1.4, -0.2), g.between(0.2, 1.4)),
            Kind::Ring { .. } => {
                let a = g.between(0., TURN);
                (a, a + g.between(0.5, 5.5))
            }
        }
    }

    /// The distance from the axis and the height.
    fn at(self, v: f64) -> (f64, f64) {
        match self {
            Kind::Cylinder { r } => (r, v),
            Kind::Cone { r, angle } => (r + v * angle.sin(), v * angle.cos()),
            Kind::Ball { r } => (r * v.cos(), r * v.sin()),
            Kind::Ring { major, r } => (major + r * v.cos(), r * v.sin()),
        }
    }

    fn area(self, du: f64, v1: f64, v2: f64) -> f64 {
        let dv = v2 - v1;
        du * match self {
            Kind::Cylinder { r } => r * dv,
            Kind::Cone { r, angle } => r * dv + angle.sin() * (v2 * v2 - v1 * v1) / 2.,
            Kind::Ball { r } => r * r * (v2.sin() - v1.sin()),
            Kind::Ring { major, r } => r * (major * dv + r * (v2.sin() - v1.sin())),
        }
    }

    fn own(self, g: &mut Rng) -> Own {
        // Two of three are turned at least by a right angle or not at all, so that seams meet.
        let theta = if g.next() < 0.7 { PI / 2. * g.below(4) as f64 } else { g.between(0., TURN) };
        let (up, hand) = (g.sign(), g.sign());
        let mut along = if g.next() < 0.5 { 0. } else { g.between(-9., 9.) };
        if matches!(self, Kind::Ball { .. } | Kind::Ring { .. }) {
            along = 0.;
        }
        let x = Dir::new(theta.cos(), theta.sin(), 0.).unwrap();
        let mut frame = Ax3::new(Pnt::new(0., 0., along), Dir::new(0., 0., up).unwrap(), x).unwrap();
        if hand < 0. {
            frame.y_reverse();
        }
        let su = up * hand;
        let mut own = Own { surface: Arc::new(Surface::Cylinder(CylindricalSurface::new(frame, 1.).unwrap())), su, u0: -su * theta, sv: up, v0: 0. };
        own.surface = Arc::new(match self {
            Kind::Cylinder { r } => {
                own.v0 = -up * along;
                Surface::Cylinder(CylindricalSurface::new(frame, r).unwrap())
            }
            Kind::Cone { r, angle } => {
                own.v0 = -up * along / angle.cos();
                // Behind the tip the cone opens to the other side, and the same angle lies opposite.
                let there = r + along * angle.tan();
                if there < 0. {
                    own.u0 += PI;
                }
                Surface::Cone(ConicalSurface::new(frame, up * there.signum() * angle, there.abs()).unwrap())
            }
            Kind::Ball { r } => Surface::Sphere(SphericalSurface::new(frame, r).unwrap()),
            Kind::Ring { major, r } => Surface::Torus(ToroidalSurface::new(frame, major, r).unwrap()),
        });
        own
    }
}

fn edge(c: Curve, a: f64, b: f64, from: &Vertex, to: &Vertex) -> Edge {
    let e = Builder.make_edge(Some(Arc::new(c)), CONFUSION);
    Builder.add(&e, &from.oriented(Orientation::Forward)).unwrap();
    Builder.add(&e, &to.oriented(Orientation::Reversed)).unwrap();
    Builder.range(&e, a, b, false).unwrap();
    e
}

fn line(x: f64, y: f64, dx: f64, dy: f64) -> Option<HCurve2d> {
    Some(Arc::new(Curve2d::Line(Line2d::from_pnt_dir(Pnt2d::new(x, y), Dir2d::new(dx, dy).unwrap()))))
}

fn one_case(g: &mut Rng) -> Result<(), String> {
    let kind = Kind::random(g);
    let whole = g.next() < 0.4;
    let (nu, nv) = (1 + g.below(4), 1 + g.below(3));
    let u1 = g.between(0., TURN);
    let width = if whole { TURN } else { g.between(0.5, 6.) };
    let (v1, v2) = kind.v_range(g);
    let us: Vec<f64> = (0..=nu).map(|i| u1 + width * i as f64 / nu as f64).collect();
    let vs: Vec<f64> = (0..=nv).map(|j| v1 + (v2 - v1) * j as f64 / nv as f64).collect();
    // The patch after the last one, where they go all the way round.
    let next = |i: usize| if whole { i % nu } else { i };

    let vertices: Vec<Vec<Vertex>> = us.iter().take(next(nu).max(nu - 1) + 1).map(|u| {
        vs.iter().map(|v| {
            let (r, z) = kind.at(*v);
            Builder.make_vertex(&Pnt::new(r * u.cos(), r * u.sin(), z), CONFUSION)
        }).collect()
    }).collect();
    let around: Vec<Vec<Edge>> = (0..nu).map(|i| {
        (0..=nv).map(|j| {
            let (r, z) = kind.at(vs[j]);
            let c = Circle::new(Ax2::new(Pnt::new(0., 0., z), Dir::DZ, Dir::DX).unwrap(), r).unwrap();
            edge(Curve::Circle(c), us[i], us[i + 1], &vertices[i][j], &vertices[next(i + 1)][j])
        }).collect()
    }).collect();
    let along: Vec<Vec<Edge>> = vertices.iter().zip(&us).map(|(l, u)| {
        let out = Dir::new(u.cos(), u.sin(), 0.).unwrap();
        (0..nv).map(|j| {
            let arc = |major: f64, r: f64| {
                let side = Dir::new(u.sin(), -u.cos(), 0.).unwrap();
                Curve::Circle(Circle::new(Ax2::new(Pnt::new(major * u.cos(), major * u.sin(), 0.), side, out).unwrap(), r).unwrap())
            };
            let c = match kind {
                Kind::Cylinder { r } => Curve::Line(Line::from_pnt_dir(Pnt::new(r * u.cos(), r * u.sin(), 0.), Dir::DZ)),
                Kind::Cone { r, angle } => {
                    let d = Dir::new(angle.sin() * u.cos(), angle.sin() * u.sin(), angle.cos()).unwrap();
                    Curve::Line(Line::from_pnt_dir(Pnt::new(r * u.cos(), r * u.sin(), 0.), d))
                }
                Kind::Ball { r } => arc(0., r),
                Kind::Ring { major, r } => arc(major, r),
            };
            edge(c, vs[j], vs[j + 1], &l[j], &l[j + 1])
        }).collect()
    }).collect();

    // One patch may be missing, if the others hang together without it.
    let missing = Some((g.below(nu), g.below(nv))).filter(|_| nv > 1 && nu > 1 && g.next() < 0.4);
    let there = |i: usize, j: usize| Some((i, j)) != missing;
    let shell = Builder.make_shell();
    let (mut area, mut volume_side) = (0., 0);
    for i in 0..nu {
        for j in (0..nv).filter(|&j| there(i, j)) {
            let mut own = kind.own(g);
            // Within the period of the surface.
            let begin = (own.su * us[i] + own.u0).min(own.su * us[i + 1] + own.u0);
            own.u0 -= TURN * ((begin + 1e-9) / TURN).floor();
            if let Kind::Ring { .. } = kind {
                let begin = (own.sv * vs[j] + own.v0).min(own.sv * vs[j + 1] + own.v0);
                own.v0 -= TURN * ((begin + 1e-9) / TURN).floor();
            }
            let turned = own.su * own.sv < 0.;
            volume_side += i32::from(turned);
            let f = Builder.make_face_loc(Some(own.surface.clone()), &Location::default(), CONFUSION);
            let w = Builder.make_wire();
            let on_u = |u: f64| line(own.su * u + own.u0, own.v0, 0., own.sv);
            let on_v = |v: f64| line(own.u0, own.sv * v + own.v0, own.su, 0.);
            let (low, high) = (&around[i][j], &around[i][j + 1]);
            let (left, right) = (&along[i][j], &along[next(i + 1)][j]);
            Builder.update_edge_pcurve_face(low, on_v(vs[j]), &f, CONFUSION).unwrap();
            Builder.update_edge_pcurve_face(high, on_v(vs[j + 1]), &f, CONFUSION).unwrap();
            if left.is_same(right) {
                let (a, b) = if turned { (us[i], us[i + 1]) } else { (us[i + 1], us[i]) };
                Builder.update_edge_pcurves_face(left, on_u(a), on_u(b), &f, CONFUSION).unwrap();
            } else {
                Builder.update_edge_pcurve_face(left, on_u(us[i]), &f, CONFUSION).unwrap();
                Builder.update_edge_pcurve_face(right, on_u(us[i + 1]), &f, CONFUSION).unwrap();
            }
            let mut l = vec![(low, false), (right, false), (high, true), (left, true)];
            if turned {
                l.reverse();
            }
            for (e, reversed) in l {
                Builder.add(&w, &e.oriented(if reversed != turned { Orientation::Reversed } else { Orientation::Forward })).unwrap();
            }
            w.set_closed(true);
            Builder.add(&f, &w).unwrap();
            Builder.add(&shell, &f.oriented(if turned { Orientation::Reversed } else { Orientation::Forward })).unwrap();
            area += kind.area(us[i + 1] - us[i], vs[j], vs[j + 1]);
        }
    }

    let what = format!("{kind:?}, {nu} x {nv} from {u1} on, {width} wide, without {missing:?}, {volume_side} turned");
    if !valid(&shell) || (size(&shell) - area).abs() > 1e-6 * area {
        return Err(format!("{what}: not a good input, area {} instead of {area}", size(&shell)));
    }
    joined(shell.as_shape(), area).map_err(|e| format!("{what}: {e}"))?;
    // Again, with the pcurves that the edges still have from the first time.
    if whole || nu * nv > 2 {
        return Ok(());
    }
    joined(shell.as_shape(), area).map_err(|e| format!("{what}, again: {e}"))
}

/// Joins the faces of a shape and looks whether that gives one sound face of a certain size.
fn joined(s: &Shape, area: f64) -> Result<(), String> {
    let mut unify = UnifySameDomain::from_shape(s.clone(), true, true, false);
    unify.build().map_err(|e| e.to_string())?;
    let s = unify.shape();
    let faces = Explorer::find(s, ShapeEnum::Face).count();
    if faces != 1 || (size(s) - area).abs() > 1e-6 * area || !valid(s) {
        return Err(format!("{faces} faces, area {} instead of {area}, valid {}", size(s), valid(s)));
    }
    let tolerance = Explorer::find(s, ShapeEnum::Vertex).map(|v| bt::tolerance_vertex(&as_v(&v))).fold(0., f64::max);
    if tolerance > 1e-6 {
        return Err(format!("a vertex with the tolerance {tolerance}"));
    }
    Ok(())
}

fn valid(s: &Shape) -> bool {
    occt_check::Analyzer::new(s, true).unwrap().is_valid_shape().unwrap()
}
fn size(s: &Shape) -> f64 {
    occt_gprop::brep_gprop::surface_properties(s, false).unwrap().mass()
}

/// Two patches of a ball side by side. The axis of the ball of the second one points in any direction that does not meet it.
fn tilted_ball(g: &mut Rng) -> Result<(), String> {
    let r = g.between(1., 3.);
    let (u, du, v, dv) = (g.between(0., 5.), g.between(0.2, 0.7), g.between(-1., 0.4), g.between(0.2, 0.6));
    let at = |u: f64, v: f64| Dir::new(v.cos() * u.cos(), v.cos() * u.sin(), v.sin()).unwrap();
    let middle = at(u + 1.5 * du, v + 0.5 * dv);
    let axis = loop {
        let d = at(g.between(0., TURN), g.between(-1.5, 1.5));
        if d.dot(&middle).abs() < 0.6 {
            break d;
        }
    };
    let point = |i: usize, j: usize| at(u + du * i as f64, v + dv * j as f64);
    let ends: Vec<Vec<Vertex>> = (0..3).map(|i| {
        (0..2).map(|j| {
            let d = point(i, j);
            Builder.make_vertex(&Pnt::new(r * d.x(), r * d.y(), r * d.z()), CONFUSION)
        }).collect()
    }).collect();
    let up: Vec<Edge> = (0..3).map(|i| {
        let a = u + du * i as f64;
        let frame = Ax2::new(Pnt::new(0., 0., 0.), Dir::new(a.sin(), -a.cos(), 0.).unwrap(), Dir::new(a.cos(), a.sin(), 0.).unwrap()).unwrap();
        edge(Curve::Circle(Circle::new(frame, r).unwrap()), v, v + dv, &ends[i][0], &ends[i][1])
    }).collect();
    let round = |i: usize, j: usize| {
        let h = v + dv * j as f64;
        let c = Circle::new(Ax2::new(Pnt::new(0., 0., r * h.sin()), Dir::DZ, Dir::DX).unwrap(), r * h.cos()).unwrap();
        edge(Curve::Circle(c), u + du * i as f64, u + du * (i + 1) as f64, &ends[i][j], &ends[i + 1][j])
    };
    let shell = Builder.make_shell();
    for (i, axis) in [Dir::DZ, axis].into_iter().enumerate() {
        let ball = SphericalSurface::new(Ax3::from_pnt_dir(Pnt::new(0., 0., 0.), axis), r).unwrap();
        let f = Builder.make_face_loc(Some(Arc::new(Surface::Sphere(ball))), &Location::default(), CONFUSION);
        let w = Builder.make_wire();
        for (e, o) in [(&round(i, 0), Orientation::Forward), (&up[i + 1], Orientation::Forward), (&round(i, 1), Orientation::Reversed), (&up[i], Orientation::Reversed)] {
            Builder.add(&w, &e.oriented(o)).unwrap();
        }
        w.set_closed(true);
        Builder.add(&f, &w).unwrap();
        // Adds the pcurves.
        let mut fix = ShapeFixFace::from_face(&f).unwrap();
        fix.perform().unwrap();
        Builder.add(&shell, fix.face()).unwrap();
    }
    let area = 2. * du * r * r * ((v + dv).sin() - v.sin());
    let what = format!("r {r}, u {u} + 2 * {du}, v {v} + {dv}, axis {axis:?}");
    if !valid(&shell) || (size(&shell) - area).abs() > 1e-6 * area {
        return Err(format!("{what}: not a good input, area {} instead of {area}", size(&shell)));
    }
    joined(shell.as_shape(), area).map_err(|e| format!("{what}: {e}"))
}

/// Runs a number of random cases and tells which are wrong.
fn many(n: usize, case: fn(&mut Rng) -> Result<(), String>) {
    let mut g = Rng(7);
    let wrong: Vec<String> = (0..n).filter_map(|i| case(&mut g).err().map(|e| format!("{i}: {e}"))).collect();
    assert!(wrong.is_empty(), "{} of {n}:\n{}", wrong.len(), wrong[..wrong.len().min(25)].join("\n"));
}

#[test]
fn patches_with_surfaces_of_their_own_become_one_face() {
    many(2000, one_case);
}

#[test]
fn patches_of_a_ball_with_another_axis_become_one_face() {
    many(200, tilted_ball);
}
