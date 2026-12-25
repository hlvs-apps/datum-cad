// Rust port of Open CASCADE Technology 8.0.2, changed for datum since 2026-12-25: see NOTICE.
//! Outlines drawn along a line, and lofts.

use super::outlines::{level, wire};
use super::{each, placed, up};
use crate::{say, Outcome};
use occt_approx::interpolate::GeomApiInterpolate;
use occt_brepbuilder::MakeEdge;
use occt_brepfill::api::{MakePipeShell, ThruSections};
use occt_brepfill::TypeOfContact;
use occt_geom::geom2d::{Curve2d, HCurve2d, Line2d};
use occt_geom::{Curve, CylindricalSurface, HSurface, Surface};
use occt_gp::{Ax1, Ax2, Ax3, Circ, Dir, Dir2d, Pnt, Pnt2d, Trsf};
use occt_topo::{top_exp, Shape, ShapeEnum, Wire};
use std::f64::consts::PI;
use std::sync::Arc;

fn outline(s: &Shape) -> Outcome<Shape> {
    Ok(each(s, ShapeEnum::Wire).into_iter().next().ok_or("an outline without a wire")?)
}

fn as_solid(mut m: MakePipeShell) -> Outcome<Shape> {
    m.build()?;
    if !m.is_done() {
        return Err("pipe: not done".into());
    }
    if !m.make_solid()? {
        return Err("pipe: no solid".into());
    }
    Ok(m.shape().clone())
}

/// Upwards from the origin along an arc of radius `r` that bends towards x.
pub fn along_arc(section: &Shape, r: f64, angle: f64) -> Outcome<Shape> {
    let frame = Ax2::new(Pnt::new(r, 0.0, 0.0), Dir::new(0.0, 1.0, 0.0)?, Dir::new(-1.0, 0.0, 0.0)?)?;
    let circle = MakeEdge::circle(&Circ::new(frame, r)?);
    let mut m = MakePipeShell::new(&wire(&[MakeEdge::curve_params(&circle, 0.0, angle)?.edge()?.clone()])?);
    m.set_mode_frenet(true)?;
    m.add(&outline(section)?, false, false)?;
    as_solid(m)
}

/// Along a helix that starts at the origin, about the axis x = -r.
pub fn along_helix(section: &Shape, r: f64, pitch: f64, turns: f64) -> Outcome<Shape> {
    let round = 2.0 * PI;
    let middle = Pnt::new(-r, 0.0, 0.0);
    let cylinder = CylindricalSurface::new(Ax3::from_ax2(&level(middle)?), r)?;
    let cylinder: HSurface = Arc::new(Surface::Cylinder(cylinder));
    let line = Line2d::from_pnt_dir(Pnt2d::new(0.0, 0.0), Dir2d::new(round, pitch)?);
    let line: HCurve2d = Arc::new(Curve2d::Line(line));
    let helix = MakeEdge::pcurve_params(&line, &cylinder, 0.0, turns * round.hypot(pitch))?.edge()?.clone();
    if !occt_brepbuilder2::brep_lib::build_curve3d(&helix, 1e-6, occt_geom::Shape::C1, 14, 30)? {
        return Err("helix: no curve".into());
    }
    say!("helix_curve 1");
    let first = placed(&outline(section)?, &Trsf::rotation(&Ax1::new(super::origin(), Dir::new(1.0, 0.0, 0.0)?), PI / 2.0))?;
    let turned = placed(&first, &Trsf::rotation(&Ax1::new(middle, Dir::new(0.0, 0.0, 1.0)?), turns * round))?;
    let last = placed(&turned, &Trsf::translation(&up(pitch * turns)))?;
    let mut m = MakePipeShell::new(&wire(std::slice::from_ref(&helix))?);
    m.set_mode_binormal(&Dir::new(0.0, 0.0, 1.0)?)?;
    m.add_at(&first, &top_exp::first_vertex(&helix, true), false, false)?;
    m.add_at(&last, &top_exp::last_vertex(&helix, true), false, false)?;
    as_solid(m)
}

/// Along a smooth line through the points x, y, z, x, y, z, ...; `upright` keeps the outline towards a second line
/// 5 mm beside the first.
pub fn along_path(section: &Shape, upright: bool, xyz: &[f64]) -> Outcome<Shape> {
    let smooth = |beside: f64| -> Outcome<Wire> {
        let points: Vec<Pnt> = xyz.chunks_exact(3).map(|p| Pnt::new(p[0], p[1] + beside, p[2])).collect();
        let mut through = GeomApiInterpolate::new(&points, false, 1e-7)?;
        through.perform()?;
        wire(&[MakeEdge::curve(&Arc::new(Curve::BSpline(through.curve()?)))?.edge()?.clone()])
    };
    let mut m = MakePipeShell::new(&smooth(0.0)?);
    if upright {
        m.set_mode_auxiliary_spine(&smooth(5.0)?, false, TypeOfContact::NoContact)?;
    } else {
        m.set_mode_frenet(true)?;
    }
    m.add(&outline(section)?, false, false)?;
    as_solid(m)
}

/// Through outlines at the given heights.
pub fn loft(sections: &[Shape], ruled: bool, heights: &[f64]) -> Outcome<Shape> {
    let mut m = ThruSections::new(true, ruled, 1e-6);
    for (s, z) in sections.iter().zip(heights) {
        m.add_wire(&Wire::try_from(outline(&placed(s, &Trsf::translation(&up(*z)))?)?)?);
    }
    m.build()?;
    if !m.is_done() {
        return Err("loft: not done".into());
    }
    Ok(m.shape().clone())
}
