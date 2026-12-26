//! Sweeps, lofts, threads and gears.
//!
//! * [`spine`]: the spline through the points of a path, what is up along it, and the profile.
//! * [`stretch`]: the walls along a piece of a spine, and the solid inside all of them.
//! * [`along`]: sweeps along such a spline. [`segments`]: along lines, arcs and splines in a row.
//! * [`around`]: sweeps along a circle or a helix.
//! * [`apart`]: whether a sweep runs into itself.

mod along;
mod apart;
mod around;
mod segments;
mod spine;
mod stretch;

use std::f64::consts::TAU;
use std::sync::Arc;

use occt_brepbuilder::{MakeEdge, MakePolygon};
use occt_brepfill::api::ThruSections;
use occt_gce::gc::MakeArcOfCircle;
use occt_geom::{Curve, GeomCurve};
use occt_gp::{gp, Pnt, Trsf, Vec3};
use occt_parallel::work;
use occt_topo::{Explorer, Shape, ShapeEnum, Wire};

use self::around::Around;
use self::spine::{PointPath, Profile, UpField};
use self::stretch::{capped, pipe, wire, Kept};
use crate::bounds::tight_box;
use crate::context::{private_copy, OcctCtx};
use crate::error::{called, fail, Answer, Failure, Result};
use crate::history::FaceHist;
use crate::primitives::{
    finite, positive, require_no_crossing, require_no_fold, require_right_side_out, sound_solid,
};
use crate::profiles::{drawn, flat_face, section_face};
use crate::transforms::transformed;
use crate::volumes::signed_volume;

/// No stretch of a path turns by more than this (rad), which is less than a quarter turn.
const TURN: f64 = 1.5;

/// The outline of face `s`: its first wire.
fn outline(s: &Shape) -> Answer<Shape> {
    if s.is_null() || s.shape_type() != ShapeEnum::Face {
        fail!("the profile is not a face");
    }
    let wires: Vec<Shape> = Explorer::find(s, ShapeEnum::Wire).collect();
    match wires.first() {
        Some(wire) => Ok(wire.clone()),
        None => fail!("the profile face has no wire"),
    }
}

/// The profile of `face` along a circular arc. The kernel finds the place of the profile on the arc, which
/// begins at the origin along Z.
fn along_arc(face: &Shape, radius: f64, angle: f64) -> Answer<Shape> {
    if !positive(&[radius, angle]) {
        fail!("degenerate arc parameters");
    }
    // Beyond the axis the wall goes through itself, and part of the volume counts as negative. (It may touch the axis.)
    let (_, _, _, reach, _, _) = tight_box(face)?.get()?;
    if reach > radius + 1e-6 {
        fail!("the sweep folds on itself: the section reaches across its rotation axis");
    }
    let on_arc = |angle: f64| Pnt::new(radius * (1.0 - angle.cos()), 0.0, radius * angle.sin());
    let ends = [on_arc(0.0), on_arc(0.5 * angle), on_arc(angle)];
    let Ok(arc) = MakeArcOfCircle::pnt_pnt_pnt(&ends[0], &ends[1], &ends[2]) else {
        fail!("could not build the arc spine");
    };
    let edge = MakeEdge::curve(&Arc::new(Curve::Trimmed(arc)))?;
    let section = private_copy(&outline(face)?)?;
    let pipe = pipe(
        &wire(&[edge.edge()?.clone()])?,
        Kept::ByBend,
        &[(&section, None)],
        None,
    );
    match pipe {
        Err(Failure::Said(why)) => {
            fail!("{why} (the path likely bends tighter than the section)")
        }
        pipe => capped(pipe?),
    }
}

/// The profile of `face` along a helix.
fn along_helix(face: &Shape, radius: f64, pitch: f64, turns: f64) -> Answer<Shape> {
    if !positive(&[radius, pitch, turns]) {
        fail!("degenerate helix parameters");
    }
    // Every half turn is a copy of the profile and two faces. (The sweep through profiles takes as many.)
    if turns > 10000.0 {
        fail!("a helix takes at most 10000 turns");
    }
    let path = Around {
        radius,
        pitch: Some(pitch),
    };
    path.require_room(face)?;
    let outline = outline(face)?;
    // One wall goes round the axis by half a turn at most: the kernel loses crossings with one of several
    // turns.
    let halves = ((2.0 * turns - 1e-9).ceil() as usize).max(1);
    let angle = turns * TAU;
    let sections = (0..=halves).map(|k| path.section(&outline, angle * k as f64 / halves as f64));
    path.solid(&sections.collect::<Answer<Vec<Shape>>>()?, angle, false)
}

impl OcctCtx {
    /// A closed polygon (x and y each) drawn up along Z, turned by `twist` (rad) in all on the way.
    pub fn gear_prism(&mut self, pts: &[f64], height: f64, twist: f64) -> Result<usize> {
        called("gear_prism", || {
            let (corners, []) = pts.as_chunks::<2>() else {
                fail!("profile needs at least 3 (x, y) points");
            };
            if corners.len() < 3 {
                fail!("profile needs at least 3 (x, y) points");
            }
            if !positive(&[height]) || !twist.is_finite() {
                fail!("height must be positive and finite, twist finite");
            }
            if !finite(pts) {
                fail!("non-finite profile point");
            }
            let corners: Vec<Pnt> = corners.iter().map(|&[x, y]| Pnt::new(x, y, 0.0)).collect();
            let polygon = MakePolygon::from_points(&corners, true)?;
            if !polygon.is_done() {
                fail!("could not build the profile wire");
            }
            let outline = polygon.wire()?;
            if twist.abs() < 1e-9 {
                let solid = drawn(&flat_face(outline)?, [0.0, 0.0, height])?;
                return self.push(solid, FaceHist::New);
            }
            // Flat patches between copies about 7 degrees apart, and not more than 64 of them.
            let steps = ((twist.abs() / 0.12).ceil() as usize).clamp(2, 64);
            let mut loft = ThruSections::new(true, true, 1e-6);
            // The sections are copies of one wire: their edges match one by one, and are not to be matched anew.
            loft.check_compatibility(false);
            for k in 0..=steps {
                work::tick();
                let part = k as f64 / steps as f64;
                let rise = Trsf::translation(&Vec3::new(0.0, 0.0, height * part));
                let turn = Trsf::rotation(&gp::OZ, twist * part);
                let section = transformed(outline, &rise.multiplied(&turn))?;
                loft.add_wire(&Wire::from_shape_unchecked(section));
            }
            let solid = lofted(loft)?;
            require_right_side_out(signed_volume(&solid)?, "the solid")?;
            self.push(solid, FaceHist::New)
        })
    }

    /// Face `h` swept along an arc (`kind` 0: `radius`, `angle`) or a helix (`kind` 1: `radius`,
    /// `pitch`, `turns`). Along a helix the profile stays in the plane through the axis, so a V
    /// makes a true thread. (`path_pts` are points on the path, which the numbers give exactly.)
    pub fn sweep(
        &mut self,
        h: usize,
        kind: usize,
        radius: f64,
        angle: f64,
        pitch: f64,
        turns: f64,
        _path_pts: &[f64],
    ) -> Result<usize> {
        called("sweep", || {
            let face = self.at(h)?;
            let solid = match kind {
                0 => along_arc(face, radius, angle)?,
                _ => along_helix(face, radius, pitch, turns)?,
            };
            self.push(solid, FaceHist::New)
        })
    }

    /// A sweep through several `profiles`, evenly spaced over `angle`, along an arc (`pitch` 0) or
    /// a helix.
    pub fn analytic_sweep_sections(
        &mut self,
        profiles: &[usize],
        radius: f64,
        angle: f64,
        pitch: f64,
    ) -> Result<usize> {
        called("analytic sweep", || {
            let pitch = (pitch != 0.0).then_some(pitch);
            let sound = positive(&[radius, angle, pitch.unwrap_or(1.0)]) && angle <= 10000.0 * TAU;
            let once_round = pitch.is_some() || angle <= TAU + 1e-12;
            if !(2..=256).contains(&profiles.len()) || !sound || !once_round {
                fail!("invalid analytic sweep stations or path");
            }
            let closed = pitch.is_none() && (angle - TAU).abs() < 1e-12;
            let steps = profiles.len() - usize::from(!closed);
            let path = Around { radius, pitch };
            let sections = profiles.iter().enumerate().map(|(k, &h)| {
                let face = section_face(self.at(h)?)?;
                path.require_room(&face)?;
                path.section(&outline(&face)?, angle * k as f64 / steps as f64)
            });
            let sections = sections.collect::<Answer<Vec<Shape>>>()?;
            let solid = path.solid(&sections, angle, closed)?;
            require_no_crossing(&solid, "the swept solid")?;
            self.push(solid, FaceHist::New)
        })
    }

    /// The `profiles` swept along the C2 spline through points (x, y and z each), upright to it at
    /// every place and with the local Y towards `up_dirs` (one direction, or one for each point).
    /// `u_from` and `u_to` cut a stretch out of the path; NaN for all of it.
    pub fn sweep_point_path(
        &mut self,
        profiles: &[usize],
        path_pts: &[f64],
        closed: bool,
        up_dirs: &[f64],
        u_from: f64,
        u_to: f64,
    ) -> Result<usize> {
        called("sweep_point_path", || {
            let path = PointPath::new(path_pts, closed)?;
            path.require_no_line()?;
            let up = UpField::new(up_dirs, &path)?;
            let profiles = profiles.iter().map(|&h| Profile::new(self.at(h)?));
            let profiles = profiles.collect::<Answer<Vec<Profile>>>()?;
            let all = u_from.is_nan() && u_to.is_nan();
            let part = (!all).then_some((u_from, u_to));
            let solid = along::swept(&path, &up, &profiles, part)?;
            self.push(solid, FaceHist::New)
        })
    }

    /// Face `profile` swept along lines (`kinds` 0), arcs (1) and splines (2). `joints` has nine
    /// numbers for each section: the origin, the local X and the tangent; `data` the numbers of
    /// each piece.
    pub fn sweep_segment_path(
        &mut self,
        profile: usize,
        joints: &[f64],
        kinds: &[usize],
        data: &[f64],
    ) -> Result<usize> {
        called("sweep_segment_path", || {
            let profile = Profile::new(self.at(profile)?)?;
            let solid = segments::swept(&profile, joints, kinds, data)?;
            self.push(solid, FaceHist::New)
        })
    }

    /// The spline of `sweep_point_path` at these parameters: the point and the derivative.
    pub fn sample_point_path_spine(
        &self,
        path_pts: &[f64],
        closed: bool,
        params: &[f64],
    ) -> Result<Vec<f64>> {
        called("sample_point_path_spine", || {
            let path = PointPath::new(path_pts, closed)?;
            let spine = path.spine()?;
            let (from, to) = (spine.first_parameter(), spine.last_parameter());
            let end = path.params[path.params.len() - 1];
            if from.abs() > 1e-9 || (to - end).abs() > 1e-9 * end.max(1.0) {
                fail!("the fitted spine is not on the chord-length parameters");
            }
            let mut out = Vec::with_capacity(6 * params.len());
            for &u in params {
                work::tick();
                if !u.is_finite() || u < from - 1e-9 || u > to + 1e-9 {
                    fail!("a parameter lies outside the spine's range");
                }
                let here = spine.d1(u.clamp(from, to))?;
                for v in [here.p.xyz(), here.d1.xyz()] {
                    out.extend(v.to_array());
                }
            }
            Ok(out)
        })
    }

    /// A solid through the faces `sections`, in their order.
    pub fn loft(&mut self, sections: &[usize], check_intersections: bool) -> Result<usize> {
        called("loft", || {
            if sections.len() < 2 {
                fail!("needs at least two sections");
            }
            let mut loft = ThruSections::new(true, false, 1e-6);
            let mut edges = Vec::new();
            for &h in sections {
                work::tick();
                // (A copy: the kernel may write into the sections.)
                let section = private_copy(&outline(self.at(h)?)?)?;
                edges.push(Explorer::find(&section, ShapeEnum::Edge).count());
                loft.add_wire(&Wire::from_shape_unchecked(section));
            }
            if !check_intersections {
                let solid = lofted(loft)?;
                require_no_fold(&solid, "the solid")?;
                require_right_side_out(signed_volume(&solid)?, "the solid")?;
                return self.push(solid, FaceHist::New);
            }
            // Placed sections may be close together and unevenly spaced: a wall of a high degree can fold
            // between them.
            loft.set_max_degree(3);
            // Edges that match one by one stay so. Only sections with different numbers of edges are cut anew.
            loft.check_compatibility(edges.iter().any(|n| *n != edges[0]));
            self.push(sound_solid(lofted(loft)?)?, FaceHist::New)
        })
    }
}

fn lofted(mut loft: ThruSections) -> Answer<Shape> {
    loft.build()?;
    if !loft.is_done() {
        fail!("the operation failed (the sections are likely incompatible)");
    }
    if loft.shape().is_null() {
        fail!("produced a null solid");
    }
    Ok(loft.shape().clone())
}
