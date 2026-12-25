//! Sweeps about an axis: along a circle or a helix.

use std::f64::consts::{FRAC_PI_2, PI, TAU};
use std::sync::Arc;

use occt_brepbuilder::make_face::cylinder;
use occt_brepbuilder::MakeEdge;
use occt_brepbuilder2::brep_lib::build_curve3d;
use occt_geom::geom2d::{Curve2d, Line2d};
use occt_geom::Shape as Continuity;
use occt_gp::{gp, Ax1, Ax2, Ax3, Circ, Cylinder, Dir2d, Pnt, Pnt2d, Trsf, Vec3};
use occt_topo::top_exp::{first_vertex, last_vertex};
use occt_topo::{Edge, Shape};

use super::stretch::{cap, pipe, sewn, walls, wire, Kept, Walls};
use crate::bounds::tight_box;
use crate::error::{fail, Answer};
use crate::transforms::transformed;

/// The path of a sweep about an axis. It begins at the origin.
///
/// A circle goes up along Z and then towards +X. A helix goes round the axis along Z through (-radius, 0),
/// and the profile stands in the plane through that axis: its X points outwards and its Y up along the axis.
pub(super) struct Around {
    pub radius: f64,
    /// How far (mm) a helix rises in one turn. None for a circle.
    pub pitch: Option<f64>,
}

impl Around {
    fn axis(&self) -> Ax1 {
        match self.pitch {
            None => Ax1::new(Pnt::new(self.radius, 0.0, 0.0), gp::DY),
            Some(_) => Ax1::new(Pnt::new(-self.radius, 0.0, 0.0), gp::DZ),
        }
    }

    /// An error for a profile that meets the axis, or the next turn of the helix.
    pub fn require_room(&self, profile: &Shape) -> Answer<()> {
        let (x0, y0, _, x1, y1, _) = tight_box(profile)?.get()?;
        let Some(pitch) = self.pitch else {
            if x1 >= self.radius - 1e-6 {
                fail!("the sweep folds on itself: section reaches its rotation axis");
            }
            return Ok(());
        };
        if self.radius + x0 <= 1e-6 {
            fail!(
                "the profile reaches the helix axis (its local x must stay above -radius: local +X points \
                 radially outward from the axis)"
            );
        }
        if y1 - y0 >= pitch - 1e-6 {
            fail!(
                "the profile is taller along the helix axis (its local y extent) than the pitch, so each turn \
                 would run into the next — reduce the profile or raise the pitch"
            );
        }
        Ok(())
    }

    /// The outline of a profile, drawn at z = 0, where the path has turned by `angle`.
    pub fn section(&self, outline: &Shape, angle: f64) -> Answer<Shape> {
        let mut place = Trsf::rotation(&self.axis(), angle);
        if let Some(pitch) = self.pitch {
            let upright = Trsf::rotation(&gp::OX, FRAC_PI_2);
            let rise = Trsf::translation(&Vec3::new(0.0, 0.0, pitch * angle / TAU));
            place = rise.multiplied(&place).multiplied(&upright);
        }
        transformed(outline, &place)
    }

    /// The edge of the path between two angles.
    fn edge(&self, from: f64, to: f64) -> Answer<Edge> {
        let Some(pitch) = self.pitch else {
            let centre = Pnt::new(self.radius, 0.0, 0.0);
            let circle = Circ::new(Ax2::new(centre, gp::DY, gp::DX.reversed())?, self.radius)?;
            let edge = MakeEdge::curve_params(&MakeEdge::circle(&circle), from, to)?;
            return Ok(edge.edge()?.clone());
        };
        // Exactly a line on the cylinder: over the angle and the height.
        let about = Ax3::new(*self.axis().location(), gp::DZ, gp::DX)?;
        let around = cylinder(&Cylinder::new(about, self.radius)?);
        let line = Line2d::from_pnt_dir(Pnt2d::new(0.0, 0.0), Dir2d::new(TAU, pitch)?);
        let slope = TAU.hypot(pitch) / TAU;
        let line = Arc::new(Curve2d::Line(line));
        let edge = MakeEdge::pcurve_params(&line, &around, from * slope, to * slope)?;
        let edge = edge.edge()?.clone();
        if !build_curve3d(&edge, 1e-6, Continuity::C1, 14, 30)? {
            fail!("could not build the helix curve");
        }
        Ok(edge)
    }

    /// The solid along the path from 0 to `angle` through `sections`, evenly spaced. When `closed`, the path is
    /// a whole circle, and the first section is also the last.
    pub fn solid(&self, sections: &[Shape], angle: f64, closed: bool) -> Answer<Shape> {
        let stretches = sections.len() - usize::from(!closed);
        let turned = |k: usize, of: usize| angle * k as f64 / of as f64;
        // A wall that goes round the axis is one that the kernel may cross wrongly, and box wrongly.
        let longest = if self.pitch.is_some() { PI } else { FRAC_PI_2 };
        let parts = ((turned(1, stretches) / longest - 1e-10).ceil() as usize).max(1);
        let stretch = |i: usize| -> Answer<Walls> {
            let edges = (i * parts..(i + 1) * parts)
                .map(|k| {
                    self.edge(
                        turned(k, stretches * parts),
                        turned(k + 1, stretches * parts),
                    )
                })
                .collect::<Answer<Vec<Edge>>>()?;
            let (first, last) = (&edges[0], &edges[parts - 1]);
            let ends = [
                (&sections[i], Some(first_vertex(first, true))),
                (
                    &sections[(i + 1) % sections.len()],
                    Some(last_vertex(last, true)),
                ),
            ];
            let kept = match self.pitch {
                Some(_) => Kept::In(gp::DZ),
                None => Kept::ByBend,
            };
            Ok(walls(&pipe(&wire(&edges)?, kept, &ends, None)?))
        };
        let stretches = (0..stretches)
            .map(stretch)
            .collect::<Answer<Vec<Walls>>>()?;
        let caps = match closed {
            true => Vec::new(),
            false => vec![cap(&sections[0])?, cap(&sections[sections.len() - 1])?],
        };
        sewn(&stretches, &caps, false)
    }
}
