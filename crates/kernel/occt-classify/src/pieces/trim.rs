//! Which part of its surface a face is.

use crate::fclass2d::FClass2d;
use occt_geom::geom2d::{Curve2d, GeomCurve2d, HCurve2d};
use occt_geom::{Geom2dAdaptorCurve, Shape as Cont};
use occt_gp::Pnt2d;
use occt_topo::brep::tool as bt;
use occt_topo::{Edge, Explorer, Face, ShapeEnum, State};

use super::geometry::At;
use crate::Result;

/// The outline of a face in the parameters of its surface.
pub struct Trim {
    class: FClass2d,
    curves: Vec<HCurve2d>,
    border: Vec<Stretch>,
}

/// A stretch of a curve of the outline: it is nowhere farther than `off` from the line between its ends.
#[derive(Clone, Copy, Debug)]
pub struct Stretch {
    curve: usize,
    from_to: [f64; 2],
    ends: [At; 2],
    off: At,
}

/// How often a stretch is cut in two for one piece of the surface. (The pieces in it cut on.)
const CUTS: usize = 4;

impl Trim {
    pub fn new(face: &Face) -> Result<Trim> {
        let class = FClass2d::with_corners(face, bt::tolerance_face(face))?;
        let mut trim = Trim { class, curves: Vec::new(), border: Vec::new() };
        for e in Explorer::find(face.as_shape(), ShapeEnum::Edge) {
            let (Some(c), from, to, _) = bt::curve_on_surface(&Edge::from_shape_unchecked(e), face) else {
                continue;
            };
            let mut ends = vec![from, to];
            if !matches!(&*c, Curve2d::Line(_)) {
                let smooth = Geom2dAdaptorCurve::with_bounds(&c, from, to).and_then(|a| a.intervals(Cont::C2));
                // (A stretch may be symmetric about its middle, which then lies on the line. Four are not.)
                let quarters = |b: &[f64]| [0.0, 0.25, 0.5, 0.75].map(|k| b[0] + (b[1] - b[0]) * k);
                ends = smooth.unwrap_or(ends).windows(2).flat_map(quarters).chain([to]).collect();
            }
            trim.curves.push(c);
            for t in ends.windows(2) {
                let stretch = trim.stretch(trim.curves.len() - 1, [t[0], t[1]])?;
                trim.border.push(stretch);
            }
        }
        Ok(trim)
    }

    fn place(&self, curve: usize, t: f64) -> Result<At> {
        let p = self.curves[curve].d0(t)?;
        Ok([p.x(), p.y()])
    }

    fn stretch(&self, curve: usize, from_to: [f64; 2]) -> Result<Stretch> {
        let [from, to] = from_to;
        let ends = [self.place(curve, from)?, self.place(curve, to)?];
        let mut off = [0.0; 2];
        if !matches!(&*self.curves[curve], Curve2d::Line(_)) {
            for k in [0.25, 0.5, 0.75] {
                let there = self.place(curve, from + (to - from) * k)?;
                for i in 0..2 {
                    off[i] = (there[i] - ends[0][i] - k * (ends[1][i] - ends[0][i])).abs().max(off[i]);
                }
            }
        }
        // (Between the places that were looked at it may be a little more.)
        Ok(Stretch { curve, from_to, ends, off: off.map(|x| 1.5 * x) })
    }

    /// Whether the face goes on around `at`, up to its outline.
    pub fn has(&self, at: At) -> Result<bool> {
        Ok(self.class.perform(&Pnt2d::new(at[0], at[1]), false)? != State::Out)
    }

    /// Whether `at` is on the face and not on its outline.
    pub fn is_within(&self, at: At) -> Result<bool> {
        Ok(self.class.perform(&Pnt2d::new(at[0], at[1]), false)? == State::In)
    }

    pub fn border(&self) -> &[Stretch] {
        &self.border
    }

    /// The outline as far as it may come into the rectangle; nothing if all of that lies outside of the face. `border`: as
    /// far as it may come into a larger one, which does not lie outside.
    pub fn inside(&self, middle: At, half: At, border: &[Stretch]) -> Result<Option<Box<[Stretch]>>> {
        if border.is_empty() {
            return Ok(Some(Box::default()));
        }
        let mut near = Vec::new();
        for stretch in border {
            self.add_near(stretch, middle, half, CUTS, &mut near)?;
        }
        Ok(if near.is_empty() && !self.has(middle)? { None } else { Some(near.into()) })
    }

    fn add_near(&self, stretch: &Stretch, middle: At, half: At, cuts: usize, near: &mut Vec<Stretch>) -> Result<()> {
        if !stretch.may_enter(middle, half) {
            return Ok(());
        }
        if cuts == 0 || (0..2).all(|i| stretch.off[i] <= 0.1 * half[i]) {
            near.push(*stretch);
            return Ok(());
        }
        let [from, to] = stretch.from_to;
        let halfway = 0.5 * (from + to);
        for from_to in [[from, halfway], [halfway, to]] {
            self.add_near(&self.stretch(stretch.curve, from_to)?, middle, half, cuts - 1, near)?;
        }
        Ok(())
    }
}

impl Stretch {
    fn may_enter(&self, middle: At, half: At) -> bool {
        let [p, q] = self.ends;
        let room = [0, 1].map(|i| half[i] * (1.0 + 1e-9) + self.off[i]);
        if (0..2).any(|i| p[i].min(q[i]) - middle[i] > room[i] || middle[i] - p[i].max(q[i]) > room[i]) {
            return false;
        }
        // Across the line.
        let n = [q[1] - p[1], p[0] - q[0]];
        let aside = n[0] * (middle[0] - p[0]) + n[1] * (middle[1] - p[1]);
        aside.abs() <= n[0].abs() * room[0] + n[1].abs() * room[1]
    }
}
