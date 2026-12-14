//! Measurements from point to point: a distance, the length along a path, an angle.
//!
//! A click gives a place and how to find it exactly ([`Find`]). Most are exact at once. Where a
//! curve or surface has no formula the kernel is asked, and whatever was taken from that point
//! (the foot of a perpendicular, a point level with it) follows when it answers.

use datum_view_proto::{FreePlane, Measurement, PointOn, PointRule, Scene, SnapKind};

use super::super::geo::*;
use super::super::words;
use super::things::node_name;
use crate::viewport::exact::{self, Solved};
use crate::viewport::live::{angle_at, length_along};
use crate::viewport::plane::Plane;
use crate::viewport::snap::{Caught, Find, Line, Spot};
use crate::viewport::{Dimension, Shape};

/// How well a point is known.
#[derive(Clone, Debug, PartialEq)]
pub enum Known {
    Exactly,
    /// The kernel has to be asked.
    Wanted,
    /// It was asked, under this number.
    Asked(u64),
    /// It could not tell, and why.
    Roughly(String),
}

#[derive(Clone, Debug)]
pub struct Point {
    pub at: V,
    /// `corner of plate`.
    pub name: String,
    pub caught: Caught,
    /// It is the point of this line level with what was caught.
    line: Option<Line>,
    /// That line goes through the point before.
    tied: bool,
    pub known: Known,
    /// For a point in free space.
    pub plane: Option<FreePlane>,
}

impl Point {
    /// `tied`: the line it was kept on starts at the point before.
    pub fn new(scene: &Scene, spot: &Spot, tied: bool, plane: FreePlane) -> Point {
        let free = matches!(spot.caught.snap, SnapKind::Free | SnapKind::Grid);
        Point {
            at: spot.at,
            name: match (free, spot.line.is_some()) {
                (true, _) => "free space".into(),
                (false, false) => name(scene, &spot.caught),
                (false, true) => format!("level with {}", name(scene, &spot.caught)),
            },
            caught: spot.caught,
            line: spot.line,
            tied: tied && spot.line.is_some(),
            known: match spot.caught.asks {
                true => Known::Wanted,
                false => Known::Exactly,
            },
            plane: free.then_some(plane),
        }
    }

    /// Whether where it is depends on the point before.
    fn follows(&self) -> bool {
        let from = matches!(
            self.caught.find,
            Some(
                Find::Tangent { .. }
                    | Find::On(PointOn {
                        rule: PointRule::Foot { .. } | PointRule::FootOnPlane { .. },
                        ..
                    })
            )
        );
        from || self.tied
    }

    /// The point before is now known better.
    fn follow(&mut self, scene: &Scene, before: V) {
        if !self.follows() {
            return;
        }
        if let Some(line) = self.line.as_mut().filter(|_| self.tied) {
            line.through = before;
        }
        let find = self.caught.find.map(|find| match find {
            Find::On(mut on) => {
                match &mut on.rule {
                    PointRule::Foot { from } | PointRule::FootOnPlane { from, .. } => {
                        *from = before;
                    }
                    _ => {}
                }
                Find::On(on)
            }
            Find::Tangent { circle, .. } => Find::Tangent {
                circle,
                from: before,
            },
        });
        let moved = find != self.caught.find;
        self.caught.find = find;
        match find.filter(|_| moved) {
            Some(Find::On(on)) => match exact::solve(scene, &on) {
                Solved::At(p) => self.found(p),
                Solved::Ask => self.known = Known::Wanted,
                Solved::Nowhere => {
                    let why = "there is no perpendicular from the point before";
                    self.known = Known::Roughly(why.into());
                }
            },
            Some(Find::Tangent { circle, from }) => {
                let here = self.caught.at;
                let far = |p: &V| len(sub(*p, here));
                let near = circle
                    .tangents(from)
                    .into_iter()
                    .min_by(|a, b| far(a).total_cmp(&far(b)));
                match near {
                    Some(p) => self.found(p),
                    None => self.known = Known::Roughly("there is no tangent".into()),
                }
            }
            None => self.place(),
        }
    }

    fn found(&mut self, at: V) {
        self.caught.at = at;
        self.known = Known::Exactly;
        self.place();
    }

    fn place(&mut self) {
        let at = self.caught.at;
        self.at = self.line.map_or(at, |l| l.foot(at));
    }
}

/// `corner of plate`, `point on bore wall of bore_hole`.
fn name(scene: &Scene, c: &Caught) -> String {
    let face = c.face.and_then(|f| scene.faces.get(f as usize));
    let of = face.map_or("the model".into(), |f| node_name(scene, f.node));
    let part = || match face.and_then(|f| scene.part_of(f.node)) {
        Some(part) => node_name(scene, part),
        None => of.clone(),
    };
    match c.snap {
        SnapKind::End => format!("corner of {of}"),
        SnapKind::Intersection => format!("crossing at {of}"),
        SnapKind::Mid => format!("middle of an edge of {of}"),
        SnapKind::Quad => format!("quadrant of {of}"),
        SnapKind::Center => format!("center of {of}"),
        SnapKind::Perpendicular => format!("perpendicular to {of}"),
        SnapKind::Tangent => format!("tangent on {of}"),
        SnapKind::Edge => format!("edge of {of}"),
        SnapKind::Face => match face {
            Some(f) => format!("{} of {of}", words::surface_name(&f.surface).to_lowercase()),
            None => of,
        },
        // A cut surface belongs to no step.
        SnapKind::Cut => format!("cut through {}", part()),
        SnapKind::Grid | SnapKind::Free => "free space".into(),
    }
}

/// How far a number can be trusted.
#[derive(Clone, Debug, PartialEq)]
pub enum Trust {
    Exact,
    /// Between exact numbers, but a place was pointed at in empty space.
    ByEye,
    /// The exact answer is on its way.
    Estimate,
    Rough(String),
}

/// The points of one measurement.
#[derive(Clone, Debug)]
pub struct Run {
    pub shape: Shape,
    pub points: Vec<Point>,
    /// The construction plane, when its axes are not X, Y and Z.
    pub plane: Option<Plane>,
}

impl Run {
    pub fn places(&self) -> Vec<V> {
        self.points.iter().map(|p| p.at).collect()
    }

    pub fn trust(&self) -> Trust {
        let mut by_eye = false;
        let mut waits = false;
        for p in &self.points {
            match &p.known {
                Known::Roughly(why) => return Trust::Rough(why.clone()),
                Known::Wanted | Known::Asked(_) => waits = true,
                Known::Exactly => by_eye |= p.caught.snap == SnapKind::Free,
            }
        }
        match (waits, by_eye) {
            (true, _) => Trust::Estimate,
            (_, true) => Trust::ByEye,
            _ => Trust::Exact,
        }
    }

    /// Let every point follow from the one before it, as far as that is known.
    fn settle(&mut self, scene: &Scene) {
        for i in 1..self.points.len() {
            let (done, rest) = self.points.split_at_mut(i);
            if let (Some(before), Some(p)) = (done.last(), rest.first_mut()) {
                p.follow(scene, before.at);
            }
        }
    }

    /// The questions that can be asked now; `number` counts them.
    pub fn questions(&mut self, number: &mut u64) -> Vec<(u64, PointOn)> {
        let mut out = Vec::new();
        let mut sure = true;
        for p in &mut self.points {
            let ready = sure || !p.follows();
            if let (Known::Wanted, true, Some(Find::On(on))) = (&p.known, ready, p.caught.find) {
                *number += 1;
                p.known = Known::Asked(*number);
                out.push((*number, on));
            }
            sure = matches!(p.known, Known::Exactly | Known::Roughly(_));
        }
        out
    }

    /// The kernel's answer, if it was this run that asked.
    pub fn answer(&mut self, scene: &Scene, request: u64, at: &Result<V, String>) -> bool {
        let asked = Known::Asked(request);
        let Some(p) = self.points.iter_mut().find(|p| p.known == asked) else {
            return false;
        };
        match at {
            Ok(at) => p.found(*at),
            Err(why) => p.known = Known::Roughly(why.clone()),
        }
        self.settle(scene);
        true
    }

    /// The connection was lost: what was not answered is asked again.
    pub fn forget_asked(&mut self) {
        for p in &mut self.points {
            if matches!(p.known, Known::Asked(_)) {
                p.known = Known::Wanted;
            }
        }
    }

    /// The number it is about, mm or degrees.
    pub fn value(&self) -> Option<f64> {
        let at = self.places();
        match (self.shape, &at[..]) {
            (Shape::Angle, [a, c, b, ..]) => angle_at(*c, *a, *b),
            (Shape::Angle, _) | (_, [] | [_]) => None,
            (_, all) => Some(length_along(all)),
        }
    }

    pub fn shown(&self) -> Option<String> {
        let v = self.value()?;
        Some(match self.shape {
            Shape::Angle => words::deg(v),
            _ => words::mm(v),
        })
    }

    /// What the number is, if that needs saying.
    pub fn label(&self) -> &'static str {
        match self.shape {
            Shape::Line => "",
            Shape::Path => "along the path",
            Shape::Angle => "angle",
        }
    }

    /// From the first point to the last, where that is one straight way.
    pub fn delta(&self) -> Option<V> {
        match (self.shape, &self.points[..]) {
            (Shape::Line, [a, b]) => Some(sub(b.at, a.at)),
            _ => None,
        }
    }

    /// The other numbers worth reading, as label and value.
    pub fn rows(&self) -> Vec<(&'static str, String)> {
        let at = self.places();
        let mut out = Vec::new();
        if let Some(d) = self.delta() {
            out.push(("Δx Δy Δz", d.map(words::num).join("   ")));
            out.extend(directions(d).map(|text| ("Direction", text)));
            if let Some(p) = &self.plane {
                let own = p.axes().map(|a| words::num(dot(d, a)));
                out.push(("Along the grid", own.join("   ")));
            }
        }
        let steps = || -> Vec<String> {
            (at.windows(2).map(|w| words::num(len(sub(w[1], w[0]))))).collect()
        };
        match self.shape {
            Shape::Path if at.len() > 2 => {
                out.push(("Steps", steps().join(" + ")));
                if let (Some(a), Some(b)) = (at.first(), at.last()) {
                    out.push(("Straight", words::mm(len(sub(*b, *a)))));
                }
            }
            Shape::Angle if at.len() > 2 => out.push(("Sides", steps().join("   "))),
            _ => {}
        }
        out
    }

    /// The whole measurement in one line, to paste somewhere.
    pub fn line(&self) -> String {
        let Some(shown) = self.shown() else {
            return String::new();
        };
        let mut out = shown;
        if !self.label().is_empty() {
            out = format!("{out} {}", self.label());
        }
        if let Some(d) = self.delta() {
            let [x, y, z] = d.map(words::num);
            out = format!("{out}, dx {x}, dy {y}, dz {z}");
        }
        let ends = self.points.iter().map(|p| {
            let at = words::point(p.at);
            format!("{} ({at})", p.name)
        });
        out = format!("{out}, {}", ends.collect::<Vec<_>>().join(" to "));
        match self.trust() {
            Trust::Exact => {}
            Trust::ByEye => out += ", pointed at by eye",
            Trust::Estimate | Trust::Rough(_) => out += " (estimate)",
        }
        out
    }

    pub fn numbers(&self) -> Measurement {
        let delta = self.delta();
        Measurement {
            distance: delta.and(self.value()),
            delta,
            angle_deg: self.value().filter(|_| self.shape == Shape::Angle),
            length: self.value().filter(|_| self.shape == Shape::Path),
            ..Measurement::default()
        }
    }

    pub fn dimension(&self) -> Option<Dimension> {
        Some(Dimension {
            shape: self.shape,
            points: self.places(),
            text: self.shown()?,
            marked: false,
        })
    }
}

/// A direction by its angles to the axes; none along an axis or square to it, which the steps
/// say already.
fn directions(d: V) -> Option<String> {
    let u = unit(d)?;
    if let Some(k) = (0..3).find(|k| u[*k].abs() > 1.0 - 1e-9) {
        return Some(format!("along {}", ["X", "Y", "Z"][k]));
    }
    let to = |k: usize| {
        let mut axis = [0.0; 3];
        axis[k] = 1.0;
        let deg = len(cross(u, axis)).atan2(u[k].abs()).to_degrees();
        // Square to this axis: the two others say it all.
        (u[k].abs() > 1e-9).then(|| format!("{} to {}", words::deg(deg), ["X", "Y", "Z"][k]))
    };
    let all: Vec<String> = (0..3).filter_map(to).collect();
    Some(all.join("   "))
}
