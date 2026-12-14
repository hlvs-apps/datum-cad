//! Measurements from point to point: a distance, the length along a path, an angle.
//!
//! A click gives a place and how to find it exactly ([`Find`]). Most are exact at once. Where a
//! curve or surface has no formula the kernel is asked, and whatever was taken from that point
//! (the foot of a perpendicular, a point level with it) follows when it answers.

use datum_view_proto::{Curve, FreePlane, Measurement, PointOn, PointRule, Scene, SnapKind};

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

/// The line a point is kept on, with the place that says which, if one had to be pointed at.
#[derive(Clone, Debug)]
pub enum Rail {
    /// Along an axis of the grid, through the point before.
    Axis(V),
    /// Through the point before and this place.
    Towards(Box<Point>),
    /// Straight up from the grid, where this place is over it.
    Up(Box<Point>, Plane),
}

impl Rail {
    pub fn line(&self, before: Option<V>) -> Option<Line> {
        Some(match self {
            Rail::Axis(dir) => Line {
                through: before?,
                dir: *dir,
            },
            Rail::Towards(p) => Line {
                through: before?,
                dir: unit(sub(p.at, before?))?,
            },
            Rail::Up(p, plane) => {
                let [x, y, _] = plane.local(p.at);
                Line {
                    through: plane.point([x, y, 0.0]),
                    dir: plane.normal(),
                }
            }
        })
    }

    pub fn base(&self) -> Option<&Point> {
        match self {
            Rail::Axis(_) => None,
            Rail::Towards(p) | Rail::Up(p, _) => Some(p),
        }
    }

    /// The point before is now known better.
    pub fn follow(&mut self, scene: &Scene, before: Option<V>) {
        if let Rail::Towards(p) | Rail::Up(p, _) = self {
            p.follow(scene, before);
        }
    }
}

#[derive(Clone, Debug)]
pub struct Point {
    pub at: V,
    /// What was caught: `corner of plate`.
    what: String,
    pub caught: Caught,
    /// Then it is the point of this line level with what was caught.
    rail: Option<Rail>,
    /// How far along that line it is, where nothing was caught.
    far: f64,
    pub known: Known,
    /// The user chose the place, not the geometry.
    by_eye: bool,
    /// For a point in free space.
    pub plane: Option<FreePlane>,
}

impl Point {
    /// `before`: the point before. `grid`: where points in free space lie, and whether the geometry
    /// gave that. `cut_by_hand`: what lies on the cut is no better than where the user put it.
    pub fn new(
        scene: &Scene,
        spot: &Spot,
        rail: Option<Rail>,
        before: Option<V>,
        grid: (FreePlane, bool),
        cut_by_hand: bool,
    ) -> Point {
        let caught = spot.caught;
        let by_eye = match caught.snap {
            SnapKind::Free => true,
            SnapKind::Grid => !grid.1,
            SnapKind::Face | SnapKind::Edge | SnapKind::Cut => {
                !spot.line.is_some_and(|l| is_level(scene, &caught, &l))
            }
            _ => false,
        } || cut_by_hand && caught.is_on_cut();
        let free = matches!(caught.snap, SnapKind::Free | SnapKind::Grid);
        let mut p = Point {
            at: spot.at,
            what: name(scene, &caught),
            caught,
            rail,
            far: spot
                .line
                .map_or(0.0, |l| dot(sub(spot.at, l.through), l.dir)),
            known: match caught.asks {
                true => Known::Wanted,
                false => Known::Exactly,
            },
            by_eye,
            plane: free.then_some(grid.0),
        };
        p.place(before);
        p
    }

    /// It is only as far along a line as what was caught, and not there.
    pub fn is_level(&self) -> bool {
        self.rail.is_some() && self.plane.is_none() && len(sub(self.at, self.caught.at)) > 1e-6
    }

    /// `corner of plate`, `level with corner of plate`, `free space`.
    pub fn name(&self) -> String {
        match self.is_level() {
            true => format!("level with {}", self.what),
            false => self.what.clone(),
        }
    }

    /// Whether all of where it is comes from the geometry, exactly.
    pub fn is_given(&self) -> bool {
        let given = |p: &Point| !p.by_eye && p.known == Known::Exactly;
        self.parts().all(given)
    }

    /// The point and the places its line comes from.
    pub fn parts(&self) -> impl Iterator<Item = &Point> {
        std::iter::successors(Some(self), |p| p.rail.as_ref()?.base())
    }

    fn base_mut(&mut self) -> Option<&mut Point> {
        match self.rail.as_mut()? {
            Rail::Axis(_) => None,
            Rail::Towards(p) | Rail::Up(p, _) => Some(p),
        }
    }

    /// The part that asked this.
    fn asked(&mut self, asked: &Known) -> Option<&mut Point> {
        match self.known == *asked {
            true => Some(self),
            false => self.base_mut()?.asked(asked),
        }
    }

    /// Whether what to ask about it depends on the point before.
    fn asks_from_before(&self) -> bool {
        matches!(
            self.caught.find,
            Some(
                Find::Tangent { .. }
                    | Find::On(PointOn {
                        rule: PointRule::Foot { .. } | PointRule::FootOnPlane { .. },
                        ..
                    })
            )
        )
    }

    /// Whether where it is depends on the point before.
    fn follows(&self) -> bool {
        let tied = |p: &Point| matches!(p.rail, Some(Rail::Axis(_) | Rail::Towards(_)));
        self.parts().any(|p| p.asks_from_before() || tied(p))
    }

    /// The questions that can be asked now. `sure`: the point before stays where it is. Whether
    /// this one does.
    fn ask(&mut self, sure: bool, number: &mut u64, out: &mut Vec<(u64, PointOn)>) -> bool {
        let based = self.base_mut().is_none_or(|b| b.ask(sure, number, out));
        let ready = sure || !self.asks_from_before();
        if let (Known::Wanted, true, Some(Find::On(on))) = (&self.known, ready, self.caught.find) {
            *number += 1;
            self.known = Known::Asked(*number);
            out.push((*number, on));
        }
        let known = matches!(self.known, Known::Exactly | Known::Roughly(_));
        known && based && (sure || !self.follows())
    }

    /// What was asked and not answered is asked again.
    fn forget_asked(&mut self) {
        if matches!(self.known, Known::Asked(_)) {
            self.known = Known::Wanted;
        }
        if let Some(base) = self.base_mut() {
            base.forget_asked();
        }
    }

    /// The point before, or the place its line comes from, is now known better.
    fn follow(&mut self, scene: &Scene, before: Option<V>) {
        if let Some(base) = self.base_mut() {
            base.follow(scene, before);
        }
        if let (Some(before), Some(find)) = (before, self.caught.find) {
            self.look_from(scene, before, find);
        }
        self.place(before);
    }

    /// Find the foot of a perpendicular, or where a line touches, from another place.
    fn look_from(&mut self, scene: &Scene, before: V, find: Find) {
        let now = match find {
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
        };
        if now == find {
            return;
        }
        self.caught.find = Some(now);
        match now {
            // What had to be asked before has to be asked again.
            Find::On(_) if self.caught.asks => self.known = Known::Wanted,
            Find::On(on) => match exact::solve(scene, &on) {
                Solved::At(p) => self.found(p),
                Solved::Ask => self.known = Known::Wanted,
                Solved::Nowhere => {
                    let why = "there is no perpendicular from the point before";
                    self.known = Known::Roughly(why.into());
                }
            },
            Find::Tangent { circle, from } => {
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
        }
    }

    fn found(&mut self, at: V) {
        self.caught.at = at;
        self.known = Known::Exactly;
    }

    fn place(&mut self, before: Option<V>) {
        let line = self.rail.as_ref().and_then(|r| r.line(before));
        self.at = match (line, &self.plane) {
            (None, _) => self.caught.at,
            (Some(l), None) => l.foot(self.caught.at),
            (Some(l), Some(_)) => add(l.through, scale(l.dir, self.far)),
        };
        if let Some(p) = &mut self.plane {
            p.height = dot(sub(self.at, p.origin), p.normal);
        }
    }
}

/// Whether all of the face or edge that was caught is at one height along the line, so that it
/// does not matter where on it the pointer was.
fn is_level(scene: &Scene, c: &Caught, line: &Line) -> bool {
    let along = |d: &V| dot(*d, line.dir).abs();
    match (c.snap, c.edge.and_then(|e| scene.edges.get(e as usize))) {
        // On a line no other face is caught.
        (SnapKind::Face, _) => true,
        (_, Some(e)) => match &e.curve {
            Curve::Line { direction } => along(direction) < 1e-9,
            Curve::Circle { axis, .. } => along(axis) > 1.0 - 1e-9,
            Curve::Other { .. } => false,
        },
        _ => false,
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
    /// Between the two places exactly, but the user chose one of them, or the direction or the
    /// plane it was found with, and not the geometry.
    ByEye,
    /// The exact answer is on its way.
    Estimate,
    Rough(String),
}

/// The points of one measurement.
#[derive(Clone, Debug)]
pub struct Run {
    /// Another one for every result.
    pub id: u64,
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
        for p in self.points.iter().flat_map(Point::parts) {
            match &p.known {
                Known::Roughly(why) => return Trust::Rough(why.clone()),
                Known::Wanted | Known::Asked(_) => waits = true,
                Known::Exactly => {}
            }
            by_eye |= p.by_eye;
        }
        match (waits, by_eye) {
            (true, _) => Trust::Estimate,
            (_, true) => Trust::ByEye,
            _ => Trust::Exact,
        }
    }

    /// Let every point follow from the one before it, as far as that is known.
    fn settle(&mut self, scene: &Scene) {
        let mut before = None;
        for p in &mut self.points {
            p.follow(scene, before);
            before = Some(p.at);
        }
    }

    /// The questions that can be asked now; `number` counts them.
    pub fn questions(&mut self, number: &mut u64) -> Vec<(u64, PointOn)> {
        let mut out = Vec::new();
        let mut sure = true;
        for p in &mut self.points {
            sure = p.ask(sure, number, &mut out);
        }
        out
    }

    /// The kernel's answer, if it was this run that asked.
    pub fn answer(&mut self, scene: &Scene, request: u64, at: &Result<V, String>) -> bool {
        let asked = Known::Asked(request);
        let Some(p) = self.points.iter_mut().find_map(|p| p.asked(&asked)) else {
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
        self.points.iter_mut().for_each(Point::forget_asked);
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
            format!("{} ({at})", p.name())
        });
        out = format!("{out}, {}", ends.collect::<Vec<_>>().join(" to "));
        match self.trust() {
            Trust::Exact => {}
            Trust::ByEye => out += " (by eye)",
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
