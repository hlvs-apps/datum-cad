//! The construction plane the user chose: where points in empty space lie.

use datum_view_proto::{FreePlane, NamedView, Scene, SectionPlane, Surface};

use super::super::geo::*;
use super::super::section::{find_again, offset_along};
use super::super::words;
use crate::viewport::exact;
use crate::viewport::plane::Plane;
use crate::viewport::Grid;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Choice {
    /// The world plane that faces the user best.
    Auto,
    View(NamedView),
    /// Along a flat face that was clicked, with this normal.
    Face(V),
    /// Where the section is.
    Cut,
}

/// Which click the grid waits for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ask {
    Point,
    Face,
    /// The one that was clicked is not flat.
    FlatFace,
}

/// The face the origin lies on, to find it again in the next build.
#[derive(Clone, Copy, Debug)]
struct On {
    face: u32,
    /// All of the plane lies on it.
    flat: bool,
}

#[derive(Debug)]
pub struct Board {
    pub choice: Choice,
    /// What "Automatic" is at the moment.
    auto: NamedView,
    origin: V,
    /// The geometry gave the origin. Else the user chose it, or it is from the mesh.
    given: bool,
    on: Option<On>,
    cut: Option<SectionPlane>,
    /// The user put the cut there by eye.
    pub cut_by_hand: bool,
    /// Shown also while nothing is measured.
    pub always: bool,
    pub ask: Option<Ask>,
}

impl Default for Board {
    fn default() -> Self {
        Board {
            choice: Choice::Auto,
            auto: NamedView::Top,
            origin: [0.0; 3],
            given: true,
            on: None,
            cut: None,
            cut_by_hand: false,
            always: false,
            ask: None,
        }
    }
}

pub fn view_name(view: NamedView) -> &'static str {
    match view {
        NamedView::Top => "Top",
        NamedView::Bottom => "Bottom",
        NamedView::Front => "Front",
        NamedView::Back => "Back",
        NamedView::Right => "Right",
        NamedView::Left => "Left",
        NamedView::Iso => "Corner",
    }
}

impl Board {
    /// Once per frame. `back`: towards the viewer. `held`: something is being measured, so the
    /// plane stays what it is.
    pub fn follow(
        &mut self,
        back: Option<V>,
        cut: Option<SectionPlane>,
        by_hand: bool,
        held: bool,
    ) {
        self.cut = cut;
        self.cut_by_hand = by_hand;
        if self.choice == Choice::Cut && cut.is_none() {
            self.choice = Choice::Auto;
        }
        if let Some(back) = back.and_then(unit).filter(|_| !held) {
            self.auto = Plane::best(back, self.auto);
        }
    }

    /// The user looks from a standard side: the plane of that side comes along.
    pub fn look_from(&mut self, view: NamedView) {
        if view != NamedView::Iso && self.choice != Choice::Auto {
            self.choice = Choice::View(view);
        }
    }

    pub fn choose(&mut self, choice: Choice) {
        self.choice = choice;
        self.ask = None;
    }

    /// The origin goes to this point of `face`; a plane on a face stays parallel to it.
    pub fn through(&mut self, p: V, given: bool, face: Option<u32>) {
        self.ask = None;
        self.origin = p;
        self.given = given;
        self.on = face.map(|face| On { face, flat: false });
        if self.choice == Choice::Cut {
            self.choice = Choice::Auto;
        }
    }

    /// On the face that was clicked at `p`, and it begins at the nearest corner, or else in the
    /// middle of a circle on it: there its numbers mean something.
    pub fn on_face(&mut self, scene: &Scene, face: Option<u32>, p: V) {
        let surface = face.and_then(|f| Some(&scene.faces.get(f as usize)?.surface));
        let (Some(face), Some(Surface::Plane { normal, .. })) = (face, surface) else {
            self.ask = Some(Ask::FlatFace);
            return;
        };
        let [corners, middles] = marks(scene, face);
        let mark = nearest(&corners, p).or_else(|| nearest(&middles, p));
        self.through(mark.unwrap_or(p), mark.is_some(), None);
        self.on = Some(On { face, flat: true });
        self.choice = Choice::Face(*normal);
    }

    /// Another build of the design. The plane moves with the face it lies on or begins at. Where
    /// that is gone it stays, and is called by its place.
    pub fn rebuilt(&mut self, old: &Scene, new: &Scene) {
        let Some(on) = self.on.take() else {
            return;
        };
        let Some((face, origin, marked)) = follow(old, new, on.face, self.origin) else {
            self.given = false;
            return;
        };
        self.origin = origin;
        self.given &= marked;
        self.on = Some(On { face, ..on });
    }

    pub fn home(&mut self) {
        self.ask = None;
        self.origin = [0.0; 3];
        self.given = true;
        self.on = None;
        if matches!(self.choice, Choice::Face(_) | Choice::Cut) {
            self.choice = Choice::Auto;
        }
    }

    pub fn is_home(&self) -> bool {
        self.origin == [0.0; 3] && matches!(self.choice, Choice::Auto | Choice::View(_))
    }

    pub fn plane(&self) -> Plane {
        let view = |v| Plane::of_view(v, self.origin);
        let found = match (self.choice, self.cut) {
            (Choice::Auto, _) => view(self.auto),
            (Choice::View(v), _) => view(v),
            (Choice::Face(normal), _) => Some(Plane::facing(normal, self.origin)),
            (Choice::Cut, Some(cut)) => unit(cut.normal).map(|n| {
                // The origin of the world, straight onto the cut.
                Plane::facing(n, scale(n, cut.offset / len(cut.normal)))
            }),
            (Choice::Cut, None) => None,
        };
        found.unwrap_or(Plane {
            origin: self.origin,
            u: [1.0, 0.0, 0.0],
            v: [0.0, 1.0, 0.0],
        })
    }

    /// What to call it: `Top`, `Front at y 12.00`, `On a face`.
    pub fn name(&self) -> String {
        let n = self.plane().normal();
        let view = match self.choice {
            Choice::Auto => Some(self.auto),
            Choice::View(v) => Some(v),
            Choice::Face(_) if self.on.is_some_and(|on| on.flat) => return "On a face".into(),
            Choice::Face(_) => side(n),
            Choice::Cut => return "On the cut".into(),
        };
        let Some(view) = view else {
            return format!("Through {}", words::point(self.origin));
        };
        let name = view_name(view);
        let axis = (0..3).find(|k| n[*k].abs() > 0.5).unwrap_or(2);
        match self.origin[axis] {
            0.0 => name.into(),
            at => format!("{name} at {} {}", ["x", "y", "z"][axis], words::num(at)),
        }
    }

    /// Where a point in free space lies, and whether the geometry gave that.
    pub fn free(&self) -> (FreePlane, bool) {
        let plane = self.plane();
        let free = FreePlane {
            name: self.name(),
            origin: plane.origin,
            normal: plane.normal(),
            height: 0.0,
        };
        let given = match self.choice {
            Choice::Cut => !self.cut_by_hand,
            _ => self.given,
        };
        (free, given)
    }

    pub fn grid(&self) -> Grid {
        Grid {
            plane: self.plane(),
            name: self.name(),
            on_top: !self.is_home(),
        }
    }
}

/// The standard view that has a plane with this normal.
fn side(n: V) -> Option<NamedView> {
    use NamedView::*;
    let has = |view: &NamedView| {
        let plane = Plane::of_view(*view, [0.0; 3]);
        plane.is_some_and(|p| dot(p.normal(), n) > 1.0 - 1e-9)
    };
    [Top, Bottom, Front, Back, Right, Left]
        .into_iter()
        .find(has)
}

/// The corners of a face, and the middles of the circles around it and in it.
fn marks(scene: &Scene, face: u32) -> [Vec<V>; 2] {
    let around = || {
        (0u32..)
            .zip(&scene.edges)
            .filter(|(_, e)| e.faces.contains(&face))
            .map(|(i, _)| i)
    };
    [
        around()
            .filter_map(|e| exact::ends_of(scene, e))
            .flatten()
            .collect(),
        around()
            .filter_map(|e| Some(exact::circle_of(scene, e)?.center))
            .collect(),
    ]
}

fn nearest(points: &[V], p: V) -> Option<V> {
    let far = |q: &&V| len(sub(**q, p));
    points
        .iter()
        .min_by(|a, b| far(a).total_cmp(&far(b)))
        .copied()
}

/// Where a point of a face is in the next build: its face there, the place, and whether that is a
/// corner or a middle as before.
fn follow(old: &Scene, new: &Scene, face: u32, p: V) -> Option<(u32, V, bool)> {
    let surface = &old.faces.get(face as usize)?.surface;
    let normal = match surface {
        Surface::Plane { normal, .. } => *normal,
        Surface::Cylinder { axis, .. } | Surface::Cone { axis, .. } => across(*axis),
        _ => return None,
    };
    let (there, zero) = find_again(old, new, face, normal)?;
    let by = zero - offset_along(surface, normal)?;
    let moved = add(p, scale(normal, by));
    for (before, now) in marks(old, face).iter().zip(marks(new, there)) {
        if let Some(i) = before.iter().position(|q| len(sub(*q, p)) < 1e-6) {
            // As many as before: then they are the same ones, however far they moved.
            let same = now.get(i).filter(|_| now.len() == before.len());
            let now = same.copied().or_else(|| nearest(&now, moved));
            return Some((there, now.unwrap_or(moved), now.is_some()));
        }
    }
    Some((there, moved, false))
}
