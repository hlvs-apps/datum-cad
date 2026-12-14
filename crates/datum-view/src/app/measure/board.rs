//! The construction plane the user chose: where points in empty space lie.

use datum_view_proto::{FreePlane, NamedView, SectionPlane};

use super::super::geo::*;
use super::super::words;
use crate::viewport::plane::Plane;
use crate::viewport::Grid;

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Choice {
    /// The world plane that faces the user best.
    Auto,
    View(NamedView),
    /// On a face that was clicked.
    Face(Plane),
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

#[derive(Debug)]
pub struct Board {
    pub choice: Choice,
    /// What "Automatic" is at the moment.
    auto: NamedView,
    origin: V,
    /// The geometry gave the origin. Else the user chose it, or it is from the mesh.
    given: bool,
    cut: Option<SectionPlane>,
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
            cut: None,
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
    pub fn follow(&mut self, back: Option<V>, cut: Option<SectionPlane>, held: bool) {
        self.cut = cut;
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

    /// The origin goes to this point; a plane on a face stays parallel to it.
    pub fn through(&mut self, p: V, given: bool) {
        self.ask = None;
        self.origin = p;
        self.given = given;
        match &mut self.choice {
            Choice::Face(plane) => plane.origin = p,
            Choice::Cut => self.choice = Choice::Auto,
            Choice::Auto | Choice::View(_) => {}
        }
    }

    pub fn on_face(&mut self, normal: V, p: V, given: bool) {
        self.ask = None;
        self.origin = p;
        self.given = given;
        self.choice = Choice::Face(Plane::facing(normal, p));
    }

    pub fn home(&mut self) {
        self.ask = None;
        self.origin = [0.0; 3];
        self.given = true;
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
            (Choice::Face(plane), _) => Some(plane),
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
        let view = match self.choice {
            Choice::Auto => self.auto,
            Choice::View(v) => v,
            Choice::Face(_) => return "On a face".into(),
            Choice::Cut => return "On the cut".into(),
        };
        let name = view_name(view);
        let n = self.plane().normal();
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
        (free, self.given || self.choice == Choice::Cut)
    }

    pub fn grid(&self) -> Grid {
        Grid {
            plane: self.plane(),
            name: self.name(),
            on_top: !self.is_home(),
        }
    }
}
