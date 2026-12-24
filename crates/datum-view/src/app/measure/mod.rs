//! The measuring tool. It has two ways to work: from POINT to point, freely, with snaps and a
//! construction plane as in Rhino ([`points`], [`board`]), and between whole THINGS
//! ([`things`]). Both put their results into one list, where they stay until they are removed.
//!
//! ```text
//! viewport ── Spot ──► Measure::point ─► Run ─► Entry ─► Dimension ──► viewport
//!    ▲                      │              ▲
//!    └── Pointing ◄─────────┘              └── the kernel's exact answer
//! ```

pub mod board;
pub mod card;
mod points;
mod things;

use datum_view_proto::{
    Answer, ClientMsg, MeasureContext, MeasureKind, MeasuredEnd, Measurement, Query, QueryError,
    Scene, SnapKind, Target,
};

use self::board::{Ask, Board};
use self::points::{Known, Point, Rail};
pub use self::points::{Run, Trust};
pub use self::things::{target_of, Things};
use super::geo::*;
use super::long::Long;
use super::selection::Pick;
use super::words;
use crate::viewport::snap::{Aim, Snaps, Spot};
use crate::viewport::{Dimension, Marked, Pointing, Shape};

#[cfg(test)]
pub use self::things::estimate;

/// The snaps that can be switched, in the order of their rank.
pub const SNAPS: [SnapKind; 9] = [
    SnapKind::End,
    SnapKind::Mid,
    SnapKind::Center,
    SnapKind::Quad,
    SnapKind::Intersection,
    SnapKind::Perpendicular,
    SnapKind::Tangent,
    SnapKind::Edge,
    SnapKind::Grid,
];

/// A result.
#[derive(Debug)]
pub enum Entry {
    Things(Box<Things>),
    Points(Run),
}

impl Entry {
    /// Good for as long as the result is what it is, whatever the kernel still says about it.
    pub fn id(&self) -> u64 {
        match self {
            Entry::Things(t) => t.id,
            Entry::Points(r) => r.id,
        }
    }

    fn things(&self) -> Option<&Things> {
        match self {
            Entry::Things(t) => Some(t),
            Entry::Points(_) => None,
        }
    }

    /// The number alone, as it is copied: with every digit that counts.
    pub fn number(&self) -> Option<String> {
        let v = match self {
            Entry::Things(t) => t.value()?.1,
            Entry::Points(r) => r.value()?,
        };
        let text = format!("{v:.4}");
        Some(text.trim_end_matches('0').trim_end_matches('.').to_owned())
    }

    /// All of it in one line.
    pub fn line(&self) -> String {
        match self {
            Entry::Things(t) => t.line(),
            Entry::Points(r) => r.line(),
        }
    }
}

/// Something the user asked the tool for.
#[derive(Debug)]
pub enum Act {
    /// Measure whole things, or points.
    Things(bool),
    /// Go on from the last point, the lengths added up; again: that was all.
    Path,
    /// Three points; again: back to distances.
    Angle,
    Snap(SnapKind, bool),
    /// One step back, and out of the tool when there is none left.
    Back,
    /// Keep one result drawn strongly, or not any more.
    Select(usize),
    /// Put a result into the message.
    Attach(usize),
    Plane(board::Choice),
    AskPlane(Ask),
    PlaneHome,
    KeepGrid(bool),
    /// Over the model: show the snaps and the grid, or put them away.
    Settings(bool),
}

#[derive(Debug)]
pub struct Measure {
    pub on: bool,
    /// Between whole things, not points.
    pub things: bool,
    pub entries: Vec<Entry>,
    /// The last of them is of one thing and still takes a second.
    pub half: bool,
    /// The points clicked so far.
    pub open: Option<Run>,
    /// What the next points make.
    pub shape: Shape,
    pub snaps: Snaps,
    pub board: Board,
    /// The direction the user keeps (Tab).
    pub keep: Option<Rail>,
    /// From where on the construction plane the point goes up.
    pub lift: Option<Rail>,
    /// Where a click would go right now.
    live: Option<Spot>,
    /// The snaps and the grid are in the card over the model, too.
    pub settings: bool,
    pub selected: Option<usize>,
    /// The result the pointer is on, in the list or in the view.
    pub hovered: Option<usize>,
    /// The questions for a volume.
    volumes: Long<()>,
    requests: u64,
    /// Counts the results.
    made: u64,
}

impl Default for Measure {
    fn default() -> Self {
        let off = [SnapKind::Grid];
        let on: Vec<SnapKind> = SNAPS.into_iter().filter(|k| !off.contains(k)).collect();
        Measure {
            on: false,
            things: false,
            entries: Vec::new(),
            half: false,
            open: None,
            shape: Shape::Line,
            snaps: Snaps::of(&on),
            board: Board::default(),
            keep: None,
            lift: None,
            live: None,
            settings: false,
            selected: None,
            hovered: None,
            volumes: Long::default(),
            requests: 0,
            made: 0,
        }
    }
}

impl Measure {
    pub fn enter(&mut self) {
        self.on = true;
        self.things = false;
    }

    /// Out of the tool. The results stay.
    pub fn leave(&mut self) {
        self.finish();
        self.on = false;
        self.half = false;
        self.shape = Shape::Line;
        self.board.ask = None;
        self.live = None;
        self.hovered = None;
    }

    pub fn clear(&mut self) {
        self.entries.clear();
        self.half = false;
        self.open = None;
        self.keep = None;
        self.lift = None;
        self.live = None;
        self.selected = None;
        self.hovered = None;
    }

    /// Whether there is anything a new build would make wrong.
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty() && self.open.is_none()
    }

    pub fn remove(&mut self, i: usize) {
        if i >= self.entries.len() {
            return;
        }
        if i + 1 == self.entries.len() {
            self.half = false;
        }
        self.entries.remove(i);
        self.hovered = None;
        self.selected = match self.selected {
            Some(s) if s == i => None,
            Some(s) if s > i => Some(s - 1),
            other => other,
        };
    }

    // ---- points --------------------------------------------------------------------------

    /// Something is begun and not finished: the pointer is on its way to the next point.
    pub fn busy(&self) -> bool {
        self.open.is_some() || self.lift.is_some()
    }

    /// Once per frame, before the view is drawn. `by_hand`: the user put the cut there by eye.
    pub fn follow(
        &mut self,
        back: Option<V>,
        cut: Option<datum_view_proto::SectionPlane>,
        by_hand: bool,
    ) {
        let held = self.busy();
        self.board.follow(back, cut, by_hand, held);
    }

    /// The point before the next one.
    fn from(&self) -> Option<V> {
        Some(self.open.as_ref()?.points.last()?.at)
    }

    /// What the view has to look for.
    pub fn pointing(&self) -> Option<Pointing> {
        if !self.on || self.things {
            return None;
        }
        let plane = self.board.plane();
        let asked = self.board.ask.is_some();
        let from = self.from().filter(|_| !asked);
        let up = self.lift.as_ref().and_then(|r| r.line(None));
        let kept = from.and_then(|p| self.keep.as_ref()?.line(Some(p)));
        // The line comes from a place that only the kernel knows exactly.
        let rails = [&self.lift, &self.keep].into_iter().flatten();
        let mut based = rails.filter_map(Rail::base).flat_map(Point::parts);
        let based = based.all(|p| p.known == Known::Exactly);
        let open = self.open.as_ref().filter(|_| !asked);
        Some(Pointing {
            aim: Aim {
                // A face is wanted then, the one under the pointer.
                snaps: match self.board.ask {
                    Some(Ask::Face | Ask::FlatFace) => Snaps::NONE,
                    _ => self.snaps,
                },
                from,
                line: up.or(kept).filter(|_| !asked),
                plane,
            },
            shape: self.shape,
            points: open.map_or(vec![], Run::places),
            sure: based && open.is_none_or(|r| !matches!(r.trust(), Trust::Estimate)),
            lifting: self.lift.is_some() && !asked,
        })
    }

    pub fn sees(&mut self, spot: Option<Spot>) {
        self.live = spot;
    }

    /// A click at `spot`. `lift`: it only says from where on the plane to go up. `double`: it
    /// came right after another one.
    pub fn point(&mut self, scene: &Scene, spot: &Spot, lift: bool, double: bool) {
        let plane = self.board.plane();
        match self.board.ask {
            Some(Ask::Point) => {
                let p = self.place(scene, spot, None);
                let face = spot.caught.face.filter(|_| !spot.is_cut());
                self.board.through(p.at, p.is_given(), face);
                return;
            }
            Some(Ask::Face | Ask::FlatFace) => {
                let face = spot.caught.face.filter(|_| !spot.is_cut());
                self.board.on_face(scene, face, spot.at);
                return;
            }
            None => {}
        }
        if lift && self.lift.is_none() {
            let rail = spot.line.and(self.keep.clone());
            let base = self.place(scene, spot, rail);
            self.lift = Some(Rail::Up(Box::new(base), plane));
            return;
        }
        // The same place twice measures nothing. And the second half of a double click on the
        // last point does not begin anew.
        let last = match self.entries.last() {
            Some(Entry::Points(r)) if double => r.points.last().map(|p| p.at),
            _ => None,
        };
        if (self.from().or(last)).is_some_and(|p| len(sub(p, spot.at)) < 1e-9) {
            return;
        }
        let rail = self.lift.take().or(self.keep.take());
        let point = self.place(scene, spot, rail);
        self.selected = None;
        let shape = self.shape;
        self.made += 1;
        let run = self.open.get_or_insert_with(|| Run {
            id: self.made,
            shape,
            points: Vec::new(),
            plane: (!plane.is_level()).then_some(plane),
        });
        run.shape = shape;
        run.points.push(point);
        let full = match shape {
            Shape::Line => run.points.len() == 2,
            Shape::Angle => run.points.len() == 3,
            Shape::Path => false,
        };
        if full {
            self.finish();
        }
    }

    /// The place that was pointed at. `rail`: the line it was kept on, unless that is an axis.
    fn place(&self, scene: &Scene, spot: &Spot, rail: Option<Rail>) -> Point {
        let rail = spot.line.map(|l| rail.unwrap_or(Rail::Axis(l.dir)));
        let (grid, by_hand) = (self.board.free(), self.board.cut_by_hand);
        Point::new(scene, spot, rail, self.from(), grid, by_hand)
    }

    /// What is open is done: kept when it is enough for a number, else dropped.
    fn finish(&mut self) {
        self.keep = None;
        self.lift = None;
        if let Some(run) = self.open.take().filter(|r| r.value().is_some()) {
            self.entries.push(Entry::Points(run));
            self.shape = Shape::Line;
        }
    }

    fn path(&mut self) {
        if self.shape == Shape::Path {
            self.finish();
            self.shape = Shape::Line;
            return;
        }
        // Two points of an angle are no path yet, but they are its first step.
        if self.open.is_none() {
            let goes_on = matches!(
                self.entries.last(),
                Some(Entry::Points(r)) if r.shape != Shape::Angle
            );
            if let Some(Entry::Points(run)) = goes_on.then(|| self.entries.pop()).flatten() {
                self.made += 1;
                let id = self.made;
                self.open = Some(Run { id, ..run });
            }
            self.selected = None;
            self.hovered = None;
        }
        self.become_shape(Shape::Path);
    }

    fn angle(&mut self) {
        if self.shape == Shape::Angle {
            self.become_shape(Shape::Line);
            return;
        }
        if self.shape == Shape::Path {
            self.finish();
        }
        self.become_shape(Shape::Angle);
    }

    fn become_shape(&mut self, shape: Shape) {
        self.shape = shape;
        if let Some(run) = &mut self.open {
            // A distance has one open point at most.
            if shape == Shape::Line {
                run.points.truncate(1);
            }
            run.shape = shape;
        }
    }

    /// One step back. Whether there was one.
    fn back(&mut self) -> bool {
        if self.board.ask.take().is_some() || self.lift.take().is_some() {
            return true;
        }
        if self.keep.take().is_some() {
            return true;
        }
        if self.things {
            if self.half {
                self.remove(self.entries.len().saturating_sub(1));
                return true;
            }
            return false;
        }
        if let Some(run) = &mut self.open {
            if run.shape == Shape::Angle && run.points.len() > 1 {
                run.points.pop();
            } else {
                self.finish();
            }
            return true;
        }
        std::mem::take(&mut self.shape) != Shape::Line
    }

    /// Tab: keep the direction the line has now, or let it go again. Whether it was of use.
    pub fn keep_direction(&mut self, scene: &Scene) -> bool {
        if !self.on || self.things || self.lift.is_some() {
            return false;
        }
        let Some(from) = self.from() else {
            return false;
        };
        let live = self.live.filter(|s| unit(sub(s.at, from)).is_some());
        self.keep = match (&self.keep, live) {
            (None, Some(s)) => Some(match s.line {
                Some(axis) => Rail::Axis(axis.dir),
                None => Rail::Towards(Box::new(self.place(scene, &s, None))),
            }),
            _ => None,
        };
        true
    }

    /// Carry out what is about the tool alone.
    pub fn act(&mut self, act: &Act) {
        match act {
            Act::Things(things) => {
                self.finish();
                self.half = false;
                self.board.ask = None;
                self.things = *things;
            }
            Act::Path => self.path(),
            Act::Angle => self.angle(),
            Act::Snap(kind, on) => self.snaps = self.snaps.with(*kind, *on),
            Act::Back => {
                if !self.back() {
                    self.leave();
                }
            }
            Act::Select(i) => {
                self.selected = (self.selected != Some(*i)).then_some(*i);
            }
            Act::Plane(choice) => self.board.choose(*choice),
            Act::AskPlane(ask) => {
                self.board.ask = (self.board.ask != Some(*ask)).then_some(*ask);
            }
            Act::PlaneHome => self.board.home(),
            Act::KeepGrid(on) => self.board.always = *on,
            Act::Settings(on) => self.settings = *on,
            Act::Attach(_) => {}
        }
    }

    // ---- things --------------------------------------------------------------------------

    /// The next thing picked: the second end of the open measurement, or a new one. `node`: what
    /// it belongs to.
    pub fn pick(&mut self, scene: &Scene, target: Target, node: u32) {
        self.made += 1;
        let id = self.made;
        match self.entries.last_mut() {
            Some(Entry::Things(e)) if self.half => {
                // The same thing twice is still one thing.
                if e.a != target {
                    e.to(scene, id, target, node);
                    self.half = false;
                }
            }
            _ => {
                let things = Things::new(scene, id, target, node);
                self.entries.push(Entry::Things(Box::new(things)));
                self.half = true;
            }
        }
        self.selected = None;
    }

    // ---- the exact answers -----------------------------------------------------------------

    fn runs(&mut self) -> impl Iterator<Item = &mut Run> {
        let kept = self.entries.iter_mut().filter_map(|e| match e {
            Entry::Points(r) => Some(r),
            Entry::Things(_) => None,
        });
        kept.chain(&mut self.open)
    }

    /// What the server has to be told by now about build `generation`: the volumes nobody waits for
    /// any more, and the exact queries still to be asked, which are marked as asked.
    pub fn say(&mut self, generation: u64) -> Vec<ClientMsg> {
        let entries = &self.entries;
        let waits = |r: u64| {
            let mut things = entries.iter().filter_map(Entry::things);
            things.any(|t| t.request == Some(r))
        };
        let mut out = self.volumes.take_back(|request, ()| waits(request));
        let mut ask = |request, query| {
            out.push(ClientMsg::Query {
                request,
                generation,
                query,
            });
        };
        let mut number = self.requests;
        for e in &mut self.entries {
            if let Entry::Things(e) = e {
                if let Some(query) = e.query().filter(|_| e.request.is_none()) {
                    number += 1;
                    e.request = Some(number);
                    if matches!(query, Query::Volume { .. }) {
                        self.volumes.add(number, ());
                    }
                    ask(number, query);
                }
            }
        }
        for run in self.runs() {
            for (request, q) in run.questions(&mut number) {
                ask(request, Query::Point(q));
            }
        }
        self.requests = number;
        out
    }

    /// The number of another question to the server: of those that are not about measuring too.
    pub fn next_request(&mut self) -> u64 {
        self.requests += 1;
        self.requests
    }

    /// The connection was lost: what was not answered is asked again.
    pub fn forget_asked(&mut self) {
        self.volumes.forget();
        for e in &mut self.entries {
            if let Entry::Things(e) = e {
                e.request = None;
            }
        }
        self.runs().for_each(Run::forget_asked);
    }

    pub fn answer(&mut self, scene: &Scene, request: u64, result: Result<Answer, QueryError>) {
        self.volumes.answered(request);
        let result = result.map_err(|e| match e {
            QueryError::NoScene => "there is no finished build to measure".into(),
            QueryError::StaleRef { built, current } => format!(
                "this was picked in build {built}, the model is now build {current}; pick again"
            ),
            other => other.to_string(),
        });
        const OTHER: &str = "the server answered something else";
        // An answer to something removed or replaced meanwhile has no taker.
        let thing = self.entries.iter_mut().find_map(|e| match e {
            Entry::Things(e) if e.request == Some(request) => Some(e),
            _ => None,
        });
        if let Some(e) = thing {
            e.answered(result.and_then(|a| match a {
                Answer::Measure(m) => Ok(m),
                _ => Err(OTHER.into()),
            }));
            return;
        }
        let at = result.and_then(|a| match a {
            Answer::Point { at } => Ok(at),
            _ => Err(OTHER.into()),
        });
        if !self.runs().any(|r| r.answer(scene, request, &at)) {
            return;
        }
        // What the next point is kept to may have been found from the one that moved now.
        let from = self.from();
        for rail in [&mut self.keep, &mut self.lift].into_iter().flatten() {
            rail.follow(scene, from);
        }
    }

    // ---- what is drawn ---------------------------------------------------------------------

    /// The things the measurement at hand is about.
    pub fn marked(&self) -> Vec<Marked> {
        let at_hand = self
            .hovered
            .or(self.selected)
            .and_then(|i| self.entries.get(i));
        let last = self.entries.last().filter(|_| self.things);
        match at_hand.or(last) {
            Some(Entry::Things(e)) => e.marked(),
            _ => vec![],
        }
    }

    /// The results as they are drawn, each with its place in the list.
    pub fn dimensions(&self, scene: &Scene) -> Vec<(usize, Dimension)> {
        let strong = self.hovered.or(self.selected);
        let drawn = |(i, e): (usize, &Entry)| {
            let d = match e {
                Entry::Things(t) => things::dimension(scene, t),
                Entry::Points(r) => r.dimension(),
            }?;
            let marked = strong == Some(i);
            Some((i, Dimension { marked, ..d }))
        };
        self.entries.iter().enumerate().filter_map(drawn).collect()
    }

    // ---- for the agent ---------------------------------------------------------------------

    /// A result with everything there is to say about it.
    pub fn context(&self, scene: &Scene, i: usize) -> Option<MeasureContext> {
        let generation = scene.generation;
        Some(match self.entries.get(i)? {
            Entry::Points(r) => MeasureContext {
                generation,
                kind: match r.shape {
                    Shape::Line => MeasureKind::Distance,
                    Shape::Path => MeasureKind::Path,
                    Shape::Angle => MeasureKind::Angle,
                },
                shown: r.shown()?,
                value: r.value()?,
                exact: r.trust() == Trust::Exact,
                ends: r.points.iter().map(|p| end_of_point(scene, p)).collect(),
                line: r.places(),
                numbers: r.numbers(),
                view: None,
            },
            Entry::Things(t) => {
                let (shown, value) = t.value()?;
                let names = std::iter::once(&t.names.0).chain(&t.names.1);
                let targets = std::iter::once(t.a).chain(t.b);
                MeasureContext {
                    generation,
                    kind: MeasureKind::Things,
                    shown,
                    value,
                    exact: matches!(t.exact, Some(Ok(_))),
                    ends: names
                        .zip(targets)
                        .map(|(name, target)| MeasuredEnd {
                            name: name.clone(),
                            snap: None,
                            at: None,
                            on: Pick::target(scene, target).map(|p| p.context),
                            plane: None,
                        })
                        .collect(),
                    line: things::dimension(scene, t).map_or(vec![], |d| d.points),
                    numbers: t.best().cloned().unwrap_or_default(),
                    view: None,
                }
            }
        })
    }
}

fn end_of_point(scene: &Scene, p: &Point) -> MeasuredEnd {
    // What it is only level with is somewhere else.
    if p.is_level() {
        return MeasuredEnd {
            name: format!("{}, in free space", p.name()),
            snap: None,
            at: Some(p.at),
            on: None,
            plane: None,
        };
    }
    let face = p.caught.face;
    let node = face.and_then(|f| Some(scene.faces.get(f as usize)?.node));
    let on = node.and_then(|n| Pick::node(scene, n, Some((face?, p.at)), None));
    MeasuredEnd {
        name: p.name(),
        snap: Some(p.caught.snap),
        at: Some(p.at),
        on: on.map(|p| p.context),
        plane: p.plane.clone(),
    }
}

impl Things {
    /// The headline as shown, and its number.
    fn value(&self) -> Option<(String, f64)> {
        let (label, shown) = self.headline()?;
        let m: &Measurement = self.best()?;
        let v = match label {
            "Distance" => m.distance,
            "Axis distance" => m.axis_distance,
            "Between planes" => m.plane_distance,
            "Angle" => m.angle_deg,
            "Diameter" => m.diameter,
            "Length" => m.length,
            "Area" => m.area,
            _ => None,
        }?;
        Some((shown, v))
    }

    fn line(&self) -> String {
        let Some((label, shown)) = self.headline() else {
            return String::new();
        };
        let mut out = format!("{label} {shown}");
        if let Some(d) = self.delta() {
            let [x, y, z] = d.map(words::num);
            out = format!("{out}, dx {x}, dy {y}, dz {z}");
        }
        out = match &self.names.1 {
            Some(to) => format!("{out}, {} to {to}", self.names.0),
            None => format!("{out}, {}", self.names.0),
        };
        match &self.exact {
            Some(Ok(_)) => out,
            _ => format!("{out} (estimate)"),
        }
    }
}

/// Whether a point still waits for its exact place.
pub fn waits(run: &Run) -> bool {
    let mut parts = run.points.iter().flat_map(Point::parts);
    parts.any(|p| matches!(p.known, Known::Asked(_)))
}
